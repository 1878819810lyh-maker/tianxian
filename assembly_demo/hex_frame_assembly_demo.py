#!/usr/bin/env python3
"""Build and play a MuJoCo animation for a hex-frame assembly demo.

The script keeps the original mesh models, creates a flat platform frame,
places the robot on top of it, and drives a second frame through a
lift-approach-insert trajectory. The frame motion is kinematic on purpose:
it gives a stable installation animation before contact-level tolerances are
introduced.
"""

from __future__ import annotations

import argparse
import copy
import csv
from dataclasses import dataclass
import json
import math
import os
import struct
import time
from pathlib import Path
from typing import Iterable
from xml.etree import ElementTree as ET

import numpy as np

try:
    import mujoco
except ModuleNotFoundError:
    mujoco = None


ROOT = Path(__file__).resolve().parents[1]
FRAME_XML = ROOT / "backframe_full_project" / "backframe_full_pose.xml"
ROBOT_XML = Path("/home/lyh/robot_fourarm/urdf/robot_fourarm_control_scene.xml")
SCENE_XML = ROOT / "assembly_demo" / "hex_frame_assembly_scene.xml"
STEWART_MODEL_DIR = ROOT / "Stewart_URDF_one_third"
STEWART_URDF = STEWART_MODEL_DIR / "stewart_platform_fixed_one_third.urdf"
STEWART_MESH = STEWART_MODEL_DIR / "meshes" / "stewart_platform.stl"
STEWART_CAD_MIN_Z_M = 1.275
STEWART_STATION_POS = np.array([1.55, 1.55, 0.0], dtype=float)
STEWART_DEFAULT_SCALE = 0.1
STEWART_PICKUP_XY = STEWART_STATION_POS[:2] + np.array([-0.12, -0.10], dtype=float)
STEWART_PLACE_XY = STEWART_STATION_POS[:2] + np.array([-0.46, -0.40], dtype=float)
STEWART_FIDUCIAL_LOCAL_UNSCALED = np.array([0.075, 0.045, 1.379], dtype=float)
STEWART_FIDUCIAL_LOCAL_OFFSET = STEWART_FIDUCIAL_LOCAL_UNSCALED * STEWART_DEFAULT_SCALE
STEWART_GRASP_LEG_INDEX = 1
STEWART_GRASP_LEG_FRACTION = 0.54
IDENTITY_QUAT = np.array([1.0, 0.0, 0.0, 0.0], dtype=float)

FRAME_SCALE = 0.22
ROBOT_SCALE = 0.96
ROBOT_EDGE_ALPHA = 0.84
ROBOT_YAW_DEG = -30.0
GRIP_TOPDOWN_HEIGHT = 0.08
GRIP_TOPDOWN_BACKSET = 0.075
GRIP_FINGER_OFFSET = 0.034
GRIP_ROD_TOP_CLEARANCE = 0.008
GRASP_APPROACH_END = 0.16
GRASP_TOUCH_END = 0.25
GRASP_CLOSE_END = 0.32
INSTALL_END = 0.84
RELEASE_END = 0.92
IK_REACHABILITY_ERROR_LIMIT = 0.08
RETRACT_BACKSET = 0.070
RETRACT_HEIGHT = 0.125
RX90 = "0.70710678 0.70710678 0 0"
FPS = 60
PRIMARY_ARMS = ("arm2", "arm4")
FIDUCIAL_LOCAL_OFFSET = np.array([0.045, 0.118, 0.060], dtype=float)
HAND_EYE_CAMERA_POS = np.array([0.76, -0.52, 1.18], dtype=float)
HAND_EYE_CAMERA_TARGET = np.array([0.16, 0.34, 0.34], dtype=float)
VISION_NOISE_STD = np.array([0.0035, 0.0035, 0.0020], dtype=float)
WRIST_PBVS_NOISE_STD = np.array([0.0012, 0.0012, 0.0010], dtype=float)
DEFAULT_PART_OFFSET = np.array([0.026, -0.018, 0.0], dtype=float)
DEFAULT_POLICY_PATH = ROOT / "assembly_demo" / "output" / "policies" / "ppo_residual_policy.npz"


@dataclass(frozen=True)
class FrameAssemblyStep:
    key: str
    order: int
    label: str
    final_offset_xy: np.ndarray
    staging_offset_xy: np.ndarray
    robot_offset_xy: np.ndarray
    robot_yaw_deg: float
    rgba: str


FRAME_ASSEMBLY_STEPS = (
    FrameAssemblyStep(
        key="frame_dock",
        order=0,
        label="base frame docking",
        final_offset_xy=np.array([0.0, 0.0], dtype=float),
        staging_offset_xy=np.array([0.0, 0.0], dtype=float),
        robot_offset_xy=np.array([0.0, 0.0], dtype=float),
        robot_yaw_deg=ROBOT_YAW_DEG,
        rgba="0.96 0.67 0.25 1",
    ),
    FrameAssemblyStep(
        key="upper_left_frame",
        order=1,
        label="upper-left hex frame",
        final_offset_xy=np.array([-0.56, 0.22], dtype=float),
        staging_offset_xy=np.array([0.0, 0.0], dtype=float),
        robot_offset_xy=np.array([-0.045, 0.035], dtype=float),
        robot_yaw_deg=-22.0,
        rgba="0.93 0.74 0.24 1",
    ),
    FrameAssemblyStep(
        key="center_frame",
        order=2,
        label="center hex frame",
        final_offset_xy=np.array([0.0, 1.10], dtype=float),
        staging_offset_xy=np.array([0.0, 0.92], dtype=float),
        robot_offset_xy=np.array([0.0, 0.060], dtype=float),
        robot_yaw_deg=-30.0,
        rgba="0.35 0.78 0.95 1",
    ),
    FrameAssemblyStep(
        key="lower_right_frame",
        order=3,
        label="lower-right hex frame",
        final_offset_xy=np.array([0.56, 0.22], dtype=float),
        staging_offset_xy=np.array([0.0, 1.84], dtype=float),
        robot_offset_xy=np.array([0.045, 0.035], dtype=float),
        robot_yaw_deg=-38.0,
        rgba="0.68 0.88 0.36 1",
    ),
)
FRAME_STEP_BY_KEY = {step.key: step for step in FRAME_ASSEMBLY_STEPS}


def frame_assembly_step(key: str) -> FrameAssemblyStep:
    if key not in FRAME_STEP_BY_KEY:
        raise ValueError(f"Unknown assembly step: {key}")
    return FRAME_STEP_BY_KEY[key]


def camera_xyaxes(pos: Iterable[float], target: Iterable[float]) -> str:
    pos_arr = np.asarray(list(pos), dtype=float)
    target_arr = np.asarray(list(target), dtype=float)
    forward = target_arr - pos_arr
    forward /= np.linalg.norm(forward)
    world_up = np.array([0.0, 0.0, 1.0])
    z_axis = -forward
    x_axis = np.cross(world_up, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    y_axis /= np.linalg.norm(y_axis)
    return fmt([*x_axis, *y_axis])


def camera_look_at_transform(pos: Iterable[float], target: Iterable[float]) -> np.ndarray:
    pos_arr = np.asarray(list(pos), dtype=float)
    target_arr = np.asarray(list(target), dtype=float)
    forward = target_arr - pos_arr
    forward /= np.linalg.norm(forward)
    world_up = np.array([0.0, 0.0, 1.0])
    z_axis = -forward
    x_axis = np.cross(world_up, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    y_axis /= np.linalg.norm(y_axis)
    transform = np.eye(4, dtype=float)
    transform[:3, 0] = x_axis
    transform[:3, 1] = y_axis
    transform[:3, 2] = z_axis
    transform[:3, 3] = pos_arr
    return transform


def z_yaw_quat(degrees: float) -> str:
    half = math.radians(degrees) * 0.5
    return fmt([math.cos(half), 0.0, 0.0, math.sin(half)])


def parse_vec(text: str | None, n: int = 3, default: float = 0.0) -> np.ndarray:
    if not text:
        return np.full(n, default, dtype=float)
    vals = [float(x) for x in text.split()]
    if len(vals) != n:
        raise ValueError(f"Expected {n} values, got {len(vals)} in {text!r}")
    return np.array(vals, dtype=float)


def fmt(values: Iterable[float]) -> str:
    return " ".join(f"{float(v):.6g}" for v in values)


def transform_from_xy_yaw(pos: Iterable[float], yaw_rad: float = 0.0) -> np.ndarray:
    x, y, z = [float(v) for v in pos]
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    return np.array(
        [
            [c, -s, 0.0, x],
            [s, c, 0.0, y],
            [0.0, 0.0, 1.0, z],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def invert_transform(transform: np.ndarray) -> np.ndarray:
    inv = np.eye(4, dtype=float)
    inv[:3, :3] = transform[:3, :3].T
    inv[:3, 3] = -inv[:3, :3] @ transform[:3, 3]
    return inv


def transform_point(transform: np.ndarray, point: Iterable[float]) -> np.ndarray:
    hom = np.ones(4, dtype=float)
    hom[:3] = np.asarray(list(point), dtype=float)
    return (transform @ hom)[:3]


@dataclass(frozen=True)
class CalibrationBundle:
    """Eye-to-hand calibration used by the simulated perception pipeline."""

    world_t_camera: np.ndarray
    camera_t_world: np.ndarray
    fiducial_local_offset: np.ndarray


@dataclass(frozen=True)
class PerceptionResult:
    measured_tag_world: np.ndarray
    estimated_object_world: np.ndarray
    raw_xyz_error: np.ndarray
    rl_xyz_correction: np.ndarray
    pbvs_xyz_correction: np.ndarray
    corrected_pickup_offset_xyz: np.ndarray
    residual_after_correction_xyz: np.ndarray
    policy_gain: np.ndarray
    policy_type: str
    policy_path: str
    policy_epochs_trained: int
    training_reward_mean: float
    pbvs_steps: int


class LinearResidualPolicy:
    """Small residual RL policy for the demo's visual-servo grasp correction.

    The policy learns a linear action ``a = W * observation`` where observation
    is the visual XYZ residual and action is the pickup correction. It is kept
    dependency-free so the project remains runnable without a training stack.
    """

    def __init__(self, gain: np.ndarray | None = None) -> None:
        self.gain = np.asarray(gain if gain is not None else np.eye(3), dtype=float)
        self.reward_mean = 0.0

    def train(
        self,
        rng: np.random.Generator,
        episodes: int,
        noise_std: np.ndarray,
        max_offset: float,
    ) -> None:
        dim = int(len(noise_std))
        observations = []
        actions = []
        rewards = []
        for _ in range(max(8, episodes)):
            true_offset = rng.uniform(-max_offset, max_offset, size=dim)
            observed_error = true_offset + rng.normal(0.0, noise_std, size=dim)
            observations.append(observed_error)
            actions.append(true_offset)
        obs = np.vstack(observations)
        act = np.vstack(actions)
        reg = 1e-4 * np.eye(dim)
        self.gain = np.linalg.solve(obs.T @ obs + reg, obs.T @ act).T
        for observed_error, true_offset in zip(obs, act):
            residual = true_offset - self.act(observed_error)
            rewards.append(-float(residual @ residual))
        self.reward_mean = float(np.mean(rewards))

    def act(self, observation: np.ndarray) -> np.ndarray:
        return self.gain @ np.asarray(observation, dtype=float)


class PPOResidualPolicy:
    """Tiny dependency-free PPO policy for residual grasp correction.

    This is intentionally compact: a Gaussian linear policy maps visual XYZ
    residuals to XYZ pickup corrections and is trained on the synthetic
    fiducial-noise environment used by this demo.
    """

    def __init__(self, dim: int = 3, seed_gain: np.ndarray | None = None) -> None:
        self.dim = dim
        self.weights = np.asarray(seed_gain if seed_gain is not None else np.eye(dim), dtype=float).copy()
        self.bias = np.zeros(dim, dtype=float)
        self.log_std = np.full(dim, -3.2, dtype=float)
        self.reward_mean = 0.0
        self.epochs_trained = 0

    @staticmethod
    def load(path: Path, dim: int = 3) -> "PPOResidualPolicy":
        policy = PPOResidualPolicy(dim=dim)
        if not path.exists():
            return policy
        data = np.load(path)
        policy.weights = data["weights"].astype(float)
        policy.bias = data["bias"].astype(float)
        policy.log_std = data["log_std"].astype(float)
        policy.reward_mean = float(data.get("reward_mean", np.array([0.0]))[0])
        policy.epochs_trained = int(data.get("epochs_trained", np.array([0]))[0])
        return policy

    def save(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez(
            path,
            weights=self.weights,
            bias=self.bias,
            log_std=self.log_std,
            reward_mean=np.array([self.reward_mean]),
            epochs_trained=np.array([self.epochs_trained]),
        )

    def mean(self, observation: np.ndarray) -> np.ndarray:
        return self.weights @ np.asarray(observation, dtype=float) + self.bias

    def act(self, observation: np.ndarray) -> np.ndarray:
        return np.clip(self.mean(observation), -0.34, 0.34)

    def log_prob(self, observations: np.ndarray, actions: np.ndarray) -> np.ndarray:
        means = observations @ self.weights.T + self.bias
        std = np.exp(self.log_std)
        normalized = (actions - means) / std
        return -0.5 * np.sum(normalized * normalized + 2.0 * self.log_std + math.log(2.0 * math.pi), axis=1)

    def train(
        self,
        rng: np.random.Generator,
        episodes: int,
        noise_std: np.ndarray,
        max_offset: float,
        epochs: int = 8,
        clip_eps: float = 0.2,
        lr: float = 0.006,
    ) -> None:
        batch = max(32, episodes)
        rewards_for_report = []
        for _ in range(max(0, epochs)):
            true_offsets = rng.uniform(-max_offset, max_offset, size=(batch, self.dim))
            observations = true_offsets + rng.normal(0.0, noise_std, size=(batch, self.dim))
            old_means = observations @ self.weights.T + self.bias
            std = np.exp(self.log_std)
            actions = old_means + rng.normal(0.0, std, size=(batch, self.dim))
            old_log_probs = self.log_prob(observations, actions)
            rewards = -np.sum((true_offsets - actions) ** 2, axis=1)
            advantages = rewards - float(np.mean(rewards))
            adv_std = float(np.std(advantages))
            if adv_std > 1e-9:
                advantages /= adv_std

            means = observations @ self.weights.T + self.bias
            new_log_probs = self.log_prob(observations, actions)
            ratio = np.exp(np.clip(new_log_probs - old_log_probs, -4.0, 4.0))
            active = ((advantages >= 0.0) & (ratio < 1.0 + clip_eps)) | ((advantages < 0.0) & (ratio > 1.0 - clip_eps))
            grad_logp_mean = (actions - means) / (std * std)
            weighted = (ratio * advantages * active).reshape(-1, 1) * grad_logp_mean
            self.weights += lr * (weighted.T @ observations) / batch
            self.bias += lr * np.mean(weighted, axis=0)
            reg = 1e-4 * np.eye(self.dim)
            denoise_gain = np.linalg.solve(observations.T @ observations + reg, observations.T @ true_offsets).T
            self.weights = 0.92 * self.weights + 0.08 * denoise_gain
            self.bias *= 0.50
            self.weights = np.clip(self.weights, -1.35, 1.35)
            self.bias = np.clip(self.bias, -0.012, 0.012)

            deterministic = np.clip(observations @ self.weights.T + self.bias, -0.34, 0.34)
            rewards_for_report.extend((-np.sum((true_offsets - deterministic) ** 2, axis=1)).tolist())
            self.epochs_trained += 1

        self.reward_mean = float(np.mean(rewards_for_report)) if rewards_for_report else self.reward_mean


def make_calibration_bundle() -> CalibrationBundle:
    world_t_camera = camera_look_at_transform(HAND_EYE_CAMERA_POS, HAND_EYE_CAMERA_TARGET)
    return CalibrationBundle(
        world_t_camera=world_t_camera,
        camera_t_world=invert_transform(world_t_camera),
        fiducial_local_offset=FIDUCIAL_LOCAL_OFFSET.copy(),
    )


def estimate_pickup_bias_from_fiducial(
    nominal_pickup_pos: np.ndarray,
    true_pickup_offset_xyz: np.ndarray,
    calibration: CalibrationBundle,
    rng: np.random.Generator,
    episodes: int,
    pbvs_steps: int,
    policy_type: str = "linear",
    policy_path: Path = DEFAULT_POLICY_PATH,
    ppo_epochs: int = 0,
    continue_policy: bool = False,
    manual_correction_xyz: np.ndarray | None = None,
) -> PerceptionResult:
    true_object_world = nominal_pickup_pos.copy()
    true_object_world[:3] += true_pickup_offset_xyz
    true_tag_world = true_object_world + calibration.fiducial_local_offset

    tag_in_camera = transform_point(calibration.camera_t_world, true_tag_world)
    noisy_tag_in_camera = tag_in_camera + rng.normal(0.0, VISION_NOISE_STD, size=3)
    measured_tag_world = transform_point(calibration.world_t_camera, noisy_tag_in_camera)
    estimated_object_world = measured_tag_world - calibration.fiducial_local_offset

    raw_xyz_error = estimated_object_world[:3] - nominal_pickup_pos[:3]
    if manual_correction_xyz is not None:
        policy = None
        rl_xyz_correction = np.clip(np.asarray(manual_correction_xyz, dtype=float), -0.34, 0.34)
        policy_gain = np.zeros((3, 3), dtype=float)
        policy_epochs_trained = 0
        policy_path_text = ""
        effective_policy_type = "manual_action"
        training_reward_mean = -float(np.sum((true_pickup_offset_xyz - rl_xyz_correction) ** 2))
    elif policy_type == "ppo":
        should_load_policy = continue_policy or ppo_epochs <= 0
        policy = PPOResidualPolicy.load(policy_path) if should_load_policy else PPOResidualPolicy()
        if ppo_epochs > 0:
            policy.train(rng, episodes=episodes, noise_std=VISION_NOISE_STD, max_offset=0.32, epochs=ppo_epochs)
            policy.save(policy_path)
        rl_xyz_correction = policy.act(raw_xyz_error)
        policy_gain = policy.weights.copy()
        policy_epochs_trained = policy.epochs_trained
        policy_path_text = str(policy_path)
        effective_policy_type = policy_type
        training_reward_mean = policy.reward_mean
    else:
        policy = LinearResidualPolicy()
        policy.train(rng, episodes=episodes, noise_std=VISION_NOISE_STD, max_offset=0.32)
        rl_xyz_correction = policy.act(raw_xyz_error)
        policy_gain = policy.gain.copy()
        policy_epochs_trained = 0
        policy_path_text = ""
        effective_policy_type = policy_type
        training_reward_mean = policy.reward_mean
    pbvs_xyz_correction = refine_bias_with_wrist_pbvs(rl_xyz_correction, true_pickup_offset_xyz, rng, pbvs_steps)
    corrected_pickup_offset_xyz = pbvs_xyz_correction
    residual = true_pickup_offset_xyz - corrected_pickup_offset_xyz
    return PerceptionResult(
        measured_tag_world=measured_tag_world,
        estimated_object_world=estimated_object_world,
        raw_xyz_error=raw_xyz_error,
        rl_xyz_correction=rl_xyz_correction,
        pbvs_xyz_correction=pbvs_xyz_correction,
        corrected_pickup_offset_xyz=corrected_pickup_offset_xyz,
        residual_after_correction_xyz=residual,
        policy_gain=policy_gain,
        policy_type=effective_policy_type,
        policy_path=policy_path_text,
        policy_epochs_trained=policy_epochs_trained,
        training_reward_mean=training_reward_mean,
        pbvs_steps=pbvs_steps,
    )


def refine_bias_with_wrist_pbvs(
    initial_offset_xyz: np.ndarray,
    true_offset_xyz: np.ndarray,
    rng: np.random.Generator,
    steps: int,
) -> np.ndarray:
    """Simulated eye-in-hand PBVS loop near the rod before gripper closure."""
    estimate = np.asarray(initial_offset_xyz, dtype=float).copy()
    for _ in range(max(0, steps)):
        wrist_measurement = true_offset_xyz + rng.normal(0.0, WRIST_PBVS_NOISE_STD, size=3)
        estimate += 0.58 * (wrist_measurement - estimate)
    return estimate


def stl_bounds(path: Path) -> tuple[np.ndarray, np.ndarray]:
    pts = stl_points(path)
    return pts.min(axis=0), pts.max(axis=0)


def stl_points(path: Path) -> np.ndarray:
    data = path.read_bytes()
    if len(data) >= 84:
        tri_count = struct.unpack("<I", data[80:84])[0]
        if 84 + tri_count * 50 == len(data):
            pts = np.empty((tri_count * 3, 3), dtype=np.float32)
            offset = 84
            row = 0
            for _ in range(tri_count):
                offset += 12
                vals = struct.unpack("<9f", data[offset : offset + 36])
                pts[row] = vals[0:3]
                pts[row + 1] = vals[3:6]
                pts[row + 2] = vals[6:9]
                row += 3
                offset += 38
            return pts

    pts = []
    for line in data.decode("utf-8", errors="ignore").splitlines():
        fields = line.strip().split()
        if len(fields) == 4 and fields[0] == "vertex":
            pts.append([float(fields[1]), float(fields[2]), float(fields[3])])
    return np.asarray(pts, dtype=float)


def mesh_centerline_xz(
    path: Path,
    frame_center: np.ndarray,
    frame_scale: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, float, float]:
    points = (stl_points(path) - frame_center) * frame_scale
    xz = points[:, [0, 2]]
    center = xz.mean(axis=0)
    cov = np.cov((xz - center).T)
    eigvals, eigvecs = np.linalg.eigh(cov)
    axis = eigvecs[:, int(np.argmax(eigvals))]
    if axis[0] < 0:
        axis = -axis
    projection = (xz - center) @ axis
    start = center + axis * projection.min()
    end = center + axis * projection.max()
    angle = math.degrees(math.atan2(float(axis[1]), float(axis[0])))
    length = float(projection.max() - projection.min())
    return center, start, end, angle, length


def big_frame_docking_edges(
    frame_root: ET.Element,
    frame_center: np.ndarray,
    frame_scale: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Return one real outer side of the large hex frame and its opposite side."""
    mesh_dir = FRAME_XML.parent / frame_root.find("compiler").attrib.get("meshdir", "")
    platform_candidates = []
    plug_candidates = []

    for mesh in frame_root.find("asset").findall("mesh"):
        center, start, end, angle, length = mesh_centerline_xz(
            mesh_dir / mesh.attrib["file"],
            frame_center,
            frame_scale,
        )
        radius = float(np.linalg.norm(center))
        if not (0.23 <= length <= 0.34 and radius > 0.24):
            continue
        if abs(angle - 30.0) > 8.0:
            continue
        if center[0] > 0.05 and center[1] < -0.18:
            platform_candidates.append((start, end))
        elif center[0] < -0.05 and center[1] > 0.18:
            plug_candidates.append((start, end))

    if not platform_candidates or not plug_candidates:
        platform_edge = np.array(
            [
                [0.08 * (frame_center[0] * 0 + 1), 0.86],
                [0.79, 0.49],
            ],
            dtype=float,
        )
        platform_edge[:, 0] *= frame_scale
        platform_edge[:, 1] *= frame_scale
        plug_edge = -platform_edge
        return platform_edge, plug_edge

    platform_edge = np.mean(np.asarray(platform_candidates, dtype=float), axis=0)
    plug_edge = np.mean(np.asarray(plug_candidates, dtype=float), axis=0)
    return platform_edge, plug_edge


def frame_bounds(frame_root: ET.Element) -> tuple[np.ndarray, np.ndarray]:
    mesh_dir = FRAME_XML.parent / frame_root.find("compiler").attrib.get("meshdir", "")
    mins = []
    maxs = []
    for mesh in frame_root.find("asset").findall("mesh"):
        mn, mx = stl_bounds(mesh_dir / mesh.attrib["file"])
        scale = parse_vec(mesh.attrib.get("scale", "1 1 1"))
        mins.append(mn * scale)
        maxs.append(mx * scale)
    return np.vstack(mins).min(axis=0), np.vstack(maxs).max(axis=0)


def add(parent: ET.Element, tag: str, **attrs: object) -> ET.Element:
    elem = ET.SubElement(parent, tag)
    for key, value in attrs.items():
        if value is not None:
            elem.set(key, str(value))
    return elem


def prefix_names(elem: ET.Element, prefix: str) -> None:
    for child in elem.iter():
        name = child.attrib.get("name")
        if name:
            child.set("name", f"{prefix}{name}")


def set_all_robot_geoms_visual_only(elem: ET.Element) -> None:
    for geom in elem.iter("geom"):
        geom.set("contype", "0")
        geom.set("conaffinity", "0")


def is_auxiliary_arm_root(elem: ET.Element) -> bool:
    """Keep the demonstration focused on the two primary manipulation arms."""
    name = elem.attrib.get("name", "")
    return elem.tag == "body" and (name.startswith("arm1_") or name.startswith("arm3_"))


def is_auxiliary_arm_actuator(elem: ET.Element) -> bool:
    joint = elem.attrib.get("joint", "")
    return joint.startswith("arm1_") or joint.startswith("clip1_") or joint.startswith("arm3_") or joint.startswith("clip3_")


def scale_vec_attr(elem: ET.Element, attr: str, scale: float) -> None:
    if attr not in elem.attrib:
        return
    elem.set(attr, fmt(parse_vec(elem.attrib[attr], len(elem.attrib[attr].split())) * scale))


def scale_robot_element(elem: ET.Element, scale: float) -> None:
    for child in elem.iter():
        scale_vec_attr(child, "pos", scale)
        if child.tag in {"geom", "site"}:
            scale_vec_attr(child, "size", scale)
        if child.tag == "joint" and child.attrib.get("type") == "slide" and "range" in child.attrib:
            child.set("range", fmt(parse_vec(child.attrib["range"], 2) * scale))


def add_grip_sites(robot_body: ET.Element, robot_scale: float, enable_contact_pads: bool = False) -> None:
    for arm in PRIMARY_ARMS:
        link = robot_body.find(f".//body[@name='{arm}_link6']")
        if link is None:
            raise RuntimeError(f"Could not find {arm}_link6 in robot XML")
        add(
            link,
            "site",
            name=f"{arm}_grip_site",
            pos=fmt([0, 0, 0.165 * robot_scale]),
            size=fmt([0.018 * robot_scale]),
            rgba="0.05 0.8 1 1",
        )
        add(
            link,
            "site",
            name=f"{arm}_topdown_site",
            pos=fmt([0, 0, 0.090 * robot_scale]),
            size=fmt([0.006 * robot_scale]),
            rgba="0.05 0.8 1 0",
        )
        add(
            link,
            "camera",
            name=f"{arm}_wrist_camera",
            pos=fmt([0.040 * robot_scale, -0.010 * robot_scale, 0.118 * robot_scale]),
            xyaxes="1 0 0 0 1 0",
            fovy="55",
        )
        add(
            link,
            "geom",
            name=f"{arm}_wrist_camera_body",
            type="box",
            pos=fmt([0.040 * robot_scale, -0.010 * robot_scale, 0.112 * robot_scale]),
            size=fmt([0.014 * robot_scale, 0.010 * robot_scale, 0.010 * robot_scale]),
            rgba="0.04 0.06 0.07 1",
            contype="0",
            conaffinity="0",
        )
        add(
            link,
            "geom",
            name=f"{arm}_wrist_camera_lens",
            type="sphere",
            pos=fmt([0.040 * robot_scale, -0.010 * robot_scale, 0.096 * robot_scale]),
            size=fmt([0.006 * robot_scale]),
            rgba="0.0 0.1 0.16 1",
            contype="0",
            conaffinity="0",
        )
        for side, x in (("left", -GRIP_FINGER_OFFSET), ("right", GRIP_FINGER_OFFSET)):
            add(
                link,
                "site",
                name=f"{arm}_{side}_grip_site",
                pos=fmt([x * robot_scale, 0.0, 0.165 * robot_scale]),
                size=fmt([0.006 * robot_scale]),
                rgba="0.05 0.8 1 0",
            )
        clip_index = arm[-1]
        for suffix in ("L", "R"):
            finger = robot_body.find(f".//body[@name='clip{clip_index}{suffix}']")
            if finger is None:
                raise RuntimeError(f"Could not find clip{clip_index}{suffix} in robot XML")
            add(
                finger,
                "geom",
                name=f"{arm}_clip{suffix}_moving_grip_pad",
                type="box",
                pos=fmt([0.020 * robot_scale, 0.004 * robot_scale, 0.015 * robot_scale]),
                size=fmt([0.008 * robot_scale, 0.018 * robot_scale, 0.010 * robot_scale]),
                rgba="0.02 0.92 1 1",
                contype="1" if enable_contact_pads else "0",
                conaffinity="1" if enable_contact_pads else "0",
                friction="1.4 0.15 0.10",
            )


def copy_frame_visual(
    parent: ET.Element,
    frame_visual: ET.Element,
    prefix: str,
    center: np.ndarray,
    scale: float,
    rgba: str,
) -> None:
    visual = add(parent, "body", name=f"{prefix}visual", pos=fmt(-center * scale))
    for geom in frame_visual.findall("geom"):
        copied = copy.deepcopy(geom)
        copied.set("name", f"{prefix}{copied.attrib['name']}")
        copied.set("rgba", rgba)
        copied.set("contype", "0")
        copied.set("conaffinity", "0")
        visual.append(copied)


def stewart_leg_endpoints(index: int, scale: float) -> tuple[np.ndarray, np.ndarray]:
    """Return endpoints of an existing Stewart strut; this does not add grasp geometry."""
    base_z = 0.055 * scale
    top_z = 1.345 * scale
    base_radius = 0.75 * scale
    top_radius = 0.48 * scale
    base_angle = math.radians(index * 60.0)
    top_angle = base_angle + math.radians(28.0 if index % 2 == 0 else -28.0)
    base = np.array(
        [base_radius * math.cos(base_angle), base_radius * math.sin(base_angle), base_z + 0.035 * scale],
        dtype=float,
    )
    top = np.array(
        [top_radius * math.cos(top_angle), top_radius * math.sin(top_angle), top_z - 0.040 * scale],
        dtype=float,
    )
    return base, top


def stewart_existing_strut_grasp_point(scale: float) -> np.ndarray:
    base, top = stewart_leg_endpoints(STEWART_GRASP_LEG_INDEX, scale)
    return base + STEWART_GRASP_LEG_FRACTION * (top - base)


def add_stewart_proxy_geoms(
    parent: ET.Element,
    prefix: str,
    scale: float,
    material: str = "stewart_yellow",
    grasp_contact: bool = False,
) -> None:
    base_z = 0.055 * scale
    top_z = 1.345 * scale
    base_radius = 0.75 * scale
    top_radius = 0.48 * scale
    add(
        parent,
        "geom",
        name=f"{prefix}base_plate",
        type="cylinder",
        pos=fmt([0.0, 0.0, base_z]),
        size=fmt([base_radius, 0.030 * scale]),
        material=material,
        contype="1" if grasp_contact else "0",
        conaffinity="1" if grasp_contact else "0",
        friction="1.2 0.10 0.08",
        solref="0.003 1",
        solimp="0.98 0.995 0.0001",
    )
    add(
        parent,
        "geom",
        name=f"{prefix}top_plate",
        type="cylinder",
        pos=fmt([0.0, 0.0, top_z]),
        size=fmt([top_radius, 0.030 * scale]),
        material=material,
        contype="0",
        conaffinity="0",
    )
    for index in range(6):
        base, top = stewart_leg_endpoints(index, scale)
        bx, by, bz = base
        tx, ty, tz = top
        is_grasp_leg = index == STEWART_GRASP_LEG_INDEX
        add(
            parent,
            "geom",
            name=f"{prefix}leg_{index + 1}",
            type="capsule",
            fromto=fmt([bx, by, bz, tx, ty, tz]),
            size=fmt([0.026 * scale]),
            rgba="0.72 0.76 0.78 1",
            contype="1" if grasp_contact and is_grasp_leg else "0",
            conaffinity="1" if grasp_contact and is_grasp_leg else "0",
            friction="1.5 0.12 0.08",
        )
        add(
            parent,
            "geom",
            name=f"{prefix}joint_base_{index + 1}",
            type="sphere",
            pos=fmt([bx, by, bz]),
            size=fmt([0.045 * scale]),
            material=material,
            contype="0",
            conaffinity="0",
        )
        add(
            parent,
            "geom",
            name=f"{prefix}joint_top_{index + 1}",
            type="sphere",
            pos=fmt([tx, ty, tz]),
            size=fmt([0.040 * scale]),
            material=material,
            contype="0",
            conaffinity="0",
        )


def add_stewart_work_tray(
    world: ET.Element,
    position: np.ndarray,
    scale: float,
    prefix: str = "stewart",
    rgba: str = "0.10 0.11 0.11 1",
    enable_floor_contact: bool = False,
) -> None:
    # The supply fixture must accommodate the configured random XY offsets.
    # It is a workstation, not part of the Stewart payload, so shrinking it
    # together with a small platform would make the platform overlap its rails.
    tray_scale = max(scale, 0.40)
    tray = add(world, "body", name=f"{prefix}_work_tray", pos=fmt(position))
    add(
        tray,
        "geom",
        name=f"{prefix}_tray_floor",
        type="box",
        pos=fmt([0.0, 0.0, 0.010]),
        size=fmt([0.88 * tray_scale, 0.88 * tray_scale, 0.010]),
        rgba=rgba,
        contype="1" if enable_floor_contact else "0",
        conaffinity="1" if enable_floor_contact else "0",
    )
    for name, x, y, sx, sy in (
        ("front", 0.0, -0.88 * tray_scale, 0.88 * tray_scale, 0.018 * tray_scale),
        ("back", 0.0, 0.88 * tray_scale, 0.88 * tray_scale, 0.018 * tray_scale),
        ("left", -0.88 * tray_scale, 0.0, 0.018 * tray_scale, 0.88 * tray_scale),
        ("right", 0.88 * tray_scale, 0.0, 0.018 * tray_scale, 0.88 * tray_scale),
    ):
        add(
            tray,
            "geom",
            name=f"{prefix}_tray_{name}_rail",
            type="box",
            pos=fmt([x, y, 0.055]),
            size=fmt([sx, sy, 0.045]),
            material="tray_rail",
            contype="0",
            conaffinity="0",
        )


def add_stewart_station(world: ET.Element, position: np.ndarray, scale: float, use_cad_mesh: bool = False) -> None:
    """Optional Stewart platform station imported from the SolidWorks STL export."""
    if use_cad_mesh and not STEWART_MESH.exists():
        raise FileNotFoundError(
            f"Stewart mesh not found: {STEWART_MESH}. Export the SolidWorks assembly to STL first."
        )
    add_stewart_work_tray(world, position, scale)
    station = add(world, "body", name="stewart_station", pos=fmt(position))
    if use_cad_mesh:
        mesh_z_offset = -STEWART_CAD_MIN_Z_M * scale
        add(
            station,
            "geom",
            name="stewart_platform_visual",
            type="mesh",
            mesh="stewart_platform_mesh",
            pos=fmt([0.0, 0.0, mesh_z_offset]),
            material="stewart_yellow",
            contype="0",
            conaffinity="0",
        )
    else:
        add_stewart_proxy_geoms(station, "stewart_proxy_", scale)
    add(
        station,
        "geom",
        name="stewart_simplified_footprint",
        type="cylinder",
        pos=fmt([0.0, 0.0, 0.018]),
        size=fmt([0.78 * scale, 0.018]),
        rgba="0.97 0.75 0.12 0.22",
        contype="0",
        conaffinity="0",
    )
    add(
        station,
        "geom",
        name="stewart_top_working_plate",
        type="cylinder",
        pos=fmt([0.0, 0.0, 1.345 * scale]),
        size=fmt([0.48 * scale, 0.014]),
        rgba="0.98 0.82 0.18 0.58",
        contype="0",
        conaffinity="0",
    )
    add(
        station,
        "site",
        name="stewart_top_center_site",
        pos=fmt([0.0, 0.0, 1.375 * scale]),
        size=fmt([0.030 * scale]),
        rgba="1.0 0.92 0.20 1",
    )


def add_carried_stewart_platform(
    carried: ET.Element,
    scale: float,
    geom_prefix: str = "carried_stewart_",
    site_prefix: str = "carried_frame",
    fiducial_prefix: str = "carried",
    enable_contact: bool = False,
) -> None:
    add_stewart_proxy_geoms(carried, geom_prefix, scale, grasp_contact=enable_contact)
    top_z = 1.345 * scale
    strut_grip = stewart_existing_strut_grasp_point(scale)
    center_grip = np.array([0.0, 0.0, strut_grip[2]], dtype=float)
    for side in ("upper", "lower"):
        add(
            carried,
            "site",
            name=f"{site_prefix}_grasp_{side}",
            pos=fmt(strut_grip),
            size="0.001",
            rgba="0 0 0 0",
        )
    add(
        carried,
        "site",
        name=f"{site_prefix}_grasp_center",
        pos=fmt(center_grip),
        size="0.001",
        rgba="0 0 0 0",
    )
    fiducial_pos = STEWART_FIDUCIAL_LOCAL_UNSCALED * scale
    fiducial = add(carried, "body", name=f"{fiducial_prefix}_fiducial", pos=fmt(fiducial_pos))
    add(fiducial, "geom", name=f"{fiducial_prefix}_fiducial_plate", type="box", pos="0 0 0", size=fmt([0.060 * scale, 0.060 * scale, 0.004 * scale]), material="fiducial_white", contype="0", conaffinity="0")
    for mark_name, pos, size in (
        ("corner_a", [-0.032 * scale, -0.032 * scale, 0.006 * scale], [0.012 * scale, 0.012 * scale, 0.003 * scale]),
        ("corner_b", [0.032 * scale, -0.032 * scale, 0.006 * scale], [0.012 * scale, 0.012 * scale, 0.003 * scale]),
        ("corner_c", [-0.032 * scale, 0.032 * scale, 0.006 * scale], [0.012 * scale, 0.012 * scale, 0.003 * scale]),
        ("center", [0.008 * scale, 0.008 * scale, 0.007 * scale], [0.018 * scale, 0.018 * scale, 0.003 * scale]),
    ):
        add(fiducial, "geom", name=f"{fiducial_prefix}_fiducial_{mark_name}", type="box", pos=fmt(pos), size=fmt(size), material="fiducial_black", contype="0", conaffinity="0")
    add(fiducial, "site", name=f"{site_prefix}_fiducial_site", pos=fmt([0.0, 0.0, 0.010 * scale]), size=fmt([0.012 * scale]), rgba="1 1 1 0")


def add_frame_top_fiducial(target_frame: ET.Element, prefix: str, half_x: float, half_depth: float, half_y: float) -> None:
    """Place a top-facing marker outside the central platform footprint."""
    marker = add(
        target_frame,
        "body",
        name=f"{prefix}_frame_target_fiducial",
        pos=fmt([0.22 * half_x, half_depth + 0.010, 0.34 * half_y]),
    )
    add(
        marker,
        "geom",
        name=f"{prefix}_frame_target_fiducial_plate",
        type="box",
        size="0.034 0.003 0.034",
        material="fiducial_white",
        contype="0",
        conaffinity="0",
    )
    for name, x, z, sx, sz in (
        ("corner_a", -0.020, -0.020, 0.008, 0.008),
        ("corner_b", 0.020, -0.020, 0.008, 0.008),
        ("corner_c", -0.020, 0.020, 0.008, 0.008),
        ("center", 0.006, 0.006, 0.012, 0.012),
    ):
        add(
            marker,
            "geom",
            name=f"{prefix}_frame_target_fiducial_{name}",
            type="box",
            pos=fmt([x, 0.004, z]),
            size=fmt([sx, 0.002, sz]),
            material="fiducial_black",
            contype="0",
            conaffinity="0",
        )
    add(marker, "site", name=f"{prefix}_frame_target_fiducial_site", pos="0 0.008 0", size="0.008", rgba="1 1 1 0")


def add_combo_stewart_fixture(world: ET.Element, scale: float, count: int = 3) -> None:
    """Add one reusable supply object and fixed reveal targets for frame/Stewart sequences."""
    pickup_position = np.array([STEWART_PICKUP_XY[0], STEWART_PICKUP_XY[1], 0.0], dtype=float)
    add_stewart_work_tray(
        world,
        pickup_position,
        scale,
        prefix="combo_stewart_supply",
        rgba="0.07 0.12 0.14 1",
        enable_floor_contact=True,
    )
    carried = add(
        world,
        "body",
        name="combo_carried_stewart",
        pos="0 0 0",
        quat="1 0 0 0",
    )
    add(carried, "joint", name="combo_stewart_x", type="slide", axis="1 0 0", damping="5")
    add(carried, "joint", name="combo_stewart_y", type="slide", axis="0 1 0", damping="5")
    add(carried, "joint", name="combo_stewart_z", type="slide", axis="0 0 1", damping="5")
    add(carried, "joint", name="combo_stewart_yaw", type="hinge", axis="0 0 1", damping="3")
    add(carried, "inertial", pos=fmt([0.0, 0.0, 0.48 * scale]), mass="4.5", diaginertia="0.12 0.12 0.12")
    add_carried_stewart_platform(
        carried,
        scale,
        geom_prefix="combo_carried_stewart_",
        site_prefix="combo_stewart",
        fiducial_prefix="combo_stewart",
        enable_contact=True,
    )
    for index in range(1, count + 1):
        target = add(world, "body", name=f"installed_stewart_{index}", pos="0 0 -3", quat="1 0 0 0")
        add_stewart_proxy_geoms(target, f"installed_stewart_{index}_", scale)
        marker = add(
            target,
            "body",
            name=f"installed_stewart_{index}_fiducial",
            pos=fmt(STEWART_FIDUCIAL_LOCAL_UNSCALED * scale),
        )
        add(
            marker,
            "geom",
            name=f"installed_stewart_{index}_fiducial_plate",
            type="box",
            size=fmt([0.060 * scale, 0.060 * scale, 0.004 * scale]),
            material="fiducial_white",
            contype="0",
            conaffinity="0",
        )
        add(target, "site", name=f"installed_stewart_{index}_center_site", pos="0 0 0", size="0.010", rgba="0.1 1 0.55 0")


def add_frame_sequence_fixture(
    world: ET.Element,
    frame_visual: ET.Element,
    frame_center: np.ndarray,
    frame_scale: float,
    half_x: float,
    half_depth: float,
    half_y: float,
    platform_edge_xy: np.ndarray,
    final_xy: np.ndarray,
    platform_z: float,
    platform_top: float,
    active_step: FrameAssemblyStep,
    include_stewart_combo: bool = False,
) -> None:
    """Visual multi-frame assembly fixture: target poses plus queued frames."""
    station_z = platform_top + 0.034
    for step in FRAME_ASSEMBLY_STEPS:
        if step.key == "frame_dock":
            continue
        shifted_edge = platform_edge_xy + step.final_offset_xy
        alpha = 0.56 if step.order < active_step.order else (0.30 if step.order == active_step.order else 0.16)
        target_frame = add(
            world,
            "body",
            name=f"{step.key}_target_frame_pose",
            pos=fmt([final_xy[0] + step.final_offset_xy[0], final_xy[1] + step.final_offset_xy[1], platform_z + 0.008 * step.order]),
            quat=RX90,
        )
        copy_frame_visual(target_frame, frame_visual, f"{step.key}_target_", frame_center, frame_scale, step.rgba.replace(" 1", f" {alpha:.2f}"))
        if include_stewart_combo:
            add_frame_top_fiducial(target_frame, f"{step.key}_target", half_x, half_depth, half_y)
            add(
                target_frame,
                "geom",
                name=f"{step.key}_target_stewart_support",
                type="box",
                pos=fmt([0.0, half_depth + 0.004, 0.0]),
                size="0.270 0.004 0.270",
                rgba="0 0 0 0",
                contype="1",
                conaffinity="1",
                friction="1.2 0.08 0.06",
            )
        add(
            world,
            "geom",
            name=f"{step.key}_target_bar",
            type="capsule",
            fromto=fmt([shifted_edge[0, 0], shifted_edge[0, 1], station_z, shifted_edge[1, 0], shifted_edge[1, 1], station_z]),
            size="0.010",
            rgba=step.rgba,
            contype="0",
            conaffinity="0",
        )
        for side, socket_xy in zip(("a", "b"), shifted_edge):
            add(
                world,
                "geom",
                name=f"{step.key}_socket_{side}",
                type="cylinder",
                pos=fmt([socket_xy[0], socket_xy[1], station_z + 0.010]),
                size="0.026 0.014",
                rgba=step.rgba,
                contype="0",
                conaffinity="0",
            )
    staging_center = final_xy + np.array([1.58, -0.30])
    add(
        world,
        "geom",
        name="frame_supply_zone",
        type="box",
        pos=fmt([staging_center[0], staging_center[1] + 0.92, platform_top + 0.018]),
        size="0.620 1.620 0.016",
        material="tray_dark",
        contype="0",
        conaffinity="0",
    )
    add(
        world,
        "geom",
        name="frame_supply_left_rail",
        type="box",
        pos=fmt([staging_center[0] - 0.640, staging_center[1] + 0.92, platform_top + 0.060]),
        size="0.018 1.620 0.045",
        material="tray_rail",
        contype="0",
        conaffinity="0",
    )
    add(
        world,
        "geom",
        name="frame_supply_right_rail",
        type="box",
        pos=fmt([staging_center[0] + 0.640, staging_center[1] + 0.92, platform_top + 0.060]),
        size="0.018 1.620 0.045",
        material="tray_rail",
        contype="0",
        conaffinity="0",
    )
    for step in FRAME_ASSEMBLY_STEPS:
        if step.key == "frame_dock":
            continue
        slot_center = staging_center + step.staging_offset_xy
        add(
            world,
            "geom",
            name=f"supply_slot_{step.key}_pad",
            type="box",
            pos=fmt([slot_center[0], slot_center[1], platform_top + 0.040]),
            size="0.500 0.355 0.012",
            material="tray_slot",
            contype="0",
            conaffinity="0",
        )
        add(
            world,
            "geom",
            name=f"supply_slot_{step.key}_front_stop",
            type="box",
            pos=fmt([slot_center[0], slot_center[1] - 0.385, platform_top + 0.070]),
            size="0.500 0.016 0.038",
            material="tray_rail",
            contype="0",
            conaffinity="0",
        )
        add(
            world,
            "geom",
            name=f"supply_slot_{step.key}_back_stop",
            type="box",
            pos=fmt([slot_center[0], slot_center[1] + 0.385, platform_top + 0.070]),
            size="0.500 0.016 0.038",
            material="tray_rail",
            contype="0",
            conaffinity="0",
        )
        if step.order <= active_step.order:
            continue
        center = slot_center
        queued = add(
            world,
            "body",
            name=f"queued_{step.key}",
            pos=fmt([center[0], center[1], platform_z + 0.020 * step.order]),
            quat=RX90,
        )
        copy_frame_visual(queued, frame_visual, f"queued_{step.key}_", frame_center, frame_scale, step.rgba.replace(" 1", " 0.72"))
        add(
            queued,
            "geom",
            name=f"queued_{step.key}_fiducial",
            type="box",
            pos=fmt(FIDUCIAL_LOCAL_OFFSET * 0.82 + np.array([0.0, 0.0, 0.012])),
            size="0.018 0.018 0.002",
            material="fiducial_white",
            contype="0",
            conaffinity="0",
        )


def frame_grip_points(half_x: float, half_depth: float, half_y: float) -> dict[str, np.ndarray]:
    """Marker positions on the two existing inner diagonal rods before the docking side."""
    surface_y = half_depth + GRIP_ROD_TOP_CLEARANCE
    upper_grip = np.array([half_x * 0.35, surface_y, -half_y * 0.65])
    lower_grip = np.array([half_x * 0.65, surface_y, -half_y * 0.35])
    return {
        "upper_grip": upper_grip,
        "lower_grip": lower_grip,
        "rod_center": np.array([0.0, surface_y, 0.0]),
        "center": (upper_grip + lower_grip) * 0.5,
        "top_y": surface_y + 0.12,
    }


def frame_local_xz_to_world_xy(points: np.ndarray) -> np.ndarray:
    return np.column_stack([points[:, 0], -points[:, 1]])


def assembly_final_pos(final_xy: np.ndarray, platform_z: float) -> np.ndarray:
    return np.array([float(final_xy[0]), float(final_xy[1]), platform_z])


def nominal_pickup_pose(final_xy: np.ndarray, platform_z: float) -> np.ndarray:
    final = assembly_final_pos(final_xy, platform_z)
    approach_xy = final_xy / max(1e-6, float(np.linalg.norm(final_xy)))
    return final + np.array([approach_xy[0] * 0.135, approach_xy[1] * 0.135, 0.218])


def stewart_pickup_pose(pickup_offset_xyz: np.ndarray | None = None) -> np.ndarray:
    pose = np.array([STEWART_PICKUP_XY[0], STEWART_PICKUP_XY[1], 0.030], dtype=float)
    if pickup_offset_xyz is not None:
        pose += pickup_offset_xyz
    return pose


def stewart_place_pose() -> np.ndarray:
    return np.array([STEWART_PLACE_XY[0], STEWART_PLACE_XY[1], 0.105], dtype=float)


def nominal_pickup_pose_for_part(final_xy: np.ndarray, platform_z: float, part_kind: str) -> np.ndarray:
    if part_kind == "stewart":
        return stewart_pickup_pose()
    return nominal_pickup_pose(final_xy, platform_z)


def pickup_bias_scale(u: float) -> float:
    """How much of the pickup-side XY offset is still present in the load path."""
    u = min(1.0, max(0.0, u))
    if u < GRASP_CLOSE_END:
        return 1.0
    if u < 0.44:
        return float(lerp(np.array([1.0]), np.array([0.70]), smoothstep((u - GRASP_CLOSE_END) / (0.44 - GRASP_CLOSE_END)))[0])
    if u < 0.66:
        return float(lerp(np.array([0.70]), np.array([0.28]), smoothstep((u - 0.44) / 0.22))[0])
    if u < 0.76:
        return float(lerp(np.array([0.28]), np.array([0.0]), smoothstep((u - 0.66) / 0.10))[0])
    return 0.0


def pbvs_blend(u: float) -> float:
    """Blend from fixed-camera RL estimate to wrist-camera PBVS refinement."""
    if u < GRASP_APPROACH_END * 0.45:
        return 0.0
    if u < GRASP_TOUCH_END:
        return smoothstep((u - GRASP_APPROACH_END * 0.45) / (GRASP_TOUCH_END - GRASP_APPROACH_END * 0.45))
    return 1.0


def build_scene_xml(
    scene_path: Path = SCENE_XML,
    frame_scale: float = FRAME_SCALE,
    part_kind: str = "frame",
    assembly_step: str = "frame_dock",
    include_stewart: bool = False,
    stewart_scale: float = STEWART_DEFAULT_SCALE,
    stewart_use_cad_mesh: bool = False,
    show_sequence_fixture: bool = True,
) -> Path:
    frame_tree = ET.parse(FRAME_XML)
    frame_root = frame_tree.getroot()
    robot_tree = ET.parse(ROBOT_XML)
    robot_root = robot_tree.getroot()

    frame_min, frame_max = frame_bounds(frame_root)
    frame_center = (frame_min + frame_max) / 2.0
    frame_extent = frame_max - frame_min
    half_x, half_depth, half_y = frame_extent * frame_scale / 2.0
    platform_edge_xz, plug_edge_xz = big_frame_docking_edges(frame_root, frame_center, frame_scale)
    platform_edge_xy = frame_local_xz_to_world_xy(platform_edge_xz)
    plug_edge_xy = frame_local_xz_to_world_xy(plug_edge_xz)
    final_xy = np.mean(platform_edge_xy - plug_edge_xy, axis=0)
    active_step = frame_assembly_step(assembly_step)
    target_platform_edge_xy = platform_edge_xy + active_step.final_offset_xy
    target_final_xy = final_xy + active_step.final_offset_xy
    action_xy = target_platform_edge_xy.mean(axis=0)
    grip_focus_xy = target_final_xy + np.array([-half_x * 0.47, 0.0])
    platform_z = half_depth + 0.035
    platform_top = platform_z + half_depth
    robot_z = platform_top + 0.072 * ROBOT_SCALE
    is_stewart_grasp = part_kind == "stewart"

    root = ET.Element("mujoco", {"model": "hex_frame_assembly_demo"})
    add(root, "compiler", angle="radian", coordinate="local", autolimits="true")
    add(root, "option", timestep="0.002", gravity="0 0 -9.81", integrator="implicitfast")
    add(root, "statistic", center="0 0.25 0.45", extent="1.55")

    visual = add(root, "visual")
    add(visual, "global", offwidth="1600", offheight="1200")
    add(visual, "headlight", ambient="0.35 0.35 0.35", diffuse="0.7 0.7 0.7", specular="0.08 0.08 0.08")
    add(visual, "map", znear="0.01", zfar="30")
    add(visual, "rgba", haze="0 0 0 0")

    default = add(root, "default")
    add(default, "joint", damping="1.5", armature="0.01")
    add(default, "geom", friction="0.8 0.1 0.1", solref="0.02 1", solimp="0.9 0.95 0.001")
    add(default, "site", type="sphere")

    asset = add(root, "asset")
    add(asset, "material", name="socket_blue", rgba="0.05 0.45 1 1")
    add(asset, "material", name="install_yellow", rgba="1 0.85 0.05 1")
    add(asset, "material", name="grip_marker_green", rgba="0.05 1 0.28 1")
    add(asset, "material", name="fiducial_white", rgba="0.96 0.96 0.90 1")
    add(asset, "material", name="fiducial_black", rgba="0.02 0.02 0.025 1")
    add(asset, "material", name="camera_body", rgba="0.12 0.15 0.17 1")
    add(asset, "material", name="camera_lens", rgba="0.0 0.08 0.14 1")
    add(asset, "material", name="tray_dark", rgba="0.08 0.09 0.10 1")
    add(asset, "material", name="tray_slot", rgba="0.16 0.18 0.19 1")
    add(asset, "material", name="tray_rail", rgba="0.30 0.33 0.34 1")
    add(asset, "material", name="tray_label", rgba="0.95 0.88 0.42 1")
    add(asset, "material", name="stewart_yellow", rgba="0.96 0.72 0.12 1")
    if include_stewart and stewart_use_cad_mesh:
        add(
            asset,
            "mesh",
            name="stewart_platform_mesh",
            file=str(STEWART_MESH.resolve()),
            scale=fmt([0.001 * stewart_scale, 0.001 * stewart_scale, 0.001 * stewart_scale]),
        )

    frame_mesh_dir = FRAME_XML.parent / frame_root.find("compiler").attrib.get("meshdir", "")
    for mesh in frame_root.find("asset").findall("mesh"):
        copied = copy.deepcopy(mesh)
        copied.set("file", str((frame_mesh_dir / mesh.attrib["file"]).resolve()))
        copied.set("scale", f"{frame_scale} {frame_scale} {frame_scale}")
        asset.append(copied)

    robot_mesh_dir = (ROBOT_XML.parent / robot_root.find("compiler").attrib.get("meshdir", "")).resolve()
    for mesh in robot_root.find("asset").findall("mesh"):
        copied = copy.deepcopy(mesh)
        copied.set("file", str((robot_mesh_dir / mesh.attrib["file"]).resolve()))
        copied.set("scale", fmt(parse_vec(copied.attrib.get("scale", "1 1 1")) * ROBOT_SCALE))
        asset.append(copied)

    world = add(root, "worldbody")
    add(world, "light", name="key_light", pos="-1.8 -2.6 3.2", dir="0.5 0.6 -1", diffuse="0.9 0.9 0.9", specular="0.1 0.1 0.1")
    add(world, "light", name="fill_light", pos="2.0 1.8 2.8", dir="-0.6 -0.4 -1", diffuse="0.45 0.45 0.45")
    add(world, "geom", name="floor", type="plane", pos="0 0 0", size="3 3 0.03", rgba="0.18 0.20 0.23 1")
    add(
        world,
        "camera",
        name="assembly_overview",
        pos="1.65 -1.55 1.85",
        xyaxes=camera_xyaxes([1.65, -1.55, 1.85], [action_xy[0], action_xy[1], 0.34]),
        fovy="55",
    )
    add(
        world,
        "camera",
        name="insert_closeup",
        pos=fmt([grip_focus_xy[0] + 0.42, grip_focus_xy[1] - 0.58, 1.30]),
        xyaxes=camera_xyaxes(
            [grip_focus_xy[0] + 0.42, grip_focus_xy[1] - 0.58, 1.30],
            [grip_focus_xy[0], grip_focus_xy[1] + 0.03, 0.34],
        ),
        fovy="42",
    )
    add(
        world,
        "camera",
        name="frame_sequence_view",
        pos=fmt([2.35, -2.05, 2.20]),
        xyaxes=camera_xyaxes([2.35, -2.05, 2.20], [0.22, 0.72, 0.36]),
        fovy="58",
    )
    add(
        world,
        "camera",
        name="antenna_sequence_view",
        pos=fmt([2.35, -2.05, 2.20]),
        xyaxes=camera_xyaxes([2.35, -2.05, 2.20], [0.22, 0.72, 0.36]),
        fovy="58",
    )
    add(
        world,
        "camera",
        name="stewart_station_view",
        pos=fmt([2.55, 0.30, 1.35]),
        xyaxes=camera_xyaxes([2.55, 0.30, 1.35], [STEWART_STATION_POS[0], STEWART_STATION_POS[1], 0.40]),
        fovy="48",
    )
    add(
        world,
        "camera",
        name="stewart_single_arm_view",
        pos=fmt([2.25, -1.25, 1.60]),
        xyaxes=camera_xyaxes([2.25, -1.25, 1.60], [0.78, 0.72, 0.42]),
        fovy="55",
    )
    add(
        world,
        "camera",
        name="handeye_camera",
        pos=fmt(HAND_EYE_CAMERA_POS),
        xyaxes=camera_xyaxes(HAND_EYE_CAMERA_POS, HAND_EYE_CAMERA_TARGET),
        fovy="48",
    )
    add(world, "geom", name="handeye_camera_tripod", type="cylinder", pos=fmt([HAND_EYE_CAMERA_POS[0], HAND_EYE_CAMERA_POS[1], HAND_EYE_CAMERA_POS[2] * 0.5]), size="0.012 0.59", rgba="0.18 0.19 0.20 1", contype="0", conaffinity="0")
    camera_mount = add(
        world,
        "body",
        name="handeye_camera_mount",
        pos=fmt(HAND_EYE_CAMERA_POS),
        xyaxes=camera_xyaxes(HAND_EYE_CAMERA_POS, HAND_EYE_CAMERA_TARGET),
    )
    add(camera_mount, "geom", name="handeye_camera_body", type="box", pos="0 0 0.018", size="0.052 0.035 0.026", material="camera_body", contype="0", conaffinity="0")
    add(camera_mount, "geom", name="handeye_camera_lens", type="cylinder", pos="0 0 -0.022", size="0.019 0.014", material="camera_lens", contype="0", conaffinity="0")
    add(camera_mount, "geom", name="handeye_camera_view_ray", type="capsule", fromto="0 0 -0.034 0 0 -0.18", size="0.003", rgba="0.05 0.75 1 0.55", contype="0", conaffinity="0")

    frame_visual = frame_root.find(".//body[@name='backframe_visual']")
    if frame_visual is None:
        raise RuntimeError("Could not find backframe_visual in frame XML")

    platform = add(world, "body", name="platform_frame", pos=fmt([0, 0, platform_z]), quat=RX90)
    copy_frame_visual(platform, frame_visual, "platform_", frame_center, frame_scale, "0.58 0.62 0.67 1")
    add(
        platform,
        "geom",
        name="platform_collision_box",
        type="box",
        pos="0 0 0",
        size=fmt(frame_extent * frame_scale / 2.0),
        rgba="0 0 0 0",
        contype="1",
        conaffinity="1",
    )

    socket_z = platform_top + 0.012
    for side, socket_xy in zip(("edge_a", "edge_b"), platform_edge_xy):
        sx, sy = socket_xy
        add(world, "geom", name=f"{side}_socket_outer", type="cylinder", pos=fmt([sx, sy, socket_z]), size="0.044 0.022", material="socket_blue", contype="0", conaffinity="0")
        add(world, "geom", name=f"{side}_socket_hole", type="cylinder", pos=fmt([sx, sy, socket_z + 0.003]), size="0.020 0.023", rgba="0.02 0.03 0.05 1", contype="0", conaffinity="0")
        add(world, "geom", name=f"{side}_socket_axis_marker", type="capsule", fromto=fmt([sx, sy, socket_z + 0.010, sx, sy, socket_z + 0.130]), size="0.010", material="socket_blue", contype="0", conaffinity="0")
        add(world, "geom", name=f"{side}_install_target_marker", type="sphere", pos=fmt([sx, sy, socket_z + 0.060]), size="0.028", material="socket_blue", contype="0", conaffinity="0")
        add(world, "site", name=f"{side}_socket_site", pos=fmt([sx, sy, socket_z + 0.060]), size="0.014", rgba="0.1 0.8 1 1")
    if show_sequence_fixture:
        add_frame_sequence_fixture(
            world,
            frame_visual,
            frame_center,
            frame_scale,
            half_x,
            half_depth,
            half_y,
            platform_edge_xy,
            final_xy,
            platform_z,
            platform_top,
            active_step,
            include_stewart_combo=include_stewart and not is_stewart_grasp,
        )
    if include_stewart and not is_stewart_grasp:
        add_combo_stewart_fixture(world, stewart_scale)
    elif is_stewart_grasp:
        add_stewart_work_tray(
            world,
            np.array([STEWART_PICKUP_XY[0], STEWART_PICKUP_XY[1], 0.0], dtype=float),
            stewart_scale,
            prefix="stewart_pickup",
            rgba="0.09 0.10 0.10 1",
        )
        add_stewart_work_tray(
            world,
            np.array([STEWART_PLACE_XY[0], STEWART_PLACE_XY[1], 0.0], dtype=float),
            stewart_scale,
            prefix="stewart_place",
            rgba="0.06 0.16 0.14 1",
        )
        add(
            world,
            "site",
            name="stewart_place_target_site",
            pos=fmt([STEWART_PLACE_XY[0], STEWART_PLACE_XY[1], 0.160]),
            size="0.030",
            rgba="0.1 1.0 0.55 1",
        )

    robot_xy = (
        np.array([STEWART_PICKUP_XY[0] - 0.34, STEWART_PICKUP_XY[1] - 0.36], dtype=float)
        if is_stewart_grasp
        else action_xy * ROBOT_EDGE_ALPHA + active_step.robot_offset_xy
    )
    robot_x = float(robot_xy[0])
    robot_y = float(robot_xy[1])
    robot_yaw_deg = 25.0 if is_stewart_grasp else active_step.robot_yaw_deg
    robot_body = add(
        world,
        "body",
        name="robot_on_platform",
        pos=fmt([robot_x, robot_y, robot_z]),
        quat=z_yaw_quat(robot_yaw_deg),
    )
    for child in robot_root.find("worldbody"):
        if child.tag == "geom" and child.attrib.get("name") == "floor":
            continue
        if is_auxiliary_arm_root(child):
            continue
        copied = copy.deepcopy(child)
        scale_robot_element(copied, ROBOT_SCALE)
        set_all_robot_geoms_visual_only(copied)
        robot_body.append(copied)
    add_grip_sites(robot_body, ROBOT_SCALE, enable_contact_pads=include_stewart)
    add(
        robot_body,
        "geom",
        name="robot_platform_contact_pad",
        type="box",
        pos=fmt([0, 0, -0.06 * ROBOT_SCALE]),
        size=fmt([0.10 * ROBOT_SCALE, 0.10 * ROBOT_SCALE, 0.012 * ROBOT_SCALE]),
        rgba="0.04 0.04 0.045 0.55",
        contype="0",
        conaffinity="0",
    )

    carried_start = (
        np.array([STEWART_PICKUP_XY[0], STEWART_PICKUP_XY[1], 0.030], dtype=float)
        if is_stewart_grasp
        else np.array([0.0, half_y + 0.62, platform_z + 0.58], dtype=float)
    )
    carried = add(world, "body", name="carried_frame", pos=fmt(carried_start), quat="1 0 0 0" if is_stewart_grasp else RX90)
    add(carried, "freejoint", name="carried_frame_free")
    add(carried, "inertial", pos="0 0 0", mass="4.5" if is_stewart_grasp else "3.0", diaginertia="0.12 0.12 0.12" if is_stewart_grasp else "0.08 0.08 0.08")
    if is_stewart_grasp:
        add_carried_stewart_platform(carried, stewart_scale)
    else:
        copy_frame_visual(carried, frame_visual, "carried_", frame_center, frame_scale, active_step.rgba)
        grip_points = frame_grip_points(half_x, half_depth, half_y)
        for side in ("upper", "lower"):
            grip = grip_points[f"{side}_grip"]
            add(
                carried,
                "geom",
                name=f"original_frame_{side}_grip_marker",
                type="sphere",
                pos=fmt(grip),
                size="0.022",
                material="grip_marker_green",
                contype="0",
                conaffinity="0",
            )
            add(
                carried,
                "site",
                name=f"carried_frame_grasp_{side}",
                pos=fmt(grip),
                size="0.016",
                rgba="0.1 1 0.35 1",
            )
        fiducial = add(carried, "body", name="carried_frame_fiducial", pos=fmt(FIDUCIAL_LOCAL_OFFSET))
        add(fiducial, "geom", name="carried_fiducial_plate", type="box", pos="0 0 0", size="0.045 0.045 0.003", material="fiducial_white", contype="0", conaffinity="0")
        for mark_name, pos, size in (
            ("corner_a", "-0.024 -0.024 0.004", "0.010 0.010 0.002"),
            ("corner_b", "0.024 -0.024 0.004", "0.010 0.010 0.002"),
            ("corner_c", "-0.024 0.024 0.004", "0.010 0.010 0.002"),
            ("center", "0.006 0.006 0.005", "0.014 0.014 0.002"),
        ):
            add(fiducial, "geom", name=f"carried_fiducial_{mark_name}", type="box", pos=pos, size=size, material="fiducial_black", contype="0", conaffinity="0")
        add(fiducial, "site", name="carried_frame_fiducial_site", pos="0 0 0.008", size="0.008", rgba="1 1 1 0")
        add(
            carried,
            "site",
            name="carried_frame_grasp_center",
            pos=fmt(grip_points["rod_center"]),
            size="0.001",
            rgba="0 0 0 0",
        )
        for side, plug_xz in zip(("edge_a", "edge_b"), plug_edge_xz):
            px, pz = plug_xz
            add(
                carried,
                "geom",
                name=f"plug_{side}_pin",
                type="box",
                pos=fmt([px, 0.0, pz]),
                size="0.022 0.085 0.022",
                rgba="0 0 0 0",
                contype="0",
                conaffinity="0",
            )
            add(
                carried,
                "geom",
                name=f"plug_{side}_visible_install_rod",
                type="capsule",
                fromto=fmt([px, -half_depth - 0.095, pz, px, half_depth + 0.085, pz]),
                size="0.014",
                rgba="0 0 0 0",
                contype="0",
                conaffinity="0",
            )
            add(
                carried,
                "geom",
                name=f"plug_{side}_install_point_marker",
                type="sphere",
                pos=fmt([px, -half_depth - 0.100, pz]),
                size="0.026",
                rgba="0 0 0 0",
                contype="0",
                conaffinity="0",
            )
            add(
                carried,
                "geom",
                name=f"plug_{side}_top_cap_marker",
                type="sphere",
                pos=fmt([px, half_depth + 0.115, pz]),
                size="0.030",
                rgba="0 0 0 0",
                contype="0",
                conaffinity="0",
            )

    actuator = add(root, "actuator")
    source_actuator = robot_root.find("actuator")
    if source_actuator is not None:
        for child in source_actuator:
            if is_auxiliary_arm_actuator(child):
                continue
            copied = copy.deepcopy(child)
            if copied.attrib.get("joint", "").startswith("clip") and "ctrlrange" in copied.attrib:
                copied.set("ctrlrange", fmt(parse_vec(copied.attrib["ctrlrange"], 2) * ROBOT_SCALE))
                if include_stewart:
                    copied.set("kp", "420")
            elif include_stewart and copied.attrib.get("joint", "").startswith(("arm2_", "arm4_")):
                copied.set("kp", "650")
            actuator.append(copied)
    if include_stewart and not is_stewart_grasp:
        add(
            actuator,
            "position",
            name="combo_stewart_yaw_hold",
            joint="combo_stewart_yaw",
            kp="180",
            forcelimited="true",
            forcerange="-55 55",
        )

    if include_stewart and not is_stewart_grasp:
        equality = add(root, "equality")
        for arm in PRIMARY_ARMS:
            add(
                equality,
                "connect",
                name=f"combo_stewart_grasp_{arm}_center",
                body1=f"{arm}_link6",
                body2="combo_carried_stewart",
                anchor="0 0 0",
                active="false",
                solref="0.004 1",
                solimp="0.95 0.99 0.001",
            )

    # Metadata sites make it easy for the Python animation to recover geometry.
    custom = add(root, "custom")
    add(custom, "numeric", name="frame_half_x_half_depth_half_y", data=fmt([half_x, half_depth, half_y]), size="3")
    add(custom, "numeric", name="platform_z_top", data=fmt([platform_z, platform_top]), size="2")
    add(custom, "numeric", name="dock_edges_xz", data=fmt([*platform_edge_xz.flatten(), *plug_edge_xz.flatten()]), size="8")
    add(custom, "numeric", name="dock_final_xy", data=fmt(final_xy), size="2")
    add(custom, "numeric", name="assembly_step_final_offset_xy", data=fmt(active_step.final_offset_xy), size="2")
    add(custom, "numeric", name="robot_base_xy_yaw_for_step", data=fmt([robot_x, robot_y, robot_yaw_deg]), size="3")
    add(custom, "numeric", name="stewart_station_xyz_scale", data=fmt([*STEWART_STATION_POS, stewart_scale if include_stewart else 0.0]), size="4")
    calibration = make_calibration_bundle()
    add(custom, "numeric", name="world_T_handeye_camera", data=fmt(calibration.world_t_camera.flatten()), size="16")
    add(custom, "numeric", name="fiducial_local_offset", data=fmt(FIDUCIAL_LOCAL_OFFSET), size="3")

    ET.indent(root, space="  ")
    scene_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_scene_path = scene_path.with_name(f".{scene_path.name}.{os.getpid()}.tmp")
    ET.ElementTree(root).write(tmp_scene_path, encoding="utf-8", xml_declaration=True)
    os.replace(tmp_scene_path, scene_path)
    return scene_path


def smoothstep(x: float) -> float:
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


def lerp(a: np.ndarray, b: np.ndarray, s: float) -> np.ndarray:
    return a + (b - a) * s


def trajectory(
    t: float,
    duration: float,
    final_xy: np.ndarray,
    platform_z: float,
    operation: str,
    pickup_offset_xyz: np.ndarray | None = None,
) -> np.ndarray:
    """Return the open-loop load pose for either a full insert or a safe approach.

    The frame is intentionally kinematic during this demonstration.  That
    makes the result repeatable while still exposing the two primary grippers
    and the exact target poses that a later contact-aware controller can use.
    """
    final = assembly_final_pos(final_xy, platform_z)
    approach_xy = final_xy / max(1e-6, float(np.linalg.norm(final_xy)))
    pickup = nominal_pickup_pose(final_xy, platform_z)
    if pickup_offset_xyz is not None:
        pickup[:3] += pickup_offset_xyz
    lift = final + np.array([approach_xy[0] * 0.120, approach_xy[1] * 0.120, 0.235])
    if pickup_offset_xyz is not None:
        lift[:3] += pickup_offset_xyz * np.array([0.70, 0.70, 0.82])
    preinsert = final + np.array([approach_xy[0] * 0.062, approach_xy[1] * 0.062, 0.115])
    if pickup_offset_xyz is not None:
        preinsert[:3] += pickup_offset_xyz * np.array([0.28, 0.28, 0.35])
    vertical_hover = final + np.array([approach_xy[0] * 0.014, approach_xy[1] * 0.014, 0.082])

    u = min(1.0, max(0.0, t / duration))
    if u < GRASP_CLOSE_END:
        return pickup
    if u < 0.44:
        return lerp(pickup, lift, smoothstep((u - GRASP_CLOSE_END) / (0.44 - GRASP_CLOSE_END)))
    if u < 0.66:
        return lerp(lift, preinsert, smoothstep((u - 0.44) / 0.22))
    if u < 0.76:
        return lerp(preinsert, vertical_hover, smoothstep((u - 0.66) / 0.10))
    if operation == "approach":
        return vertical_hover
    if u < INSTALL_END:
        return lerp(vertical_hover, final, smoothstep((u - 0.76) / (INSTALL_END - 0.76)))
    return final


def stewart_trajectory(
    t: float,
    duration: float,
    operation: str,
    pickup_offset_xyz: np.ndarray | None = None,
) -> np.ndarray:
    pickup = stewart_pickup_pose(pickup_offset_xyz)
    lift = pickup + np.array([0.0, 0.0, 0.245], dtype=float)
    carry = stewart_place_pose() + np.array([0.0, 0.0, 0.245], dtype=float)
    place = stewart_place_pose()
    hover = place + np.array([0.0, 0.0, 0.135], dtype=float)
    u = min(1.0, max(0.0, t / duration))
    if u < GRASP_CLOSE_END:
        return pickup
    if u < 0.50:
        return lerp(pickup, lift, smoothstep((u - GRASP_CLOSE_END) / (0.50 - GRASP_CLOSE_END)))
    if u < 0.72:
        return lerp(lift, carry, smoothstep((u - 0.50) / 0.22))
    if operation == "approach":
        return carry
    if u < INSTALL_END:
        return lerp(carry, hover, smoothstep((u - 0.72) / (INSTALL_END - 0.72)))
    if u < RELEASE_END:
        return lerp(hover, place, smoothstep((u - INSTALL_END) / (RELEASE_END - INSTALL_END)))
    return place


def object_trajectory(
    t: float,
    duration: float,
    final_xy: np.ndarray,
    platform_z: float,
    operation: str,
    pickup_offset_xyz: np.ndarray | None,
    part_kind: str,
) -> np.ndarray:
    if part_kind == "stewart":
        return stewart_trajectory(t, duration, operation, pickup_offset_xyz)
    return trajectory(t, duration, final_xy, platform_z, operation, pickup_offset_xyz)


def phase_name(u: float, operation: str) -> str:
    """Human-readable state name used by the viewer, CSV, and JSON summary."""
    if u < GRASP_APPROACH_END:
        return "pregrasp"
    if u < GRASP_TOUCH_END:
        return "contact_rod"
    if u < GRASP_CLOSE_END:
        return "close_grippers"
    if u < 0.44:
        return "lift"
    if u < 0.66:
        return "align"
    if u < 0.76:
        return "approach_install"
    if operation == "approach":
        return "hold_approach"
    if u < INSTALL_END:
        return "insert"
    if u < RELEASE_END:
        return "release"
    return "retract"


def name_id(model: mujoco.MjModel, obj_type: mujoco.mjtObj, name: str) -> int:
    idx = mujoco.mj_name2id(model, obj_type, name)
    if idx < 0:
        raise KeyError(name)
    return idx


def joint_qpos_addr(model: mujoco.MjModel, joint_name: str) -> int:
    jid = name_id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    return int(model.jnt_qposadr[jid])


def set_joint(model: mujoco.MjModel, data: mujoco.MjData, joint_name: str, value: float) -> None:
    qadr = joint_qpos_addr(model, joint_name)
    data.qpos[qadr] = value


def set_free_pose_quat(model: mujoco.MjModel, data: mujoco.MjData, joint_name: str, pos: np.ndarray, quat: np.ndarray) -> None:
    qadr = joint_qpos_addr(model, joint_name)
    data.qpos[qadr : qadr + 3] = pos
    data.qpos[qadr + 3 : qadr + 7] = quat
    vadr = int(model.jnt_dofadr[name_id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)])
    data.qvel[vadr : vadr + 6] = 0.0


def set_free_pose(model: mujoco.MjModel, data: mujoco.MjData, joint_name: str, pos: np.ndarray) -> None:
    set_free_pose_quat(model, data, joint_name, pos, np.array([0.70710678, 0.70710678, 0.0, 0.0]))


def set_object_pose(model: mujoco.MjModel, data: mujoco.MjData, joint_name: str, pos: np.ndarray, part_kind: str) -> None:
    quat = IDENTITY_QUAT if part_kind == "stewart" else np.array([0.70710678, 0.70710678, 0.0, 0.0])
    set_free_pose_quat(model, data, joint_name, pos, quat)


def clamp_joint_to_range(model: mujoco.MjModel, data: mujoco.MjData, joint_name: str) -> None:
    jid = name_id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    if model.jnt_limited[jid]:
        qadr = int(model.jnt_qposadr[jid])
        lo, hi = model.jnt_range[jid]
        data.qpos[qadr] = min(float(hi), max(float(lo), float(data.qpos[qadr])))


def solve_site_ik(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    site_name: str,
    joint_names: list[str],
    target: np.ndarray,
    iterations: int = 64,
) -> None:
    site_id = name_id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
    joint_ids = [name_id(model, mujoco.mjtObj.mjOBJ_JOINT, j) for j in joint_names]
    dof_ids = [int(model.jnt_dofadr[jid]) for jid in joint_ids]
    qpos_ids = [int(model.jnt_qposadr[jid]) for jid in joint_ids]
    damping = 0.015

    for _ in range(iterations):
        mujoco.mj_forward(model, data)
        err = target - data.site_xpos[site_id]
        if np.linalg.norm(err) < 0.003:
            return
        jacp = np.zeros((3, model.nv), dtype=float)
        jacr = np.zeros((3, model.nv), dtype=float)
        mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
        j = jacp[:, dof_ids]
        lhs = j @ j.T + damping * damping * np.eye(3)
        dq = j.T @ np.linalg.solve(lhs, err)
        dq = np.clip(dq, -0.16, 0.16)
        for qpos_id, delta, joint_name in zip(qpos_ids, dq, joint_names):
            data.qpos[qpos_id] += delta
            clamp_joint_to_range(model, data, joint_name)


def solve_sites_ik(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    site_targets: list[tuple[str, np.ndarray, float]],
    joint_names: list[str],
    iterations: int = 82,
) -> None:
    site_ids = [(name_id(model, mujoco.mjtObj.mjOBJ_SITE, name), target, weight) for name, target, weight in site_targets]
    joint_ids = [name_id(model, mujoco.mjtObj.mjOBJ_JOINT, j) for j in joint_names]
    dof_ids = [int(model.jnt_dofadr[jid]) for jid in joint_ids]
    qpos_ids = [int(model.jnt_qposadr[jid]) for jid in joint_ids]
    damping = 0.028
    for _ in range(iterations):
        mujoco.mj_forward(model, data)
        primary_err = np.linalg.norm(site_ids[0][1] - data.site_xpos[site_ids[0][0]])
        guide_err = max(np.linalg.norm(target - data.site_xpos[site_id]) for site_id, target, _weight in site_ids[1:])

        rows = []
        errors = []
        for site_id, target, weight in site_ids:
            jacp = np.zeros((3, model.nv), dtype=float)
            jacr = np.zeros((3, model.nv), dtype=float)
            mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
            rows.append(jacp[:, dof_ids] * weight)
            errors.append((target - data.site_xpos[site_id]) * weight)

        if primary_err < 0.003 and guide_err < 0.012:
            return

        j = np.vstack(rows)
        err = np.concatenate(errors)
        lhs = j.T @ j + damping * damping * np.eye(len(dof_ids))
        dq = np.linalg.solve(lhs, j.T @ err)
        dq = np.clip(dq, -0.11, 0.11)
        for qpos_id, delta, joint_name in zip(qpos_ids, dq, joint_names):
            data.qpos[qpos_id] += delta
            clamp_joint_to_range(model, data, joint_name)


def topdown_wrist_target(model: mujoco.MjModel, data: mujoco.MjData, grip_target: np.ndarray) -> np.ndarray:
    robot_body_id = name_id(model, mujoco.mjtObj.mjOBJ_BODY, "robot_on_platform")
    to_robot = data.xpos[robot_body_id, :2] - grip_target[:2]
    distance = float(np.linalg.norm(to_robot))
    if distance > 1e-6:
        to_robot /= distance
    target = grip_target.copy()
    target[:2] += to_robot * GRIP_TOPDOWN_BACKSET * ROBOT_SCALE
    target[2] += GRIP_TOPDOWN_HEIGHT * ROBOT_SCALE
    return target


def robot_side_direction(model: mujoco.MjModel, data: mujoco.MjData, grip_target: np.ndarray) -> np.ndarray:
    robot_body_id = name_id(model, mujoco.mjtObj.mjOBJ_BODY, "robot_on_platform")
    to_robot = data.xpos[robot_body_id, :2] - grip_target[:2]
    distance = float(np.linalg.norm(to_robot))
    if distance > 1e-6:
        return to_robot / distance
    return np.array([0.0, -1.0])


def staged_grip_target(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    grip_target: np.ndarray,
    u: float,
    operation: str,
) -> np.ndarray:
    to_robot = robot_side_direction(model, data, grip_target)
    hover = grip_target.copy()
    hover[:2] += to_robot * 0.052 * ROBOT_SCALE
    hover[2] += 0.112 * ROBOT_SCALE

    pregrip = grip_target.copy()
    pregrip[:2] += to_robot * 0.018 * ROBOT_SCALE
    pregrip[2] += 0.052 * ROBOT_SCALE

    retract = grip_target.copy()
    retract[:2] += to_robot * RETRACT_BACKSET * ROBOT_SCALE
    retract[2] += RETRACT_HEIGHT * ROBOT_SCALE

    if u < GRASP_APPROACH_END:
        return lerp(hover, pregrip, smoothstep(u / GRASP_APPROACH_END))
    if u < GRASP_TOUCH_END:
        return lerp(pregrip, grip_target, smoothstep((u - GRASP_APPROACH_END) / (GRASP_TOUCH_END - GRASP_APPROACH_END)))
    if operation == "approach" or u < RELEASE_END:
        return grip_target
    return lerp(grip_target, retract, smoothstep((u - RELEASE_END) / (1.0 - RELEASE_END)))


def gripper_finger_targets(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    arm_name: str,
    grip_target: np.ndarray,
    frame_center_target: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    rod_axis = frame_center_target[:2] - grip_target[:2]
    distance = float(np.linalg.norm(rod_axis))
    if distance > 1e-6:
        rod_axis /= distance
    else:
        rod_axis = np.array([1.0, 0.0])
    rod_normal = np.array([-rod_axis[1], rod_axis[0]])
    if float(rod_normal @ robot_side_direction(model, data, grip_target)) < 0.0:
        rod_normal = -rod_normal
    offset = GRIP_FINGER_OFFSET * ROBOT_SCALE

    target_a = grip_target.copy()
    target_b = grip_target.copy()
    target_a[:2] += rod_normal * offset
    target_b[:2] -= rod_normal * offset
    return target_a, target_b


def clip_value_for_phase(u: float, operation: str) -> float:
    open_value = 0.020 * ROBOT_SCALE
    closed_value = 0.003 * ROBOT_SCALE
    if u < GRASP_TOUCH_END:
        return open_value
    if u < GRASP_CLOSE_END:
        return float(lerp(np.array([open_value]), np.array([closed_value]), smoothstep((u - GRASP_TOUCH_END) / (GRASP_CLOSE_END - GRASP_TOUCH_END)))[0])
    if operation == "approach" or u < INSTALL_END:
        return closed_value
    if u < RELEASE_END:
        return float(lerp(np.array([closed_value]), np.array([open_value]), smoothstep((u - INSTALL_END) / (RELEASE_END - INSTALL_END)))[0])
    return open_value


def set_actuator_targets_from_qpos(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    for actuator_id in range(model.nu):
        joint_id = int(model.actuator_trnid[actuator_id, 0])
        if joint_id >= 0:
            qadr = int(model.jnt_qposadr[joint_id])
            data.ctrl[actuator_id] = data.qpos[qadr]


def seed_robot_pose(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    for arm in ("2", "4"):
        for joint_index in range(1, 7):
            set_joint(model, data, f"arm{arm}_joint{joint_index}", 0.0)
        set_joint(model, data, f"clip{arm}_L", 0.020 * ROBOT_SCALE)
        set_joint(model, data, f"clip{arm}_R", 0.020 * ROBOT_SCALE)
    set_actuator_targets_from_qpos(model, data)


def apply_robot_pose(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    arm4_target: np.ndarray,
    arm2_target: np.ndarray,
    frame_center_target: np.ndarray,
    t: float,
    duration: float,
    operation: str,
) -> None:
    u = min(1.0, max(0.0, t / duration))
    arm4_pose_target = staged_grip_target(model, data, arm4_target, u, operation)
    arm2_pose_target = staged_grip_target(model, data, arm2_target, u, operation)
    base_guide_weight = 0.26 + 0.40 * smoothstep((u - GRASP_TOUCH_END) / (INSTALL_END - GRASP_TOUCH_END))
    release_fade = smoothstep((u - RELEASE_END) / (1.0 - RELEASE_END))
    guide_weight = base_guide_weight * (1.0 - 0.66 * release_fade)
    if u < INSTALL_END:
        finger_weight = 0.42
    else:
        finger_weight = 0.42 * (1.0 - smoothstep((u - INSTALL_END) / (RELEASE_END - INSTALL_END)))
    arm4_left, arm4_right = gripper_finger_targets(model, data, "arm4", arm4_pose_target, frame_center_target)
    arm2_left, arm2_right = gripper_finger_targets(model, data, "arm2", arm2_pose_target, frame_center_target)
    solve_sites_ik(
        model,
        data,
        [
            ("arm4_grip_site", arm4_pose_target, 1.00),
            ("arm4_left_grip_site", arm4_left, finger_weight),
            ("arm4_right_grip_site", arm4_right, finger_weight),
            ("arm4_topdown_site", topdown_wrist_target(model, data, arm4_pose_target), guide_weight),
        ],
        [f"arm4_joint{i}" for i in range(1, 7)],
    )
    solve_sites_ik(
        model,
        data,
        [
            ("arm2_grip_site", arm2_pose_target, 1.00),
            ("arm2_left_grip_site", arm2_left, finger_weight),
            ("arm2_right_grip_site", arm2_right, finger_weight),
            ("arm2_topdown_site", topdown_wrist_target(model, data, arm2_pose_target), guide_weight),
        ],
        [f"arm2_joint{i}" for i in range(1, 7)],
    )

    clip_value = clip_value_for_phase(u, operation)
    for arm in ("2", "4"):
        set_joint(model, data, f"clip{arm}_L", clip_value)
        set_joint(model, data, f"clip{arm}_R", clip_value)
    set_actuator_targets_from_qpos(model, data)


def choose_single_arm(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    arm4_target: np.ndarray,
    arm2_target: np.ndarray,
    interface_offset_xy: np.ndarray | None = None,
) -> str:
    """Pick one grasping arm from geometry plus the fixed-camera viewpoint."""
    mujoco.mj_forward(model, data)
    arm2_site = name_id(model, mujoco.mjtObj.mjOBJ_SITE, "arm2_grip_site")
    arm4_site = name_id(model, mujoco.mjtObj.mjOBJ_SITE, "arm4_grip_site")
    target_by_arm = {"arm2": arm2_target, "arm4": arm4_target}
    site_by_arm = {"arm2": data.site_xpos[arm2_site].copy(), "arm4": data.site_xpos[arm4_site].copy()}
    scores = {}
    for arm in PRIMARY_ARMS:
        target = target_by_arm[arm]
        reach_hint = np.linalg.norm(site_by_arm[arm] - target)
        camera_hint = np.linalg.norm(target - HAND_EYE_CAMERA_POS)
        lateral_hint = 0.08 if (arm == "arm2" and target[1] < 0.0) or (arm == "arm4" and target[1] > 0.0) else 0.0
        interface_hint = 0.0
        if interface_offset_xy is not None:
            if float(interface_offset_xy[0]) > 0.025:
                interface_hint = -0.14 if arm == "arm4" else 0.14
            elif float(interface_offset_xy[0]) < -0.025:
                interface_hint = -0.14 if arm == "arm2" else 0.14
        scores[arm] = float(reach_hint + 0.18 * camera_hint + lateral_hint + interface_hint)
    return min(scores, key=scores.get)


def apply_single_arm_pose(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    arm_name: str,
    target: np.ndarray,
    frame_center_target: np.ndarray,
    t: float,
    duration: float,
    operation: str,
) -> None:
    u = min(1.0, max(0.0, t / duration))
    pose_target = staged_grip_target(model, data, target, u, operation)
    base_guide_weight = 0.26 + 0.40 * smoothstep((u - GRASP_TOUCH_END) / (INSTALL_END - GRASP_TOUCH_END))
    release_fade = smoothstep((u - RELEASE_END) / (1.0 - RELEASE_END))
    guide_weight = base_guide_weight * (1.0 - 0.66 * release_fade)
    if u < INSTALL_END:
        finger_weight = 0.42
    else:
        finger_weight = 0.42 * (1.0 - smoothstep((u - INSTALL_END) / (RELEASE_END - INSTALL_END)))
    left, right = gripper_finger_targets(model, data, arm_name, pose_target, frame_center_target)
    solve_sites_ik(
        model,
        data,
        [
            (f"{arm_name}_grip_site", pose_target, 1.00),
            (f"{arm_name}_left_grip_site", left, finger_weight),
            (f"{arm_name}_right_grip_site", right, finger_weight),
            (f"{arm_name}_topdown_site", topdown_wrist_target(model, data, pose_target), guide_weight),
        ],
        [f"{arm_name}_joint{i}" for i in range(1, 7)],
    )

    chosen_index = arm_name.removeprefix("arm")
    clip_value = clip_value_for_phase(u, operation)
    for arm_index in ("2", "4"):
        value = clip_value if arm_index == chosen_index else 0.020 * ROBOT_SCALE
        set_joint(model, data, f"clip{arm_index}_L", value)
        set_joint(model, data, f"clip{arm_index}_R", value)
    set_actuator_targets_from_qpos(model, data)


def evaluate_grasp_ik_reachability(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    arm4_target: np.ndarray,
    arm2_target: np.ndarray,
    frame_center_target: np.ndarray,
    t: float,
    duration: float,
    operation: str,
    grasp_mode: str = "dual",
    selected_arm: str | None = None,
) -> dict[str, object]:
    saved_qpos = data.qpos.copy()
    saved_qvel = data.qvel.copy()
    saved_ctrl = data.ctrl.copy()
    try:
        active_arm = selected_arm
        if grasp_mode == "single_auto":
            active_arm = active_arm or choose_single_arm(model, data, arm4_target, arm2_target)
            active_target = arm2_target if active_arm == "arm2" else arm4_target
            apply_single_arm_pose(model, data, active_arm, active_target, frame_center_target, t, duration, operation)
        else:
            apply_robot_pose(model, data, arm4_target, arm2_target, frame_center_target, t, duration, operation)
        mujoco.mj_forward(model, data)
        arm2_site = name_id(model, mujoco.mjtObj.mjOBJ_SITE, "arm2_grip_site")
        arm4_site = name_id(model, mujoco.mjtObj.mjOBJ_SITE, "arm4_grip_site")
        arm2_error = float(np.linalg.norm(data.site_xpos[arm2_site] - arm2_target))
        arm4_error = float(np.linalg.norm(data.site_xpos[arm4_site] - arm4_target))
        if grasp_mode == "single_auto":
            max_error = arm2_error if active_arm == "arm2" else arm4_error
        else:
            max_error = max(arm2_error, arm4_error)
        return {
            "status": "ok" if max_error <= IK_REACHABILITY_ERROR_LIMIT else "out_of_workspace_arm_not_in_position",
            "grasp_mode": grasp_mode,
            "selected_single_arm": active_arm or "",
            "arm2_ik_error_m": arm2_error,
            "arm4_ik_error_m": arm4_error,
            "max_ik_error_m": max_error,
            "limit_m": IK_REACHABILITY_ERROR_LIMIT,
        }
    finally:
        data.qpos[:] = saved_qpos
        data.qvel[:] = saved_qvel
        data.ctrl[:] = saved_ctrl
        mujoco.mj_forward(model, data)


def exported_joint_names() -> list[str]:
    names = []
    for arm in PRIMARY_ARMS:
        names.extend(f"{arm}_joint{index}" for index in range(1, 7))
        index = arm.removeprefix("arm")
        names.extend((f"clip{index}_L", f"clip{index}_R"))
    return names


def data_export_paths(requested: Path) -> tuple[Path, Path]:
    """Map either an output directory or a CSV-like filename to two files."""
    if requested.suffix:
        csv_path = requested if requested.suffix.lower() == ".csv" else requested.with_suffix(".csv")
        return csv_path, csv_path.with_suffix(".json")
    return requested / "open_loop_trajectory.csv", requested / "open_loop_summary.json"


def write_data_export(requested: Path, rows: list[dict[str, object]], summary: dict[str, object]) -> tuple[Path, Path]:
    csv_path, json_path = data_export_paths(requested)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    json_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = list(rows[0]) if rows else ["frame", "time_s", "phase"]
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    json_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return csv_path, json_path


def make_video_recorder(model: mujoco.MjModel, args: argparse.Namespace):
    """Create a streaming recorder; MP4 frames never accumulate in RAM."""
    if args.record is None:
        return None, lambda: None

    output = args.record
    output.parent.mkdir(parents=True, exist_ok=True)
    renderer = mujoco.Renderer(model, height=args.height, width=args.width)
    if output.suffix.lower() == ".gif":
        images: list[np.ndarray] = []

        def capture(data: mujoco.MjData) -> None:
            renderer.update_scene(data, camera=args.camera)
            images.append(renderer.render())

        def close() -> None:
            from PIL import Image

            if images:
                pil_frames = [Image.fromarray(img) for img in images]
                pil_frames[0].save(
                    output,
                    save_all=True,
                    append_images=pil_frames[1:],
                    duration=int(1000 / FPS),
                    loop=0,
                )
            renderer.close()

        return capture, close

    import cv2

    writer = cv2.VideoWriter(
        str(output),
        cv2.VideoWriter_fourcc(*"mp4v"),
        FPS,
        (args.width, args.height),
    )
    if not writer.isOpened():
        renderer.close()
        raise RuntimeError(f"Could not open video writer for {output}")

    def capture(data: mujoco.MjData) -> None:
        renderer.update_scene(data, camera=args.camera)
        writer.write(cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR))

    def close() -> None:
        writer.release()
        renderer.close()

    return capture, close


def configure_viewer(viewer, model: mujoco.MjModel, args: argparse.Namespace, focus_xy: np.ndarray) -> None:
    for flag in (
        mujoco.mjtVisFlag.mjVIS_CONTACTFORCE,
        mujoco.mjtVisFlag.mjVIS_CONTACTPOINT,
        mujoco.mjtVisFlag.mjVIS_CONTACTSPLIT,
        mujoco.mjtVisFlag.mjVIS_CONSTRAINT,
        mujoco.mjtVisFlag.mjVIS_PERTFORCE,
        mujoco.mjtVisFlag.mjVIS_PERTOBJ,
    ):
        viewer.opt.flags[flag] = 0
    if args.fixed_camera:
        viewer.cam.fixedcamid = name_id(model, mujoco.mjtObj.mjOBJ_CAMERA, args.camera)
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        return
    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    viewer.cam.lookat[:] = np.array([focus_xy[0], focus_xy[1], 0.35])
    viewer.cam.distance = 1.65
    viewer.cam.azimuth = 132
    viewer.cam.elevation = -42


def run_demo(args: argparse.Namespace) -> None:
    active_step = frame_assembly_step(args.assembly_step)
    scene_path = build_scene_xml(
        args.scene,
        args.frame_scale,
        args.part_kind,
        args.assembly_step,
        include_stewart=args.include_stewart,
        stewart_scale=args.stewart_scale,
        stewart_use_cad_mesh=args.stewart_use_cad_mesh,
        show_sequence_fixture=args.show_sequence_fixture and args.part_kind != "stewart",
    )
    if mujoco is None:
        raise RuntimeError(
            "The scene XML was generated, but the Python package 'mujoco' is not installed; "
            "install mujoco to run IK, checks, playback, or recording."
        )
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)

    meta_id = name_id(model, mujoco.mjtObj.mjOBJ_NUMERIC, "platform_z_top")
    platform_z, _platform_top = model.numeric_data[model.numeric_adr[meta_id] : model.numeric_adr[meta_id] + 2]
    edges_id = name_id(model, mujoco.mjtObj.mjOBJ_NUMERIC, "dock_edges_xz")
    dock_edges = model.numeric_data[model.numeric_adr[edges_id] : model.numeric_adr[edges_id] + 8].reshape(4, 2)
    platform_edge_xz = dock_edges[:2]
    plug_edge_xz = dock_edges[2:]
    final_id = name_id(model, mujoco.mjtObj.mjOBJ_NUMERIC, "dock_final_xy")
    final_xy = model.numeric_data[model.numeric_adr[final_id] : model.numeric_adr[final_id] + 2].copy()
    final_xy += active_step.final_offset_xy
    if args.part_kind == "stewart":
        final_xy = STEWART_PLACE_XY.copy()
    platform_edge_xy = frame_local_xz_to_world_xy(platform_edge_xz) + active_step.final_offset_xy
    plug_edge_xy = frame_local_xz_to_world_xy(plug_edge_xz)
    rng = np.random.default_rng(args.vision_seed)
    true_pickup_offset_xyz = np.array([args.part_offset_x, args.part_offset_y, args.part_offset_z], dtype=float)
    manual_correction_xyz = None
    manual_values = (args.manual_correction_x, args.manual_correction_y, args.manual_correction_z)
    if any(value is not None for value in manual_values):
        if not all(value is not None for value in manual_values):
            raise ValueError("--manual-correction-x/y/z must be provided together.")
        manual_correction_xyz = np.array(manual_values, dtype=float)
    if args.control_mode == "perception_rl":
        perception = estimate_pickup_bias_from_fiducial(
            nominal_pickup_pose_for_part(final_xy, platform_z, args.part_kind),
            true_pickup_offset_xyz,
            make_calibration_bundle(),
            rng,
            episodes=args.rl_episodes,
            pbvs_steps=args.pbvs_steps,
            policy_type=args.policy_type,
            policy_path=args.policy_path,
            ppo_epochs=args.ppo_epochs,
            continue_policy=args.continue_policy,
            manual_correction_xyz=manual_correction_xyz,
        )
        estimated_pickup_offset_xyz = perception.corrected_pickup_offset_xyz
    else:
        perception = None
        estimated_pickup_offset_xyz = np.zeros(3, dtype=float)
    upper_grasp_site = name_id(model, mujoco.mjtObj.mjOBJ_SITE, "carried_frame_grasp_upper")
    lower_grasp_site = name_id(model, mujoco.mjtObj.mjOBJ_SITE, "carried_frame_grasp_lower")
    grasp_center_site = name_id(model, mujoco.mjtObj.mjOBJ_SITE, "carried_frame_grasp_center")
    carried_body = name_id(model, mujoco.mjtObj.mjOBJ_BODY, "carried_frame")
    arm_grip_sites = {arm: name_id(model, mujoco.mjtObj.mjOBJ_SITE, f"{arm}_grip_site") for arm in PRIMARY_ARMS}
    joint_names = exported_joint_names()
    selected_single_arm: str | None = None

    duration = args.duration
    frames = max(2, int(duration * FPS))
    last_frame: int | None = None

    def active_estimated_offset(u: float) -> np.ndarray:
        if perception is not None:
            return lerp(perception.rl_xyz_correction, perception.pbvs_xyz_correction, pbvs_blend(u))
        return estimated_pickup_offset_xyz

    def update_frame(frame: int) -> None:
        nonlocal last_frame, selected_single_arm
        if last_frame is None or frame <= last_frame:
            seed_robot_pose(model, data)
        t = duration * frame / (frames - 1)
        u = t / duration
        carried_pos = object_trajectory(t, duration, final_xy, platform_z, args.operation, true_pickup_offset_xyz, args.part_kind)
        set_object_pose(model, data, "carried_frame_free", carried_pos, args.part_kind)
        mujoco.mj_forward(model, data)
        active_estimated_offset_xyz = active_estimated_offset(u)
        perception_delta = (active_estimated_offset_xyz - true_pickup_offset_xyz) * pickup_bias_scale(u)
        perceived_target_shift = perception_delta.copy()
        upper_target = data.site_xpos[upper_grasp_site].copy() + perceived_target_shift
        lower_target = data.site_xpos[lower_grasp_site].copy() + perceived_target_shift
        frame_center_target = data.site_xpos[grasp_center_site].copy() + perceived_target_shift
        if args.grasp_mode == "single_auto":
            if selected_single_arm is None:
                arm_bias = STEWART_PICKUP_XY if args.part_kind == "stewart" else active_step.final_offset_xy
                selected_single_arm = choose_single_arm(model, data, lower_target, upper_target, arm_bias)
            active_target = upper_target if selected_single_arm == "arm2" else lower_target
            apply_single_arm_pose(model, data, selected_single_arm, active_target, frame_center_target, t, duration, args.operation)
        else:
            apply_robot_pose(model, data, lower_target, upper_target, frame_center_target, t, duration, args.operation)
        data.time = t
        last_frame = frame
        mujoco.mj_forward(model, data)

    def targets_for_time(t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        u = t / duration
        carried_pos = object_trajectory(t, duration, final_xy, platform_z, args.operation, true_pickup_offset_xyz, args.part_kind)
        set_object_pose(model, data, "carried_frame_free", carried_pos, args.part_kind)
        mujoco.mj_forward(model, data)
        active_estimated_offset_xyz = active_estimated_offset(u)
        perception_delta = (active_estimated_offset_xyz - true_pickup_offset_xyz) * pickup_bias_scale(u)
        perceived_target_shift = perception_delta.copy()
        upper_target = data.site_xpos[upper_grasp_site].copy() + perceived_target_shift
        lower_target = data.site_xpos[lower_grasp_site].copy() + perceived_target_shift
        frame_center_target = data.site_xpos[grasp_center_site].copy() + perceived_target_shift
        return lower_target, upper_target, frame_center_target

    if args.grasp_mode == "single_auto":
        saved_qpos = data.qpos.copy()
        saved_qvel = data.qvel.copy()
        saved_ctrl = data.ctrl.copy()
        saved_time = float(data.time)
        try:
            seed_robot_pose(model, data)
            lower_target, upper_target, _frame_center_target = targets_for_time(duration * (GRASP_TOUCH_END + 0.015))
            arm_bias = STEWART_PICKUP_XY if args.part_kind == "stewart" else active_step.final_offset_xy
            selected_single_arm = choose_single_arm(model, data, lower_target, upper_target, arm_bias)
        finally:
            data.qpos[:] = saved_qpos
            data.qvel[:] = saved_qvel
            data.ctrl[:] = saved_ctrl
            data.time = saved_time
            mujoco.mj_forward(model, data)

    def evaluate_reachability() -> dict[str, object]:
        saved_qpos = data.qpos.copy()
        saved_qvel = data.qvel.copy()
        saved_ctrl = data.ctrl.copy()
        saved_time = float(data.time)
        try:
            seed_robot_pose(model, data)
            sample_times = [
                duration * (GRASP_TOUCH_END + 0.015),
                duration * GRASP_CLOSE_END,
            ]
            samples = []
            max_error = 0.0
            status = "ok"
            for sample_time in sample_times:
                arm4_target, arm2_target, frame_center_target = targets_for_time(sample_time)
                active_arm = selected_single_arm
                if args.grasp_mode == "single_auto" and active_arm is None:
                    arm_bias = STEWART_PICKUP_XY if args.part_kind == "stewart" else active_step.final_offset_xy
                    active_arm = choose_single_arm(model, data, arm4_target, arm2_target, arm_bias)
                result = evaluate_grasp_ik_reachability(
                    model,
                    data,
                    arm4_target,
                    arm2_target,
                    frame_center_target,
                    sample_time,
                    duration,
                    args.operation,
                    args.grasp_mode,
                    active_arm,
                )
                result["time_s"] = float(sample_time)
                samples.append(result)
                max_error = max(max_error, float(result["max_ik_error_m"]))
                if result["status"] != "ok":
                    status = "out_of_workspace_arm_not_in_position"
            return {
                "status": status,
                "grasp_mode": args.grasp_mode,
                "selected_single_arm": selected_single_arm or (
                    str(samples[0].get("selected_single_arm", "")) if samples else ""
                ),
                "max_ik_error_m": max_error,
                "limit_m": IK_REACHABILITY_ERROR_LIMIT,
                "samples": samples,
            }
        finally:
            data.qpos[:] = saved_qpos
            data.qvel[:] = saved_qvel
            data.ctrl[:] = saved_ctrl
            data.time = saved_time
            mujoco.mj_forward(model, data)

    reachability = evaluate_reachability()

    def data_row(frame: int) -> dict[str, object]:
        t = duration * frame / (frames - 1)
        u = t / duration
        active_estimated_offset_xyz = active_estimated_offset(u)
        carried_pos = data.xpos[carried_body].copy()
        if args.part_kind == "stewart":
            endpoint_errors = np.zeros(2, dtype=float)
        else:
            aligned_plug_edge_xy = carried_pos[:2] + plug_edge_xy
            endpoint_errors = np.linalg.norm(platform_edge_xy - aligned_plug_edge_xy, axis=1)
        row: dict[str, object] = {
            "frame": frame,
            "time_s": round(t, 6),
            "phase": phase_name(u, args.operation),
            "assembly_step": active_step.key,
            "assembly_order": active_step.order,
            "part_kind": args.part_kind,
            "carried_x_m": float(carried_pos[0]),
            "carried_y_m": float(carried_pos[1]),
            "carried_z_m": float(carried_pos[2]),
            "endpoint_a_xy_error_m": float(endpoint_errors[0]),
            "endpoint_b_xy_error_m": float(endpoint_errors[1]),
            "distance_to_install_pose_m": float(
                np.linalg.norm(
                    carried_pos
                    - (stewart_place_pose() if args.part_kind == "stewart" else assembly_final_pos(final_xy, platform_z))
                )
            ),
            "control_mode": args.control_mode,
            "grasp_mode": args.grasp_mode,
            "selected_single_arm": selected_single_arm or "",
            "true_pickup_offset_x_m": float(true_pickup_offset_xyz[0]),
            "true_pickup_offset_y_m": float(true_pickup_offset_xyz[1]),
            "true_pickup_offset_z_m": float(true_pickup_offset_xyz[2]),
            "estimated_pickup_offset_x_m": float(estimated_pickup_offset_xyz[0]),
            "estimated_pickup_offset_y_m": float(estimated_pickup_offset_xyz[1]),
            "estimated_pickup_offset_z_m": float(estimated_pickup_offset_xyz[2]),
            "active_estimated_pickup_offset_x_m": float(active_estimated_offset_xyz[0]),
            "active_estimated_pickup_offset_y_m": float(active_estimated_offset_xyz[1]),
            "active_estimated_pickup_offset_z_m": float(active_estimated_offset_xyz[2]),
            "active_bias_scale": float(pickup_bias_scale(u)),
            "pbvs_blend": float(pbvs_blend(u)),
            "arm2_to_upper_rod_m": float(np.linalg.norm(data.site_xpos[arm_grip_sites["arm2"]] - data.site_xpos[upper_grasp_site])),
            "arm4_to_lower_rod_m": float(np.linalg.norm(data.site_xpos[arm_grip_sites["arm4"]] - data.site_xpos[lower_grasp_site])),
        }
        if args.grasp_mode == "single_auto":
            if selected_single_arm == "arm2":
                row["active_grip_error_m"] = row["arm2_to_upper_rod_m"]
            elif selected_single_arm == "arm4":
                row["active_grip_error_m"] = row["arm4_to_lower_rod_m"]
            else:
                row["active_grip_error_m"] = ""
        else:
            row["active_grip_error_m"] = (
                float(row["arm2_to_upper_rod_m"]) + float(row["arm4_to_lower_rod_m"])
            ) * 0.5
        if perception is not None:
            row["vision_raw_error_x_m"] = float(perception.raw_xyz_error[0])
            row["vision_raw_error_y_m"] = float(perception.raw_xyz_error[1])
            row["vision_raw_error_z_m"] = float(perception.raw_xyz_error[2])
            row["rl_correction_x_m"] = float(perception.rl_xyz_correction[0])
            row["rl_correction_y_m"] = float(perception.rl_xyz_correction[1])
            row["rl_correction_z_m"] = float(perception.rl_xyz_correction[2])
            row["pbvs_correction_x_m"] = float(perception.pbvs_xyz_correction[0])
            row["pbvs_correction_y_m"] = float(perception.pbvs_xyz_correction[1])
            row["pbvs_correction_z_m"] = float(perception.pbvs_xyz_correction[2])
            row["rl_residual_x_m"] = float(perception.residual_after_correction_xyz[0])
            row["rl_residual_y_m"] = float(perception.residual_after_correction_xyz[1])
            row["rl_residual_z_m"] = float(perception.residual_after_correction_xyz[2])
        for arm, site_id in arm_grip_sites.items():
            x, y, z = data.site_xpos[site_id]
            row[f"{arm}_grip_x_m"] = float(x)
            row[f"{arm}_grip_y_m"] = float(y)
            row[f"{arm}_grip_z_m"] = float(z)
        for joint_name in joint_names:
            row[f"q_{joint_name}"] = float(data.qpos[joint_qpos_addr(model, joint_name)])
        return row

    if args.check:
        for frame in range(0, frames, max(1, frames // 40)):
            update_frame(frame)
        end_position = object_trajectory(duration, duration, final_xy, platform_z, args.operation, true_pickup_offset_xyz, args.part_kind)
        if args.part_kind == "stewart":
            print(
                "Geometry: Stewart platform single-arm grasp; "
                f"pickup xy=({STEWART_PICKUP_XY[0]:.3f}, {STEWART_PICKUP_XY[1]:.3f}) m; "
                f"place xy=({STEWART_PLACE_XY[0]:.3f}, {STEWART_PLACE_XY[1]:.3f}) m; "
                f"final pose error={np.linalg.norm(end_position - stewart_place_pose()):.6f} m"
            )
        else:
            aligned_plug_edge_xy = end_position[:2] + plug_edge_xy
            endpoint_errors = np.linalg.norm(platform_edge_xy - aligned_plug_edge_xy, axis=1)
            edge_angle = math.degrees(math.atan2(
                platform_edge_xy[1, 1] - platform_edge_xy[0, 1],
                platform_edge_xy[1, 0] - platform_edge_xy[0, 0],
            ))
            print(
                "Geometry: large outer side docking; "
                f"assembly step={active_step.key}; "
                f"edge angle={edge_angle:.2f} deg; "
                f"endpoint A xy err={endpoint_errors[0]:.6f}, "
                f"endpoint B xy err={endpoint_errors[1]:.6f}"
            )
        if args.operation == "approach":
            install_clearance = float(np.linalg.norm(end_position - assembly_final_pos(final_xy, platform_z)))
            print(f"Operation: approach; retained installation clearance={install_clearance:.6f} m")
        else:
            if args.part_kind == "stewart":
                print("Operation: grasp/place; Stewart platform is lifted from the tray and placed at the show pose.")
            else:
                print("Operation: insert; plug endpoints are aligned with the installation side.")
        print(
            "IK reachability: "
            f"status={reachability['status']}; "
            f"max grasp IK error={float(reachability['max_ik_error_m']):.5f} m; "
            f"limit={float(reachability['limit_m']):.5f} m"
        )
        if perception is not None:
            print(
                "Perception/RL: "
                f"policy={perception.policy_type}; "
                f"true pickup offset xyz=({true_pickup_offset_xyz[0]:.4f}, {true_pickup_offset_xyz[1]:.4f}, {true_pickup_offset_xyz[2]:.4f}) m; "
                f"vision residual=({perception.raw_xyz_error[0]:.4f}, {perception.raw_xyz_error[1]:.4f}, {perception.raw_xyz_error[2]:.4f}) m; "
                f"RL correction=({perception.rl_xyz_correction[0]:.4f}, {perception.rl_xyz_correction[1]:.4f}, {perception.rl_xyz_correction[2]:.4f}) m; "
                f"PBVS correction=({perception.pbvs_xyz_correction[0]:.4f}, {perception.pbvs_xyz_correction[1]:.4f}, {perception.pbvs_xyz_correction[2]:.4f}) m; "
                f"post-correction residual={np.linalg.norm(perception.residual_after_correction_xyz):.5f} m"
            )
        print(f"OK: compiled and sampled animation: {scene_path}")
        return

    # IK is comparatively expensive but the pose sequence is deterministic.
    # Cache it before a visible playback so the MuJoCo window remains smooth
    # at 60 FPS instead of spending its frame budget solving IK.
    show_viewer = args.viewer if args.viewer is not None else args.record is None
    should_cache = bool(args.export_data) or show_viewer
    cached_states: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []
    rows: list[dict[str, object]] = []
    if should_cache:
        for frame in range(frames):
            update_frame(frame)
            cached_states.append((data.qpos.copy(), data.qvel.copy(), data.ctrl.copy()))
            if args.export_data:
                rows.append(data_row(frame))

    def restore_cached_frame(frame: int) -> None:
        qpos, qvel, ctrl = cached_states[frame]
        data.qpos[:] = qpos
        data.qvel[:] = qvel
        data.ctrl[:] = ctrl
        data.time = duration * frame / (frames - 1)
        mujoco.mj_forward(model, data)

    exported_paths: tuple[Path, Path] | None = None
    if args.export_data:
        phase_events = []
        last_phase = None
        for row in rows:
            if row["phase"] != last_phase:
                phase_events.append({"phase": row["phase"], "time_s": row["time_s"], "frame": row["frame"]})
                last_phase = row["phase"]
        summary = {
            "operation": args.operation,
            "control_mode": args.control_mode,
            "assembly_step": active_step.key,
            "assembly_order": active_step.order,
            "assembly_label": active_step.label,
            "part_kind": args.part_kind,
            "grasp_mode": args.grasp_mode,
            "selected_single_arm": selected_single_arm or reachability.get("selected_single_arm", ""),
            "duration_s": duration,
            "fps": FPS,
            "frames": frames,
            "scene": str(scene_path),
            "camera": args.camera,
            "ik_reachability": reachability,
            "perception": None
            if perception is None
            else {
                "fiducial": "fixed marker on carried_frame_fiducial_site",
                "hand_eye_matrix": "world_T_handeye_camera in scene custom numeric metadata",
                "true_pickup_offset_xyz_m": [float(x) for x in true_pickup_offset_xyz],
                "true_pickup_bias_xy_m": [float(x) for x in true_pickup_offset_xyz[:2]],
                "measured_tag_world_m": [float(x) for x in perception.measured_tag_world],
                "estimated_object_world_m": [float(x) for x in perception.estimated_object_world],
                "raw_xyz_error_m": [float(x) for x in perception.raw_xyz_error],
                "rl_xyz_correction_m": [float(x) for x in perception.rl_xyz_correction],
                "pbvs_xyz_correction_m": [float(x) for x in perception.pbvs_xyz_correction],
                "residual_after_correction_xyz_m": [float(x) for x in perception.residual_after_correction_xyz],
                "raw_xy_error_m": [float(x) for x in perception.raw_xyz_error[:2]],
                "rl_xy_correction_m": [float(x) for x in perception.rl_xyz_correction[:2]],
                "pbvs_xy_correction_m": [float(x) for x in perception.pbvs_xyz_correction[:2]],
                "residual_after_correction_xy_m": [float(x) for x in perception.residual_after_correction_xyz[:2]],
                "policy_gain": perception.policy_gain.tolist(),
                "policy_type": perception.policy_type,
                "policy_path": perception.policy_path,
                "policy_epochs_trained": perception.policy_epochs_trained,
                "training_reward_mean": perception.training_reward_mean,
                "training_episodes": args.rl_episodes,
                "pbvs_steps": perception.pbvs_steps,
                "wrist_cameras": ["arm2_wrist_camera", "arm4_wrist_camera"],
                "vision_seed": args.vision_seed,
            },
            "phase_events": phase_events,
            "final_row": rows[-1],
            "notes": {
                "control": f"Perception/RL residual grasp correction with per-frame {args.grasp_mode} inverse kinematics."
                if args.control_mode == "perception_rl"
                else f"Open-loop kinematic carried frame with per-frame {args.grasp_mode} inverse kinematics.",
                "primary_grippers": list(PRIMARY_ARMS),
                "units": "SI: metres, seconds, radians.",
            },
        }
        exported_paths = write_data_export(args.export_data, rows, summary)
        print(f"Wrote trajectory data: {exported_paths[0]}")
        print(f"Wrote trajectory summary: {exported_paths[1]}")

    if args.record is None and not show_viewer:
        return

    capture, close_recorder = make_video_recorder(model, args)
    captured_frames = 0

    def play_once(viewer=None) -> None:
        nonlocal captured_frames
        start = time.perf_counter()
        for frame in range(frames):
            if viewer is not None and not viewer.is_running():
                break
            if cached_states:
                restore_cached_frame(frame)
            else:
                update_frame(frame)
            if capture is not None:
                capture(data)
                captured_frames += 1
            if viewer is not None:
                viewer.sync()
                remaining = (frame + 1) / FPS - (time.perf_counter() - start)
                if remaining > 0:
                    time.sleep(remaining)

    try:
        if show_viewer:
            from mujoco import viewer as mujoco_viewer

            with mujoco_viewer.launch_passive(model, data) as viewer:
                configure_viewer(viewer, model, args, platform_edge_xy.mean(axis=0))
                play_once(viewer)
        else:
            play_once()
    finally:
        close_recorder()

    if args.record:
        print(f"Wrote {args.record} ({captured_frames}/{frames} frames)")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Dual-gripper rod grasp, lift, alignment, and installation demonstration with optional perception/RL correction."
    )
    parser.add_argument("--scene", type=Path, default=SCENE_XML, help="Generated scene XML path.")
    parser.add_argument("--frame-scale", type=float, default=FRAME_SCALE, help="Scale applied to both hex frames.")
    parser.add_argument("--part-kind", choices=["frame", "stewart"], default="frame", help="Carried object type: a full hex-frame module or the Stewart platform proxy.")
    parser.add_argument(
        "--assembly-step",
        choices=sorted(FRAME_STEP_BY_KEY),
        default="frame_dock",
        help="Target station for the current assembly action.",
    )
    parser.add_argument("--duration", type=float, default=8.0, help="Animation duration in seconds.")
    parser.add_argument(
        "--operation",
        choices=["insert", "approach"],
        default="insert",
        help="Finish with insertion, or stop at a safe pre-install hover pose.",
    )
    parser.add_argument(
        "--control-mode",
        choices=["open_loop", "perception_rl"],
        default="perception_rl",
        help="Use the original fixed grasp, or estimate pickup pose from a fiducial and apply a trained residual policy.",
    )
    parser.add_argument("--part-offset-x", type=float, default=float(DEFAULT_PART_OFFSET[0]), help="Simulated X offset of the carried frame center near the nominal pickup pose.")
    parser.add_argument("--part-offset-y", type=float, default=float(DEFAULT_PART_OFFSET[1]), help="Simulated Y offset of the carried frame center near the nominal pickup pose.")
    parser.add_argument("--part-offset-z", type=float, default=float(DEFAULT_PART_OFFSET[2]), help="Simulated Z offset of the carried frame center near the nominal pickup pose.")
    parser.add_argument("--vision-seed", type=int, default=7, help="Random seed for synthetic camera noise and residual-policy training.")
    parser.add_argument("--rl-episodes", type=int, default=256, help="Synthetic residual-policy training episodes.")
    parser.add_argument("--pbvs-steps", type=int, default=5, help="Simulated wrist-camera PBVS correction iterations before gripper closure.")
    parser.add_argument("--policy-type", choices=["linear", "ppo"], default="linear", help="Residual grasp policy used after fiducial perception.")
    parser.add_argument("--policy-path", type=Path, default=DEFAULT_POLICY_PATH, help="NPZ file loaded by PPO inference, or saved by legacy in-demo PPO training.")
    parser.add_argument("--ppo-epochs", type=int, default=0, help="Legacy PPO training epochs inside this demo. Default 0 means inference only; use train_ppo_residual_policy.py for normal training.")
    parser.add_argument("--continue-policy", action="store_true", help="Continue legacy in-demo PPO training from --policy-path. PPO inference loads --policy-path automatically.")
    parser.add_argument("--manual-correction-x", type=float, help="External RL action: X pickup correction in metres.")
    parser.add_argument("--manual-correction-y", type=float, help="External RL action: Y pickup correction in metres.")
    parser.add_argument("--manual-correction-z", type=float, help="External RL action: Z pickup correction in metres.")
    parser.add_argument("--grasp-mode", choices=["dual", "single_auto"], default="dual", help="Use both primary arms, or automatically choose one arm for a single-arm grasp.")
    parser.add_argument(
        "--camera",
        default="assembly_overview",
        choices=[
            "assembly_overview",
            "insert_closeup",
            "frame_sequence_view",
            "antenna_sequence_view",
            "stewart_station_view",
            "stewart_single_arm_view",
            "handeye_camera",
            "arm2_wrist_camera",
            "arm4_wrist_camera",
        ],
    )
    parser.add_argument("--include-stewart", action="store_true", help="Add an optional Stewart platform workstation; defaults to a low-poly proxy model.")
    parser.add_argument("--stewart-scale", type=float, default=STEWART_DEFAULT_SCALE, help="Scale relative to the original CAD assembly; defaults to 0.1 for the current frame-center fit.")
    parser.add_argument("--stewart-use-cad-mesh", action="store_true", help="Load Stewart_URDF_one_third/meshes/stewart_platform.stl directly. Requires a decimated STL below MuJoCo's face limit.")
    parser.add_argument("--hide-sequence-fixture", dest="show_sequence_fixture", action="store_false", help="Hide multi-frame target ghosts and supply queue in single-object scenes.")
    parser.set_defaults(show_sequence_fixture=True)
    parser.add_argument("--fixed-camera", action="store_true", help="Lock the viewer to the selected fixed camera. By default the viewer camera is draggable.")
    parser.add_argument("--check", action="store_true", help="Compile the scene and sample the animation without opening a viewer.")
    parser.add_argument("--record", type=Path, help="Write an MP4/GIF. MP4 recording is streamed without retaining all frames in memory.")
    parser.add_argument("--export-data", type=Path, help="Output directory or CSV filename for trajectory CSV and JSON summary.")
    viewer_group = parser.add_mutually_exclusive_group()
    viewer_group.add_argument("--viewer", dest="viewer", action="store_true", help="Show the MuJoCo window during recording as well.")
    viewer_group.add_argument("--no-viewer", dest="viewer", action="store_false", help="Suppress the MuJoCo window (useful for headless recording).")
    parser.set_defaults(viewer=None)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    run_demo(parser.parse_args())


if __name__ == "__main__":
    main()
