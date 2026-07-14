#!/usr/bin/env python3
"""Gym-like MuJoCo grasp rollout environment.

This is a deliberately small environment wrapper around the existing MuJoCo
grasp demo. One environment step runs one complete grasp rollout. The action is
the XYZ pickup correction produced by a policy, and the reward is computed from
the MuJoCo rollout metrics exported by ``hex_frame_assembly_demo.py``.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
from typing import Any

import numpy as np

from hex_frame_assembly_demo import DEFAULT_PART_OFFSET, VISION_NOISE_STD


ROOT = Path(__file__).resolve().parents[1]
DEMO = ROOT / "assembly_demo" / "hex_frame_assembly_demo.py"
DEFAULT_OUTPUT = ROOT / "assembly_demo" / "output" / "grasp_rl_env"
CONTACT_PHASES = {"contact_rod", "close_grippers"}
GRASP_SUCCESS_CONTACT_MIN_M = 0.018
GRASP_SUCCESS_CONTACT_MEAN_M = 0.045
STATUS_OK = "ok"


@dataclass(frozen=True)
class GraspEnvConfig:
    output_dir: Path = DEFAULT_OUTPUT
    duration: float = 2.0
    random_xy_range: float = 0.28
    random_z_range: float = 0.155
    base_offset: tuple[float, float, float] = tuple(float(x) for x in DEFAULT_PART_OFFSET)
    use_base: bool = False
    grasp_mode: str = "single_auto"
    camera: str = "assembly_overview"
    pbvs_steps: int = 0
    action_limit: float = 0.34
    python_executable: str = sys.executable


class MuJoCoGraspResidualEnv:
    """One-step RL environment for residual grasp correction.

    Observation:
        Noisy XYZ estimate of the carried-frame center offset.

    Action:
        XYZ correction sent to the grasp demo via ``--manual-correction-x/y/z``.

    Reward:
        A scalar score computed from the complete MuJoCo rollout:
        ``success_bonus - 20*contact_mean - 5*endpoint_error - 2*ik_fail
        - 0.02*||action||^2``.

    The episode is terminal after one step because one step is one complete
    grasp attempt.
    """

    def __init__(self, config: GraspEnvConfig | None = None, seed: int | None = None) -> None:
        self.config = config or GraspEnvConfig()
        self.rng = np.random.default_rng(seed)
        self.episode_index = 0
        self.current_true_offset = np.zeros(3, dtype=float)
        self.current_observation = np.zeros(3, dtype=float)
        self.current_seed = int(seed or time.time_ns() % (2**31 - 1))
        self.output_dir = self.config.output_dir.resolve()
        self.output_dir.mkdir(parents=True, exist_ok=True)

    def reset(self, seed: int | None = None, offset: np.ndarray | None = None) -> np.ndarray:
        if seed is not None:
            self.rng = np.random.default_rng(seed)
            self.current_seed = int(seed)
        else:
            self.current_seed = int(self.rng.integers(0, 2**31 - 1))

        if offset is not None:
            self.current_true_offset = np.asarray(offset, dtype=float).copy()
        elif self.config.use_base:
            self.current_true_offset = np.asarray(self.config.base_offset, dtype=float)
        else:
            self.current_true_offset = np.array(
                [
                    self.rng.uniform(-self.config.random_xy_range, self.config.random_xy_range),
                    self.rng.uniform(-self.config.random_xy_range, self.config.random_xy_range),
                    self.rng.uniform(-self.config.random_z_range, self.config.random_z_range),
                ],
                dtype=float,
            )
        self.current_observation = self.current_true_offset + self.rng.normal(0.0, VISION_NOISE_STD, size=3)
        return self.current_observation.copy()

    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, dict[str, Any]]:
        action = np.clip(np.asarray(action, dtype=float), -self.config.action_limit, self.config.action_limit)
        self.episode_index += 1
        episode_dir = self.output_dir / f"episode_{self.episode_index:03d}"
        episode_dir.mkdir(parents=True, exist_ok=True)
        csv_path = episode_dir / "trajectory.csv"

        command = [
            self.config.python_executable,
            str(DEMO),
            "--control-mode",
            "perception_rl",
            "--operation",
            "insert",
            "--duration",
            str(self.config.duration),
            "--part-offset-x",
            str(float(self.current_true_offset[0])),
            "--part-offset-y",
            str(float(self.current_true_offset[1])),
            "--part-offset-z",
            str(float(self.current_true_offset[2])),
            "--vision-seed",
            str(self.current_seed),
            "--pbvs-steps",
            str(self.config.pbvs_steps),
            "--manual-correction-x",
            str(float(action[0])),
            "--manual-correction-y",
            str(float(action[1])),
            "--manual-correction-z",
            str(float(action[2])),
            "--grasp-mode",
            self.config.grasp_mode,
            "--camera",
            self.config.camera,
            "--fixed-camera",
            "--no-viewer",
            "--export-data",
            str(csv_path),
        ]
        env = os.environ.copy()
        subprocess.run(command, cwd=ROOT, check=True, env=env)

        summary_path = csv_path.with_suffix(".json")
        metrics = self._metrics_from_rollout(csv_path, summary_path, action)
        reward = self._reward(metrics, action)
        info = {
            **metrics,
            "episode_dir": str(episode_dir),
            "trajectory_csv": str(csv_path),
            "summary_json": str(summary_path),
            "true_offset_xyz_m": [float(x) for x in self.current_true_offset],
            "observation_xyz_m": [float(x) for x in self.current_observation],
            "action_xyz_m": [float(x) for x in action],
        }
        return self.current_observation.copy(), reward, True, info

    def _metrics_from_rollout(self, csv_path: Path, summary_path: Path, action: np.ndarray) -> dict[str, Any]:
        with csv_path.open(newline="", encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        contact_rows = [row for row in rows if row["phase"] in CONTACT_PHASES]

        def active_error(row: dict[str, str]) -> float:
            value = row.get("active_grip_error_m", "")
            if value != "":
                return float(value)
            return (float(row["arm2_to_upper_rod_m"]) + float(row["arm4_to_lower_rod_m"])) * 0.5

        contact_errors = [active_error(row) for row in contact_rows] or [active_error(rows[-1])]
        final = summary["final_row"]
        endpoint_error = (
            float(final["endpoint_a_xy_error_m"]) + float(final["endpoint_b_xy_error_m"])
        ) * 0.5
        ik = summary.get("ik_reachability", {})
        contact_mean = float(sum(contact_errors) / len(contact_errors))
        contact_min = float(min(contact_errors))
        status = str(ik.get("status", STATUS_OK))
        success = (
            status == STATUS_OK
            and contact_mean <= GRASP_SUCCESS_CONTACT_MEAN_M
            and contact_min <= GRASP_SUCCESS_CONTACT_MIN_M
        )
        return {
            "success": bool(success),
            "contact_mean_grip_error_m": contact_mean,
            "contact_min_grip_error_m": contact_min,
            "contact_max_grip_error_m": float(max(contact_errors)),
            "endpoint_mean_error_m": endpoint_error,
            "distance_to_install_pose_m": float(final["distance_to_install_pose_m"]),
            "ik_status": status,
            "ik_max_error_m": float(ik.get("max_ik_error_m", math.inf)),
            "selected_single_arm": str(summary.get("selected_single_arm", "")),
            "action_norm_m": float(np.linalg.norm(action)),
        }

    @staticmethod
    def _reward(metrics: dict[str, Any], action: np.ndarray) -> float:
        success_bonus = 1.0 if metrics["success"] else 0.0
        ik_fail = 0.0 if metrics["ik_status"] == STATUS_OK else 1.0
        return float(
            success_bonus
            - 20.0 * metrics["contact_mean_grip_error_m"]
            - 5.0 * metrics["endpoint_mean_error_m"]
            - 2.0 * ik_fail
            - 0.02 * float(action @ action)
        )

