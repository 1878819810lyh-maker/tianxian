#!/usr/bin/env python3
"""Run one continuous ordered multi-hex-frame assembly demo."""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import random
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

import hex_frame_assembly_demo as demo


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT = ROOT / "assembly_demo" / "output" / "multi_frame_assembly"
DEFAULT_POLICY_PATH = ROOT / "assembly_demo" / "output" / "policies" / "ppo_best_policy.npz"
BASE_OFFSET = (0.026, -0.018, 0.0)
SEQUENCE_STEPS = ("upper_left_frame", "center_frame", "lower_right_frame")
SINGLE_MOTHER_INTERFACE_YAWS_DEG = {
    "upper_left_frame": 0.0,
    "center_frame": 60.0,
    "lower_right_frame": -60.0,
}
CHAIN_INTERFACE_YAW_STEP_DEG = 0.0
RX90_QUAT = np.array([0.70710678, 0.70710678, 0.0, 0.0], dtype=float)
TRANSFER_END_U = 0.78
CONTACT_PHASES = {"contact_rod", "close_grippers"}
STATUS_OK = "ok"
STATUS_LABELS = {
    STATUS_OK: "ok",
    "out_of_workspace_arm_not_in_position": "未进入机械臂工作空间，机械臂未到位",
}


def report_path(path: Path) -> str:
    resolved = path.resolve()
    try:
        return str(resolved.relative_to(ROOT))
    except ValueError:
        return str(resolved)


def mean(values: list[float]) -> float:
    return sum(values) / max(1, len(values))


def validate_mp4(path: Path) -> None:
    if shutil.which("ffprobe") is None:
        return
    subprocess.run(
        ["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "default=nw=1:nk=1", str(path)],
        cwd=ROOT,
        check=True,
        stdout=subprocess.DEVNULL,
    )


def refresh_latest(run_dir: Path, latest_dir: Path) -> None:
    if latest_dir.exists() or latest_dir.is_symlink():
        if latest_dir.is_dir() and not latest_dir.is_symlink():
            shutil.rmtree(latest_dir)
        else:
            latest_dir.unlink()
    try:
        latest_dir.symlink_to(run_dir, target_is_directory=True)
    except OSError:
        shutil.copytree(run_dir, latest_dir)


def write_csv(rows: list[dict[str, object]], path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = list(rows[0]) if rows else ["frame", "time_s"]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def write_chart(rows: list[dict[str, object]], output_dir: Path) -> Path:
    png_path = output_dir / "multi_frame_metrics.png"
    try:
        os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        labels = [str(row["assembly_step"]) for row in rows]
        values = [float(row["contact_mean_grip_error_m"]) for row in rows]
        colors = ["#d89b2b", "#2f8f83", "#4e86c6"]
        fig, ax = plt.subplots(figsize=(8.8, 4.8), dpi=160)
        bars = ax.bar(labels, values, color=colors[: len(labels)])
        ax.set_title("Continuous Multi-Frame Assembly")
        ax.set_ylabel("Contact mean active-gripper error (m)")
        ax.grid(axis="y", alpha=0.25)
        for bar, value in zip(bars, values):
            ax.text(bar.get_x() + bar.get_width() / 2, value, f"{value:.4f} m", ha="center", va="bottom")
        fig.tight_layout()
        fig.savefig(png_path)
        plt.close(fig)
        return png_path
    except Exception:
        svg_path = output_dir / "multi_frame_metrics.svg"
        width, height = 860, 430
        values = [float(row["contact_mean_grip_error_m"]) for row in rows]
        max_value = max(values) * 1.25 if values else 1.0
        parts = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
            '<rect width="100%" height="100%" fill="#fff"/>',
            '<text x="36" y="42" font-family="Arial" font-size="22" font-weight="700">Continuous Multi-Frame Assembly</text>',
            '<text x="36" y="66" font-family="Arial" font-size="14" fill="#555">Contact mean active-gripper error by frame id</text>',
        ]
        for index, row in enumerate(rows):
            value = float(row["contact_mean_grip_error_m"])
            x = 82 + index * 230
            bar_h = int(250 * value / max_value)
            y = 360 - bar_h
            parts.append(f'<rect x="{x}" y="{y}" width="150" height="{bar_h}" fill="#4e86c6"/>')
            parts.append(f'<text x="{x + 75}" y="388" text-anchor="middle" font-family="Arial" font-size="13">{row["assembly_step"]}</text>')
            parts.append(f'<text x="{x + 75}" y="{y - 8}" text-anchor="middle" font-family="Arial" font-size="13">{value:.4f} m</text>')
        parts.append("</svg>")
        svg_path.write_text("\n".join(parts), encoding="utf-8")
        return svg_path


def write_report(rows: list[dict[str, object]], path: Path, chart_path: Path, trajectory_path: Path, summary_path: Path, args: argparse.Namespace) -> None:
    topology_note = (
        "single mother frame with three different interface stations"
        if args.assembly_topology == "single_mother"
        else "chain topology: frame 1 docks to the mother frame, frame 2 docks to frame 1, frame 3 docks to frame 2"
    )
    lines = [
        "# Continuous Multi-Frame Assembly Report",
        "",
        "## Setup",
        "",
        f"- assembly topology: `{args.assembly_topology}` ({topology_note})",
        f"- control mode: `{args.control_mode}`",
        f"- policy type: `{args.policy_type}`",
        f"- policy path: `{args.policy_path}`",
        f"- grasp mode: `{args.grasp_mode}`",
        f"- camera: `{args.camera}`",
        f"- RRT-Connect transfer planning: `{'on' if args.rrt_connect else 'off'}`",
        f"- shortcut post-processing: `{'on' if args.shortcut else 'off'}`",
        f"- random/base mode: `{'base' if args.base else 'random'}`",
        f"- continuous trajectory: `{report_path(trajectory_path)}`",
        f"- summary json: `{report_path(summary_path)}`",
        f"- chart: `{report_path(chart_path)}`",
        "",
        "## Ordered Frame Inserts",
        "",
        "| order | frame id | path plan | IK status | selected arm | pickup offset xyz (m) | min static clearance (m) | contact mean (m) | contact min (m) | endpoint mean (m) | RL/PBVS residual (m) |",
        "| ---: | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for row in rows:
        residual = row["rl_pbvs_residual_m"]
        residual_text = "-" if residual == "" else f"{float(residual):.6f}"
        lines.append(
            "| {order} | {step} | {path_status} | {status} | {arm} | ({ox:.3f}, {oy:.3f}, {oz:.3f}) | {clearance:.6f} | {contact_mean:.6f} | {contact_min:.6f} | {endpoint:.6f} | {residual} |".format(
                order=row["assembly_order"],
                step=row["assembly_step"],
                path_status=row["path_planning_status"],
                status=STATUS_LABELS.get(str(row["ik_status"]), str(row["ik_status"])),
                arm=row["selected_single_arm"],
                ox=float(row["true_pickup_offset_x_m"]),
                oy=float(row["true_pickup_offset_y_m"]),
                oz=float(row["true_pickup_offset_z_m"]),
                clearance=float(row["min_manipulator_static_frame_clearance_m"]),
                contact_mean=float(row["contact_mean_grip_error_m"]),
                contact_min=float(row["contact_min_grip_error_m"]),
                endpoint=float(row["final_endpoint_mean_error_m"]),
                residual=residual_text,
            )
        )
    lines.extend(
        [
            "",
            "## Interpretation",
            "",
            "- The mother frame is a single fixed `platform_frame` in the scene.",
            "- Future target-frame ghosts are hidden; a child frame becomes visible at the installed pose only after it is actually inserted.",
            "- Each child frame receives its own randomized pickup-center offset unless `--base` is used.",
            "- During every insert, the suspended base first moves to the supply pickup pose, then carries the grasped child frame back to the docking pose.",
            "- Previous inserts remain visible at their installed pose while the next child frame is grasped.",
        ]
    )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def load_scene_metadata(model: demo.mujoco.MjModel) -> dict[str, np.ndarray | float]:
    meta_id = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_NUMERIC, "platform_z_top")
    platform_z, platform_top = model.numeric_data[model.numeric_adr[meta_id] : model.numeric_adr[meta_id] + 2]
    half_id = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_NUMERIC, "frame_half_x_half_depth_half_y")
    half_x, half_depth, half_y = model.numeric_data[model.numeric_adr[half_id] : model.numeric_adr[half_id] + 3]
    edges_id = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_NUMERIC, "dock_edges_xz")
    dock_edges = model.numeric_data[model.numeric_adr[edges_id] : model.numeric_adr[edges_id] + 8].reshape(4, 2)
    final_id = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_NUMERIC, "dock_final_xy")
    final_xy = model.numeric_data[model.numeric_adr[final_id] : model.numeric_adr[final_id] + 2].copy()
    return {
        "platform_z": float(platform_z),
        "platform_top": float(platform_top),
        "frame_half_x": float(half_x),
        "frame_half_y": float(half_y),
        "frame_half_depth": float(half_depth),
        "platform_edge_xy": demo.frame_local_xz_to_world_xy(dock_edges[:2]),
        "plug_edge_xy": demo.frame_local_xz_to_world_xy(dock_edges[2:]),
        "final_xy": final_xy,
    }


def set_robot_base_for_step(
    model: demo.mujoco.MjModel,
    data: demo.mujoco.MjData,
    target_edge_xy: np.ndarray,
    robot_offset_xy: np.ndarray,
    robot_yaw_deg: float,
    robot_alpha: float = demo.ROBOT_EDGE_ALPHA,
) -> None:
    robot_body = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_BODY, "robot_on_platform")
    action_xy = target_edge_xy.mean(axis=0)
    robot_xy = action_xy * robot_alpha + robot_offset_xy
    model.body_pos[robot_body, 0] = float(robot_xy[0])
    model.body_pos[robot_body, 1] = float(robot_xy[1])
    model.body_quat[robot_body, :] = demo.parse_vec(demo.z_yaw_quat(robot_yaw_deg), 4)
    demo.mujoco.mj_forward(model, data)


def install_robot_xy(target_edge_xy: np.ndarray, robot_offset_xy: np.ndarray, robot_alpha: float) -> np.ndarray:
    return target_edge_xy.mean(axis=0) * robot_alpha + robot_offset_xy


def dock_station_robot_xy(target_edge_xy: np.ndarray, final_xy: np.ndarray, lateral_m: float = 0.030, stand_off_m: float = 0.300) -> np.ndarray:
    edge = np.asarray(target_edge_xy, dtype=float)
    final = np.asarray(final_xy, dtype=float)
    edge_center = edge.mean(axis=0)
    outward = final - edge_center
    outward_norm = max(1e-9, float(np.linalg.norm(outward)))
    outward_axis = outward / outward_norm
    edge_vector = edge[1] - edge[0]
    tangent_norm = max(1e-9, float(np.linalg.norm(edge_vector)))
    tangent_axis = edge_vector / tangent_norm
    return final + outward_axis * stand_off_m + tangent_axis * lateral_m


def rot2(yaw_rad: float) -> np.ndarray:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    return np.array([[c, -s], [s, c]], dtype=float)


def rotate_xy(points: np.ndarray, yaw_rad: float) -> np.ndarray:
    arr = np.asarray(points, dtype=float)
    return (rot2(yaw_rad) @ arr.T).T


def quat_multiply(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = [float(v) for v in q1]
    w2, x2, y2, z2 = [float(v) for v in q2]
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=float,
    )


def yaw_rx90_quat(yaw_rad: float) -> np.ndarray:
    half = yaw_rad * 0.5
    qz = np.array([math.cos(half), 0.0, 0.0, math.sin(half)], dtype=float)
    quat = quat_multiply(qz, RX90_QUAT)
    return quat / max(1e-12, float(np.linalg.norm(quat)))


def set_free_pose_yaw(
    model: demo.mujoco.MjModel,
    data: demo.mujoco.MjData,
    joint_name: str,
    pos: np.ndarray,
    yaw_rad: float,
) -> None:
    qadr = demo.joint_qpos_addr(model, joint_name)
    data.qpos[qadr : qadr + 3] = pos
    data.qpos[qadr + 3 : qadr + 7] = yaw_rx90_quat(yaw_rad)
    vadr = int(model.jnt_dofadr[demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_JOINT, joint_name)])
    data.qvel[vadr : vadr + 6] = 0.0


def docking_pose_from_port(
    parent_center_xy: np.ndarray,
    parent_port_yaw_rad: float,
    platform_edge_xy: np.ndarray,
    plug_edge_xy: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    target_edge_xy = np.asarray(parent_center_xy, dtype=float) + rotate_xy(platform_edge_xy, parent_port_yaw_rad)
    rotated_plug_edge_xy = rotate_xy(plug_edge_xy, parent_port_yaw_rad)
    child_center_xy = np.mean(target_edge_xy - rotated_plug_edge_xy, axis=0)
    return child_center_xy, target_edge_xy, rotated_plug_edge_xy


def transfer_progress(u: float) -> float:
    if u <= demo.GRASP_CLOSE_END:
        return 0.0
    return demo.smoothstep((min(TRANSFER_END_U, u) - demo.GRASP_CLOSE_END) / (TRANSFER_END_U - demo.GRASP_CLOSE_END))


def interpolate_polyline_xy(points: np.ndarray, progress: float) -> np.ndarray:
    path = np.asarray(points, dtype=float)
    if len(path) == 0:
        raise ValueError("robot path must contain at least one point")
    if len(path) == 1:
        return path[0].copy()
    lengths = np.linalg.norm(path[1:] - path[:-1], axis=1)
    total = float(lengths.sum())
    if total < 1e-9:
        return path[-1].copy()
    target = min(1.0, max(0.0, progress)) * total
    acc = 0.0
    for index, length in enumerate(lengths):
        next_acc = acc + float(length)
        if target <= next_acc or index == len(lengths) - 1:
            segment_u = 0.0 if length < 1e-9 else (target - acc) / float(length)
            return demo.lerp(path[index], path[index + 1], segment_u)
        acc = next_acc
    return path[-1].copy()


def mobile_robot_xy(context: dict[str, object], u: float, step_duration: float, platform_z: float) -> np.ndarray:
    if u < demo.GRASP_CLOSE_END:
        return np.asarray(context["pickup_robot_xy"], dtype=float)
    if u < TRANSFER_END_U:
        return interpolate_polyline_xy(np.asarray(context["robot_path_xy"], dtype=float), transfer_progress(u))
    return np.asarray(context["install_robot_xy"], dtype=float)


def set_mobile_robot_base(
    model: demo.mujoco.MjModel,
    data: demo.mujoco.MjData,
    context: dict[str, object],
    u: float,
    step_duration: float,
    platform_z: float,
) -> None:
    robot_body = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_BODY, "robot_on_platform")
    robot_xy = mobile_robot_xy(context, u, step_duration, platform_z)
    model.body_pos[robot_body, 0] = float(robot_xy[0])
    model.body_pos[robot_body, 1] = float(robot_xy[1])
    model.body_quat[robot_body, :] = demo.parse_vec(demo.z_yaw_quat(float(context["robot_yaw_deg"])), 4)
    demo.mujoco.mj_forward(model, data)


def park_idle_primary_arm(model: demo.mujoco.MjModel, data: demo.mujoco.MjData, active_arm: str) -> None:
    idle_arm = "arm4" if active_arm == "arm2" else "arm2"
    robot_body = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_BODY, "robot_on_platform")
    local_target = np.array([0.44, -0.38, 0.30], dtype=float) if idle_arm == "arm2" else np.array([-0.44, 0.38, 0.30], dtype=float)
    robot_rot = data.xmat[robot_body].reshape(3, 3)
    target = data.xpos[robot_body] + robot_rot @ local_target
    demo.solve_site_ik(
        model,
        data,
        f"{idle_arm}_grip_site",
        [f"{idle_arm}_joint{i}" for i in range(1, 7)],
        target,
        iterations=48,
    )
    idle_index = idle_arm.removeprefix("arm")
    demo.set_joint(model, data, f"clip{idle_index}_L", 0.020 * demo.ROBOT_SCALE)
    demo.set_joint(model, data, f"clip{idle_index}_R", 0.020 * demo.ROBOT_SCALE)
    demo.set_actuator_targets_from_qpos(model, data)


def geom_ids_by_prefix(model: demo.mujoco.MjModel, prefix: str) -> list[int]:
    ids: list[int] = []
    for geom_id in range(model.ngeom):
        name = demo.mujoco.mj_id2name(model, demo.mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
        if name.startswith(prefix):
            ids.append(geom_id)
    return ids


def body_id_or_none(model: demo.mujoco.MjModel, name: str) -> int | None:
    body_id = demo.mujoco.mj_name2id(model, demo.mujoco.mjtObj.mjOBJ_BODY, name)
    return None if body_id < 0 else int(body_id)


def manipulation_geom_ids(model: demo.mujoco.MjModel) -> list[int]:
    prefixes = ("arm2_", "arm4_", "clip2", "clip4")
    ids: list[int] = []
    for geom_id in range(model.ngeom):
        body_id = int(model.geom_bodyid[geom_id])
        body_name = demo.mujoco.mj_id2name(model, demo.mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
        if body_name.startswith(prefixes):
            ids.append(geom_id)
    return ids


def static_frame_geom_ids(model: demo.mujoco.MjModel) -> list[int]:
    ids: list[int] = []
    for geom_id in range(model.ngeom):
        name = demo.mujoco.mj_id2name(model, demo.mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
        if name.startswith("platform_v_") or "_target_v_" in name:
            ids.append(geom_id)
    return ids


def geom_bounding_radius(model: demo.mujoco.MjModel, geom_id: int) -> float:
    geom_type = int(model.geom_type[geom_id])
    size = model.geom_size[geom_id]
    if geom_type == int(demo.mujoco.mjtGeom.mjGEOM_SPHERE):
        return float(size[0])
    if geom_type == int(demo.mujoco.mjtGeom.mjGEOM_CAPSULE):
        return float(size[0] + size[1])
    return float(np.linalg.norm(size))


def min_approx_geom_clearance(
    model: demo.mujoco.MjModel,
    data: demo.mujoco.MjData,
    moving_ids: list[int],
    static_ids: list[int],
) -> tuple[float, str]:
    best = float("inf")
    best_pair = ""
    for moving_id in moving_ids:
        moving_radius = geom_bounding_radius(model, moving_id)
        moving_name = demo.mujoco.mj_id2name(model, demo.mujoco.mjtObj.mjOBJ_GEOM, moving_id) or f"geom_{moving_id}"
        for static_id in static_ids:
            if model.geom_rgba[static_id, 3] <= 0.05:
                continue
            static_radius = geom_bounding_radius(model, static_id)
            clearance = float(np.linalg.norm(data.geom_xpos[moving_id] - data.geom_xpos[static_id]) - moving_radius - static_radius)
            if clearance < best:
                static_name = demo.mujoco.mj_id2name(model, demo.mujoco.mjtObj.mjOBJ_GEOM, static_id) or f"geom_{static_id}"
                best = clearance
                best_pair = f"{moving_name}->{static_name}"
    if best == float("inf"):
        return 999.0, ""
    return best, best_pair


def set_group_alpha(model: demo.mujoco.MjModel, geom_ids: list[int], alpha: float, original_rgba: np.ndarray) -> None:
    for geom_id in geom_ids:
        model.geom_rgba[geom_id, :] = original_rgba[geom_id, :]
        model.geom_rgba[geom_id, 3] = alpha


def set_carried_color(model: demo.mujoco.MjModel, geom_ids: list[int], rgba: str) -> None:
    color = demo.parse_vec(rgba, 4)
    for geom_id in geom_ids:
        name = demo.mujoco.mj_id2name(model, demo.mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
        if name.startswith("carried_v_"):
            model.geom_rgba[geom_id, :] = color


def set_capsule_between(model: demo.mujoco.MjModel, geom_id: int, start_xy: np.ndarray, end_xy: np.ndarray, z: float) -> None:
    start = np.array([float(start_xy[0]), float(start_xy[1]), z], dtype=float)
    end = np.array([float(end_xy[0]), float(end_xy[1]), z], dtype=float)
    vector = end - start
    length = float(np.linalg.norm(vector))
    if length < 1e-9:
        return
    model.geom_pos[geom_id, :] = (start + end) * 0.5
    model.geom_size[geom_id, 1] = length * 0.5
    quat = np.zeros(4, dtype=float)
    demo.mujoco.mju_quatZ2Vec(quat, vector / length)
    model.geom_quat[geom_id, :] = quat


def set_interface_marker_pose(model: demo.mujoco.MjModel, step_key: str, target_edge_xy: np.ndarray) -> None:
    edge = np.asarray(target_edge_xy, dtype=float)
    bar_id = demo.mujoco.mj_name2id(model, demo.mujoco.mjtObj.mjOBJ_GEOM, f"{step_key}_target_bar")
    if bar_id >= 0:
        set_capsule_between(model, int(bar_id), edge[0], edge[1], float(model.geom_pos[bar_id, 2]))
    for suffix, point in (("a", edge[0]), ("b", edge[1])):
        socket_id = demo.mujoco.mj_name2id(model, demo.mujoco.mjtObj.mjOBJ_GEOM, f"{step_key}_socket_{suffix}")
        if socket_id >= 0:
            model.geom_pos[socket_id, 0] = float(point[0])
            model.geom_pos[socket_id, 1] = float(point[1])
    bead_ids = geom_ids_by_prefix(model, f"{step_key}_order_bead_")
    if bead_ids:
        center = edge.mean(axis=0)
        edge_vector = edge[1] - edge[0]
        edge_norm = max(1e-9, float(np.linalg.norm(edge_vector)))
        edge_axis = edge_vector / edge_norm
        normal_axis = np.array([-edge_axis[1], edge_axis[0]], dtype=float)
        bead_center = center + normal_axis * 0.060
        for bead_index, bead_id in enumerate(bead_ids):
            offset = (bead_index - (len(bead_ids) - 1) * 0.5) * 0.018
            pos = bead_center + edge_axis * offset
            model.geom_pos[bead_id, 0] = float(pos[0])
            model.geom_pos[bead_id, 1] = float(pos[1])


def frame_for_time(global_t: float, total_duration: float, step_count: int) -> tuple[int, float, float]:
    step_duration = total_duration / step_count
    index = min(step_count - 1, int(global_t / step_duration))
    local_t = global_t - index * step_duration
    if index == step_count - 1:
        local_t = min(local_t, step_duration)
    local_u = local_t / step_duration
    return index, local_t, local_u


def regular_hex_vertices(side_center_xy: np.ndarray) -> np.ndarray:
    apothem = max(1e-6, float(np.linalg.norm(side_center_xy)))
    normal_angle = math.atan2(float(side_center_xy[1]), float(side_center_xy[0]))
    radius = 2.0 * apothem / math.sqrt(3.0)
    first_vertex_angle = normal_angle + math.radians(30.0)
    return np.array(
        [
            [radius * math.cos(first_vertex_angle + math.radians(60.0 * k)), radius * math.sin(first_vertex_angle + math.radians(60.0 * k))]
            for k in range(6)
        ],
        dtype=float,
    )


def polygon_axes(vertices: np.ndarray) -> list[np.ndarray]:
    axes: list[np.ndarray] = []
    for index in range(len(vertices)):
        edge = vertices[(index + 1) % len(vertices)] - vertices[index]
        normal = np.array([-edge[1], edge[0]], dtype=float)
        norm = float(np.linalg.norm(normal))
        if norm > 1e-9:
            axes.append(normal / norm)
    return axes


def polygon_gap(vertices_a: np.ndarray, vertices_b: np.ndarray) -> tuple[bool, float]:
    best_gap = -float("inf")
    for axis in [*polygon_axes(vertices_a), *polygon_axes(vertices_b)]:
        proj_a = vertices_a @ axis
        proj_b = vertices_b @ axis
        gap = max(float(proj_b.min() - proj_a.max()), float(proj_a.min() - proj_b.max()))
        best_gap = max(best_gap, gap)
        if gap >= -1e-5:
            return False, gap
    return True, best_gap


def footprint_clearance_report(
    centers: list[np.ndarray],
    yaws: list[float],
    side_center_xy: np.ndarray,
    clearance_tolerance: float = -1e-5,
) -> list[dict[str, object]]:
    reports: list[dict[str, object]] = []
    local_hex = regular_hex_vertices(side_center_xy)
    world_hexes = [np.asarray(center, dtype=float) + rotate_xy(local_hex, yaw) for center, yaw in zip(centers, yaws)]
    for i in range(len(centers)):
        for j in range(i + 1, len(centers)):
            delta = np.asarray(centers[j], dtype=float) - np.asarray(centers[i], dtype=float)
            overlap, gap = polygon_gap(world_hexes[i], world_hexes[j])
            reports.append(
                {
                    "pair": [i + 1, j + 1],
                    "center_distance_m": float(np.linalg.norm(delta)),
                    "signed_hex_gap_m": float(gap),
                    "hex_overlap": bool(overlap and gap < clearance_tolerance),
                    "hex_clearance_ok": bool(not overlap or gap >= clearance_tolerance),
                }
            )
    return reports


def point_in_polygon(point: np.ndarray, polygon: np.ndarray) -> bool:
    x = float(point[0])
    y = float(point[1])
    inside = False
    j = len(polygon) - 1
    for i in range(len(polygon)):
        xi, yi = float(polygon[i, 0]), float(polygon[i, 1])
        xj, yj = float(polygon[j, 0]), float(polygon[j, 1])
        if (yi > y) != (yj > y):
            denom = yj - yi
            if abs(denom) < 1e-12:
                j = i
                continue
            x_at_y = (xj - xi) * (y - yi) / denom + xi
            if x < x_at_y:
                inside = not inside
        j = i
    return inside


def point_segment_distance(point: np.ndarray, start: np.ndarray, end: np.ndarray) -> float:
    segment = end - start
    denom = float(segment @ segment)
    if denom < 1e-12:
        return float(np.linalg.norm(point - start))
    t = min(1.0, max(0.0, float((point - start) @ segment / denom)))
    projection = start + t * segment
    return float(np.linalg.norm(point - projection))


def point_polygon_distance(point: np.ndarray, polygon: np.ndarray) -> float:
    if point_in_polygon(point, polygon):
        return 0.0
    return min(point_segment_distance(point, polygon[i], polygon[(i + 1) % len(polygon)]) for i in range(len(polygon)))


def collision_free_point(point: np.ndarray, obstacle_polygons: list[np.ndarray], clearance_m: float) -> bool:
    return all(point_polygon_distance(np.asarray(point, dtype=float), polygon) >= clearance_m for polygon in obstacle_polygons)


def collision_free_segment(start: np.ndarray, end: np.ndarray, obstacle_polygons: list[np.ndarray], clearance_m: float, resolution_m: float = 0.035) -> bool:
    distance = float(np.linalg.norm(end - start))
    steps = max(1, int(math.ceil(distance / resolution_m)))
    for index in range(steps + 1):
        point = demo.lerp(start, end, index / steps)
        if not collision_free_point(point, obstacle_polygons, clearance_m):
            return False
    return True


def nearest_node(nodes: list[dict[str, object]], point: np.ndarray) -> int:
    distances = [float(np.linalg.norm(np.asarray(node["point"], dtype=float) - point)) for node in nodes]
    return int(np.argmin(distances))


def steer_toward(start: np.ndarray, target: np.ndarray, step_size_m: float) -> np.ndarray:
    delta = target - start
    distance = float(np.linalg.norm(delta))
    if distance <= step_size_m:
        return target.copy()
    return start + delta / distance * step_size_m


def trace_tree(nodes: list[dict[str, object]], index: int) -> list[np.ndarray]:
    path: list[np.ndarray] = []
    while index >= 0:
        node = nodes[index]
        path.append(np.asarray(node["point"], dtype=float))
        index = int(node["parent"])
    path.reverse()
    return path


def extend_rrt_tree(
    nodes: list[dict[str, object]],
    target: np.ndarray,
    obstacle_polygons: list[np.ndarray],
    clearance_m: float,
    step_size_m: float,
) -> tuple[str, int]:
    nearest_index = nearest_node(nodes, target)
    nearest = np.asarray(nodes[nearest_index]["point"], dtype=float)
    new_point = steer_toward(nearest, target, step_size_m)
    if not collision_free_segment(nearest, new_point, obstacle_polygons, clearance_m):
        return "trapped", nearest_index
    nodes.append({"point": new_point, "parent": nearest_index})
    new_index = len(nodes) - 1
    if float(np.linalg.norm(new_point - target)) < 1e-6:
        return "reached", new_index
    return "advanced", new_index


def smooth_rrt_path(path: list[np.ndarray], obstacle_polygons: list[np.ndarray], clearance_m: float) -> list[np.ndarray]:
    if len(path) <= 2:
        return path
    smoothed: list[np.ndarray] = [path[0]]
    anchor = 0
    while anchor < len(path) - 1:
        target = len(path) - 1
        while target > anchor + 1:
            if collision_free_segment(path[anchor], path[target], obstacle_polygons, clearance_m):
                break
            target -= 1
        smoothed.append(path[target])
        anchor = target
    return smoothed


def point_at_path_s(path: list[np.ndarray], s: float) -> tuple[int, np.ndarray]:
    if len(path) < 2:
        return 0, np.asarray(path[0], dtype=float).copy()
    acc = 0.0
    for index in range(len(path) - 1):
        start = np.asarray(path[index], dtype=float)
        end = np.asarray(path[index + 1], dtype=float)
        length = float(np.linalg.norm(end - start))
        if s <= acc + length or index == len(path) - 2:
            u = 0.0 if length < 1e-9 else (s - acc) / length
            return index, demo.lerp(start, end, min(1.0, max(0.0, u)))
        acc += length
    return len(path) - 2, np.asarray(path[-1], dtype=float).copy()


def append_distinct(points: list[np.ndarray], point: np.ndarray, eps: float = 1e-7) -> None:
    arr = np.asarray(point, dtype=float)
    if not points or float(np.linalg.norm(points[-1] - arr)) > eps:
        points.append(arr)


def shortcut_rrt_path(
    path: list[np.ndarray],
    obstacle_polygons: list[np.ndarray],
    clearance_m: float,
    rng: random.Random,
    attempts: int = 120,
) -> tuple[list[np.ndarray], int]:
    shortened = [np.asarray(point, dtype=float).copy() for point in path]
    accepted = 0
    for _ in range(attempts):
        if len(shortened) < 3:
            break
        total_length = path_length(shortened)
        if total_length < 1e-9:
            break
        s1, s2 = sorted([rng.uniform(0.0, total_length), rng.uniform(0.0, total_length)])
        if s2 - s1 < 0.050:
            continue
        i, p1 = point_at_path_s(shortened, s1)
        j, p2 = point_at_path_s(shortened, s2)
        if j <= i:
            continue
        if collision_free_segment(p1, p2, obstacle_polygons, clearance_m):
            candidate: list[np.ndarray] = []
            for point in shortened[: i + 1]:
                append_distinct(candidate, point)
            append_distinct(candidate, p1)
            append_distinct(candidate, p2)
            for point in shortened[j + 1 :]:
                append_distinct(candidate, point)
            if path_length(candidate) + 1e-6 < path_length(shortened):
                shortened = candidate
                accepted += 1
    return smooth_rrt_path(shortened, obstacle_polygons, clearance_m), accepted


def rrt_connect_path(
    start: np.ndarray,
    goal: np.ndarray,
    obstacle_polygons: list[np.ndarray],
    bounds: tuple[float, float, float, float],
    rng: random.Random,
    clearance_m: float = 0.160,
    step_size_m: float = 0.220,
    max_iterations: int = 900,
    shortcut_attempts: int = 120,
) -> tuple[list[np.ndarray], dict[str, object]]:
    start = np.asarray(start, dtype=float)
    goal = np.asarray(goal, dtype=float)
    if collision_free_segment(start, goal, obstacle_polygons, clearance_m):
        return [start, goal], {
            "status": "straight",
            "iterations": 0,
            "raw_waypoints": 2,
            "greedy_waypoints": 2,
            "shortcut_attempts": 0,
            "shortcuts_accepted": 0,
            "waypoints": 2,
        }

    if not collision_free_point(start, obstacle_polygons, clearance_m):
        return [start, goal], {
            "status": "start_in_collision_fallback_direct",
            "iterations": 0,
            "raw_waypoints": 2,
            "greedy_waypoints": 2,
            "shortcut_attempts": 0,
            "shortcuts_accepted": 0,
            "waypoints": 2,
        }
    if not collision_free_point(goal, obstacle_polygons, clearance_m):
        return [start, goal], {
            "status": "goal_in_collision_fallback_direct",
            "iterations": 0,
            "raw_waypoints": 2,
            "greedy_waypoints": 2,
            "shortcut_attempts": 0,
            "shortcuts_accepted": 0,
            "waypoints": 2,
        }

    xmin, xmax, ymin, ymax = bounds
    tree_start = [{"point": start, "parent": -1}]
    tree_goal = [{"point": goal, "parent": -1}]
    for iteration in range(1, max_iterations + 1):
        active_is_start = iteration % 2 == 1
        active_tree = tree_start if active_is_start else tree_goal
        other_tree = tree_goal if active_is_start else tree_start
        if rng.random() < 0.18:
            sample = goal if active_is_start else start
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)], dtype=float)
        status_a, index_a = extend_rrt_tree(active_tree, sample, obstacle_polygons, clearance_m, step_size_m)
        if status_a != "trapped":
            new_point = np.asarray(active_tree[index_a]["point"], dtype=float)
            while True:
                status_b, index_b = extend_rrt_tree(other_tree, new_point, obstacle_polygons, clearance_m, step_size_m)
                if status_b != "advanced":
                    break
            if status_b == "reached":
                active_path = trace_tree(active_tree, index_a)
                other_path = trace_tree(other_tree, index_b)
                if active_is_start:
                    raw_path = active_path + list(reversed(other_path))[1:]
                else:
                    raw_path = other_path + list(reversed(active_path))[1:]
                greedy_path = smooth_rrt_path(raw_path, obstacle_polygons, clearance_m)
                path, accepted_shortcuts = shortcut_rrt_path(greedy_path, obstacle_polygons, clearance_m, rng, shortcut_attempts)
                return path, {
                    "status": "rrt_connect",
                    "iterations": iteration,
                    "raw_waypoints": len(raw_path),
                    "greedy_waypoints": len(greedy_path),
                    "shortcut_attempts": shortcut_attempts,
                    "shortcuts_accepted": accepted_shortcuts,
                    "waypoints": len(path),
                }
    return [start, goal], {
        "status": "rrt_failed_fallback_direct",
        "iterations": max_iterations,
        "raw_waypoints": 2,
        "greedy_waypoints": 2,
        "shortcut_attempts": 0,
        "shortcuts_accepted": 0,
        "waypoints": 2,
    }


def path_length(points: list[np.ndarray] | np.ndarray) -> float:
    path = np.asarray(points, dtype=float)
    if len(path) < 2:
        return 0.0
    return float(np.linalg.norm(path[1:] - path[:-1], axis=1).sum())


def obstacle_polygons_from_contexts(contexts: list[dict[str, object]], side_center_xy: np.ndarray) -> list[np.ndarray]:
    local_hex = regular_hex_vertices(side_center_xy)
    polygons = [rotate_xy(local_hex, 0.0)]
    for context in contexts:
        center = np.asarray(context["final_xy"], dtype=float)
        yaw = float(context["yaw_rad"])
        polygons.append(center + rotate_xy(local_hex, yaw))
    return polygons


def planning_bounds(start: np.ndarray, goal: np.ndarray, obstacle_polygons: list[np.ndarray], margin_m: float = 0.65) -> tuple[float, float, float, float]:
    points = [np.asarray(start, dtype=float), np.asarray(goal, dtype=float)]
    for polygon in obstacle_polygons:
        points.extend([point for point in polygon])
    cloud = np.vstack(points)
    return (
        float(cloud[:, 0].min() - margin_m),
        float(cloud[:, 0].max() + margin_m),
        float(cloud[:, 1].min() - margin_m),
        float(cloud[:, 1].max() + margin_m),
    )


def pickup_lane_pose(base_final_xy: np.ndarray, index: int, platform_z: float) -> np.ndarray:
    lane_origin = base_final_xy + np.array([1.58, -0.30], dtype=float)
    lane_step = np.array([0.0, 0.92], dtype=float)
    xy = lane_origin + lane_step * index
    return np.array([float(xy[0]), float(xy[1]), platform_z + 0.218], dtype=float)


def transported_frame_pose(context: dict[str, object], local_t: float, step_duration: float, platform_z: float) -> np.ndarray:
    u = min(1.0, max(0.0, local_t / step_duration))
    final_xy = np.asarray(context["final_xy"], dtype=float)
    final = demo.assembly_final_pos(final_xy, platform_z)
    pickup = np.asarray(context["pickup_pose"], dtype=float).copy()
    pickup += np.asarray(context["true_offset"], dtype=float)
    target_edge_center = np.asarray(context["target_edge_xy"], dtype=float).mean(axis=0)
    approach_xy = final_xy - target_edge_center
    approach_xy /= max(1e-6, float(np.linalg.norm(approach_xy)))
    pickup_robot_xy = np.asarray(context["pickup_robot_xy"], dtype=float)
    install_robot_xy_arr = np.asarray(context["install_robot_xy"], dtype=float)
    pickup_relative_xy = pickup[:2] - pickup_robot_xy
    install_relative_xy = final_xy - install_robot_xy_arr
    vertical_hover = final + np.array([approach_xy[0] * 0.020, approach_xy[1] * 0.020, 0.190], dtype=float)

    if u < demo.GRASP_CLOSE_END:
        return pickup
    if u < TRANSFER_END_U:
        progress = transfer_progress(u)
        robot_xy = interpolate_polyline_xy(np.asarray(context["robot_path_xy"], dtype=float), progress)
        relative_xy = demo.lerp(pickup_relative_xy, install_relative_xy, progress)
        z_lift = pickup[2] + 0.245
        z_preinsert = final[2] + 0.300
        z = float(demo.lerp(np.array([z_lift]), np.array([z_preinsert]), progress)[0])
        return np.array([float(robot_xy[0] + relative_xy[0]), float(robot_xy[1] + relative_xy[1]), z], dtype=float)
    if u < demo.INSTALL_END:
        preinsert = final + np.array([0.0, 0.0, 0.300], dtype=float)
        return demo.lerp(preinsert, vertical_hover, demo.smoothstep((u - TRANSFER_END_U) / (demo.INSTALL_END - TRANSFER_END_U)))
    if u < demo.RELEASE_END:
        return demo.lerp(vertical_hover, final, demo.smoothstep((u - demo.INSTALL_END) / (demo.RELEASE_END - demo.INSTALL_END)))
    return final


def main() -> None:
    parser = argparse.ArgumentParser(description="Run one continuous multi-hex-frame closed-loop assembly inference demo.")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--base", action="store_true", help="Use the fixed baseline pickup offset for every child frame.")
    parser.add_argument("--vision-seed", type=int, help="Seed for per-frame random offsets and synthetic camera noise.")
    parser.add_argument("--random-offset-range", type=float, default=0.16)
    parser.add_argument("--random-offset-z-range", type=float, default=0.080)
    parser.add_argument("--duration", type=float, default=36.0, help="Total continuous animation duration for all ordered inserts. Default is slow enough for suspended transfer visualization.")
    parser.add_argument(
        "--assembly-topology",
        choices=["single_mother", "chain"],
        default="single_mother",
        help="single_mother: three child frames dock to one mother frame; chain: frame1->mother, frame2->frame1, frame3->frame2.",
    )
    parser.add_argument("--control-mode", choices=["open_loop", "perception_rl"], default="perception_rl")
    parser.add_argument("--policy-type", choices=["linear", "ppo"], default="linear")
    parser.add_argument("--policy-path", type=Path, default=DEFAULT_POLICY_PATH)
    parser.add_argument("--rl-episodes", type=int, default=256)
    parser.add_argument("--pbvs-steps", type=int, default=5)
    parser.add_argument("--grasp-mode", choices=["dual", "single_auto"], default="single_auto")
    parser.add_argument("--rrt-connect", action="store_true", help="Enable 2D RRT-Connect planning for the suspended-base XY transfer.")
    parser.add_argument("--shortcut", action="store_true", help="Enable random shortcut post-processing after RRT-Connect. Implies --rrt-connect.")
    parser.add_argument("--steps", nargs="+", choices=SEQUENCE_STEPS, default=list(SEQUENCE_STEPS))
    parser.add_argument(
        "--camera",
        choices=["assembly_overview", "insert_closeup", "frame_sequence_view", "handeye_camera", "arm2_wrist_camera", "arm4_wrist_camera"],
        default="frame_sequence_view",
    )
    parser.add_argument("--record-video", action="store_true")
    parser.add_argument("--record", type=Path, help="Optional explicit MP4/GIF output path.")
    parser.add_argument("--no-viewer", action="store_true")
    parser.add_argument("--fixed-camera", action="store_true", default=True)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--mujoco-gl", choices=["egl", "osmesa", "glfw"], default="egl")
    args = parser.parse_args()

    if demo.mujoco is None:
        raise RuntimeError("The Python package 'mujoco' is required for the continuous multi-frame demo.")
    if args.shortcut:
        args.rrt_connect = True
    if args.vision_seed is None:
        args.vision_seed = int(time.time_ns() % (2**31 - 1))

    run_mode = "base" if args.base else "random"
    run_id = f"{time.strftime('%Y%m%d_%H%M%S')}_{run_mode}_{args.assembly_topology}_continuous_multi_frame_seed{args.vision_seed}"
    run_dir = args.output_dir.resolve() / "runs" / run_id
    latest_dir = args.output_dir.resolve() / "latest"
    run_dir.mkdir(parents=True, exist_ok=True)
    if args.record is None and args.record_video:
        args.record = run_dir / "multi_frame_continuous_demo.mp4"

    if args.record_video or args.record is not None:
        os.environ.setdefault("MUJOCO_GL", args.mujoco_gl)
        os.environ.setdefault("PYOPENGL_PLATFORM", args.mujoco_gl)

    scene_path = run_dir / "multi_frame_assembly_scene.xml"
    demo.build_scene_xml(scene_path, demo.FRAME_SCALE, "frame", args.steps[0])
    model = demo.mujoco.MjModel.from_xml_path(str(scene_path))
    data = demo.mujoco.MjData(model)
    meta = load_scene_metadata(model)
    platform_z = float(meta["platform_z"])
    platform_edge_xy = np.asarray(meta["platform_edge_xy"], dtype=float)
    plug_edge_xy = np.asarray(meta["plug_edge_xy"], dtype=float)
    base_final_xy = np.asarray(meta["final_xy"], dtype=float)

    rng = random.Random(args.vision_seed)
    np_rng = np.random.default_rng(args.vision_seed)
    steps = [demo.frame_assembly_step(key) for key in args.steps]
    step_duration = args.duration / len(steps)
    frames = max(2, int(args.duration * demo.FPS))
    platform_side_center_xy = platform_edge_xy.mean(axis=0)

    carried_body = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_BODY, "carried_frame")
    upper_grasp_site = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, "carried_frame_grasp_upper")
    lower_grasp_site = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, "carried_frame_grasp_lower")
    grasp_center_site = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, "carried_frame_grasp_center")
    arm_grip_sites = {arm: demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, f"{arm}_grip_site") for arm in demo.PRIMARY_ARMS}
    joint_names = demo.exported_joint_names()

    original_rgba = model.geom_rgba.copy()
    target_geoms = {step.key: geom_ids_by_prefix(model, f"{step.key}_target_") for step in steps}
    target_bodies = {step.key: body_id_or_none(model, f"{step.key}_target_frame_pose") for step in steps}
    queue_bodies = {step.key: body_id_or_none(model, f"queued_{step.key}") for step in steps}
    interface_geoms = {
        step.key: [
            *geom_ids_by_prefix(model, f"{step.key}_target_bar"),
            *geom_ids_by_prefix(model, f"{step.key}_socket_"),
            *geom_ids_by_prefix(model, f"{step.key}_order_bead_"),
        ]
        for step in steps
    }
    queue_geoms = {step.key: geom_ids_by_prefix(model, f"queued_{step.key}") for step in steps}
    carried_visual_geoms = geom_ids_by_prefix(model, "carried_v_")
    manipulator_geoms = manipulation_geom_ids(model)
    static_frame_geoms = static_frame_geom_ids(model)

    contexts: list[dict[str, object]] = []
    for index, step in enumerate(steps, start=1):
        if args.base:
            offset = np.array(BASE_OFFSET, dtype=float)
        else:
            offset = np.array(
                [
                    rng.uniform(-args.random_offset_range, args.random_offset_range),
                    rng.uniform(-args.random_offset_range, args.random_offset_range),
                    rng.uniform(-args.random_offset_z_range, args.random_offset_z_range),
                ],
                dtype=float,
            )
        if args.assembly_topology == "single_mother":
            port_yaw_rad = math.radians(SINGLE_MOTHER_INTERFACE_YAWS_DEG.get(step.key, 0.0))
            child_yaw_rad = port_yaw_rad
            final_xy, target_edge_xy, rotated_plug_edge_xy = docking_pose_from_port(
                np.zeros(2, dtype=float),
                port_yaw_rad,
                platform_edge_xy,
                plug_edge_xy,
            )
            robot_offset_xy = rotate_xy(np.asarray(step.robot_offset_xy, dtype=float), port_yaw_rad)
            robot_yaw_deg = step.robot_yaw_deg + math.degrees(port_yaw_rad)
            robot_alpha = 1.0
            parent_frame = "platform_frame"
            relation = "child_to_single_mother_hex_port"
            interface_offset_xy = final_xy - base_final_xy
            arm_bias_xy = interface_offset_xy
        else:
            if index == 1:
                parent_center_xy = np.zeros(2, dtype=float)
                parent_yaw_rad = 0.0
                parent_frame = "platform_frame"
                relation = "child_to_mother_original_hex_port"
            else:
                parent_context = contexts[index - 2]
                parent_center_xy = np.asarray(parent_context["final_xy"], dtype=float)
                parent_yaw_rad = float(parent_context["yaw_rad"])
                parent_frame = steps[index - 2].key
                relation = "child_to_previous_child_hex_port"
            port_yaw_rad = parent_yaw_rad + math.radians(CHAIN_INTERFACE_YAW_STEP_DEG)
            child_yaw_rad = port_yaw_rad
            final_xy, target_edge_xy, rotated_plug_edge_xy = docking_pose_from_port(
                parent_center_xy,
                port_yaw_rad,
                platform_edge_xy,
                plug_edge_xy,
            )
            robot_offset_xy = rotate_xy(np.array([0.0, 0.050], dtype=float), port_yaw_rad)
            robot_yaw_deg = step.robot_yaw_deg + math.degrees(port_yaw_rad)
            robot_alpha = 1.0
            interface_offset_xy = final_xy - base_final_xy
            arm_bias_xy = final_xy - base_final_xy
        pickup_pose = pickup_lane_pose(base_final_xy, index - 1, platform_z)
        install_xy = dock_station_robot_xy(target_edge_xy, final_xy)
        pickup_robot_xy = pickup_pose[:2] + offset[:2] + np.array([0.0, -0.105], dtype=float)
        obstacle_polygons = obstacle_polygons_from_contexts(contexts, platform_side_center_xy)
        if args.rrt_connect:
            robot_path, planning_report = rrt_connect_path(
                pickup_robot_xy,
                install_xy,
                obstacle_polygons,
                planning_bounds(pickup_robot_xy, install_xy, obstacle_polygons),
                random.Random(args.vision_seed + index * 7919),
                shortcut_attempts=120 if args.shortcut else 0,
            )
        else:
            robot_path = [pickup_robot_xy, install_xy]
            planning_report = {
                "status": "direct_unplanned",
                "iterations": 0,
                "raw_waypoints": 2,
                "greedy_waypoints": 2,
                "shortcut_attempts": 0,
                "shortcuts_accepted": 0,
                "waypoints": 2,
            }
        planning_report["path_length_m"] = path_length(robot_path)
        planning_report["straight_length_m"] = float(np.linalg.norm(install_xy - pickup_robot_xy))
        if "fallback" in str(planning_report["status"]):
            print(
                "WARNING: RRT-Connect path planning fallback: "
                f"step={step.key}, status={planning_report['status']}"
            )
        if args.control_mode == "perception_rl":
            perception = demo.estimate_pickup_bias_from_fiducial(
                pickup_pose,
                offset,
                demo.make_calibration_bundle(),
                np_rng,
                episodes=args.rl_episodes,
                pbvs_steps=args.pbvs_steps,
                policy_type=args.policy_type,
                policy_path=args.policy_path,
                ppo_epochs=0,
                continue_policy=True,
            )
            estimated_offset = perception.corrected_pickup_offset_xyz
        else:
            perception = None
            estimated_offset = np.zeros(3, dtype=float)
        contexts.append(
            {
                "index": index - 1,
                "step": step,
                "final_xy": final_xy,
                "yaw_rad": child_yaw_rad,
                "child_yaw_deg": math.degrees(child_yaw_rad),
                "target_port_yaw_deg": math.degrees(port_yaw_rad),
                "interface_offset_xy": interface_offset_xy,
                "target_edge_xy": target_edge_xy,
                "rotated_plug_edge_xy": rotated_plug_edge_xy,
                "platform_side_center_xy": platform_side_center_xy,
                "pickup_pose": pickup_pose,
                "pickup_robot_xy": pickup_robot_xy,
                "install_robot_xy": install_xy,
                "robot_path_xy": np.asarray(robot_path, dtype=float),
                "path_planning": planning_report,
                "true_offset": offset,
                "perception": perception,
                "estimated_offset": estimated_offset,
                "selected_arm": "",
                "reachability": {},
                "parent_frame": parent_frame,
                "dock_relation": relation,
                "robot_offset_xy": robot_offset_xy,
                "robot_yaw_deg": robot_yaw_deg,
                "robot_alpha": robot_alpha,
                "arm_bias_xy": arm_bias_xy,
            }
        )

    for context in contexts:
        set_interface_marker_pose(model, context["step"].key, np.asarray(context["target_edge_xy"], dtype=float))
        body_id = target_bodies[context["step"].key]
        if body_id is not None:
            final_xy = np.asarray(context["final_xy"], dtype=float)
            model.body_pos[body_id, 0] = float(final_xy[0])
            model.body_pos[body_id, 1] = float(final_xy[1])
            model.body_quat[body_id, :] = yaw_rx90_quat(float(context["yaw_rad"]))
            demo.mujoco.mj_forward(model, data)
        queue_body = queue_bodies[context["step"].key]
        if queue_body is not None:
            pickup_pose = np.asarray(context["pickup_pose"], dtype=float)
            model.body_pos[queue_body, 0] = float(pickup_pose[0])
            model.body_pos[queue_body, 1] = float(pickup_pose[1])
            model.body_quat[queue_body, :] = yaw_rx90_quat(float(context["yaw_rad"]))
            demo.mujoco.mj_forward(model, data)

    footprint_reports = footprint_clearance_report(
        [np.asarray(context["final_xy"], dtype=float) for context in contexts],
        [float(context["yaw_rad"]) for context in contexts],
        platform_side_center_xy,
    )
    for report in footprint_reports:
        if not report["hex_clearance_ok"]:
            print(
                "WARNING: installed frame footprint may overlap: "
                f"pair={report['pair']}, signed_hex_gap={report['signed_hex_gap_m']:.4f} m"
            )

    def active_estimated_offset(context: dict[str, object], u: float) -> np.ndarray:
        perception = context["perception"]
        if perception is not None:
            return demo.lerp(perception.rl_xyz_correction, perception.pbvs_xyz_correction, demo.pbvs_blend(u))
        return np.asarray(context["estimated_offset"], dtype=float)

    def target_points(context: dict[str, object], local_t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        u = local_t / step_duration
        set_mobile_robot_base(model, data, context, u, step_duration, platform_z)
        carried_pos = transported_frame_pose(context, local_t, step_duration, platform_z)
        set_free_pose_yaw(model, data, "carried_frame_free", carried_pos, float(context["yaw_rad"]))
        demo.mujoco.mj_forward(model, data)
        perception_delta = (active_estimated_offset(context, u) - np.asarray(context["true_offset"], dtype=float)) * demo.pickup_bias_scale(u)
        upper_target = data.site_xpos[upper_grasp_site].copy() + perception_delta
        lower_target = data.site_xpos[lower_grasp_site].copy() + perception_delta
        center_target = data.site_xpos[grasp_center_site].copy() + perception_delta
        return lower_target, upper_target, center_target

    for context in contexts:
        step = context["step"]
        set_mobile_robot_base(model, data, context, demo.GRASP_TOUCH_END + 0.015, step_duration, platform_z)
        demo.seed_robot_pose(model, data)
        lower_target, upper_target, center_target = target_points(context, step_duration * (demo.GRASP_TOUCH_END + 0.015))
        if args.grasp_mode == "single_auto":
            context["selected_arm"] = demo.choose_single_arm(model, data, lower_target, upper_target, np.asarray(context["arm_bias_xy"], dtype=float))
            if args.assembly_topology == "single_mother":
                context["selected_arm"] = "arm4" if float(context["target_port_yaw_deg"]) >= 0.0 else "arm2"
        else:
            context["selected_arm"] = ""
        samples = []
        max_error = 0.0
        status = STATUS_OK
        for sample_t in (
            step_duration * (demo.GRASP_TOUCH_END + 0.015),
            step_duration * demo.GRASP_CLOSE_END,
            step_duration * 0.70,
        ):
            lower_target, upper_target, center_target = target_points(context, sample_t)
            result = demo.evaluate_grasp_ik_reachability(
                model,
                data,
                lower_target,
                upper_target,
                center_target,
                sample_t,
                step_duration,
                "insert",
                args.grasp_mode,
                str(context["selected_arm"]) or None,
            )
            result["time_s"] = float(sample_t)
            samples.append(result)
            max_error = max(max_error, float(result["max_ik_error_m"]))
            if result["status"] != STATUS_OK:
                status = "out_of_workspace_arm_not_in_position"
        context["reachability"] = {
            "status": status,
            "grasp_mode": args.grasp_mode,
            "selected_single_arm": context["selected_arm"],
            "max_ik_error_m": max_error,
            "limit_m": demo.IK_REACHABILITY_ERROR_LIMIT,
            "samples": samples,
        }
        if status != STATUS_OK:
            print(
                "WARNING: 未进入机械臂工作空间，机械臂未到位: "
                f"step={step.key}, ik_max_error={max_error:.4f} m"
            )

    def set_visual_state(active_index: int, local_u: float) -> None:
        for index, context in enumerate(contexts):
            step = context["step"]
            if index < active_index:
                target_alpha = 0.92
                interface_alpha = 1.0
                queue_alpha = 0.0
            elif index == active_index:
                target_alpha = 0.0
                interface_alpha = 1.0
                queue_alpha = 0.0
            else:
                target_alpha = 0.0
                interface_alpha = 0.62
                queue_alpha = 0.72
            if args.assembly_topology == "chain":
                interface_alpha = 0.0
            set_group_alpha(model, target_geoms[step.key], target_alpha, original_rgba)
            set_group_alpha(model, interface_geoms[step.key], interface_alpha, original_rgba)
            set_group_alpha(model, queue_geoms[step.key], queue_alpha, original_rgba)
        set_carried_color(model, carried_visual_geoms, contexts[active_index]["step"].rgba)

    last_step_index: int | None = None

    def update_frame(frame: int) -> None:
        nonlocal last_step_index
        global_t = args.duration * frame / (frames - 1)
        step_index, local_t, local_u = frame_for_time(global_t, args.duration, len(contexts))
        context = contexts[step_index]
        step = context["step"]
        if last_step_index != step_index:
            set_mobile_robot_base(model, data, context, local_u, step_duration, platform_z)
            demo.seed_robot_pose(model, data)
            last_step_index = step_index
        else:
            set_mobile_robot_base(model, data, context, local_u, step_duration, platform_z)
        set_visual_state(step_index, local_u)
        carried_pos = transported_frame_pose(context, local_t, step_duration, platform_z)
        set_free_pose_yaw(model, data, "carried_frame_free", carried_pos, float(context["yaw_rad"]))
        demo.mujoco.mj_forward(model, data)
        perception_delta = (active_estimated_offset(context, local_u) - np.asarray(context["true_offset"], dtype=float)) * demo.pickup_bias_scale(local_u)
        upper_target = data.site_xpos[upper_grasp_site].copy() + perception_delta
        lower_target = data.site_xpos[lower_grasp_site].copy() + perception_delta
        center_target = data.site_xpos[grasp_center_site].copy() + perception_delta
        if args.grasp_mode == "single_auto":
            selected_arm = str(context["selected_arm"])
            active_target = upper_target if selected_arm == "arm2" else lower_target
            demo.apply_single_arm_pose(model, data, selected_arm, active_target, center_target, local_t, step_duration, "insert")
            park_idle_primary_arm(model, data, selected_arm)
        else:
            demo.apply_robot_pose(model, data, lower_target, upper_target, center_target, local_t, step_duration, "insert")
        data.time = global_t
        demo.mujoco.mj_forward(model, data)

    def data_row(frame: int) -> dict[str, object]:
        global_t = args.duration * frame / (frames - 1)
        step_index, local_t, local_u = frame_for_time(global_t, args.duration, len(contexts))
        context = contexts[step_index]
        step = context["step"]
        carried_pos = data.xpos[carried_body].copy()
        endpoint_errors = np.linalg.norm(
            np.asarray(context["target_edge_xy"], dtype=float)
            - (carried_pos[:2] + np.asarray(context["rotated_plug_edge_xy"], dtype=float)),
            axis=1,
        )
        static_clearance, static_clearance_pair = min_approx_geom_clearance(model, data, manipulator_geoms, static_frame_geoms)
        active_offset = active_estimated_offset(context, local_u)
        robot_xy = mobile_robot_xy(context, local_u, step_duration, platform_z)
        if local_u < demo.GRASP_CLOSE_END:
            transport_phase = "pickup_at_supply"
        elif local_u < 0.70:
            transport_phase = "suspended_transfer"
        elif local_u < demo.RELEASE_END:
            transport_phase = "dock_at_interface"
        else:
            transport_phase = "installed"
        row: dict[str, object] = {
            "frame": frame,
            "time_s": round(global_t, 6),
            "step_time_s": round(local_t, 6),
            "phase": demo.phase_name(local_u, "insert"),
            "transport_phase": transport_phase,
            "assembly_step": step.key,
            "assembly_order": step.order,
            "part_kind": "frame",
            "carried_x_m": float(carried_pos[0]),
            "carried_y_m": float(carried_pos[1]),
            "carried_z_m": float(carried_pos[2]),
            "target_interface_center_x_m": float(np.asarray(context["target_edge_xy"], dtype=float).mean(axis=0)[0]),
            "target_interface_center_y_m": float(np.asarray(context["target_edge_xy"], dtype=float).mean(axis=0)[1]),
            "pickup_x_m": float(np.asarray(context["pickup_pose"], dtype=float)[0]),
            "pickup_y_m": float(np.asarray(context["pickup_pose"], dtype=float)[1]),
            "robot_base_x_m": float(robot_xy[0]),
            "robot_base_y_m": float(robot_xy[1]),
            "dock_parent_frame": context["parent_frame"],
            "dock_relation": context["dock_relation"],
            "target_port_yaw_deg": float(context["target_port_yaw_deg"]),
            "child_yaw_deg": float(context["child_yaw_deg"]),
            "path_planning_status": context["path_planning"]["status"],
            "path_planning_waypoints": context["path_planning"]["waypoints"],
            "path_shortcuts_accepted": context["path_planning"]["shortcuts_accepted"],
            "manipulator_static_frame_clearance_m": float(static_clearance),
            "manipulator_static_frame_clearance_pair": static_clearance_pair,
            "endpoint_a_xy_error_m": float(endpoint_errors[0]),
            "endpoint_b_xy_error_m": float(endpoint_errors[1]),
            "distance_to_install_pose_m": float(np.linalg.norm(carried_pos - demo.assembly_final_pos(np.asarray(context["final_xy"], dtype=float), platform_z))),
            "control_mode": args.control_mode,
            "grasp_mode": args.grasp_mode,
            "selected_single_arm": context["selected_arm"],
            "true_pickup_offset_x_m": float(np.asarray(context["true_offset"], dtype=float)[0]),
            "true_pickup_offset_y_m": float(np.asarray(context["true_offset"], dtype=float)[1]),
            "true_pickup_offset_z_m": float(np.asarray(context["true_offset"], dtype=float)[2]),
            "active_estimated_pickup_offset_x_m": float(active_offset[0]),
            "active_estimated_pickup_offset_y_m": float(active_offset[1]),
            "active_estimated_pickup_offset_z_m": float(active_offset[2]),
            "active_bias_scale": float(demo.pickup_bias_scale(local_u)),
            "pbvs_blend": float(demo.pbvs_blend(local_u)),
            "arm2_to_upper_rod_m": float(np.linalg.norm(data.site_xpos[arm_grip_sites["arm2"]] - data.site_xpos[upper_grasp_site])),
            "arm4_to_lower_rod_m": float(np.linalg.norm(data.site_xpos[arm_grip_sites["arm4"]] - data.site_xpos[lower_grasp_site])),
        }
        if args.grasp_mode == "single_auto":
            if context["selected_arm"] == "arm2":
                row["active_grip_error_m"] = row["arm2_to_upper_rod_m"]
            elif context["selected_arm"] == "arm4":
                row["active_grip_error_m"] = row["arm4_to_lower_rod_m"]
            else:
                row["active_grip_error_m"] = ""
        else:
            row["active_grip_error_m"] = (float(row["arm2_to_upper_rod_m"]) + float(row["arm4_to_lower_rod_m"])) * 0.5
        perception = context["perception"]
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
            row[f"q_{joint_name}"] = float(data.qpos[demo.joint_qpos_addr(model, joint_name)])
        return row

    rows: list[dict[str, object]] = []
    cached_states: list[tuple[int, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = []
    for frame in range(frames):
        update_frame(frame)
        rows.append(data_row(frame))
        robot_body = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_BODY, "robot_on_platform")
        cached_states.append(
            (
                frame,
                data.qpos.copy(),
                data.qvel.copy(),
                data.ctrl.copy(),
                model.body_pos[robot_body].copy(),
                model.body_quat[robot_body].copy(),
            )
        )

    metric_rows: list[dict[str, object]] = []
    for context in contexts:
        step = context["step"]
        step_rows = [row for row in rows if row["assembly_step"] == step.key]
        contact_rows = [row for row in step_rows if row["phase"] in CONTACT_PHASES]
        contact_errors = [float(row["active_grip_error_m"] or 0.0) for row in contact_rows]
        static_clearances = [float(row["manipulator_static_frame_clearance_m"]) for row in step_rows]
        final = step_rows[-1]
        residual = ""
        perception = context["perception"]
        if perception is not None:
            residual = float(np.linalg.norm(perception.residual_after_correction_xyz))
        metric_rows.append(
            {
                "assembly_order": step.order,
                "assembly_step": step.key,
                "assembly_label": step.label,
                "control_mode": args.control_mode,
                "policy_type": args.policy_type if perception is not None else "",
                "grasp_mode": args.grasp_mode,
                "selected_single_arm": context["selected_arm"],
                "target_port_yaw_deg": float(context["target_port_yaw_deg"]),
                "child_yaw_deg": float(context["child_yaw_deg"]),
                "path_planning_status": context["path_planning"]["status"],
                "path_planning_waypoints": context["path_planning"]["waypoints"],
                "path_raw_waypoints": context["path_planning"]["raw_waypoints"],
                "path_greedy_waypoints": context["path_planning"]["greedy_waypoints"],
                "path_shortcut_attempts": context["path_planning"]["shortcut_attempts"],
                "path_shortcuts_accepted": context["path_planning"]["shortcuts_accepted"],
                "path_length_m": context["path_planning"]["path_length_m"],
                "straight_length_m": context["path_planning"]["straight_length_m"],
                "min_manipulator_static_frame_clearance_m": min(static_clearances) if static_clearances else 999.0,
                "true_pickup_offset_x_m": final["true_pickup_offset_x_m"],
                "true_pickup_offset_y_m": final["true_pickup_offset_y_m"],
                "true_pickup_offset_z_m": final["true_pickup_offset_z_m"],
                "contact_mean_grip_error_m": mean(contact_errors),
                "contact_min_grip_error_m": min(contact_errors) if contact_errors else 0.0,
                "final_endpoint_mean_error_m": (float(final["endpoint_a_xy_error_m"]) + float(final["endpoint_b_xy_error_m"])) * 0.5,
                "rl_pbvs_residual_m": residual,
                "ik_status": context["reachability"].get("status", STATUS_OK),
                "ik_max_error_m": context["reachability"].get("max_ik_error_m", 0.0),
            }
        )

    trajectory_path = run_dir / "multi_frame_trajectory.csv"
    metrics_path = run_dir / "multi_frame_metrics.csv"
    summary_path = run_dir / "multi_frame_summary.json"
    chart_path = write_chart(metric_rows, run_dir)
    report_path_md = run_dir / "multi_frame_report.md"
    write_csv(rows, trajectory_path)
    write_csv(metric_rows, metrics_path)
    summary = {
        "run_id": run_id,
        "run_directory": str(run_dir),
        "run_mode": run_mode,
        "continuous": True,
        "mother_frame": "single fixed platform_frame",
        "assembly_topology": args.assembly_topology,
        "steps": [step.key for step in steps],
        "duration_s": args.duration,
        "step_duration_s": step_duration,
        "fps": demo.FPS,
        "frames": frames,
        "scene": str(scene_path),
        "camera": args.camera,
        "control_mode": args.control_mode,
        "policy_type": args.policy_type,
        "policy_path": str(args.policy_path),
        "grasp_mode": args.grasp_mode,
        "rrt_connect": bool(args.rrt_connect),
        "shortcut": bool(args.shortcut),
        "vision_seed": args.vision_seed,
        "footprint_clearance": footprint_reports,
        "metrics": metric_rows,
        "step_contexts": [
            {
                "assembly_step": context["step"].key,
                "assembly_order": context["step"].order,
                "target_offset_xy_m": [float(x) for x in np.asarray(context["interface_offset_xy"], dtype=float)],
                "final_xy_m": [float(x) for x in np.asarray(context["final_xy"], dtype=float)],
                "target_port_yaw_deg": float(context["target_port_yaw_deg"]),
                "child_yaw_deg": float(context["child_yaw_deg"]),
                "target_edge_xy_m": [[float(v) for v in point] for point in np.asarray(context["target_edge_xy"], dtype=float)],
                "rotated_plug_edge_xy_m": [
                    [float(v) for v in point] for point in np.asarray(context["rotated_plug_edge_xy"], dtype=float)
                ],
                "pickup_pose_m": [float(x) for x in np.asarray(context["pickup_pose"], dtype=float)],
                "pickup_robot_xy_m": [float(x) for x in np.asarray(context["pickup_robot_xy"], dtype=float)],
                "install_robot_xy_m": [float(x) for x in np.asarray(context["install_robot_xy"], dtype=float)],
                "robot_path_xy_m": [[float(v) for v in point] for point in np.asarray(context["robot_path_xy"], dtype=float)],
                "path_planning": context["path_planning"],
                "dock_parent_frame": context["parent_frame"],
                "dock_relation": context["dock_relation"],
                "true_pickup_offset_xyz_m": [float(x) for x in np.asarray(context["true_offset"], dtype=float)],
                "selected_single_arm": context["selected_arm"],
                "ik_reachability": context["reachability"],
                "perception": None
                if context["perception"] is None
                else {
                    "policy_type": context["perception"].policy_type,
                    "policy_path": context["perception"].policy_path,
                    "raw_xyz_error_m": [float(x) for x in context["perception"].raw_xyz_error],
                    "rl_xyz_correction_m": [float(x) for x in context["perception"].rl_xyz_correction],
                    "pbvs_xyz_correction_m": [float(x) for x in context["perception"].pbvs_xyz_correction],
                    "residual_after_correction_xyz_m": [float(x) for x in context["perception"].residual_after_correction_xyz],
                    "pbvs_steps": context["perception"].pbvs_steps,
                },
            }
            for context in contexts
        ],
    }
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    write_report(metric_rows, report_path_md, chart_path, trajectory_path, summary_path, args)
    (run_dir / "run_config.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    refresh_latest(run_dir, latest_dir)

    print(f"Wrote continuous multi-frame assembly run: {run_dir}")
    print(f"Wrote trajectory CSV: {trajectory_path}")
    print(f"Wrote metrics CSV: {metrics_path}")
    print(f"Wrote report: {report_path_md}")
    print(f"Wrote chart: {chart_path}")
    print(f"Updated latest pointer: {latest_dir}")

    def restore_cached_frame(frame: int) -> None:
        cached_frame, qpos, qvel, ctrl, body_pos, body_quat = cached_states[frame]
        step_index, _local_t, local_u = frame_for_time(args.duration * cached_frame / (frames - 1), args.duration, len(contexts))
        set_visual_state(step_index, local_u)
        robot_body = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_BODY, "robot_on_platform")
        model.body_pos[robot_body, :] = body_pos
        model.body_quat[robot_body, :] = body_quat
        data.qpos[:] = qpos
        data.qvel[:] = qvel
        data.ctrl[:] = ctrl
        data.time = args.duration * cached_frame / (frames - 1)
        demo.mujoco.mj_forward(model, data)

    capture, close_recorder = demo.make_video_recorder(model, args)
    captured_frames = 0

    def play_once(viewer=None) -> None:
        nonlocal captured_frames
        start = time.perf_counter()
        for frame in range(frames):
            if viewer is not None and not viewer.is_running():
                break
            restore_cached_frame(frame)
            if capture is not None:
                capture(data)
                captured_frames += 1
            if viewer is not None:
                viewer.sync()
                remaining = (frame + 1) / demo.FPS - (time.perf_counter() - start)
                if remaining > 0:
                    time.sleep(remaining)

    show_viewer = not args.no_viewer and args.record is None
    try:
        if show_viewer:
            from mujoco import viewer as mujoco_viewer

            with mujoco_viewer.launch_passive(model, data) as viewer:
                demo.configure_viewer(viewer, model, args, np.array([0.0, 0.62]))
                play_once(viewer)
        elif args.record is not None:
            play_once()
    finally:
        close_recorder()

    if args.record is not None:
        validate_mp4(args.record)
        print(f"Wrote {args.record} ({captured_frames}/{frames} frames)")


if __name__ == "__main__":
    main()
