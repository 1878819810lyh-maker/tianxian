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
STEWART_LIFT_END_U = 0.44
BASE_REPOSITION_END_U = 0.18
REPOSITION_RAISE_END = 0.18
REPOSITION_FOLD_END = 0.40
REPOSITION_LOWER_START = 0.72
REPOSITION_SAFE_LIFT_M = 0.55
STEWART_PLACE_END_U = 0.86
STEWART_RELEASE_START_U = 0.94
STEWART_CLEAR_END_U = 0.965
STEWART_RELEASE_END_U = 0.985
CONTACT_PHASES = {"contact_rod", "close_grippers"}
STATUS_OK = "ok"
STATUS_LABELS = {
    STATUS_OK: "ok",
    "out_of_workspace_arm_not_in_position": "未进入机械臂工作空间，机械臂未到位",
}

PARKED_PRIMARY_ARM_Q = {
    "arm2": (-0.011658, -0.959133, -0.090340, -1.861740, 2.463109, 0.0),
    "arm4": (-0.034629, -0.975220, -0.120802, -1.854825, 2.461999, 0.0),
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
        colors = ["#4e86c6" if row.get("part_kind") == "frame" else "#d89b2b" for row in rows]
        fig, ax = plt.subplots(figsize=(8.8, 4.8), dpi=160)
        bars = ax.bar(labels, values, color=colors[: len(labels)])
        ax.set_title("Continuous Frame / Stewart Assembly")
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
        width, height = max(860, 90 + 150 * len(rows)), 430
        values = [float(row["contact_mean_grip_error_m"]) for row in rows]
        max_value = max(values) * 1.25 if values else 1.0
        parts = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
            '<rect width="100%" height="100%" fill="#fff"/>',
            '<text x="36" y="42" font-family="Arial" font-size="22" font-weight="700">Continuous Frame / Stewart Assembly</text>',
            '<text x="36" y="66" font-family="Arial" font-size="14" fill="#555">Contact mean active-gripper error by ordered part</text>',
        ]
        for index, row in enumerate(rows):
            value = float(row["contact_mean_grip_error_m"])
            x = 52 + index * 150
            bar_h = int(250 * value / max_value)
            y = 360 - bar_h
            color = "#4e86c6" if row.get("part_kind") == "frame" else "#d89b2b"
            parts.append(f'<rect x="{x}" y="{y}" width="96" height="{bar_h}" fill="{color}"/>')
            parts.append(f'<text x="{x + 48}" y="388" text-anchor="middle" font-family="Arial" font-size="11">{row["assembly_step"]}</text>')
            parts.append(f'<text x="{x + 48}" y="{y - 8}" text-anchor="middle" font-family="Arial" font-size="12">{value:.4f} m</text>')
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
        f"- RRT-Connect transfer planning: `{'on (automatic for Stewart)' if args.include_stewart and not args.rrt_connect else ('on' if args.rrt_connect else 'off')}`",
        f"- shortcut post-processing: `{'on' if args.shortcut else 'off'}`",
        f"- alternating frame/Stewart assembly: `{'on' if args.include_stewart else 'off'}`",
        f"- Stewart model URDF: `{demo.STEWART_URDF}`",
        f"- Stewart mesh source: `{demo.STEWART_MESH}`",
        f"- Stewart STL scene scale: `{args.stewart_scale}`",
        f"- Stewart CAD mesh loading: `{'on' if args.stewart_use_cad_mesh else 'off'}`",
        f"- random/base mode: `{'base' if args.base else 'random'}`",
        f"- continuous trajectory: `{report_path(trajectory_path)}`",
        f"- summary json: `{report_path(summary_path)}`",
        f"- chart: `{report_path(chart_path)}`",
        "",
        "## Ordered Assembly Steps",
        "",
        "| order | part | step id | path plan | IK status | selected arm | grasp constraint | pickup offset xyz (m) | robot-static clearance (m) | payload-static clearance (m) | robot-active-payload clearance (m) | contact mean (m) | final alignment (m) | RL/PBVS residual (m) |",
        "| ---: | --- | --- | --- | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for row in rows:
        residual = row["rl_pbvs_residual_m"]
        residual_text = "-" if residual == "" else f"{float(residual):.6f}"
        lines.append(
            "| {order} | {part} | {step} | {path_status} | {status} | {arm} | {constraint} | ({ox:.3f}, {oy:.3f}, {oz:.3f}) | {clearance:.6f} | {payload_clearance:.6f} | {active_payload_clearance:.6f} | {contact_mean:.6f} | {endpoint:.6f} | {residual} |".format(
                order=row["assembly_order"],
                part=row["part_kind"],
                step=row["assembly_step"],
                path_status=row["path_planning_status"],
                status=STATUS_LABELS.get(str(row["ik_status"]), str(row["ik_status"])),
                arm=row["selected_single_arm"],
                constraint="yes" if row["grasp_constraint_succeeded"] else ("n/a" if row["part_kind"] == "frame" else "no"),
                ox=float(row["true_pickup_offset_x_m"]),
                oy=float(row["true_pickup_offset_y_m"]),
                oz=float(row["true_pickup_offset_z_m"]),
                clearance=float(row["min_manipulator_static_frame_clearance_m"]),
                payload_clearance=float(row["min_payload_static_frame_clearance_m"]),
                active_payload_clearance=float(
                    row["min_manipulator_active_payload_clearance_m"]
                ),
                contact_mean=float(row["contact_mean_grip_error_m"]),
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
            "- With `--include-stewart`, every frame insert is followed by a single-arm grasp of an existing Stewart strut and a placement on that frame's top hexagon center.",
            "- `final alignment` is frame docking endpoint error for frame rows and top-center XY error for Stewart rows.",
            "- Stewart geometry is unchanged. Transport uses a validated grasp point on an existing strut after finger closure; the temporary platform rigid body permits x/y/z/yaw and remains level.",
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


def frame_outward_axes(target_edge_xy: np.ndarray, final_xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return the outward and tangential axes of the active frame interface."""
    edge = np.asarray(target_edge_xy, dtype=float)
    final = np.asarray(final_xy, dtype=float)
    outward = final - edge.mean(axis=0)
    outward /= max(1e-9, float(np.linalg.norm(outward)))
    tangent = edge[1] - edge[0]
    tangent /= max(1e-9, float(np.linalg.norm(tangent)))
    return outward, tangent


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


def stewart_translation_progress(u: float) -> float:
    if u <= STEWART_LIFT_END_U:
        return 0.0
    return demo.smoothstep(
        (min(TRANSFER_END_U, u) - STEWART_LIFT_END_U)
        / (TRANSFER_END_U - STEWART_LIFT_END_U)
    )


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
    if u < BASE_REPOSITION_END_U:
        phase_progress = u / BASE_REPOSITION_END_U
        progress = demo.smoothstep((phase_progress - REPOSITION_FOLD_END) / (1.0 - REPOSITION_FOLD_END))
        return interpolate_polyline_xy(
            np.asarray(context.get("approach_robot_path_xy", [context["pickup_robot_xy"]]), dtype=float),
            progress,
        )
    if u < demo.GRASP_CLOSE_END:
        return np.asarray(context["pickup_robot_xy"], dtype=float)
    if u < TRANSFER_END_U:
        progress = stewart_translation_progress(u) if context["part_kind"] == "stewart" else transfer_progress(u)
        return interpolate_polyline_xy(np.asarray(context["robot_path_xy"], dtype=float), progress)
    release_end = STEWART_RELEASE_END_U if context["part_kind"] == "stewart" else demo.RELEASE_END
    if context["part_kind"] == "stewart" and u > STEWART_RELEASE_START_U:
        retreat_u = demo.smoothstep(
            (u - STEWART_RELEASE_START_U) / (1.0 - STEWART_RELEASE_START_U)
        )
        return demo.lerp(
            np.asarray(context["install_robot_xy"], dtype=float),
            np.asarray(context["postinstall_robot_xy"], dtype=float),
            retreat_u,
        )
    if context["part_kind"] == "frame" and u <= release_end:
        return np.asarray(context["install_robot_xy"], dtype=float)
    if u > release_end:
        retreat_u = demo.smoothstep((u - release_end) / (1.0 - release_end))
        return demo.lerp(
            np.asarray(context["install_robot_xy"], dtype=float),
            np.asarray(context["postinstall_robot_xy"], dtype=float),
            retreat_u,
        )
    return np.asarray(context["install_robot_xy"], dtype=float)


def mobile_robot_z(context: dict[str, object], u: float) -> float:
    pickup_z = float(context["pickup_robot_z"])
    install_z = float(context["install_robot_z"])
    transfer_z = float(context.get("transfer_robot_z", install_z))
    if u < BASE_REPOSITION_END_U:
        start_z = float(context.get("start_robot_z", pickup_z))
        phase_progress = u / BASE_REPOSITION_END_U
        safe_z = max(start_z, pickup_z) + REPOSITION_SAFE_LIFT_M
        if phase_progress < REPOSITION_RAISE_END:
            raise_progress = demo.smoothstep(phase_progress / REPOSITION_RAISE_END)
            return float(demo.lerp(np.array([start_z]), np.array([safe_z]), raise_progress)[0])
        if phase_progress < REPOSITION_LOWER_START:
            return safe_z
        lower_progress = demo.smoothstep(
            (phase_progress - REPOSITION_LOWER_START) / (1.0 - REPOSITION_LOWER_START)
        )
        return float(demo.lerp(np.array([safe_z]), np.array([pickup_z]), lower_progress)[0])
    if u <= demo.GRASP_CLOSE_END:
        return pickup_z
    if u < TRANSFER_END_U:
        if context["part_kind"] == "stewart":
            raise_progress = demo.smoothstep(
                (u - demo.GRASP_CLOSE_END) / (STEWART_LIFT_END_U - demo.GRASP_CLOSE_END)
            )
        else:
            raise_progress = demo.smoothstep(transfer_progress(u) / 0.32)
        return float(demo.lerp(np.array([pickup_z]), np.array([transfer_z]), raise_progress)[0])
    if u < demo.INSTALL_END:
        lower_progress = demo.smoothstep((u - TRANSFER_END_U) / (demo.INSTALL_END - TRANSFER_END_U))
        return float(demo.lerp(np.array([transfer_z]), np.array([install_z]), lower_progress)[0])
    return install_z


def manipulation_u_after_reposition(u: float) -> float:
    """Preserve the full grasp trajectory after the suspended base reaches the supply pose."""
    if u <= BASE_REPOSITION_END_U:
        return 0.0
    if u < demo.GRASP_CLOSE_END:
        return demo.GRASP_CLOSE_END * (
            (u - BASE_REPOSITION_END_U) / (demo.GRASP_CLOSE_END - BASE_REPOSITION_END_U)
        )
    return u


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
    pickup_yaw_deg = float(context.get("pickup_robot_yaw_deg", context["robot_yaw_deg"]))
    install_yaw_deg = float(context.get("install_robot_yaw_deg", context["robot_yaw_deg"]))
    if u < BASE_REPOSITION_END_U:
        start_yaw_deg = float(context.get("start_robot_yaw_deg", pickup_yaw_deg))
        phase_progress = u / BASE_REPOSITION_END_U
        motion_progress = demo.smoothstep(
            (phase_progress - REPOSITION_FOLD_END) / (1.0 - REPOSITION_FOLD_END)
        )
        robot_yaw_deg = float(
            demo.lerp(
                np.array([start_yaw_deg]),
                np.array([pickup_yaw_deg]),
                motion_progress,
            )[0]
        )
    elif u <= demo.GRASP_CLOSE_END:
        robot_yaw_deg = pickup_yaw_deg
    elif u < TRANSFER_END_U:
        robot_yaw_deg = float(
            demo.lerp(
                np.array([pickup_yaw_deg]),
                np.array([install_yaw_deg]),
                transfer_progress(u),
            )[0]
        )
    else:
        robot_yaw_deg = install_yaw_deg
    model.body_pos[robot_body, 0] = float(robot_xy[0])
    model.body_pos[robot_body, 1] = float(robot_xy[1])
    model.body_pos[robot_body, 2] = mobile_robot_z(context, u)
    model.body_quat[robot_body, :] = demo.parse_vec(demo.z_yaw_quat(robot_yaw_deg), 4)
    demo.mujoco.mj_forward(model, data)


def park_primary_arm(model: demo.mujoco.MjModel, data: demo.mujoco.MjData, arm: str) -> None:
    for joint_index, value in enumerate(PARKED_PRIMARY_ARM_Q[arm], start=1):
        demo.set_joint(model, data, f"{arm}_joint{joint_index}", value)
    arm_index = arm.removeprefix("arm")
    demo.set_joint(model, data, f"clip{arm_index}_L", 0.020 * demo.ROBOT_SCALE)
    demo.set_joint(model, data, f"clip{arm_index}_R", 0.020 * demo.ROBOT_SCALE)
    demo.set_actuator_targets_from_qpos(model, data)


def park_idle_primary_arm(model: demo.mujoco.MjModel, data: demo.mujoco.MjData, active_arm: str) -> None:
    park_primary_arm(model, data, "arm4" if active_arm == "arm2" else "arm2")


def park_both_primary_arms(model: demo.mujoco.MjModel, data: demo.mujoco.MjData) -> None:
    for arm in demo.PRIMARY_ARMS:
        park_primary_arm(model, data, arm)


def interpolate_robot_joint_state(
    model: demo.mujoco.MjModel,
    data: demo.mujoco.MjData,
    start_qpos: np.ndarray,
    target_qpos: np.ndarray,
    progress: float,
) -> None:
    blend = demo.smoothstep(progress)
    for joint_name in demo.exported_joint_names():
        qadr = demo.joint_qpos_addr(model, joint_name)
        data.qpos[qadr] = float(
            demo.lerp(
                np.array([start_qpos[qadr]]),
                np.array([target_qpos[qadr]]),
                blend,
            )[0]
        )
    demo.set_actuator_targets_from_qpos(model, data)
    demo.mujoco.mj_forward(model, data)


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
    robot_body = body_id_or_none(model, "robot_on_platform")
    if robot_body is None:
        return []
    ids: list[int] = []
    for geom_id in range(model.ngeom):
        geom_name = demo.mujoco.mj_id2name(
            model, demo.mujoco.mjtObj.mjOBJ_GEOM, geom_id
        ) or ""
        # The real robot-on-platform mesh is audited below.  This generated pad
        # is only a conservative contact aid and would count the same base twice.
        if geom_name == "robot_platform_contact_pad":
            continue
        body_id = int(model.geom_bodyid[geom_id])
        ancestor = body_id
        while ancestor > 0 and ancestor != robot_body:
            ancestor = int(model.body_parentid[ancestor])
        if ancestor == robot_body:
            ids.append(geom_id)
    return ids


def body_subtree_geom_ids(model: demo.mujoco.MjModel, body_name: str) -> list[int]:
    root_body = body_id_or_none(model, body_name)
    if root_body is None:
        return []
    ids: list[int] = []
    for geom_id in range(model.ngeom):
        ancestor = int(model.geom_bodyid[geom_id])
        while ancestor > 0 and ancestor != root_body:
            ancestor = int(model.body_parentid[ancestor])
        if ancestor == root_body:
            ids.append(geom_id)
    return ids


def direct_body_geom_ids(
    model: demo.mujoco.MjModel,
    body_name: str,
    excluded_names: set[str] | None = None,
) -> list[int]:
    body_id = body_id_or_none(model, body_name)
    if body_id is None:
        return []
    excluded = excluded_names or set()
    return [
        geom_id
        for geom_id in range(model.ngeom)
        if int(model.geom_bodyid[geom_id]) == body_id
        and (
            demo.mujoco.mj_id2name(
                model, demo.mujoco.mjtObj.mjOBJ_GEOM, geom_id
            )
            or ""
        )
        not in excluded
    ]


def static_frame_geom_ids(model: demo.mujoco.MjModel) -> list[int]:
    ids: list[int] = []
    for geom_id in range(model.ngeom):
        name = demo.mujoco.mj_id2name(model, demo.mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
        if (
            name.startswith("platform_v_")
            or "_target_v_" in name
            or name.startswith("installed_stewart_")
            or name.startswith("combo_stewart_supply_tray_")
        ):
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


def min_exact_geom_clearance(
    model: demo.mujoco.MjModel,
    data: demo.mujoco.MjData,
    moving_ids: list[int],
    static_ids: list[int],
    excluded_pairs: set[tuple[int, int]] | None = None,
) -> tuple[float, str]:
    best = float("inf")
    best_pair = ""
    visible_static_ids = [static_id for static_id in static_ids if model.geom_rgba[static_id, 3] > 0.05]
    candidates: list[tuple[float, int, int]] = []
    for moving_id in moving_ids:
        moving_name = demo.mujoco.mj_id2name(model, demo.mujoco.mjtObj.mjOBJ_GEOM, moving_id) or f"geom_{moving_id}"
        moving_radius = float(model.geom_rbound[moving_id])
        for static_id in visible_static_ids:
            if excluded_pairs is not None and (moving_id, static_id) in excluded_pairs:
                continue
            sphere_lower_bound = float(
                np.linalg.norm(data.geom_xpos[moving_id] - data.geom_xpos[static_id])
                - moving_radius
                - float(model.geom_rbound[static_id])
            )
            candidates.append((sphere_lower_bound, moving_id, static_id))
    for sphere_lower_bound, moving_id, static_id in sorted(candidates, key=lambda item: item[0]):
        if sphere_lower_bound >= best:
            break
        moving_name = demo.mujoco.mj_id2name(model, demo.mujoco.mjtObj.mjOBJ_GEOM, moving_id) or f"geom_{moving_id}"
        try:
            clearance = float(demo.mujoco.mj_geomDistance(model, data, moving_id, static_id, 10.0, None))
        except demo.mujoco.FatalError:
            clearance = sphere_lower_bound
        if clearance < best:
            static_name = demo.mujoco.mj_id2name(model, demo.mujoco.mjtObj.mjOBJ_GEOM, static_id) or f"geom_{static_id}"
            best = clearance
            best_pair = f"{moving_name}->{static_name}"
    if best == float("inf"):
        return 999.0, ""
    return best, best_pair


def min_robot_self_clearance(
    model: demo.mujoco.MjModel,
    data: demo.mujoco.MjData,
    base_geoms: list[int],
    arm2_geoms: list[int],
    arm4_geoms: list[int],
) -> tuple[float, str]:
    """Check distal arms against the central body and against each other."""
    checks = (
        (arm2_geoms, base_geoms),
        (arm4_geoms, base_geoms),
        (arm2_geoms, arm4_geoms),
    )
    best = 999.0
    best_pair = ""
    for moving, static in checks:
        clearance, pair = min_exact_geom_clearance(model, data, moving, static)
        if clearance < best:
            best = clearance
            best_pair = pair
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


def match_installed_stewart_rendering(
    model: demo.mujoco.MjModel,
    installed_geoms: dict[int, list[int]],
) -> None:
    """Make installed copies use exactly the carried Stewart materials/colors."""
    for platform_index, geom_ids in installed_geoms.items():
        installed_prefix = f"installed_stewart_{platform_index}_"
        for geom_id in geom_ids:
            name = demo.mujoco.mj_id2name(
                model, demo.mujoco.mjtObj.mjOBJ_GEOM, geom_id
            ) or ""
            suffix = name.removeprefix(installed_prefix)
            carried_name = (
                f"combo_stewart_{suffix}"
                if suffix.startswith("fiducial")
                else f"combo_carried_stewart_{suffix}"
            )
            carried_id = demo.mujoco.mj_name2id(
                model, demo.mujoco.mjtObj.mjOBJ_GEOM, carried_name
            )
            if carried_id < 0:
                continue
            model.geom_matid[geom_id] = model.geom_matid[carried_id]
            model.geom_rgba[geom_id, :] = model.geom_rgba[carried_id, :]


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
        raise RuntimeError("RRT-Connect 起点处于当前装配体安全区内，拒绝退回穿障直线")
    if not collision_free_point(goal, obstacle_polygons, clearance_m):
        raise RuntimeError("RRT-Connect 终点处于当前装配体安全区内，拒绝退回穿障直线")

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
    raise RuntimeError(f"RRT-Connect 在 {max_iterations} 次迭代内未找到无碰撞路径")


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
    payload_preinsert_xy = np.asarray(context.get("payload_preinsert_xy", final_xy), dtype=float)
    install_relative_xy = payload_preinsert_xy - install_robot_xy_arr
    vertical_hover = final + np.array([approach_xy[0] * 0.020, approach_xy[1] * 0.020, 0.190], dtype=float)
    transfer_height = float(context.get("frame_transfer_height_m", 0.300))

    if u < demo.GRASP_CLOSE_END:
        return pickup
    if u < TRANSFER_END_U:
        progress = transfer_progress(u)
        robot_xy = interpolate_polyline_xy(np.asarray(context["robot_path_xy"], dtype=float), progress)
        relative_xy = demo.lerp(pickup_relative_xy, install_relative_xy, progress)
        carried_xy = robot_xy + relative_xy
        z_lift = pickup[2] + max(0.245, transfer_height - 0.030)
        z_preinsert = final[2] + transfer_height
        z = float(demo.lerp(np.array([z_lift]), np.array([z_preinsert]), progress)[0])
        return np.array([float(carried_xy[0]), float(carried_xy[1]), z], dtype=float)
    if u < demo.INSTALL_END:
        preinsert = np.array([payload_preinsert_xy[0], payload_preinsert_xy[1], final[2] + transfer_height], dtype=float)
        return demo.lerp(preinsert, vertical_hover, demo.smoothstep((u - TRANSFER_END_U) / (demo.INSTALL_END - TRANSFER_END_U)))
    if u < demo.RELEASE_END:
        return demo.lerp(vertical_hover, final, demo.smoothstep((u - demo.INSTALL_END) / (demo.RELEASE_END - demo.INSTALL_END)))
    return final


def transported_stewart_pose(context: dict[str, object], local_t: float, step_duration: float) -> np.ndarray:
    """Desired platform pose used to command the grasping arm after strut closure."""
    u = min(1.0, max(0.0, local_t / step_duration))
    pickup = np.asarray(context["pickup_pose"], dtype=float) + np.asarray(context["true_offset"], dtype=float)
    final = np.asarray(context["final_pose"], dtype=float)
    if u < demo.GRASP_CLOSE_END:
        return pickup
    high_z = max(float(pickup[2] + 0.62), float(final[2] + 0.62))
    if u < STEWART_LIFT_END_U:
        lift_progress = demo.smoothstep(
            (u - demo.GRASP_CLOSE_END) / (STEWART_LIFT_END_U - demo.GRASP_CLOSE_END)
        )
        return np.array(
            [pickup[0], pickup[1], float(demo.lerp(np.array([pickup[2]]), np.array([high_z]), lift_progress)[0])],
            dtype=float,
        )
    if u < TRANSFER_END_U:
        progress = stewart_translation_progress(u)
        robot_xy = interpolate_polyline_xy(np.asarray(context["robot_path_xy"], dtype=float), progress)
        pickup_relative_xy = pickup[:2] - np.asarray(context["pickup_robot_xy"], dtype=float)
        final_relative_xy = final[:2] - np.asarray(context["install_robot_xy"], dtype=float)
        relative_xy = demo.lerp(pickup_relative_xy, final_relative_xy, progress)
        z = float(demo.lerp(np.array([high_z]), np.array([final[2] + 0.62]), progress)[0])
        z += 0.06 * math.sin(math.pi * progress)
        return np.array([robot_xy[0] + relative_xy[0], robot_xy[1] + relative_xy[1], z], dtype=float)
    hover = final + np.array([0.0, 0.0, 0.10], dtype=float)
    if u < demo.INSTALL_END:
        preplace = final + np.array([0.0, 0.0, 0.62], dtype=float)
        return demo.lerp(preplace, hover, demo.smoothstep((u - TRANSFER_END_U) / (demo.INSTALL_END - TRANSFER_END_U)))
    if u < STEWART_PLACE_END_U:
        return demo.lerp(hover, final, demo.smoothstep((u - demo.INSTALL_END) / (STEWART_PLACE_END_U - demo.INSTALL_END)))
    return final


def transported_stewart_yaw(context: dict[str, object], local_t: float, step_duration: float) -> float:
    """Keep every supply pickup identical, then orient the platform during transfer."""
    u = min(1.0, max(0.0, local_t / step_duration))
    pickup_yaw = float(context.get("pickup_yaw_rad", 0.0))
    final_yaw = float(context["yaw_rad"])
    if u <= demo.GRASP_CLOSE_END:
        return pickup_yaw
    if u < TRANSFER_END_U:
        return float(
            demo.lerp(
                np.array([pickup_yaw]),
                np.array([final_yaw]),
                transfer_progress(u),
            )[0]
        )
    return final_yaw


def stewart_strut_target_world(platform_pos: np.ndarray, yaw_rad: float, scale: float) -> np.ndarray:
    """Transform the grasp point on the unchanged Stewart strut into world coordinates."""
    local = demo.stewart_existing_strut_grasp_point(scale)
    rotated_xy = rotate_xy(local[:2], yaw_rad)
    return np.asarray(platform_pos, dtype=float) + np.array([rotated_xy[0], rotated_xy[1], local[2]], dtype=float)


def stewart_arm_retract_delta(context: dict[str, object], u: float) -> np.ndarray:
    """Withdraw the released gripper away from the installed platform footprint."""
    if u <= STEWART_RELEASE_START_U:
        return np.zeros(3, dtype=float)
    local_grasp = demo.stewart_existing_strut_grasp_point(float(context["stewart_scale"]))
    outward = rotate_xy(local_grasp[:2], float(context["yaw_rad"]))
    outward /= max(1e-9, float(np.linalg.norm(outward)))
    outward_progress = demo.smoothstep(
        (u - STEWART_RELEASE_START_U) / (STEWART_CLEAR_END_U - STEWART_RELEASE_START_U)
    )
    lift_progress = demo.smoothstep((u - STEWART_CLEAR_END_U) / (1.0 - STEWART_CLEAR_END_U))
    return np.array(
        [
            outward[0] * 0.08 * outward_progress,
            outward[1] * 0.08 * outward_progress,
            0.18 * lift_progress,
        ],
        dtype=float,
    )


def set_combo_stewart_pose(
    model: demo.mujoco.MjModel,
    data: demo.mujoco.MjData,
    pos: np.ndarray,
    yaw_rad: float,
) -> None:
    pose = np.asarray(pos, dtype=float)
    for joint_name, value in (
        ("combo_stewart_x", pose[0]),
        ("combo_stewart_y", pose[1]),
        ("combo_stewart_z", pose[2]),
        ("combo_stewart_yaw", yaw_rad),
    ):
        joint_id = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_JOINT, joint_name)
        qadr = int(model.jnt_qposadr[joint_id])
        dadr = int(model.jnt_dofadr[joint_id])
        data.qpos[qadr] = float(value)
        data.qvel[dadr] = 0.0


def deactivate_combo_grasp_constraints(model: demo.mujoco.MjModel, data: demo.mujoco.MjData) -> None:
    for arm in demo.PRIMARY_ARMS:
        for suffix in ("center",):
            eq_id = demo.mujoco.mj_name2id(
                model,
                demo.mujoco.mjtObj.mjOBJ_EQUALITY,
                f"combo_stewart_grasp_{arm}_{suffix}",
            )
            if eq_id >= 0:
                data.eq_active[eq_id] = 0


def activate_combo_grasp_constraint(
    model: demo.mujoco.MjModel,
    data: demo.mujoco.MjData,
    arm: str,
) -> None:
    """Constrain the enclosed point on the existing strut to the gripper."""
    deactivate_combo_grasp_constraints(model, data)
    arm_body = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_BODY, f"{arm}_link6")
    platform_body = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_BODY, "combo_carried_stewart")
    arm_rot = data.xmat[arm_body].reshape(3, 3)
    platform_rot = data.xmat[platform_body].reshape(3, 3)
    site_pairs = (("center", f"{arm}_grip_site", "combo_stewart_grasp_upper" if arm == "arm2" else "combo_stewart_grasp_lower"),)
    for suffix, arm_site_name, platform_site_name in site_pairs:
        eq_id = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_EQUALITY, f"combo_stewart_grasp_{arm}_{suffix}")
        arm_site = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, arm_site_name)
        platform_site = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, platform_site_name)
        world_anchor = 0.5 * (data.site_xpos[arm_site] + data.site_xpos[platform_site])
        model.eq_data[eq_id, 0:3] = arm_rot.T @ (world_anchor - data.xpos[arm_body])
        model.eq_data[eq_id, 3:6] = platform_rot.T @ (world_anchor - data.xpos[platform_body])
        data.eq_active[eq_id] = 1


def main() -> None:
    parser = argparse.ArgumentParser(description="Run one continuous multi-hex-frame closed-loop assembly inference demo.")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUT)
    parser.add_argument(
        "--base",
        action="store_true",
        help="Use the fixed baseline pickup offset for every frame and Stewart supply step.",
    )
    parser.add_argument("--vision-seed", type=int, help="Seed for per-frame random offsets and synthetic camera noise.")
    parser.add_argument("--random-offset-range", type=float, default=0.16)
    parser.add_argument("--random-offset-z-range", type=float, default=0.080)
    parser.add_argument(
        "--duration",
        type=float,
        help="Total animation duration. Defaults to 36 s for frames only and 90 s for the slower alternating frame/Stewart sequence.",
    )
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
        choices=[
            "assembly_overview",
            "insert_closeup",
            "frame_sequence_view",
            "stewart_station_view",
            "stewart_single_arm_view",
            "handeye_camera",
            "arm2_wrist_camera",
            "arm4_wrist_camera",
        ],
        default="frame_sequence_view",
    )
    parser.add_argument(
        "--include-stewart",
        action="store_true",
        help="After every frame insert, single-arm grasp and place one Stewart platform on that frame's top-center hexagon.",
    )
    parser.add_argument("--stewart-scale", type=float, default=demo.STEWART_DEFAULT_SCALE, help="Scale relative to the original CAD assembly; defaults to 0.1 for the current frame-center fit.")
    parser.add_argument("--stewart-use-cad-mesh", action="store_true", help="Load the Stewart STL directly. Requires a decimated STL below MuJoCo's face limit.")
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
    if args.duration is None:
        args.duration = 90.0 if args.include_stewart else 36.0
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
    demo.build_scene_xml(
        scene_path,
        demo.FRAME_SCALE,
        "frame",
        args.steps[0],
        include_stewart=args.include_stewart,
        stewart_scale=args.stewart_scale,
        stewart_use_cad_mesh=args.stewart_use_cad_mesh,
    )
    model = demo.mujoco.MjModel.from_xml_path(str(scene_path))
    data = demo.mujoco.MjData(model)
    # Sites remain available to perception and IK, but are implementation
    # markers rather than physical objects and should not appear as dots.
    model.site_rgba[:, 3] = 0.0
    meta = load_scene_metadata(model)
    platform_z = float(meta["platform_z"])
    platform_edge_xy = np.asarray(meta["platform_edge_xy"], dtype=float)
    plug_edge_xy = np.asarray(meta["plug_edge_xy"], dtype=float)
    base_final_xy = np.asarray(meta["final_xy"], dtype=float)

    rng = random.Random(args.vision_seed)
    np_rng = np.random.default_rng(args.vision_seed)
    steps = [demo.frame_assembly_step(key) for key in args.steps]
    platform_side_center_xy = platform_edge_xy.mean(axis=0)

    carried_body = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_BODY, "carried_frame")
    robot_body_id = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_BODY, "robot_on_platform")
    nominal_robot_z = float(model.body_pos[robot_body_id, 2])
    upper_grasp_site = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, "carried_frame_grasp_upper")
    lower_grasp_site = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, "carried_frame_grasp_lower")
    grasp_center_site = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, "carried_frame_grasp_center")
    arm_grip_sites = {arm: demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, f"{arm}_grip_site") for arm in demo.PRIMARY_ARMS}
    joint_names = demo.exported_joint_names()

    original_rgba = model.geom_rgba.copy()
    target_geoms = {
        step.key: [
            geom_id
            for geom_id in geom_ids_by_prefix(model, f"{step.key}_target_")
            if not (
                demo.mujoco.mj_id2name(model, demo.mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
            ).endswith("_target_stewart_support")
        ]
        for step in steps
    }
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
    combo_stewart_body = body_id_or_none(model, "combo_carried_stewart")
    combo_stewart_visual_geoms = [
        *geom_ids_by_prefix(model, "combo_carried_stewart_"),
        *geom_ids_by_prefix(model, "combo_stewart_fiducial"),
    ]
    combo_stewart_base_geom = (
        demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_GEOM, "combo_carried_stewart_base_plate")
        if args.include_stewart
        else -1
    )
    combo_stewart_grasp_sites = (
        {
            "upper": demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, "combo_stewart_grasp_upper"),
            "lower": demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, "combo_stewart_grasp_lower"),
            "center": demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_SITE, "combo_stewart_grasp_center"),
        }
        if args.include_stewart
        else {}
    )
    combo_stewart_yaw_actuator = (
        demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_ACTUATOR, "combo_stewart_yaw_hold")
        if args.include_stewart
        else None
    )
    installed_stewart_bodies = {
        index: body_id_or_none(model, f"installed_stewart_{index}") for index in range(1, len(steps) + 1)
    }
    installed_stewart_geoms = {
        index: geom_ids_by_prefix(model, f"installed_stewart_{index}_") for index in range(1, len(steps) + 1)
    }
    if args.include_stewart:
        match_installed_stewart_rendering(model, installed_stewart_geoms)
        for geoms in installed_stewart_geoms.values():
            original_rgba[geoms, :] = model.geom_rgba[geoms, :]
    manipulator_geoms = manipulation_geom_ids(model)
    robot_base_self_geoms = direct_body_geom_ids(
        model,
        "robot_on_platform",
        excluded_names={"robot_platform_contact_pad"},
    )
    arm2_self_geoms = body_subtree_geom_ids(model, "arm2_link2")
    arm4_self_geoms = body_subtree_geom_ids(model, "arm4_link2")
    finger_geoms_by_arm = {
        "arm2": body_subtree_geom_ids(model, "clip2L") + body_subtree_geom_ids(model, "clip2R"),
        "arm4": body_subtree_geom_ids(model, "clip4L") + body_subtree_geom_ids(model, "clip4R"),
    }
    end_effector_geoms_by_arm = {
        arm: body_subtree_geom_ids(model, f"{arm}_link6") for arm in demo.PRIMARY_ARMS
    }
    static_frame_geoms = static_frame_geom_ids(model)
    stewart_supply_xy = demo.STEWART_PICKUP_XY.copy()
    if args.include_stewart:
        # Keep the shared Stewart loading station outside the completed-frame
        # envelope.  In single-mother mode the old station sat immediately
        # behind the +60 degree child frame, so a valid pickup IK pose could
        # still sweep arm4 through that installed frame.
        supply_shift = (
            np.array([1.10, 0.65], dtype=float)
            if args.assembly_topology == "single_mother"
            else np.array([0.92, -0.70], dtype=float)
        )
        stewart_supply_xy = demo.STEWART_PICKUP_XY + supply_shift
        supply_tray_body = body_id_or_none(model, "combo_stewart_supply_work_tray")
        if supply_tray_body is not None:
            model.body_pos[supply_tray_body, 0] = float(stewart_supply_xy[0])
            model.body_pos[supply_tray_body, 1] = float(stewart_supply_xy[1])
            demo.mujoco.mj_forward(model, data)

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
        install_xy = dock_station_robot_xy(
            target_edge_xy,
            final_xy,
            lateral_m=0.055,
            stand_off_m=0.700 if args.include_stewart else 0.300,
        )
        install_outward_axis, _install_tangent_axis = frame_outward_axes(target_edge_xy, final_xy)
        postinstall_xy = install_xy + install_outward_axis * 0.400
        release_robot_xy = install_xy + install_outward_axis * 0.250
        # Back-compute the pickup station from the guarded pre-insert
        # relationship so the grasped frame stays on the same side of the
        # robot throughout suspended transport.
        obstacle_polygons = obstacle_polygons_from_contexts(contexts, platform_side_center_xy)
        payload_preinsert_xy = final_xy.copy()
        transfer_payload_relative_xy = payload_preinsert_xy - install_xy
        pickup_robot_xy = pickup_pose[:2] + offset[:2] - transfer_payload_relative_xy
        payload_path = []
        payload_planning = {
            "status": "rigid_with_robot_3d_transfer",
            "waypoints": 0,
            "path_length_m": 0.0,
        }
        if args.rrt_connect or args.include_stewart:
            robot_path, planning_report = rrt_connect_path(
                pickup_robot_xy,
                install_xy,
                obstacle_polygons,
                planning_bounds(pickup_robot_xy, install_xy, obstacle_polygons),
                random.Random(args.vision_seed + index * 7919),
                clearance_m=0.340 if args.include_stewart else 0.160,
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
                "postinstall_robot_xy": postinstall_xy,
                "release_robot_xy": release_robot_xy,
                "pickup_robot_z": nominal_robot_z
                + (0.300 if args.include_stewart else 0.0)
                + float(offset[2]),
                "transfer_robot_z": nominal_robot_z + (0.300 if args.include_stewart else 0.0),
                "install_robot_z": nominal_robot_z + (0.300 if args.include_stewart else 0.0),
                "frame_transfer_height_m": 0.550,
                "robot_path_xy": np.asarray(robot_path, dtype=float),
                "path_planning": planning_report,
                "payload_path_xy": np.asarray(payload_path, dtype=float) if payload_path else None,
                "payload_preinsert_xy": payload_preinsert_xy,
                "payload_path_planning": payload_planning,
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
                "part_kind": "frame",
            }
        )

    frame_contexts = list(contexts)
    if args.include_stewart:
        combo_contexts: list[dict[str, object]] = []
        base_calibration = demo.make_calibration_bundle()
        stewart_calibration = demo.CalibrationBundle(
            world_t_camera=base_calibration.world_t_camera,
            camera_t_world=base_calibration.camera_t_world,
            fiducial_local_offset=demo.STEWART_FIDUCIAL_LOCAL_UNSCALED * args.stewart_scale,
        )
        for frame_index, frame_context in enumerate(frame_contexts, start=1):
            frame_context["assembly_order"] = 2 * frame_index - 1
            combo_contexts.append(frame_context)

            if args.base:
                stewart_offset = np.array(BASE_OFFSET, dtype=float)
            else:
                # The Stewart part is supported by a fixed loading tray.  A
                # random negative Z embeds its base plate in that tray, while a
                # positive Z leaves it floating.  Keep the physical support
                # height fixed and randomize only the in-plane incoming pose.
                stewart_offset = np.array(
                    [
                        rng.uniform(-args.random_offset_range, args.random_offset_range),
                        rng.uniform(-args.random_offset_range, args.random_offset_range),
                        0.0,
                    ],
                    dtype=float,
                )
            frame_step = frame_context["step"]
            frame_final_xy = np.asarray(frame_context["final_xy"], dtype=float)
            frame_yaw = float(frame_context["yaw_rad"])
            outward_axis, tangent_axis = frame_outward_axes(
                np.asarray(frame_context["target_edge_xy"], dtype=float),
                frame_final_xy,
            )
            support_top_z = platform_z + 0.008 * float(frame_step.order) + float(meta["frame_half_depth"]) + 0.008
            stewart_final_pose = np.array(
                [frame_final_xy[0], frame_final_xy[1], support_top_z - 0.025 * args.stewart_scale],
                dtype=float,
            )
            stewart_pickup_pose = np.array(
                [stewart_supply_xy[0], stewart_supply_xy[1], 0.022],
                dtype=float,
            )
            stewart_pickup_yaw = frame_yaw
            stewart_safe_preinstall_xy = frame_final_xy + outward_axis * 0.720 - tangent_axis * 0.100
            stewart_install_robot_xy = frame_final_xy + outward_axis * 0.580 - tangent_axis * 0.100
            stewart_final_yaw = frame_yaw
            install_target_direction_deg = math.degrees(math.atan2(-outward_axis[1], -outward_axis[0]))
            stewart_install_robot_yaw_deg = install_target_direction_deg - 20.0
            # Approach the shared supply platform from the same relative side
            # used at installation.  This avoids asking the grasping arm to
            # sweep a constrained Stewart load from one side of the robot to
            # the other halfway through transport.
            strut_local = demo.stewart_existing_strut_grasp_point(args.stewart_scale)
            pickup_strut_xy = (
                stewart_pickup_pose[:2]
                + stewart_offset[:2]
                + rotate_xy(strut_local[:2], stewart_pickup_yaw)
            )
            installed_strut_xy = frame_final_xy + rotate_xy(strut_local[:2], stewart_final_yaw)
            installed_grasp_relative_xy = installed_strut_xy - stewart_install_robot_xy
            stewart_pickup_robot_xy = pickup_strut_xy - installed_grasp_relative_xy
            pickup_approach_axis = installed_grasp_relative_xy / max(
                1e-9,
                float(np.linalg.norm(installed_grasp_relative_xy)),
            )
            stewart_pickup_robot_xy += pickup_approach_axis * 0.020
            obstacle_polygons = obstacle_polygons_from_contexts(frame_contexts[:frame_index], platform_side_center_xy)
            if args.rrt_connect or args.include_stewart:
                stewart_robot_path, stewart_planning = rrt_connect_path(
                    stewart_pickup_robot_xy,
                    stewart_safe_preinstall_xy,
                    obstacle_polygons,
                    planning_bounds(stewart_pickup_robot_xy, stewart_safe_preinstall_xy, obstacle_polygons),
                    random.Random(args.vision_seed + frame_index * 104729),
                    clearance_m=0.320,
                    shortcut_attempts=120 if args.shortcut else 0,
                )
                append_distinct(stewart_robot_path, stewart_install_robot_xy)
                stewart_planning["status"] = f"{stewart_planning['status']}_plus_guarded_final_approach"
                stewart_planning["waypoints"] = len(stewart_robot_path)
            else:
                stewart_robot_path = [stewart_pickup_robot_xy, stewart_install_robot_xy]
                stewart_planning = {
                    "status": "direct_unplanned",
                    "iterations": 0,
                    "raw_waypoints": 2,
                    "greedy_waypoints": 2,
                    "shortcut_attempts": 0,
                    "shortcuts_accepted": 0,
                    "waypoints": 2,
                }
            stewart_planning["path_length_m"] = path_length(stewart_robot_path)
            stewart_planning["straight_length_m"] = float(np.linalg.norm(stewart_install_robot_xy - stewart_pickup_robot_xy))
            if args.control_mode == "perception_rl":
                stewart_perception = demo.estimate_pickup_bias_from_fiducial(
                    stewart_pickup_pose,
                    stewart_offset,
                    stewart_calibration,
                    np_rng,
                    episodes=args.rl_episodes,
                    pbvs_steps=args.pbvs_steps,
                    policy_type=args.policy_type,
                    policy_path=args.policy_path,
                    ppo_epochs=0,
                    continue_policy=True,
                )
                stewart_estimated_offset = stewart_perception.corrected_pickup_offset_xyz
            else:
                stewart_perception = None
                stewart_estimated_offset = np.zeros(3, dtype=float)
            stewart_step = demo.FrameAssemblyStep(
                key=f"{frame_step.key}_stewart",
                order=frame_step.order,
                label=f"Stewart platform on {frame_step.key}",
                final_offset_xy=np.zeros(2, dtype=float),
                staging_offset_xy=np.zeros(2, dtype=float),
                robot_offset_xy=np.zeros(2, dtype=float),
                robot_yaw_deg=stewart_install_robot_yaw_deg,
                rgba="0.96 0.72 0.12 1",
            )
            combo_contexts.append(
                {
                    "index": len(combo_contexts),
                    "step": stewart_step,
                    "assembly_order": 2 * frame_index,
                    "part_kind": "stewart",
                    "stewart_scale": args.stewart_scale,
                    "platform_index": frame_index,
                    "final_xy": frame_final_xy,
                    "final_pose": stewart_final_pose,
                    "pickup_yaw_rad": stewart_pickup_yaw,
                    "yaw_rad": stewart_final_yaw,
                    "child_yaw_deg": math.degrees(stewart_final_yaw),
                    "target_port_yaw_deg": math.degrees(frame_yaw),
                    "interface_offset_xy": frame_final_xy - base_final_xy,
                    "target_edge_xy": np.vstack([frame_final_xy, frame_final_xy]),
                    "rotated_plug_edge_xy": np.zeros((2, 2), dtype=float),
                    "platform_side_center_xy": platform_side_center_xy,
                    "pickup_pose": stewart_pickup_pose,
                    "pickup_robot_xy": stewart_pickup_robot_xy,
                    "install_robot_xy": stewart_install_robot_xy,
                    "postinstall_robot_xy": stewart_install_robot_xy + outward_axis * 0.400,
                    "pickup_robot_z": nominal_robot_z + float(stewart_offset[2]),
                    "transfer_robot_z": nominal_robot_z + 0.460,
                    "install_robot_z": nominal_robot_z,
                    "robot_path_xy": np.asarray(stewart_robot_path, dtype=float),
                    "path_planning": stewart_planning,
                    "true_offset": stewart_offset,
                    "perception": stewart_perception,
                    "estimated_offset": stewart_estimated_offset,
                    "selected_arm": "",
                    "reachability": {},
                    "parent_frame": frame_step.key,
                    "dock_relation": "stewart_center_to_frame_top_hex_center",
                    "robot_offset_xy": np.zeros(2, dtype=float),
                    "robot_yaw_deg": stewart_install_robot_yaw_deg,
                    "pickup_robot_yaw_deg": stewart_install_robot_yaw_deg,
                    "install_robot_yaw_deg": stewart_install_robot_yaw_deg,
                    "robot_alpha": 1.0,
                    "arm_bias_xy": frame_final_xy - base_final_xy,
                    "grasp_latched": False,
                    "grasp_ever_latched": False,
                    "grasp_validation_error_m": float("inf"),
                    "grasp_warning_printed": False,
                }
            )
        contexts = combo_contexts
    else:
        for frame_index, frame_context in enumerate(frame_contexts, start=1):
            frame_context["assembly_order"] = frame_index

    for context_index, context in enumerate(contexts):
        pickup_xy = np.asarray(context["pickup_robot_xy"], dtype=float)
        if context_index == 0:
            context["start_robot_xy"] = pickup_xy.copy()
            context["start_robot_yaw_deg"] = float(context.get("pickup_robot_yaw_deg", context["robot_yaw_deg"]))
            context["start_robot_z"] = float(context["pickup_robot_z"])
            context["approach_robot_path_xy"] = np.asarray([pickup_xy], dtype=float)
            context["approach_path_planning"] = {
                "status": "initial_at_pickup",
                "waypoints": 1,
                "path_length_m": 0.0,
            }
            continue

        previous = contexts[context_index - 1]
        start_xy = np.asarray(previous["postinstall_robot_xy"], dtype=float)
        previous_center = np.asarray(previous["final_xy"], dtype=float)
        retreat_direction = start_xy - previous_center
        retreat_direction /= max(1e-9, float(np.linalg.norm(retreat_direction)))
        retreat_xy = start_xy + retreat_direction * (0.28 if args.include_stewart else 0.18)
        previous_frames = [
            frame_context
            for frame_context in frame_contexts
            if int(frame_context["assembly_order"]) < int(context["assembly_order"])
        ]
        approach_obstacles = obstacle_polygons_from_contexts(previous_frames, platform_side_center_xy)
        approach_clearance = 0.520 if args.include_stewart else 0.160
        approach_goal = pickup_xy.copy()
        guarded_pickup_approach = False
        if not collision_free_point(approach_goal, approach_obstacles, approach_clearance):
            nearest_polygon = min(
                approach_obstacles,
                key=lambda polygon: point_polygon_distance(approach_goal, polygon),
            )
            outward = approach_goal - np.asarray(nearest_polygon, dtype=float).mean(axis=0)
            outward /= max(1e-9, float(np.linalg.norm(outward)))
            for extra_clearance in np.linspace(0.20, 1.20, 11):
                candidate = pickup_xy + outward * float(extra_clearance)
                if collision_free_point(candidate, approach_obstacles, approach_clearance):
                    approach_goal = candidate
                    guarded_pickup_approach = True
                    break
            if not guarded_pickup_approach:
                raise RuntimeError("随机供料位附近无法构造无碰撞预抓点")
        planned_approach, approach_report = rrt_connect_path(
            retreat_xy,
            approach_goal,
            approach_obstacles,
            planning_bounds(retreat_xy, approach_goal, approach_obstacles),
            random.Random(args.vision_seed + 500003 + context_index * 65537),
            clearance_m=approach_clearance,
            shortcut_attempts=120 if args.shortcut else 0,
        )
        approach_path = [start_xy, retreat_xy, *planned_approach[1:]]
        if guarded_pickup_approach:
            append_distinct(approach_path, pickup_xy)
            approach_report["status"] = f"{approach_report['status']}_plus_guarded_pickup_approach"
        context["start_robot_xy"] = start_xy
        context["start_robot_yaw_deg"] = float(
            previous.get("install_robot_yaw_deg", previous["robot_yaw_deg"])
        )
        context["start_robot_z"] = float(previous["install_robot_z"])
        context["approach_robot_path_xy"] = np.asarray(approach_path, dtype=float)
        approach_report["path_length_m"] = path_length(approach_path)
        context["approach_path_planning"] = approach_report

    step_duration = args.duration / len(contexts)
    frames = max(2, int(args.duration * demo.FPS))

    for context in frame_contexts:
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

    if args.include_stewart:
        for context in contexts:
            if context["part_kind"] != "stewart":
                continue
            platform_index = int(context["platform_index"])
            target_body = installed_stewart_bodies[platform_index]
            if target_body is None:
                raise RuntimeError(f"Missing installed Stewart target body {platform_index}")
            model.body_pos[target_body, :] = np.asarray(context["final_pose"], dtype=float)
            model.body_quat[target_body, :] = demo.parse_vec(demo.z_yaw_quat(float(context["child_yaw_deg"])), 4)
        demo.mujoco.mj_forward(model, data)

    footprint_reports = footprint_clearance_report(
        [np.asarray(context["final_xy"], dtype=float) for context in frame_contexts],
        [float(context["yaw_rad"]) for context in frame_contexts],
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
        if context["part_kind"] == "stewart":
            carried_pos = transported_stewart_pose(context, local_t, step_duration)
            carried_yaw = transported_stewart_yaw(context, local_t, step_duration)
            set_combo_stewart_pose(model, data, carried_pos, carried_yaw)
            active_sites = combo_stewart_grasp_sites
        else:
            carried_pos = transported_frame_pose(context, local_t, step_duration, platform_z)
            set_free_pose_yaw(model, data, "carried_frame_free", carried_pos, float(context["yaw_rad"]))
            active_sites = {"upper": upper_grasp_site, "lower": lower_grasp_site, "center": grasp_center_site}
        demo.mujoco.mj_forward(model, data)
        perception_delta = (active_estimated_offset(context, u) - np.asarray(context["true_offset"], dtype=float)) * demo.pickup_bias_scale(u)
        upper_target = data.site_xpos[active_sites["upper"]].copy() + perception_delta
        lower_target = data.site_xpos[active_sites["lower"]].copy() + perception_delta
        center_target = data.site_xpos[active_sites["center"]].copy() + perception_delta
        if context["part_kind"] == "frame":
            robot_xy_now = mobile_robot_xy(context, u, step_duration, platform_z)
            grip_outward = robot_xy_now - center_target[:2]
            grip_outward /= max(1e-9, float(np.linalg.norm(grip_outward)))
            combo_wrist_clearance = 0.050 if args.include_stewart else 0.0
            upper_target[:2] += grip_outward * combo_wrist_clearance
            lower_target[:2] += grip_outward * combo_wrist_clearance
        return lower_target, upper_target, center_target

    for context in contexts:
        step = context["step"]
        set_mobile_robot_base(model, data, context, demo.GRASP_TOUCH_END + 0.015, step_duration, platform_z)
        demo.seed_robot_pose(model, data)
        lower_target, upper_target, center_target = target_points(context, step_duration * (demo.GRASP_TOUCH_END + 0.015))
        effective_grasp_mode = "single_auto" if context["part_kind"] == "stewart" else args.grasp_mode
        if effective_grasp_mode == "single_auto":
            if context["part_kind"] == "stewart":
                base_yaw_deg = float(context["robot_yaw_deg"])
                candidate_results: dict[tuple[str, float], dict[str, float]] = {}
                grasp_geom_name = (
                    f"combo_carried_stewart_leg_{demo.STEWART_GRASP_LEG_INDEX + 1}"
                )
                grasp_geom_id = demo.mujoco.mj_name2id(
                    model,
                    demo.mujoco.mjtObj.mjOBJ_GEOM,
                    grasp_geom_name,
                )
                for yaw_offset in (-120.0, -90.0, -60.0, -30.0, 0.0, 30.0, 60.0, 90.0, 120.0, 180.0):
                    candidate_yaw = base_yaw_deg + yaw_offset
                    context["robot_yaw_deg"] = candidate_yaw
                    context["pickup_robot_yaw_deg"] = candidate_yaw
                    context["install_robot_yaw_deg"] = candidate_yaw
                    for candidate_arm in demo.PRIMARY_ARMS:
                        demo.seed_robot_pose(model, data)
                        park_both_primary_arms(model, data)
                        candidate_max_error = 0.0
                        candidate_min_payload = float("inf")
                        candidate_min_static = float("inf")
                        candidate_min_self = float("inf")
                        expected_contact_pairs = (
                            {
                                (finger_geom, int(grasp_geom_id))
                                for finger_geom in finger_geoms_by_arm[candidate_arm]
                            }
                            if grasp_geom_id >= 0
                            else set()
                        )
                        for candidate_u in (
                            demo.GRASP_TOUCH_END + 0.015,
                            demo.GRASP_CLOSE_END,
                            0.70,
                            0.90,
                        ):
                            candidate_lower, candidate_upper, candidate_center = target_points(
                                context, step_duration * candidate_u
                            )
                            candidate_target = candidate_upper if candidate_arm == "arm2" else candidate_lower
                            desired_pos = transported_stewart_pose(
                                context, step_duration * candidate_u, step_duration
                            )
                            radial_xy = candidate_target[:2] - desired_pos[:2]
                            radial_norm = float(np.linalg.norm(radial_xy))
                            if radial_norm > 1e-9:
                                candidate_target[:2] += radial_xy / radial_norm * 0.010
                            retract = stewart_arm_retract_delta(context, candidate_u)
                            candidate_target += retract
                            candidate_center += retract
                            demo.apply_single_arm_pose(
                                model,
                                data,
                                candidate_arm,
                                candidate_target,
                                candidate_center,
                                step_duration * candidate_u,
                                step_duration,
                                "approach",
                            )
                            park_idle_primary_arm(model, data, candidate_arm)
                            demo.mujoco.mj_forward(model, data)
                            grip_site = arm_grip_sites[candidate_arm]
                            object_site = combo_stewart_grasp_sites[
                                "upper" if candidate_arm == "arm2" else "lower"
                            ]
                            if candidate_u <= STEWART_RELEASE_START_U:
                                candidate_max_error = max(
                                    candidate_max_error,
                                    float(np.linalg.norm(data.site_xpos[grip_site] - data.site_xpos[object_site])),
                                )
                            payload_clearance, _ = min_exact_geom_clearance(
                                model,
                                data,
                                manipulator_geoms,
                                combo_stewart_visual_geoms,
                                excluded_pairs=expected_contact_pairs,
                            )
                            static_clearance, _ = min_exact_geom_clearance(
                                model, data, manipulator_geoms, static_frame_geoms
                            )
                            self_clearance, _ = min_robot_self_clearance(
                                model,
                                data,
                                robot_base_self_geoms,
                                arm2_self_geoms,
                                arm4_self_geoms,
                            )
                            candidate_min_payload = min(candidate_min_payload, payload_clearance)
                            candidate_min_static = min(candidate_min_static, static_clearance)
                            candidate_min_self = min(candidate_min_self, self_clearance)
                        score = (
                            candidate_max_error
                            + 50.0
                            * max(
                                0.0,
                                candidate_max_error - demo.IK_REACHABILITY_ERROR_LIMIT,
                            )
                            + 14.0 * max(0.0, -candidate_min_payload)
                            + 14.0 * max(0.0, -candidate_min_static)
                            + 14.0 * max(0.0, -candidate_min_self)
                        )
                        candidate_results[(candidate_arm, candidate_yaw)] = {
                            "score": score,
                            "max_grip_error_m": candidate_max_error,
                            "min_active_payload_clearance_m": candidate_min_payload,
                            "min_static_clearance_m": candidate_min_static,
                            "min_robot_self_clearance_m": candidate_min_self,
                        }
                selected_arm, selected_yaw = min(
                    candidate_results,
                    key=lambda key: candidate_results[key]["score"],
                )
                context["selected_arm"] = selected_arm
                context["robot_yaw_deg"] = selected_yaw
                context["pickup_robot_yaw_deg"] = selected_yaw
                context["install_robot_yaw_deg"] = selected_yaw
                context["arm_selection_scores_m"] = {
                    f"{arm}@{yaw:.1f}": values["score"]
                    for (arm, yaw), values in candidate_results.items()
                }
                context["arm_selection_details"] = candidate_results[(selected_arm, selected_yaw)]
                print(
                    f"Auto arm/yaw selection: step={step.key}, selected={selected_arm}, "
                    f"yaw={selected_yaw:.1f} deg, details={context['arm_selection_details']}"
                )
            else:
                base_yaw_deg = float(context["robot_yaw_deg"])
                candidate_results: dict[tuple[str, float], dict[str, float]] = {}
                for yaw_offset in (-120.0, -90.0, -60.0, -30.0, 0.0, 30.0, 60.0, 90.0, 120.0, 180.0):
                    candidate_yaw = base_yaw_deg + yaw_offset
                    context["robot_yaw_deg"] = candidate_yaw
                    for candidate_arm in demo.PRIMARY_ARMS:
                        demo.seed_robot_pose(model, data)
                        park_both_primary_arms(model, data)
                        max_grip_error = 0.0
                        min_clearance = float("inf")
                        min_self_clearance = float("inf")
                        for candidate_u in (demo.GRASP_CLOSE_END, 0.42, 0.62, 0.82, 0.88, 0.91):
                            candidate_lower, candidate_upper, candidate_center = target_points(
                                context,
                                step_duration * candidate_u,
                            )
                            candidate_target = candidate_upper if candidate_arm == "arm2" else candidate_lower
                            demo.apply_single_arm_pose(
                                model,
                                data,
                                candidate_arm,
                                candidate_target,
                                candidate_center,
                                step_duration * candidate_u,
                                step_duration,
                                "insert",
                            )
                            demo.mujoco.mj_forward(model, data)
                            grip_site = arm_grip_sites[candidate_arm]
                            object_site = upper_grasp_site if candidate_arm == "arm2" else lower_grasp_site
                            grip_error = float(np.linalg.norm(data.site_xpos[grip_site] - data.site_xpos[object_site]))
                            max_grip_error = max(max_grip_error, grip_error)
                            nearby_grasp_geoms = [
                                payload_geom
                                for payload_geom in carried_visual_geoms
                                if float(
                                    np.linalg.norm(data.geom_xpos[payload_geom] - data.site_xpos[object_site])
                                    - model.geom_rbound[payload_geom]
                                )
                                <= 0.025
                            ]
                            allowed_pairs = {
                                (end_geom, payload_geom)
                                for end_geom in end_effector_geoms_by_arm[candidate_arm]
                                for payload_geom in nearby_grasp_geoms
                            }
                            clearance, _pair = min_exact_geom_clearance(
                                model,
                                data,
                                manipulator_geoms,
                                carried_visual_geoms,
                                excluded_pairs=allowed_pairs,
                            )
                            self_clearance, _self_pair = min_robot_self_clearance(
                                model,
                                data,
                                robot_base_self_geoms,
                                arm2_self_geoms,
                                arm4_self_geoms,
                            )
                            min_clearance = min(min_clearance, clearance)
                            min_self_clearance = min(min_self_clearance, self_clearance)
                        score = (
                            max_grip_error
                            + 14.0 * max(0.0, -min_clearance)
                            + 14.0 * max(0.0, -min_self_clearance)
                        )
                        candidate_results[(candidate_arm, candidate_yaw)] = {
                            "score": score,
                            "max_grip_error_m": max_grip_error,
                            "min_active_payload_clearance_m": min_clearance,
                            "min_robot_self_clearance_m": min_self_clearance,
                        }
                selected_arm, selected_yaw = min(
                    candidate_results,
                    key=lambda key: candidate_results[key]["score"],
                )
                context["selected_arm"] = selected_arm
                context["robot_yaw_deg"] = selected_yaw
                context["arm_selection_scores_m"] = {
                    f"{arm}@{yaw:.1f}": values["score"]
                    for (arm, yaw), values in candidate_results.items()
                }
                context["arm_selection_details"] = candidate_results[(selected_arm, selected_yaw)]
                print(
                    f"Auto arm/yaw selection: step={step.key}, selected={selected_arm}, "
                    f"yaw={selected_yaw:.1f} deg, details={context['arm_selection_details']}"
                )
        else:
            context["selected_arm"] = ""
        samples = []
        max_error = 0.0
        status = STATUS_OK
        for sample_t in (
            step_duration * (demo.GRASP_TOUCH_END + 0.015),
            step_duration * demo.GRASP_CLOSE_END,
            step_duration * 0.70,
            step_duration * 0.90,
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
                effective_grasp_mode,
                str(context["selected_arm"]) or None,
            )
            result["time_s"] = float(sample_t)
            samples.append(result)
            max_error = max(max_error, float(result["max_ik_error_m"]))
            if result["status"] != STATUS_OK:
                status = "out_of_workspace_arm_not_in_position"
        context["reachability"] = {
            "status": status,
            "grasp_mode": effective_grasp_mode,
            "selected_single_arm": context["selected_arm"],
            "max_ik_error_m": max_error,
            "limit_m": demo.IK_REACHABILITY_ERROR_LIMIT,
            "samples": samples,
        }
    demo.seed_robot_pose(model, data)
    park_both_primary_arms(model, data)
    safe_reposition_qpos = data.qpos.copy()

    def set_visual_state(active_index: int, local_u: float) -> None:
        active_context = contexts[active_index]
        for frame_index, frame_context in enumerate(frame_contexts, start=1):
            step = frame_context["step"]
            frame_sequence_index = 2 * (frame_index - 1) if args.include_stewart else frame_index - 1
            target_alpha = 0.92 if active_index > frame_sequence_index else 0.0
            interface_alpha = 1.0 if active_index >= frame_sequence_index else 0.62
            queue_alpha = 0.72 if active_index < frame_sequence_index else 0.0
            if args.assembly_topology == "chain":
                interface_alpha = 0.0
            set_group_alpha(model, target_geoms[step.key], target_alpha, original_rgba)
            set_group_alpha(model, interface_geoms[step.key], interface_alpha, original_rgba)
            set_group_alpha(model, queue_geoms[step.key], queue_alpha, original_rgba)
        if active_context["part_kind"] == "frame":
            set_carried_color(model, carried_visual_geoms, active_context["step"].rgba)
            set_group_alpha(model, carried_visual_geoms, 1.0, model.geom_rgba.copy())
        else:
            set_group_alpha(model, carried_visual_geoms, 0.0, original_rgba)
        if args.include_stewart:
            set_group_alpha(
                model,
                combo_stewart_visual_geoms,
                1.0 if active_context["part_kind"] == "stewart" else 0.0,
                original_rgba,
            )
            for platform_index, geoms in installed_stewart_geoms.items():
                platform_sequence_index = 2 * platform_index - 1
                set_group_alpha(model, geoms, 1.0 if active_index > platform_sequence_index else 0.0, original_rgba)

    last_step_index: int | None = None

    def update_frame(frame: int) -> None:
        nonlocal last_step_index
        global_t = args.duration * frame / (frames - 1)
        step_index, local_t, local_u = frame_for_time(global_t, args.duration, len(contexts))
        context = contexts[step_index]
        step = context["step"]
        control_u = local_u
        if (
            context["part_kind"] == "stewart"
            and not context.get("grasp_latched", False)
            and not context.get("grasp_ever_latched", False)
        ):
            control_u = min(local_u, demo.GRASP_CLOSE_END)
        control_local_t = control_u * step_duration
        arm_control_u = manipulation_u_after_reposition(control_u)
        arm_control_local_t = arm_control_u * step_duration
        if last_step_index != step_index:
            context["reposition_start_qpos"] = data.qpos.copy()
            if args.include_stewart:
                deactivate_combo_grasp_constraints(model, data)
                if context["part_kind"] == "frame":
                    model.geom_contype[combo_stewart_base_geom] = 0
                    model.geom_conaffinity[combo_stewart_base_geom] = 0
                for item in contexts:
                    if item["part_kind"] == "stewart":
                        item["grasp_latched"] = False
            set_mobile_robot_base(model, data, context, control_u, step_duration, platform_z)
            last_step_index = step_index
        else:
            set_mobile_robot_base(model, data, context, control_u, step_duration, platform_z)
        if local_u < BASE_REPOSITION_END_U:
            reposition_progress = local_u / BASE_REPOSITION_END_U
            fold_progress = (
                (reposition_progress - REPOSITION_RAISE_END)
                / (REPOSITION_FOLD_END - REPOSITION_RAISE_END)
            )
            interpolate_robot_joint_state(
                model,
                data,
                np.asarray(context["reposition_start_qpos"], dtype=float),
                safe_reposition_qpos,
                fold_progress,
            )
        set_visual_state(step_index, local_u)
        perception_delta = (active_estimated_offset(context, control_u) - np.asarray(context["true_offset"], dtype=float)) * demo.pickup_bias_scale(control_u)
        if context["part_kind"] == "stewart":
            desired_pos = transported_stewart_pose(context, control_local_t, step_duration)
            desired_yaw = transported_stewart_yaw(context, control_local_t, step_duration)
            contact_enabled = (
                local_u <= STEWART_LIFT_END_U
                or local_u >= STEWART_PLACE_END_U
            )
            model.geom_contype[combo_stewart_base_geom] = 1 if contact_enabled else 0
            model.geom_conaffinity[combo_stewart_base_geom] = 1 if contact_enabled else 0
            if (
                control_u <= demo.GRASP_CLOSE_END
                and not context["grasp_latched"]
                and not context["grasp_ever_latched"]
            ):
                set_combo_stewart_pose(model, data, desired_pos, desired_yaw)
            demo.mujoco.mj_forward(model, data)
            strut_target = stewart_strut_target_world(
                desired_pos,
                desired_yaw,
                args.stewart_scale,
            ) + perception_delta
            radial_xy = strut_target[:2] - desired_pos[:2]
            radial_norm = float(np.linalg.norm(radial_xy))
            if radial_norm > 1e-9:
                strut_target[:2] += radial_xy / radial_norm * 0.010
            # Aim at the selected existing strut itself.  On the compact model,
            # an extra radial bias pushes the opposite finger into its
            # neighbouring leg even though the selected leg is reachable.
            center_target = desired_pos + np.array(
                [0.0, 0.0, demo.stewart_existing_strut_grasp_point(args.stewart_scale)[2]],
                dtype=float,
            ) + perception_delta
            if context["grasp_latched"]:
                # Closed-loop Cartesian placement correction.  The Stewart
                # body remains connected to the real gripper constraint; this
                # term moves the arm target based on measured load lag rather
                # than writing the load pose directly.
                actual_platform_pos = data.xpos[combo_stewart_body].copy()
                platform_error = desired_pos - actual_platform_pos
                error_norm = float(np.linalg.norm(platform_error))
                if error_norm > 0.18:
                    platform_error *= 0.18 / error_norm
                servo_correction = 0.85 * platform_error
                strut_target += servo_correction
                center_target += servo_correction
            retract_delta = stewart_arm_retract_delta(context, local_u)
            strut_target += retract_delta
            center_target += retract_delta
            selected_arm = str(context["selected_arm"])
            if local_u >= BASE_REPOSITION_END_U:
                if context["grasp_latched"] and local_u >= STEWART_RELEASE_START_U:
                    for joint_name in ("combo_stewart_x", "combo_stewart_y", "combo_stewart_z", "combo_stewart_yaw"):
                        joint_id = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_JOINT, joint_name)
                        data.qvel[int(model.jnt_dofadr[joint_id])] = 0.0
                    deactivate_combo_grasp_constraints(model, data)
                    context["grasp_latched"] = False
                demo.apply_single_arm_pose(
                    model,
                    data,
                    selected_arm,
                    strut_target,
                    center_target,
                    arm_control_local_t,
                    step_duration,
                    "approach",
                )
                if local_u < demo.GRASP_CLOSE_END and not context["grasp_latched"]:
                    # Refine the same continuous multi-site IK solution
                    # before closing without relaxing the physical gate.
                    demo.apply_single_arm_pose(
                        model,
                        data,
                        selected_arm,
                        strut_target,
                        center_target,
                        arm_control_local_t,
                        step_duration,
                        "approach",
                    )
                demo.set_actuator_targets_from_qpos(model, data)
            if local_u >= demo.GRASP_CLOSE_END:
                closed_value = 0.003 * demo.ROBOT_SCALE
                open_value = 0.020 * demo.ROBOT_SCALE
                if local_u < STEWART_CLEAR_END_U:
                    stewart_clip_value = closed_value
                elif local_u < STEWART_RELEASE_END_U:
                    release_u = demo.smoothstep(
                        (local_u - STEWART_CLEAR_END_U) / (STEWART_RELEASE_END_U - STEWART_CLEAR_END_U)
                    )
                    stewart_clip_value = float(demo.lerp(np.array([closed_value]), np.array([open_value]), release_u)[0])
                else:
                    stewart_clip_value = open_value
                arm_index = selected_arm.removeprefix("arm")
                demo.set_joint(model, data, f"clip{arm_index}_L", stewart_clip_value)
                demo.set_joint(model, data, f"clip{arm_index}_R", stewart_clip_value)
                demo.set_actuator_targets_from_qpos(model, data)
            if local_u >= BASE_REPOSITION_END_U:
                park_idle_primary_arm(model, data, selected_arm)
            if combo_stewart_yaw_actuator is not None:
                data.ctrl[combo_stewart_yaw_actuator] = desired_yaw
            demo.mujoco.mj_forward(model, data)
            active_grip_site = arm_grip_sites[selected_arm]
            actual_strut_site = combo_stewart_grasp_sites["upper" if selected_arm == "arm2" else "lower"]
            grasp_error = float(np.linalg.norm(data.site_xpos[active_grip_site] - data.site_xpos[actual_strut_site]))
            context["grasp_validation_error_m"] = min(float(context["grasp_validation_error_m"]), grasp_error)
            if local_u >= demo.GRASP_TOUCH_END and local_u < STEWART_RELEASE_START_U and not context["grasp_latched"]:
                if grasp_error <= 0.035:
                    activate_combo_grasp_constraint(model, data, selected_arm)
                    context["grasp_latched"] = True
                    context["grasp_ever_latched"] = True
            if context["grasp_latched"] and local_u >= demo.INSTALL_END:
                # Damp only the final descent.  Damping the transfer itself
                # makes the payload lag behind the wrist, while carrying its
                # downward momentum into placement causes support penetration.
                for joint_name in ("combo_stewart_x", "combo_stewart_y", "combo_stewart_z", "combo_stewart_yaw"):
                    joint_id = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_JOINT, joint_name)
                    dof_id = int(model.jnt_dofadr[joint_id])
                    data.qvel[dof_id] *= 0.15
            if local_u < STEWART_RELEASE_START_U:
                for _ in range(8):
                    demo.mujoco.mj_step(model, data)
                if local_u >= demo.GRASP_TOUCH_END and not context["grasp_latched"]:
                    demo.mujoco.mj_forward(model, data)
                    settled_grasp_error = float(
                        np.linalg.norm(
                            data.site_xpos[active_grip_site]
                            - data.site_xpos[actual_strut_site]
                        )
                    )
                    context["grasp_validation_error_m"] = min(
                        float(context["grasp_validation_error_m"]),
                        settled_grasp_error,
                    )
                    if settled_grasp_error <= 0.035:
                        activate_combo_grasp_constraint(model, data, selected_arm)
                        context["grasp_latched"] = True
                        context["grasp_ever_latched"] = True
                    elif local_u > demo.GRASP_CLOSE_END + 0.04 and not context["grasp_warning_printed"]:
                        print(
                            "WARNING: Stewart 原有支链杆未进入夹爪闭合区: "
                            f"step={step.key}, error={settled_grasp_error:.4f} m"
                        )
                        context["grasp_warning_printed"] = True
            else:
                demo.mujoco.mj_forward(model, data)
        else:
            carried_pos = transported_frame_pose(context, local_t, step_duration, platform_z)
            set_free_pose_yaw(model, data, "carried_frame_free", carried_pos, float(context["yaw_rad"]))
            demo.mujoco.mj_forward(model, data)
            upper_target = data.site_xpos[upper_grasp_site].copy() + perception_delta
            lower_target = data.site_xpos[lower_grasp_site].copy() + perception_delta
            center_target = data.site_xpos[grasp_center_site].copy() + perception_delta
            robot_xy_now = mobile_robot_xy(context, local_u, step_duration, platform_z)
            grip_outward = robot_xy_now - center_target[:2]
            grip_outward /= max(1e-9, float(np.linalg.norm(grip_outward)))
            combo_wrist_clearance = 0.050 if args.include_stewart else 0.0
            upper_target[:2] += grip_outward * combo_wrist_clearance
            lower_target[:2] += grip_outward * combo_wrist_clearance
            if local_u < BASE_REPOSITION_END_U:
                pass
            elif local_u >= demo.RELEASE_END:
                if "release_start_qpos" not in context:
                    context["release_start_qpos"] = data.qpos.copy()
                interpolate_robot_joint_state(
                    model,
                    data,
                    np.asarray(context["release_start_qpos"], dtype=float),
                    safe_reposition_qpos,
                    (local_u - demo.RELEASE_END) / (1.0 - demo.RELEASE_END),
                )
            elif args.grasp_mode == "single_auto":
                selected_arm = str(context["selected_arm"])
                active_target = upper_target if selected_arm == "arm2" else lower_target
                demo.apply_single_arm_pose(model, data, selected_arm, active_target, center_target, arm_control_local_t, step_duration, "insert")
                park_idle_primary_arm(model, data, selected_arm)
            else:
                demo.apply_robot_pose(model, data, lower_target, upper_target, center_target, arm_control_local_t, step_duration, "insert")
        data.time = global_t
        demo.mujoco.mj_forward(model, data)

    def data_row(frame: int) -> dict[str, object]:
        global_t = args.duration * frame / (frames - 1)
        step_index, local_t, local_u = frame_for_time(global_t, args.duration, len(contexts))
        context = contexts[step_index]
        step = context["step"]
        if context["part_kind"] == "stewart":
            if combo_stewart_body is None:
                raise RuntimeError("Missing combo_carried_stewart body")
            carried_pos = data.xpos[combo_stewart_body].copy()
            final_pose = np.asarray(context["final_pose"], dtype=float)
            center_xy_error = float(np.linalg.norm(carried_pos[:2] - final_pose[:2]))
            endpoint_errors = np.array([center_xy_error, center_xy_error], dtype=float)
            upper_object_site = combo_stewart_grasp_sites["upper"]
            lower_object_site = combo_stewart_grasp_sites["lower"]
            install_distance = float(np.linalg.norm(carried_pos - final_pose))
            effective_grasp_mode = "single_auto"
        else:
            carried_pos = data.xpos[carried_body].copy()
            endpoint_errors = np.linalg.norm(
                np.asarray(context["target_edge_xy"], dtype=float)
                - (carried_pos[:2] + np.asarray(context["rotated_plug_edge_xy"], dtype=float)),
                axis=1,
            )
            upper_object_site = upper_grasp_site
            lower_object_site = lower_grasp_site
            install_distance = float(
                np.linalg.norm(carried_pos - demo.assembly_final_pos(np.asarray(context["final_xy"], dtype=float), platform_z))
            )
            effective_grasp_mode = args.grasp_mode
        if frame % 6 == 0 or "last_collision_audit" not in context or local_u >= 0.995:
            context["last_collision_audit"] = min_exact_geom_clearance(
                model,
                data,
                manipulator_geoms,
                static_frame_geoms,
            )
        static_clearance, static_clearance_pair = context["last_collision_audit"]
        if frame % 6 == 0 or "last_self_collision_audit" not in context or local_u >= 0.995:
            context["last_self_collision_audit"] = min_robot_self_clearance(
                model,
                data,
                robot_base_self_geoms,
                arm2_self_geoms,
                arm4_self_geoms,
            )
        self_clearance, self_clearance_pair = context["last_self_collision_audit"]
        active_payload_geoms = (
            combo_stewart_visual_geoms
            if context["part_kind"] == "stewart"
            else carried_visual_geoms
        )
        allowed_grasp_pairs: set[tuple[int, int]] = set()
        release_end = STEWART_RELEASE_END_U if context["part_kind"] == "stewart" else demo.RELEASE_END
        if demo.GRASP_APPROACH_END <= local_u < release_end:
            selected_arms = (
                [str(context["selected_arm"])]
                if context["part_kind"] == "stewart" or args.grasp_mode == "single_auto"
                else list(demo.PRIMARY_ARMS)
            )
            if context["part_kind"] == "stewart":
                grasp_geom_name = f"combo_carried_stewart_leg_{demo.STEWART_GRASP_LEG_INDEX + 1}"
                grasp_geom_id = demo.mujoco.mj_name2id(
                    model,
                    demo.mujoco.mjtObj.mjOBJ_GEOM,
                    grasp_geom_name,
                )
                allowed_payload_geoms = [] if grasp_geom_id < 0 else [int(grasp_geom_id)]
            else:
                active_object_sites = (
                    [upper_object_site]
                    if str(context["selected_arm"]) == "arm2"
                    else [lower_object_site]
                ) if args.grasp_mode == "single_auto" else [upper_object_site, lower_object_site]
                allowed_payload_geoms = [
                    payload_geom
                    for payload_geom in active_payload_geoms
                    if any(
                        float(
                            np.linalg.norm(data.geom_xpos[payload_geom] - data.site_xpos[site_id])
                            - model.geom_rbound[payload_geom]
                        )
                        <= 0.025
                        for site_id in active_object_sites
                    )
                ]
            allowed_grasp_pairs = {
                (finger_geom, payload_geom)
                for arm in selected_arms
                for finger_geom in (
                    finger_geoms_by_arm[arm]
                    if context["part_kind"] == "stewart"
                    else end_effector_geoms_by_arm[arm]
                )
                for payload_geom in allowed_payload_geoms
            }
        if (
            frame % 6 == 0
            or "last_active_payload_collision_audit" not in context
            or local_u >= release_end
        ):
            context["last_active_payload_collision_audit"] = min_exact_geom_clearance(
                model,
                data,
                manipulator_geoms,
                active_payload_geoms,
                excluded_pairs=allowed_grasp_pairs,
            )
        active_payload_clearance, active_payload_clearance_pair = context[
            "last_active_payload_collision_audit"
        ]
        if local_u < TRANSFER_END_U:
            if frame % 6 == 0 or "last_payload_collision_audit" not in context:
                payload_geoms = combo_stewart_visual_geoms if context["part_kind"] == "stewart" else carried_visual_geoms
                context["last_payload_collision_audit"] = min_exact_geom_clearance(
                    model,
                    data,
                    payload_geoms,
                    static_frame_geoms,
                )
            payload_clearance, payload_clearance_pair = context["last_payload_collision_audit"]
        else:
            payload_clearance, payload_clearance_pair = 999.0, "expected_docking_contact_excluded"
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
            "assembly_order": context["assembly_order"],
            "part_kind": context["part_kind"],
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
            "robot_self_clearance_m": float(self_clearance),
            "robot_self_clearance_pair": self_clearance_pair,
            "payload_static_frame_clearance_m": float(payload_clearance),
            "payload_static_frame_clearance_pair": payload_clearance_pair,
            "manipulator_active_payload_clearance_m": float(active_payload_clearance),
            "manipulator_active_payload_clearance_pair": active_payload_clearance_pair,
            "endpoint_a_xy_error_m": float(endpoint_errors[0]),
            "endpoint_b_xy_error_m": float(endpoint_errors[1]),
            "distance_to_install_pose_m": install_distance,
            "control_mode": args.control_mode,
            "grasp_mode": effective_grasp_mode,
            "selected_single_arm": context["selected_arm"],
            "true_pickup_offset_x_m": float(np.asarray(context["true_offset"], dtype=float)[0]),
            "true_pickup_offset_y_m": float(np.asarray(context["true_offset"], dtype=float)[1]),
            "true_pickup_offset_z_m": float(np.asarray(context["true_offset"], dtype=float)[2]),
            "active_estimated_pickup_offset_x_m": float(active_offset[0]),
            "active_estimated_pickup_offset_y_m": float(active_offset[1]),
            "active_estimated_pickup_offset_z_m": float(active_offset[2]),
            "active_bias_scale": float(demo.pickup_bias_scale(local_u)),
            "pbvs_blend": float(demo.pbvs_blend(local_u)),
            "arm2_to_upper_rod_m": float(np.linalg.norm(data.site_xpos[arm_grip_sites["arm2"]] - data.site_xpos[upper_object_site])),
            "arm4_to_lower_rod_m": float(np.linalg.norm(data.site_xpos[arm_grip_sites["arm4"]] - data.site_xpos[lower_object_site])),
            "grasp_constraint_active": bool(context.get("grasp_latched", False)),
            "grasp_constraint_ever_active": bool(context.get("grasp_ever_latched", False)),
            "grasp_validation_error_m": ""
            if context["part_kind"] == "frame"
            else float(context["grasp_validation_error_m"]),
        }
        if effective_grasp_mode == "single_auto":
            if context["selected_arm"] == "arm2":
                row["active_grip_error_m"] = row["arm2_to_upper_rod_m"]
            elif context["selected_arm"] == "arm4":
                row["active_grip_error_m"] = row["arm4_to_lower_rod_m"]
            else:
                row["active_grip_error_m"] = ""
        else:
            row["active_grip_error_m"] = (float(row["arm2_to_upper_rod_m"]) + float(row["arm4_to_lower_rod_m"])) * 0.5
        if context["part_kind"] == "stewart":
            desired_platform = transported_stewart_pose(context, local_t, step_duration)
            desired_yaw = transported_stewart_yaw(context, local_t, step_duration)
            commanded_strut = stewart_strut_target_world(
                desired_platform,
                desired_yaw,
                args.stewart_scale,
            )
            commanded_strut += (active_estimated_offset(context, local_u) - np.asarray(context["true_offset"], dtype=float)) * demo.pickup_bias_scale(local_u)
            selected_grip = arm_grip_sites[str(context["selected_arm"])]
            platform_up = data.xmat[combo_stewart_body].reshape(3, 3)[:, 2]
            platform_tilt_deg = math.degrees(math.acos(min(1.0, max(-1.0, float(platform_up[2])))))
            row["commanded_grip_error_m"] = float(np.linalg.norm(data.site_xpos[selected_grip] - commanded_strut))
            row["stewart_platform_tilt_deg"] = platform_tilt_deg
            row["stewart_rod_tilt_deg"] = platform_tilt_deg
        else:
            row["commanded_grip_error_m"] = ""
            row["stewart_platform_tilt_deg"] = ""
            row["stewart_rod_tilt_deg"] = ""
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
    cached_states: list[tuple[int, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = []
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
                data.eq_active.copy(),
                model.eq_data.copy(),
            )
        )

    metric_rows: list[dict[str, object]] = []
    for context in contexts:
        step = context["step"]
        step_rows = [row for row in rows if row["assembly_step"] == step.key]
        contact_rows = [row for row in step_rows if row["phase"] in CONTACT_PHASES]
        contact_errors = [float(row["active_grip_error_m"] or 0.0) for row in contact_rows]
        static_clearances = [float(row["manipulator_static_frame_clearance_m"]) for row in step_rows]
        min_manipulator_row = min(
            step_rows,
            key=lambda row: float(row["manipulator_static_frame_clearance_m"]),
            default=None,
        )
        self_clearances = [float(row["robot_self_clearance_m"]) for row in step_rows]
        min_self_row = min(
            step_rows,
            key=lambda row: float(row["robot_self_clearance_m"]),
            default=None,
        )
        payload_clearances = [
            float(row["payload_static_frame_clearance_m"])
            for row in step_rows
            if float(row["payload_static_frame_clearance_m"]) < 900.0
        ]
        min_payload_row = min(
            (row for row in step_rows if float(row["payload_static_frame_clearance_m"]) < 900.0),
            key=lambda row: float(row["payload_static_frame_clearance_m"]),
            default=None,
        )
        active_payload_clearances = [
            float(row["manipulator_active_payload_clearance_m"])
            for row in step_rows
        ]
        min_active_payload_row = min(
            step_rows,
            key=lambda row: float(row["manipulator_active_payload_clearance_m"]),
            default=None,
        )
        final = step_rows[-1]
        residual = ""
        perception = context["perception"]
        if perception is not None:
            residual = float(np.linalg.norm(perception.residual_after_correction_xyz))
        executed_grip_error = min(contact_errors) if contact_errors else float("inf")
        grasp_executed = context["part_kind"] != "stewart" or bool(context.get("grasp_ever_latched", False))
        executed_ik_status = (
            STATUS_OK
            if grasp_executed and executed_grip_error <= demo.IK_REACHABILITY_ERROR_LIMIT
            else "out_of_workspace_arm_not_in_position"
        )
        metric_rows.append(
            {
                "assembly_order": context["assembly_order"],
                "assembly_step": step.key,
                "assembly_label": step.label,
                "part_kind": context["part_kind"],
                "control_mode": args.control_mode,
                "policy_type": args.policy_type if perception is not None else "",
                "grasp_mode": "single_auto" if context["part_kind"] == "stewart" else args.grasp_mode,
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
                "min_manipulator_clearance_phase": "" if min_manipulator_row is None else min_manipulator_row["phase"],
                "min_manipulator_clearance_pair": ""
                if min_manipulator_row is None
                else min_manipulator_row["manipulator_static_frame_clearance_pair"],
                "min_robot_self_clearance_m": min(self_clearances)
                if self_clearances
                else 999.0,
                "min_robot_self_clearance_phase": ""
                if min_self_row is None
                else min_self_row["phase"],
                "min_robot_self_clearance_pair": ""
                if min_self_row is None
                else min_self_row["robot_self_clearance_pair"],
                "min_payload_static_frame_clearance_m": min(payload_clearances) if payload_clearances else 999.0,
                "min_payload_clearance_phase": "" if min_payload_row is None else min_payload_row["phase"],
                "min_payload_clearance_pair": "" if min_payload_row is None else min_payload_row["payload_static_frame_clearance_pair"],
                "min_manipulator_active_payload_clearance_m": min(active_payload_clearances)
                if active_payload_clearances
                else 999.0,
                "min_manipulator_active_payload_clearance_phase": ""
                if min_active_payload_row is None
                else min_active_payload_row["phase"],
                "min_manipulator_active_payload_clearance_pair": ""
                if min_active_payload_row is None
                else min_active_payload_row["manipulator_active_payload_clearance_pair"],
                "true_pickup_offset_x_m": final["true_pickup_offset_x_m"],
                "true_pickup_offset_y_m": final["true_pickup_offset_y_m"],
                "true_pickup_offset_z_m": final["true_pickup_offset_z_m"],
                "contact_mean_grip_error_m": mean(contact_errors),
                "contact_min_grip_error_m": min(contact_errors) if contact_errors else 0.0,
                "final_endpoint_mean_error_m": (float(final["endpoint_a_xy_error_m"]) + float(final["endpoint_b_xy_error_m"])) * 0.5,
                "rl_pbvs_residual_m": residual,
                "ik_status": executed_ik_status,
                "ik_max_error_m": executed_grip_error,
                "ik_preflight_status": context["reachability"].get("status", STATUS_OK),
                "ik_preflight_max_error_m": context["reachability"].get("max_ik_error_m", 0.0),
                "grasp_constraint_succeeded": bool(context.get("grasp_ever_latched", False)),
                "grasp_validation_error_m": ""
                if context["part_kind"] == "frame"
                else float(context["grasp_validation_error_m"]),
            }
        )

    trajectory_path = run_dir / "multi_frame_trajectory.csv"
    metrics_path = run_dir / "multi_frame_metrics.csv"
    summary_path = run_dir / "multi_frame_summary.json"
    write_csv(rows, trajectory_path)
    write_csv(metric_rows, metrics_path)

    collision_failures = [
        row
        for row in metric_rows
        if float(row["min_manipulator_static_frame_clearance_m"]) < -0.001
        or float(row["min_robot_self_clearance_m"]) < -0.001
        or float(row["min_payload_static_frame_clearance_m"]) < -0.001
        or float(row["min_manipulator_active_payload_clearance_m"]) < -0.001
    ]
    if collision_failures and (args.include_stewart or args.rrt_connect):
        details = ", ".join(
            f"{row['assembly_step']}: robot={float(row['min_manipulator_static_frame_clearance_m']):.4f} m, "
            f"({row['min_manipulator_clearance_phase']}, {row['min_manipulator_clearance_pair']}), "
            f"self={float(row['min_robot_self_clearance_m']):.4f} m "
            f"({row['min_robot_self_clearance_phase']}, {row['min_robot_self_clearance_pair']}), "
            f"payload={float(row['min_payload_static_frame_clearance_m']):.4f} m "
            f"({row['min_payload_clearance_phase']}, {row['min_payload_clearance_pair']}), "
            f"robot-active-payload={float(row['min_manipulator_active_payload_clearance_m']):.4f} m "
            f"({row['min_manipulator_active_payload_clearance_phase']}, "
            f"{row['min_manipulator_active_payload_clearance_pair']})"
            for row in collision_failures
        )
        raise RuntimeError(f"当前状态碰撞检测失败，拒绝输出穿模轨迹: {details}")
    grasp_failures = [
        row
        for row in metric_rows
        if row["part_kind"] == "stewart" and not bool(row["grasp_constraint_succeeded"])
    ]
    if grasp_failures:
        details = ", ".join(
            f"{row['assembly_step']}: min_grip_error={float(row['grasp_validation_error_m']):.4f} m"
            for row in grasp_failures
        )
        raise RuntimeError(f"Stewart 原有支链杆未被夹爪真实夹住，装配已停止: {details}")
    execution_failures = [row for row in metric_rows if row["ik_status"] != STATUS_OK]
    if execution_failures:
        details = ", ".join(
            f"{row['assembly_step']}: executed_grip_error={float(row['ik_max_error_m']):.4f} m"
            for row in execution_failures
        )
        raise RuntimeError(f"未进入机械臂工作空间，机械臂未到位: {details}")
    stewart_alignment_failures = [
        row
        for row in metric_rows
        if row["part_kind"] == "stewart"
        and float(row["final_endpoint_mean_error_m"]) > 0.040
    ]
    if stewart_alignment_failures:
        details = ", ".join(
            f"{row['assembly_step']}: center_error={float(row['final_endpoint_mean_error_m']):.4f} m"
            for row in stewart_alignment_failures
        )
        raise RuntimeError(f"Stewart 平台中心未到位，拒绝输出伪成功结果: {details}")

    chart_path = write_chart(metric_rows, run_dir)
    report_path_md = run_dir / "multi_frame_report.md"
    summary = {
        "run_id": run_id,
        "run_directory": str(run_dir),
        "run_mode": run_mode,
        "continuous": True,
        "mother_frame": "single fixed platform_frame",
        "assembly_topology": args.assembly_topology,
        "steps": [context["step"].key for context in contexts],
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
        "rrt_connect": bool(args.rrt_connect or args.include_stewart),
        "rrt_connect_requested": bool(args.rrt_connect),
        "shortcut": bool(args.shortcut),
        "include_stewart": bool(args.include_stewart),
        "assembly_pattern": "frame -> Stewart -> frame -> Stewart" if args.include_stewart else "frame only",
        "stewart_grasp_model": "single-arm closure gate on an existing Stewart strut plus MuJoCo point constraint; runtime-scaled fixed-platform proxy; x/y/z/yaw load joints",
        "stewart_model_urdf": str(demo.STEWART_URDF),
        "stewart_mesh_source": str(demo.STEWART_MESH),
        "stewart_scale": float(args.stewart_scale),
        "stewart_use_cad_mesh": bool(args.stewart_use_cad_mesh),
        "vision_seed": args.vision_seed,
        "collision_audit": {
            "method": "MuJoCo mj_geomDistance",
            "penetration_tolerance_m": 0.001,
            "checks": [
                "mobile robot and both arms vs visible assembly",
                "carried payload vs visible assembly before docking",
                "mobile robot and both arms vs active carried payload through grasp, transport, release, and transition",
            ],
            "unsafe_direct_fallback": False,
            "hard_gate_enabled": bool(args.include_stewart or args.rrt_connect),
        },
        "footprint_clearance": footprint_reports,
        "metrics": metric_rows,
        "step_contexts": [
            {
                "assembly_step": context["step"].key,
                "assembly_order": context["assembly_order"],
                "part_kind": context["part_kind"],
                "target_offset_xy_m": [float(x) for x in np.asarray(context["interface_offset_xy"], dtype=float)],
                "final_xy_m": [float(x) for x in np.asarray(context["final_xy"], dtype=float)],
                "final_pose_m": None
                if context["part_kind"] == "frame"
                else [float(x) for x in np.asarray(context["final_pose"], dtype=float)],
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
                "approach_robot_path_xy_m": [
                    [float(v) for v in point]
                    for point in np.asarray(context["approach_robot_path_xy"], dtype=float)
                ],
                "approach_path_planning": context["approach_path_planning"],
                "payload_path_xy_m": None
                if context.get("payload_path_xy") is None
                else [[float(v) for v in point] for point in np.asarray(context["payload_path_xy"], dtype=float)],
                "payload_path_planning": context.get("payload_path_planning"),
                "dock_parent_frame": context["parent_frame"],
                "dock_relation": context["dock_relation"],
                "true_pickup_offset_xyz_m": [float(x) for x in np.asarray(context["true_offset"], dtype=float)],
                "selected_single_arm": context["selected_arm"],
                "pickup_robot_yaw_deg": float(context.get("pickup_robot_yaw_deg", context["robot_yaw_deg"])),
                "install_robot_yaw_deg": float(context.get("install_robot_yaw_deg", context["robot_yaw_deg"])),
                "arm_selection_scores_m": context.get("arm_selection_scores_m", {}),
                "ik_reachability": context["reachability"],
                "grasp_constraint_succeeded": bool(context.get("grasp_ever_latched", False)),
                "grasp_validation_error_m": None
                if context["part_kind"] == "frame"
                else float(context["grasp_validation_error_m"]),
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
        cached_frame, qpos, qvel, ctrl, body_pos, body_quat, eq_active, eq_data = cached_states[frame]
        step_index, _local_t, local_u = frame_for_time(args.duration * cached_frame / (frames - 1), args.duration, len(contexts))
        set_visual_state(step_index, local_u)
        if args.include_stewart:
            contact_enabled = contexts[step_index]["part_kind"] == "stewart" and (
                local_u <= STEWART_LIFT_END_U
                or local_u >= STEWART_PLACE_END_U
            )
            model.geom_contype[combo_stewart_base_geom] = 1 if contact_enabled else 0
            model.geom_conaffinity[combo_stewart_base_geom] = 1 if contact_enabled else 0
        robot_body = demo.name_id(model, demo.mujoco.mjtObj.mjOBJ_BODY, "robot_on_platform")
        model.body_pos[robot_body, :] = body_pos
        model.body_quat[robot_body, :] = body_quat
        data.qpos[:] = qpos
        data.qvel[:] = qvel
        data.ctrl[:] = ctrl
        if model.neq:
            data.eq_active[:] = eq_active
            model.eq_data[:] = eq_data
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
