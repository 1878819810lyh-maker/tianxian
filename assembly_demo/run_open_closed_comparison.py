#!/usr/bin/env python3
"""Generate open-loop/closed-loop report artifacts and optionally record videos."""

from __future__ import annotations

import argparse
import csv
import json
import os
import random
import shutil
import subprocess
import sys
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DEMO = ROOT / "assembly_demo" / "hex_frame_assembly_demo.py"
DEFAULT_OUT = ROOT / "assembly_demo" / "output" / "comparison_report"
RUNS_DIRNAME = "runs"
LATEST_DIRNAME = "latest"
BASE_OFFSET = (0.026, -0.018, 0.0)
FRAME_STEPS = ("frame_dock", "upper_left_frame", "center_frame", "lower_right_frame")
CONTACT_PHASES = {"contact_rod", "close_grippers"}
GRASP_PHASES = {"pregrasp", "contact_rod", "close_grippers"}
GRASP_SUCCESS_CONTACT_MIN_M = 0.018
GRASP_SUCCESS_CONTACT_MEAN_M = 0.045
STATUS_OK = "ok"
STATUS_OUT_OF_WORKSPACE = "out_of_workspace_arm_not_in_position"
STATUS_LABELS = {
    STATUS_OK: "ok",
    STATUS_OUT_OF_WORKSPACE: "未进入机械臂工作空间，机械臂未到位",
}


def report_path(path: Path) -> str:
    resolved = path.resolve()
    try:
        return str(resolved.relative_to(ROOT))
    except ValueError:
        return str(resolved)


def run_command(command: list[str], env: dict[str, str] | None = None) -> None:
    print("$ " + " ".join(str(x) for x in command), flush=True)
    subprocess.run(command, cwd=ROOT, check=True, env=env)


def validate_mp4(path: Path) -> None:
    if shutil.which("ffprobe") is None:
        return
    subprocess.run(
        ["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "default=nw=1:nk=1", str(path)],
        cwd=ROOT,
        check=True,
        stdout=subprocess.DEVNULL,
    )


def make_run_id(run_mode: str, seed: int) -> str:
    stamp = time.strftime("%Y%m%d_%H%M%S")
    return f"{stamp}_{run_mode}_seed{seed}"


def prepare_output_dirs(base_dir: Path, run_id: str, use_flat_output: bool) -> tuple[Path, Path]:
    base_dir = base_dir.resolve()
    if use_flat_output:
        run_dir = base_dir
        latest_dir = base_dir
    else:
        run_dir = base_dir / RUNS_DIRNAME / run_id
        latest_dir = base_dir / LATEST_DIRNAME
    run_dir.mkdir(parents=True, exist_ok=True)
    return run_dir, latest_dir


def refresh_latest(run_dir: Path, latest_dir: Path) -> None:
    if latest_dir == run_dir:
        return
    if latest_dir.exists() or latest_dir.is_symlink():
        if latest_dir.is_dir() and not latest_dir.is_symlink():
            shutil.rmtree(latest_dir)
        else:
            latest_dir.unlink()
    try:
        latest_dir.symlink_to(run_dir, target_is_directory=True)
    except OSError:
        shutil.copytree(run_dir, latest_dir)


def append_runs_index(base_dir: Path, run_dir: Path, run_id: str, run_mode: str, args: argparse.Namespace, metrics: list[dict[str, float | str]]) -> Path:
    index_path = base_dir.resolve() / "runs_index.csv"
    index_path.parent.mkdir(parents=True, exist_ok=True)
    fields = [
        "run_id",
        "run_mode",
        "run_directory",
        "part_offset_x_m",
        "part_offset_y_m",
        "part_offset_z_m",
        "vision_seed",
        "policy_type",
        "part_kind",
        "assembly_step",
        "grasp_mode",
        "open_loop_contact_mean_m",
        "perception_rl_contact_mean_m",
        "perception_rl_residual_m",
        "perception_rl_status",
        "perception_rl_ik_max_error_m",
        "record_video",
    ]
    by_mode = {str(metric["mode"]): metric for metric in metrics}
    row = {
        "run_id": run_id,
        "run_mode": run_mode,
        "run_directory": report_path(run_dir),
        "part_offset_x_m": f"{args.part_offset_x:.9f}",
        "part_offset_y_m": f"{args.part_offset_y:.9f}",
        "part_offset_z_m": f"{args.part_offset_z:.9f}",
        "vision_seed": args.vision_seed,
        "policy_type": args.policy_type,
        "part_kind": args.part_kind,
        "assembly_step": args.assembly_step,
        "grasp_mode": args.grasp_mode,
        "open_loop_contact_mean_m": fmt_metric(by_mode["open_loop"]["contact_mean_grip_error_m"]) if "open_loop" in by_mode else "",
        "perception_rl_contact_mean_m": fmt_metric(by_mode["perception_rl"]["contact_mean_grip_error_m"]) if "perception_rl" in by_mode else "",
        "perception_rl_residual_m": fmt_metric(by_mode["perception_rl"]["rl_residual_norm_m"]) if "perception_rl" in by_mode else "",
        "perception_rl_status": by_mode.get("perception_rl", {}).get("reachability_status", ""),
        "perception_rl_ik_max_error_m": fmt_metric(by_mode["perception_rl"]["ik_max_error_m"]) if "perception_rl" in by_mode else "",
        "record_video": args.record_video,
    }
    needs_header = not index_path.exists()
    with index_path.open("a", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        if needs_header:
            writer.writeheader()
        writer.writerow(row)
    return index_path


def demo_command(mode: str, args: argparse.Namespace) -> list[str]:
    command = [
        sys.executable,
        str(DEMO),
        "--control-mode",
        mode,
        "--operation",
        args.operation,
        "--part-kind",
        args.part_kind,
        "--assembly-step",
        args.assembly_step,
        "--duration",
        str(args.duration),
        "--part-offset-x",
        str(args.part_offset_x),
        "--part-offset-y",
        str(args.part_offset_y),
        "--part-offset-z",
        str(args.part_offset_z),
        "--vision-seed",
        str(args.vision_seed),
        "--rl-episodes",
        str(args.rl_episodes),
        "--pbvs-steps",
        str(args.pbvs_steps),
        "--policy-type",
        args.policy_type,
        "--policy-path",
        str(args.policy_path),
        "--ppo-epochs",
        str(args.ppo_epochs),
        "--grasp-mode",
        args.grasp_mode,
        "--camera",
        args.camera,
        "--fixed-camera",
    ]
    if args.continue_policy:
        command.append("--continue-policy")
    return command


def run_demo(
    mode: str,
    output_dir: Path,
    args: argparse.Namespace,
) -> tuple[Path, Path, Path | None]:
    csv_path = output_dir / f"{mode}_trajectory.csv"
    mp4_path = output_dir / f"{mode}_demo.mp4"
    command = demo_command(mode, args)
    command.extend(["--no-viewer", "--export-data", str(csv_path)])
    if args.record_video:
        command.extend(["--record", str(mp4_path), "--width", str(args.width), "--height", str(args.height)])
    env = os.environ.copy()
    if args.record_video:
        env.setdefault("MUJOCO_GL", args.mujoco_gl)
        env.setdefault("PYOPENGL_PLATFORM", args.mujoco_gl)
    run_command(command, env=env)
    if args.record_video:
        validate_mp4(mp4_path)
    return csv_path, csv_path.with_suffix(".json"), mp4_path if args.record_video else None


def run_viewer_once(mode: str, args: argparse.Namespace) -> None:
    command = demo_command(mode, args)
    command.append("--viewer")
    run_command(command, env=os.environ.copy())


def run_ppo_training_viewer(args: argparse.Namespace) -> None:
    if args.policy_type != "ppo" or args.ppo_epochs <= 0:
        return
    total_epochs = args.ppo_epochs
    original_continue = args.continue_policy
    print(
        "Showing PPO training rollout after each epoch. "
        "Close the MuJoCo window after each rollout to continue to the next epoch."
    )
    for epoch_index in range(total_epochs):
        epoch_args = argparse.Namespace(**vars(args))
        epoch_args.ppo_epochs = 1
        epoch_args.continue_policy = original_continue or epoch_index > 0
        command = demo_command("perception_rl", epoch_args)
        command.extend(["--viewer"])
        print(f"PPO visual epoch {epoch_index + 1}/{total_epochs}")
        try:
            run_command(command, env=os.environ.copy())
        except subprocess.CalledProcessError as exc:
            print(
                "WARNING: MuJoCo viewer failed during PPO training visualization. "
                "The current policy file may still have been updated before the viewer error. "
                "For normal training, use train_ppo_residual_policy.py; for demo visualization, use --record-video --no-viewer if GLX/GLFW is unstable. "
                f"epoch={epoch_index + 1}, exit_code={exc.returncode}"
            )
            break
    args.continue_policy = True
    args.ppo_epochs = 0


def record_ppo_training_rollouts(args: argparse.Namespace, output_dir: Path) -> list[Path]:
    if args.policy_type != "ppo" or args.ppo_epochs <= 0:
        return []
    total_epochs = args.ppo_epochs
    original_continue = args.continue_policy
    videos: list[Path] = []
    training_dir = output_dir / "ppo_training_rollouts"
    training_dir.mkdir(parents=True, exist_ok=True)
    for epoch_index in range(total_epochs):
        epoch_args = argparse.Namespace(**vars(args))
        epoch_args.ppo_epochs = 1
        epoch_args.continue_policy = original_continue or epoch_index > 0
        video_path = training_dir / f"epoch_{epoch_index + 1:03d}.mp4"
        command = demo_command("perception_rl", epoch_args)
        command.extend(
            [
                "--no-viewer",
                "--record",
                str(video_path),
                "--width",
                str(args.width),
                "--height",
                str(args.height),
            ]
        )
        env = os.environ.copy()
        env.setdefault("MUJOCO_GL", args.mujoco_gl)
        env.setdefault("PYOPENGL_PLATFORM", args.mujoco_gl)
        print(f"Recording PPO visual epoch {epoch_index + 1}/{total_epochs}: {video_path}")
        run_command(command, env=env)
        validate_mp4(video_path)
        videos.append(video_path)
    args.continue_policy = True
    args.ppo_epochs = 0
    return videos


def load_rows(csv_path: Path) -> list[dict[str, str]]:
    with csv_path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def mean(values: list[float]) -> float:
    return sum(values) / max(1, len(values))


def metrics_for(csv_path: Path, summary_path: Path) -> dict[str, float | str]:
    rows = load_rows(csv_path)
    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    contact_rows = [row for row in rows if row["phase"] in CONTACT_PHASES]
    grasp_rows = [row for row in rows if row["phase"] in GRASP_PHASES]
    final = summary["final_row"]

    def dual_grip_error(row: dict[str, str]) -> float:
        if row.get("active_grip_error_m", "") != "":
            return float(row["active_grip_error_m"])
        return (float(row["arm2_to_upper_rod_m"]) + float(row["arm4_to_lower_rod_m"])) * 0.5

    contact_errors = [dual_grip_error(row) for row in contact_rows]
    grasp_errors = [dual_grip_error(row) for row in grasp_rows]
    endpoint_error = (
        float(final["endpoint_a_xy_error_m"]) + float(final["endpoint_b_xy_error_m"])
    ) * 0.5
    metric: dict[str, float | str] = {
        "mode": str(summary["control_mode"]),
        "policy_type": str(summary.get("perception", {}).get("policy_type", "")) if summary.get("perception") else "",
        "part_kind": str(summary.get("part_kind", "")),
        "assembly_step": str(summary.get("assembly_step", "")),
        "grasp_mode": str(summary.get("grasp_mode", "dual")),
        "selected_single_arm": str(summary.get("selected_single_arm", "")),
        "contact_mean_grip_error_m": mean(contact_errors),
        "contact_min_grip_error_m": min(contact_errors),
        "contact_max_grip_error_m": max(contact_errors),
        "grasp_mean_grip_error_m": mean(grasp_errors),
        "final_endpoint_mean_error_m": endpoint_error,
        "final_distance_to_install_pose_m": float(final["distance_to_install_pose_m"]),
        "true_pickup_offset_norm_m": (
            float(final["true_pickup_offset_x_m"]) ** 2
            + float(final["true_pickup_offset_y_m"]) ** 2
            + float(final["true_pickup_offset_z_m"]) ** 2
        )
        ** 0.5,
        "reachability_status": summary.get("ik_reachability", {}).get("status", STATUS_OK),
        "ik_max_error_m": float(summary.get("ik_reachability", {}).get("max_ik_error_m", 0.0)),
        "ik_error_limit_m": float(summary.get("ik_reachability", {}).get("limit_m", 0.0)),
    }
    if summary.get("perception"):
        residual = summary["perception"].get("residual_after_correction_xyz_m")
        if residual is None:
            residual = summary["perception"]["residual_after_correction_xy_m"]
        metric["rl_residual_norm_m"] = sum(float(v) ** 2 for v in residual) ** 0.5
        pbvs = summary["perception"].get("pbvs_xyz_correction_m")
        if pbvs is None:
            pbvs = summary["perception"]["pbvs_xy_correction_m"]
        metric["pbvs_correction_norm_m"] = sum(float(v) ** 2 for v in pbvs) ** 0.5
    else:
        metric["rl_residual_norm_m"] = ""
        metric["pbvs_correction_norm_m"] = ""
    metric["grasp_quality_status"] = (
        "large_contact_error"
        if float(metric["contact_min_grip_error_m"]) > GRASP_SUCCESS_CONTACT_MIN_M
        or float(metric["contact_mean_grip_error_m"]) > GRASP_SUCCESS_CONTACT_MEAN_M
        else "ok"
    )
    return metric


def write_metrics_csv(metrics: list[dict[str, float | str]], path: Path) -> None:
    fields = [
        "mode",
        "policy_type",
        "part_kind",
        "assembly_step",
        "grasp_mode",
        "selected_single_arm",
        "contact_mean_grip_error_m",
        "contact_min_grip_error_m",
        "contact_max_grip_error_m",
        "grasp_mean_grip_error_m",
        "final_endpoint_mean_error_m",
        "final_distance_to_install_pose_m",
        "true_pickup_offset_norm_m",
        "rl_residual_norm_m",
        "pbvs_correction_norm_m",
        "reachability_status",
        "ik_max_error_m",
        "ik_error_limit_m",
        "grasp_quality_status",
    ]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(metrics)


def fmt_metric(value: float | str) -> str:
    if value == "":
        return "-"
    return f"{float(value):.6f}"


def write_markdown(
    metrics: list[dict[str, float | str]],
    path: Path,
    videos: dict[str, Path | None],
    chart: Path,
    run_mode: str,
    offset_xyz: tuple[float, float, float],
    run_dir: Path,
    ppo_training_videos: list[Path] | None = None,
) -> None:
    lines = [
        "# Open-loop vs Perception/RL Comparison",
        "",
        "## Run Setup",
        "",
        f"- run directory: `{report_path(run_dir)}`",
        f"- mode: `{run_mode}`",
        f"- carried-frame center offset xyz: `({offset_xyz[0]:.4f}, {offset_xyz[1]:.4f}, {offset_xyz[2]:.4f}) m`",
        f"- part kind: `{metrics[0].get('part_kind', '-') if metrics else '-'}`",
        f"- assembly step: `{metrics[0].get('assembly_step', '-') if metrics else '-'}`",
        f"- residual policy: `{metrics[1].get('policy_type', '-') if len(metrics) > 1 else '-'}`",
        f"- grasp mode: `{metrics[0].get('grasp_mode', '-') if metrics else '-'}`",
        f"- selected single arm: `{metrics[0].get('selected_single_arm', '') if metrics else ''}`",
        "",
        "## Videos",
        "",
    ]
    for mode, video in videos.items():
        if video is not None:
            lines.append(f"- `{mode}`: `{report_path(video)}`")
    if ppo_training_videos:
        lines.extend(["", "## PPO Training Rollouts", ""])
        for video in ppo_training_videos:
            lines.append(f"- `{video.stem}`: `{report_path(video)}`")
    lines.extend(
        [
            "",
            "## Metrics",
            "",
            "| mode | IK status | max IK error (m) | contact mean grip error (m) | contact min (m) | contact max (m) | grasp mean (m) | final endpoint mean (m) | RL/PBVS residual (m) | PBVS correction (m) |",
            "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        ]
    )
    for metric in metrics:
        lines.append(
            "| {mode} | {status} | {ik_max} | {contact_mean} | {contact_min} | {contact_max} | {grasp_mean} | {endpoint} | {rl_residual} | {pbvs_correction} |".format(
                mode=metric["mode"],
                status=STATUS_LABELS.get(str(metric["reachability_status"]), str(metric["reachability_status"])),
                ik_max=fmt_metric(metric["ik_max_error_m"]),
                contact_mean=fmt_metric(metric["contact_mean_grip_error_m"]),
                contact_min=fmt_metric(metric["contact_min_grip_error_m"]),
                contact_max=fmt_metric(metric["contact_max_grip_error_m"]),
                grasp_mean=fmt_metric(metric["grasp_mean_grip_error_m"]),
                endpoint=fmt_metric(metric["final_endpoint_mean_error_m"]),
                rl_residual=fmt_metric(metric["rl_residual_norm_m"]),
                pbvs_correction=fmt_metric(metric["pbvs_correction_norm_m"]),
            )
        )
    lines.extend(["", f"Chart: `{report_path(chart)}`", ""])
    path.write_text("\n".join(lines), encoding="utf-8")


def write_svg_chart(metrics: list[dict[str, float | str]], path: Path) -> None:
    width, height = 760, 420
    margin = 70
    values = [float(m["contact_mean_grip_error_m"]) for m in metrics]
    max_value = max(values) * 1.25 if values else 1.0
    bar_width = 180
    gap = 90
    colors = ["#d65f36", "#2f8f83"]
    labels = [str(m["mode"]) for m in metrics]
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        '<text x="38" y="38" font-family="Arial" font-size="22" font-weight="700">Open-loop vs Perception/RL</text>',
        '<text x="38" y="64" font-family="Arial" font-size="14" fill="#555">Contact-stage mean active-gripper error, lower is better</text>',
        f'<line x1="{margin}" y1="{height - margin}" x2="{width - 35}" y2="{height - margin}" stroke="#333"/>',
        f'<line x1="{margin}" y1="{height - margin}" x2="{margin}" y2="90" stroke="#333"/>',
    ]
    for index, value in enumerate(values):
        x = margin + 80 + index * (bar_width + gap)
        bar_height = int((height - 160) * value / max_value)
        y = height - margin - bar_height
        parts.append(f'<rect x="{x}" y="{y}" width="{bar_width}" height="{bar_height}" fill="{colors[index % len(colors)]}"/>')
        parts.append(f'<text x="{x + bar_width / 2}" y="{height - 38}" text-anchor="middle" font-family="Arial" font-size="15">{labels[index]}</text>')
        parts.append(f'<text x="{x + bar_width / 2}" y="{y - 10}" text-anchor="middle" font-family="Arial" font-size="15">{value:.4f} m</text>')
    parts.append("</svg>")
    path.write_text("\n".join(parts), encoding="utf-8")


def write_chart(metrics: list[dict[str, float | str]], output_dir: Path) -> Path:
    png_path = output_dir / "comparison_metrics.png"
    try:
        os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        labels = [str(m["mode"]) for m in metrics]
        values = [float(m["contact_mean_grip_error_m"]) for m in metrics]
        fig, ax = plt.subplots(figsize=(8.0, 4.6), dpi=160)
        bars = ax.bar(labels, values, color=["#d65f36", "#2f8f83"])
        ax.set_title("Open-loop vs Perception/RL")
        ax.set_ylabel("Contact mean active-gripper error (m)")
        ax.grid(axis="y", alpha=0.25)
        for bar, value in zip(bars, values):
            ax.text(bar.get_x() + bar.get_width() / 2, value, f"{value:.4f} m", ha="center", va="bottom")
        fig.tight_layout()
        fig.savefig(png_path)
        plt.close(fig)
        return png_path
    except Exception as exc:
        svg_path = output_dir / "comparison_metrics.svg"
        write_svg_chart(metrics, svg_path)
        print(f"matplotlib unavailable, wrote SVG chart instead: {exc}")
        return svg_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Run open-loop/perception-RL inference demos, write metrics, and optionally show a viewer or record videos.")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--flat-output", action="store_true", help="Write files directly into --output-dir instead of creating a timestamped run folder.")
    parser.add_argument("--operation", choices=["insert", "approach"], default="insert")
    parser.add_argument("--part-kind", choices=["frame"], default="frame", help="Carried object type. The active object is a full hex-frame module.")
    parser.add_argument("--assembly-step", choices=FRAME_STEPS, default="frame_dock", help="Target frame interface for this assembly action.")
    parser.add_argument("--duration", type=float, default=8.0)
    parser.add_argument("--base", action="store_true", help="Use the fixed baseline pickup offset for teacher-report comparison.")
    parser.add_argument("--part-offset-x", type=float, help="Override carried-frame center X offset. Implies a fixed offset for this run.")
    parser.add_argument("--part-offset-y", type=float, help="Override carried-frame center Y offset. Implies a fixed offset for this run.")
    parser.add_argument("--part-offset-z", type=float, help="Override carried-frame center Z offset. Implies a fixed offset for this run.")
    parser.add_argument("--random-offset-range", type=float, default=0.28, help="Max absolute XY carried-frame center offset when --base is not used.")
    parser.add_argument("--random-offset-z-range", type=float, default=0.155, help="Max absolute Z carried-frame center offset when --base is not used.")
    parser.add_argument("--vision-seed", type=int, help="Seed for vision noise and random offset. Omit it to vary every run.")
    parser.add_argument("--rl-episodes", type=int, default=256)
    parser.add_argument("--pbvs-steps", type=int, default=5)
    parser.add_argument("--policy-type", choices=["linear", "ppo"], default="linear", help="Residual policy type used by perception_rl.")
    parser.add_argument("--policy-path", type=Path, default=ROOT / "assembly_demo" / "output" / "policies" / "ppo_residual_policy.npz")
    parser.add_argument("--ppo-epochs", type=int, default=0, help="Legacy in-demo PPO epochs. Default 0 means inference only; use train_ppo_residual_policy.py for normal PPO training.")
    parser.add_argument("--continue-policy", action="store_true", help="Load --policy-path before legacy in-demo PPO training. In normal inference, PPO policies are loaded automatically.")
    parser.add_argument("--show-ppo-training", action="store_true", help="Legacy option: after each in-demo PPO epoch, open a MuJoCo rollout with the current policy.")
    parser.add_argument("--record-ppo-training", action="store_true", help="Legacy option: after each in-demo PPO epoch, record a MuJoCo rollout MP4 instead of opening a viewer.")
    parser.add_argument("--grasp-mode", choices=["dual", "single_auto"], default="dual", help="Use dual-arm grasping or automatically selected single-arm grasping.")
    parser.add_argument(
        "--camera",
        choices=["assembly_overview", "insert_closeup", "frame_sequence_view", "antenna_sequence_view", "handeye_camera", "arm2_wrist_camera", "arm4_wrist_camera"],
        default="assembly_overview",
    )
    parser.add_argument("--width", type=int, default=854)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--mujoco-gl", choices=["egl", "osmesa", "glfw"], default="egl", help="MuJoCo offscreen rendering backend for MP4 recording.")
    parser.add_argument("--record-video", action="store_true", help="Record open-loop and perception/RL MP4 videos. By default no videos are recorded.")
    parser.add_argument("--skip-video", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--no-viewer", action="store_true", help="Do not open the MuJoCo viewer after writing metrics.")
    parser.add_argument("--show-unreachable-viewer", action="store_true", help="Show the viewer even when IK reachability status is not ok.")
    parser.add_argument(
        "--viewer-mode",
        choices=["both", "open_loop", "perception_rl"],
        default="both",
        help="Which control mode to show in the MuJoCo viewer. Default shows open-loop first, then perception/RL.",
    )
    args = parser.parse_args()
    args.requested_ppo_epochs = args.ppo_epochs
    if args.policy_type == "ppo" and args.ppo_epochs <= 0:
        args.continue_policy = True
    if args.skip_video:
        args.record_video = False

    if args.vision_seed is None:
        args.vision_seed = int(time.time_ns() % (2**31 - 1))
    rng = random.Random(args.vision_seed)
    explicit_offset = args.part_offset_x is not None or args.part_offset_y is not None or args.part_offset_z is not None
    if args.base and not explicit_offset:
        args.part_offset_x, args.part_offset_y, args.part_offset_z = BASE_OFFSET
        run_mode = "base"
    elif explicit_offset:
        args.part_offset_x = BASE_OFFSET[0] if args.part_offset_x is None else args.part_offset_x
        args.part_offset_y = BASE_OFFSET[1] if args.part_offset_y is None else args.part_offset_y
        args.part_offset_z = BASE_OFFSET[2] if args.part_offset_z is None else args.part_offset_z
        run_mode = "fixed_override"
    else:
        args.part_offset_x = rng.uniform(-args.random_offset_range, args.random_offset_range)
        args.part_offset_y = rng.uniform(-args.random_offset_range, args.random_offset_range)
        args.part_offset_z = rng.uniform(-args.random_offset_z_range, args.random_offset_z_range)
        run_mode = "random"

    run_id = make_run_id(run_mode, args.vision_seed)
    run_dir, latest_dir = prepare_output_dirs(args.output_dir, run_id, args.flat_output)
    ppo_training_videos: list[Path] = []
    if args.show_ppo_training and args.record_ppo_training:
        raise SystemExit("--show-ppo-training and --record-ppo-training cannot be used together.")
    if args.show_ppo_training:
        run_ppo_training_viewer(args)
    elif args.record_ppo_training:
        ppo_training_videos = record_ppo_training_rollouts(args, run_dir)
    videos: dict[str, Path | None] = {}
    metric_rows: list[dict[str, float | str]] = []
    for mode in ("open_loop", "perception_rl"):
        csv_path, summary_path, video_path = run_demo(mode, run_dir, args)
        videos[mode] = video_path
        metric_rows.append(metrics_for(csv_path, summary_path))

    csv_metrics_path = run_dir / "comparison_metrics.csv"
    md_path = run_dir / "comparison_report.md"
    chart_path = write_chart(metric_rows, run_dir)
    write_metrics_csv(metric_rows, csv_metrics_path)
    run_config_path = run_dir / "run_config.json"
    run_config_path.write_text(
        json.dumps(
            {
                "run_id": run_id,
                "run_directory": str(run_dir),
                "run_mode": run_mode,
                "part_offset_xyz_m": [args.part_offset_x, args.part_offset_y, args.part_offset_z],
                "vision_seed": args.vision_seed,
                "pbvs_steps": args.pbvs_steps,
                "part_kind": args.part_kind,
                "assembly_step": args.assembly_step,
                "policy_type": args.policy_type,
                "policy_path": str(args.policy_path),
                "requested_ppo_epochs": args.requested_ppo_epochs,
                "ppo_epochs": args.ppo_epochs,
                "continue_policy": args.continue_policy,
                "show_ppo_training": args.show_ppo_training,
                "record_ppo_training": args.record_ppo_training,
                "ppo_training_rollouts": [str(path) for path in ppo_training_videos],
                "grasp_mode": args.grasp_mode,
                "camera": args.camera,
                "width": args.width,
                "height": args.height,
                "record_video": args.record_video,
                "viewer_mode": None if args.no_viewer else args.viewer_mode,
                "show_unreachable_viewer": args.show_unreachable_viewer,
                "ik_reachability_note": "status is computed from grasp-target inverse-kinematics residual, not from contact error",
            },
            indent=2,
            ensure_ascii=False,
        )
        + "\n",
        encoding="utf-8",
    )
    write_markdown(
        metric_rows,
        md_path,
        videos,
        chart_path,
        run_mode,
        (args.part_offset_x, args.part_offset_y, args.part_offset_z),
        run_dir,
        ppo_training_videos,
    )
    refresh_latest(run_dir, latest_dir)
    index_path = append_runs_index(args.output_dir, run_dir, run_id, run_mode, args, metric_rows)
    for metric in metric_rows:
        if metric["reachability_status"] != STATUS_OK:
            print(
                "WARNING: 未进入机械臂工作空间，机械臂未到位: "
                f"mode={metric['mode']}, "
                f"ik_max_error={float(metric['ik_max_error_m']):.4f} m, "
                f"ik_limit={float(metric['ik_error_limit_m']):.4f} m"
            )

    print(f"Wrote run directory: {run_dir}")
    if latest_dir != run_dir:
        print(f"Updated latest pointer: {latest_dir}")
    print(f"Updated runs index: {index_path}")
    print(f"Wrote metrics CSV: {csv_metrics_path}")
    print(f"Wrote report: {md_path}")
    print(f"Wrote chart: {chart_path}")
    print(f"Wrote run config: {run_config_path}")
    if not args.no_viewer:
        modes = ["open_loop", "perception_rl"] if args.viewer_mode == "both" else [args.viewer_mode]
        metrics_by_mode = {str(metric["mode"]): metric for metric in metric_rows}
        for mode in modes:
            metric = metrics_by_mode.get(mode)
            if (
                metric is not None
                and metric["reachability_status"] != STATUS_OK
                and not args.show_unreachable_viewer
            ):
                print(
                    "Skipping MuJoCo viewer because IK reachability is not ok: "
                    f"mode={mode}, "
                    f"status={STATUS_LABELS.get(str(metric['reachability_status']), metric['reachability_status'])}. "
                    "Use --show-unreachable-viewer to force visualization."
                )
                continue
            print(f"Opening MuJoCo viewer: {mode}")
            try:
                run_viewer_once(mode, args)
            except subprocess.CalledProcessError as exc:
                print(
                    "WARNING: MuJoCo viewer failed while closing or opening. "
                    "Metrics and reports have already been written. "
                    "Use --no-viewer for batch runs, or --record-video --no-viewer to avoid GLX/GLFW viewer errors. "
                    f"mode={mode}, exit_code={exc.returncode}"
                )


if __name__ == "__main__":
    main()
