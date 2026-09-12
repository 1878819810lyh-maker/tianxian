#!/usr/bin/env python3
"""Run an additive Stewart-workstation single-arm grasp demo."""

from __future__ import annotations

import argparse
import random
import subprocess
import sys
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_POLICY_PATH = ROOT / "assembly_demo" / "output" / "policies" / "ppo_best_policy.npz"
DEFAULT_OUT = ROOT / "assembly_demo" / "output" / "stewart_single_arm"


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Show the imported Stewart platform workstation while reusing the existing single-auto-arm grasp pipeline."
    )
    parser.add_argument("--base", action="store_true", help="Use the fixed baseline pickup offset.")
    parser.add_argument("--control-mode", choices=["open_loop", "perception_rl"], default="perception_rl")
    parser.add_argument("--policy-type", choices=["linear", "ppo"], default="linear")
    parser.add_argument("--policy-path", type=Path, default=DEFAULT_POLICY_PATH)
    parser.add_argument("--assembly-step", choices=["frame_dock", "upper_left_frame", "center_frame", "lower_right_frame"], default="frame_dock")
    parser.add_argument("--duration", type=float, default=18.0)
    parser.add_argument("--vision-seed", type=int, default=7)
    parser.add_argument("--part-offset-x", type=float, help="Manual X offset; only used together with --part-offset-y/z.")
    parser.add_argument("--part-offset-y", type=float, help="Manual Y offset; only used together with --part-offset-x/z.")
    parser.add_argument("--part-offset-z", type=float, help="Manual Z offset; only used together with --part-offset-x/y.")
    parser.add_argument("--random-offset-range", type=float, default=0.16)
    parser.add_argument("--random-offset-z-range", type=float, default=0.080)
    parser.add_argument("--stewart-scale", type=float, default=demo.STEWART_DEFAULT_SCALE)
    parser.add_argument("--stewart-use-cad-mesh", action="store_true", help="Try to load the Stewart STL directly; it must be decimated below MuJoCo's face limit.")
    parser.add_argument("--camera", choices=["stewart_single_arm_view", "stewart_station_view", "assembly_overview", "frame_sequence_view"], default="stewart_single_arm_view")
    parser.add_argument("--fixed-camera", action="store_true", default=True)
    parser.add_argument("--record-video", action="store_true")
    parser.add_argument("--record", type=Path)
    parser.add_argument("--no-viewer", action="store_true")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    args = parser.parse_args()

    output_dir = DEFAULT_OUT / time.strftime("%Y%m%d_%H%M%S")
    output_dir.mkdir(parents=True, exist_ok=True)
    record_path = args.record
    if args.record_video and record_path is None:
        record_path = output_dir / "stewart_single_arm_demo.mp4"

    manual_offset = (args.part_offset_x, args.part_offset_y, args.part_offset_z)
    if any(value is not None for value in manual_offset):
        if not all(value is not None for value in manual_offset):
            raise ValueError("--part-offset-x/y/z must be provided together.")
        offset = tuple(float(value) for value in manual_offset)
    elif args.base:
        offset = (0.026, -0.018, 0.0)
    else:
        rng = random.Random(args.vision_seed)
        offset = (
            rng.uniform(-args.random_offset_range, args.random_offset_range),
            rng.uniform(-args.random_offset_range, args.random_offset_range),
            rng.uniform(-args.random_offset_z_range, args.random_offset_z_range),
        )
    command = [
        sys.executable,
        str(ROOT / "assembly_demo" / "hex_frame_assembly_demo.py"),
        "--include-stewart",
        "--hide-sequence-fixture",
        "--part-kind",
        "stewart",
        "--stewart-scale",
        str(args.stewart_scale),
        "--grasp-mode",
        "single_auto",
        "--control-mode",
        args.control_mode,
        "--policy-type",
        args.policy_type,
        "--policy-path",
        str(args.policy_path),
        "--assembly-step",
        args.assembly_step,
        "--duration",
        str(args.duration),
        "--vision-seed",
        str(args.vision_seed),
        "--part-offset-x",
        str(offset[0]),
        "--part-offset-y",
        str(offset[1]),
        "--part-offset-z",
        str(offset[2]),
        "--camera",
        args.camera,
        "--export-data",
        str(output_dir / "trajectory.csv"),
        "--width",
        str(args.width),
        "--height",
        str(args.height),
    ]
    if args.fixed_camera:
        command.append("--fixed-camera")
    if args.stewart_use_cad_mesh:
        command.append("--stewart-use-cad-mesh")
    if args.no_viewer:
        command.append("--no-viewer")
    else:
        command.append("--viewer")
    if record_path is not None:
        command.extend(["--record", str(record_path)])

    subprocess.run(command, cwd=ROOT, check=True)
    print(f"Wrote Stewart single-arm run: {output_dir}")
    if record_path is not None:
        print(f"Wrote video: {record_path}")


if __name__ == "__main__":
    main()
