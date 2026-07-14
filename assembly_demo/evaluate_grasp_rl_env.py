#!/usr/bin/env python3
"""Run repeated MuJoCo grasp-rollout RL environment evaluations."""

from __future__ import annotations

import argparse
import csv
import json
import time
from pathlib import Path
from typing import Any

import numpy as np

from grasp_rl_env import GraspEnvConfig, MuJoCoGraspResidualEnv
from hex_frame_assembly_demo import DEFAULT_POLICY_PATH, PPOResidualPolicy


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT = ROOT / "assembly_demo" / "output" / "grasp_rl_eval"


def make_run_dir(base_dir: Path) -> Path:
    run_dir = base_dir / time.strftime("%Y%m%d_%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)
    return run_dir


def action_for_policy(policy_name: str, observation: np.ndarray, true_offset: np.ndarray, ppo_policy: PPOResidualPolicy) -> np.ndarray:
    if policy_name == "zero":
        return np.zeros(3, dtype=float)
    if policy_name == "vision":
        return observation.copy()
    if policy_name == "ppo":
        return ppo_policy.act(observation)
    if policy_name == "oracle":
        return true_offset.copy()
    raise ValueError(f"Unknown policy: {policy_name}")


def summarize(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    policies = sorted({str(row["policy"]) for row in rows})
    summary_rows = []
    for policy in policies:
        items = [row for row in rows if row["policy"] == policy]
        success_rate = sum(float(row["success"]) for row in items) / max(1, len(items))
        summary_rows.append(
            {
                "policy": policy,
                "trials": len(items),
                "success_rate": success_rate,
                "reward_mean": mean(row["reward"] for row in items),
                "contact_mean_grip_error_m": mean(row["contact_mean_grip_error_m"] for row in items),
                "contact_min_grip_error_m": mean(row["contact_min_grip_error_m"] for row in items),
                "ik_max_error_m": mean(row["ik_max_error_m"] for row in items),
                "action_norm_m": mean(row["action_norm_m"] for row in items),
            }
        )
    return summary_rows


def mean(values) -> float:
    vals = [float(value) for value in values]
    return sum(vals) / max(1, len(vals))


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = list(rows[0]) if rows else ["policy"]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def write_report(path: Path, detail_rows: list[dict[str, Any]], summary_rows: list[dict[str, Any]], args: argparse.Namespace) -> None:
    lines = [
        "# MuJoCo Grasp RL Environment Evaluation",
        "",
        "## Setup",
        "",
        f"- trials: `{args.trials}`",
        f"- policies: `{', '.join(args.policies)}`",
        f"- duration: `{args.duration:.3f} s`",
        f"- base mode: `{args.base}`",
        f"- grasp mode: `{args.grasp_mode}`",
        "",
        "## Summary",
        "",
        "| policy | trials | success rate | reward mean | contact mean (m) | contact min (m) | IK max error (m) | action norm (m) |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for row in summary_rows:
        lines.append(
            "| {policy} | {trials} | {success_rate:.3f} | {reward_mean:.4f} | {contact_mean_grip_error_m:.5f} | {contact_min_grip_error_m:.5f} | {ik_max_error_m:.5f} | {action_norm_m:.5f} |".format(
                **row
            )
        )
    lines.extend(
        [
            "",
            "## Reward",
            "",
            "One environment step is one complete MuJoCo grasp rollout.",
            "",
            "```text",
            "reward = success_bonus",
            "         - 20.0 * contact_mean_grip_error_m",
            "         - 5.0  * endpoint_mean_error_m",
            "         - 2.0  * ik_fail",
            "         - 0.02 * ||action||^2",
            "```",
            "",
            "`success_bonus = 1` only when IK is ok and contact-stage active-gripper errors pass the configured thresholds.",
            "",
            "Detailed per-trial results are in `per_trial_metrics.csv`.",
            "",
        ]
    )
    path.write_text("\n".join(lines), encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate grasp rollout policies over repeated MuJoCo attempts.")
    parser.add_argument("--trials", type=int, default=10)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--duration", type=float, default=2.0)
    parser.add_argument("--base", action="store_true", help="Use the fixed base offset for every trial.")
    parser.add_argument("--random-offset-range", type=float, default=0.28)
    parser.add_argument("--random-offset-z-range", type=float, default=0.155)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--grasp-mode", choices=["dual", "single_auto"], default="single_auto")
    parser.add_argument("--pbvs-steps", type=int, default=0, help="Keep 0 when evaluating the raw RL environment action.")
    parser.add_argument("--policy-path", type=Path, default=DEFAULT_POLICY_PATH)
    parser.add_argument("--policies", nargs="+", choices=["zero", "vision", "ppo", "oracle"], default=["zero", "vision", "ppo"])
    args = parser.parse_args()

    run_dir = make_run_dir(args.output_dir)
    ppo_policy = PPOResidualPolicy.load(args.policy_path)
    rng = np.random.default_rng(args.seed)
    detail_rows: list[dict[str, Any]] = []

    for trial in range(1, args.trials + 1):
        trial_seed = int(rng.integers(0, 2**31 - 1))
        seed_env = MuJoCoGraspResidualEnv(
            GraspEnvConfig(
                output_dir=run_dir / "_seed_probe",
                duration=args.duration,
                random_xy_range=args.random_offset_range,
                random_z_range=args.random_offset_z_range,
                use_base=args.base,
                grasp_mode=args.grasp_mode,
                pbvs_steps=args.pbvs_steps,
            ),
            seed=trial_seed,
        )
        observation = seed_env.reset(seed=trial_seed)
        true_offset = seed_env.current_true_offset.copy()

        for policy_name in args.policies:
            env = MuJoCoGraspResidualEnv(
                GraspEnvConfig(
                    output_dir=run_dir / policy_name / f"trial_{trial:03d}",
                    duration=args.duration,
                    random_xy_range=args.random_offset_range,
                    random_z_range=args.random_offset_z_range,
                    use_base=args.base,
                    grasp_mode=args.grasp_mode,
                    pbvs_steps=args.pbvs_steps,
                ),
                seed=trial_seed,
            )
            observation = env.reset(seed=trial_seed, offset=true_offset)
            action = action_for_policy(policy_name, observation, true_offset, ppo_policy)
            _next_obs, reward, done, info = env.step(action)
            detail_rows.append(
                {
                    "trial": trial,
                    "policy": policy_name,
                    "reward": reward,
                    "done": done,
                    "success": int(bool(info["success"])),
                    "contact_mean_grip_error_m": info["contact_mean_grip_error_m"],
                    "contact_min_grip_error_m": info["contact_min_grip_error_m"],
                    "contact_max_grip_error_m": info["contact_max_grip_error_m"],
                    "endpoint_mean_error_m": info["endpoint_mean_error_m"],
                    "ik_status": info["ik_status"],
                    "ik_max_error_m": info["ik_max_error_m"],
                    "selected_single_arm": info["selected_single_arm"],
                    "action_norm_m": info["action_norm_m"],
                    "true_offset_x_m": info["true_offset_xyz_m"][0],
                    "true_offset_y_m": info["true_offset_xyz_m"][1],
                    "true_offset_z_m": info["true_offset_xyz_m"][2],
                    "obs_x_m": info["observation_xyz_m"][0],
                    "obs_y_m": info["observation_xyz_m"][1],
                    "obs_z_m": info["observation_xyz_m"][2],
                    "action_x_m": info["action_xyz_m"][0],
                    "action_y_m": info["action_xyz_m"][1],
                    "action_z_m": info["action_xyz_m"][2],
                    "episode_dir": info["episode_dir"],
                }
            )

    summary_rows = summarize(detail_rows)
    write_csv(run_dir / "per_trial_metrics.csv", detail_rows)
    write_csv(run_dir / "summary_metrics.csv", summary_rows)
    (run_dir / "run_config.json").write_text(json.dumps(vars(args), ensure_ascii=False, indent=2, default=str) + "\n", encoding="utf-8")
    write_report(run_dir / "evaluation_report.md", detail_rows, summary_rows, args)
    print(f"Wrote RL environment evaluation: {run_dir}")
    print(f"Wrote per-trial CSV: {run_dir / 'per_trial_metrics.csv'}")
    print(f"Wrote summary CSV: {run_dir / 'summary_metrics.csv'}")
    print(f"Wrote report: {run_dir / 'evaluation_report.md'}")


if __name__ == "__main__":
    main()
