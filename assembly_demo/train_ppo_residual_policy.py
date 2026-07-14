#!/usr/bin/env python3
"""Train and select the best PPO residual grasp policy.

This script is the training entrypoint. Demo scripts are inference/evaluation
entrypoints. The policy learns a visual XYZ residual -> grasp XYZ correction
mapping on randomized offset/noise samples, validates after every epoch, and
saves the best epoch by validation RMSE.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
from pathlib import Path
import shutil
import time

import numpy as np

from hex_frame_assembly_demo import DEFAULT_POLICY_PATH, PPOResidualPolicy, VISION_NOISE_STD


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_TRAIN_ROOT = ROOT / "assembly_demo" / "output" / "policies" / "ppo_training"
DEFAULT_BEST_POLICY = ROOT / "assembly_demo" / "output" / "policies" / "ppo_best_policy.npz"


def make_run_dir(base_dir: Path) -> Path:
    run_dir = base_dir / time.strftime("%Y%m%d_%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)
    return run_dir


def evaluate_policy(
    policy: PPOResidualPolicy,
    rng: np.random.Generator,
    episodes: int,
    max_offset: float,
) -> dict[str, float]:
    true_offsets = rng.uniform(-max_offset, max_offset, size=(episodes, 3))
    observations = true_offsets + rng.normal(0.0, VISION_NOISE_STD, size=(episodes, 3))
    actions = np.vstack([policy.act(obs) for obs in observations])
    residuals = true_offsets - actions
    residual_norms = np.linalg.norm(residuals, axis=1)
    rewards = -np.sum(residuals * residuals, axis=1)
    return {
        "validation_reward_mean": float(np.mean(rewards)),
        "validation_rmse_m": float(np.sqrt(np.mean(residuals * residuals))),
        "validation_residual_mean_m": float(np.mean(residual_norms)),
        "validation_residual_p95_m": float(np.percentile(residual_norms, 95)),
        "validation_success_rate_2cm": float(np.mean(residual_norms <= 0.02)),
    }


def write_metrics(path: Path, rows: list[dict[str, float | int | str]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = list(rows[0]) if rows else ["epoch"]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def write_training_chart(rows: list[dict[str, float | int | str]], path: Path) -> Path:
    try:
        os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        epochs = [int(row["epoch"]) for row in rows]
        rmse = [float(row["validation_rmse_m"]) for row in rows]
        reward = [float(row["validation_reward_mean"]) for row in rows]
        fig, ax1 = plt.subplots(figsize=(8.4, 4.8), dpi=160)
        ax1.plot(epochs, rmse, marker="o", color="#2f6f9f", label="validation RMSE")
        ax1.set_xlabel("PPO epoch")
        ax1.set_ylabel("validation RMSE (m)", color="#2f6f9f")
        ax1.tick_params(axis="y", labelcolor="#2f6f9f")
        ax1.grid(alpha=0.25)
        ax2 = ax1.twinx()
        ax2.plot(epochs, reward, marker="s", color="#b45f30", label="validation reward")
        ax2.set_ylabel("validation reward", color="#b45f30")
        ax2.tick_params(axis="y", labelcolor="#b45f30")
        fig.suptitle("PPO Residual Policy Training")
        fig.tight_layout()
        fig.savefig(path)
        plt.close(fig)
        return path
    except Exception:
        svg_path = path.with_suffix(".svg")
        width, height = 820, 430
        rmse_values = [float(row["validation_rmse_m"]) for row in rows]
        max_rmse = max(rmse_values) if rmse_values else 1.0
        parts = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
            '<rect width="100%" height="100%" fill="#fff"/>',
            '<text x="36" y="38" font-family="Arial" font-size="22" font-weight="700">PPO Residual Policy Training</text>',
            '<text x="36" y="62" font-family="Arial" font-size="14" fill="#555">Validation RMSE per epoch, lower is better</text>',
        ]
        if rows:
            x0, y0, plot_w, plot_h = 70, 360, 700, 250
            parts.append(f'<line x1="{x0}" y1="{y0}" x2="{x0 + plot_w}" y2="{y0}" stroke="#333"/>')
            parts.append(f'<line x1="{x0}" y1="{y0}" x2="{x0}" y2="{y0 - plot_h}" stroke="#333"/>')
            points = []
            for index, value in enumerate(rmse_values):
                x = x0 + (plot_w * index / max(1, len(rmse_values) - 1))
                y = y0 - (plot_h * value / max_rmse)
                points.append(f"{x:.1f},{y:.1f}")
                parts.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="4" fill="#2f6f9f"/>')
            parts.append(f'<polyline points="{" ".join(points)}" fill="none" stroke="#2f6f9f" stroke-width="2"/>')
        parts.append("</svg>")
        svg_path.write_text("\n".join(parts), encoding="utf-8")
        return svg_path


def write_report(run_dir: Path, rows: list[dict[str, float | int | str]], best_row: dict[str, float | int | str], chart_path: Path, args: argparse.Namespace) -> None:
    lines = [
        "# PPO Residual Policy Training Report",
        "",
        "## Setup",
        "",
        f"- epochs: `{args.epochs}`",
        f"- episodes per epoch: `{args.episodes}`",
        f"- validation episodes: `{args.validation_episodes}`",
        f"- max offset: `{args.max_offset:.3f} m`",
        f"- best epoch: `{best_row['epoch']}`",
        f"- best validation RMSE: `{float(best_row['validation_rmse_m']):.6f} m`",
        f"- best policy: `{args.best_policy_path}`",
        f"- default inference policy copy: `{args.policy_path}`",
        "",
        f"Chart: `{chart_path}`",
        "",
        "## Metrics",
        "",
        "| epoch | train reward | validation reward | validation RMSE (m) | residual mean (m) | residual p95 (m) | success <=2cm |",
        "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for row in rows:
        lines.append(
            "| {epoch} | {train_reward_mean:.6f} | {validation_reward_mean:.6f} | {validation_rmse_m:.6f} | {validation_residual_mean_m:.6f} | {validation_residual_p95_m:.6f} | {validation_success_rate_2cm:.3f} |".format(
                **row
            )
        )
    (run_dir / "training_report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="Train PPO residual policy and save the best epoch.")
    parser.add_argument("--epochs", type=int, default=40)
    parser.add_argument("--episodes", type=int, default=512)
    parser.add_argument("--validation-episodes", type=int, default=2048)
    parser.add_argument("--max-offset", type=float, default=0.32)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--continue-policy", action="store_true", help="Continue from --policy-path instead of starting from identity.")
    parser.add_argument("--policy-path", type=Path, default=DEFAULT_POLICY_PATH, help="Default policy path used by inference scripts.")
    parser.add_argument("--best-policy-path", type=Path, default=DEFAULT_BEST_POLICY)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_TRAIN_ROOT)
    args = parser.parse_args()

    run_dir = make_run_dir(args.output_dir.resolve())
    epoch_dir = run_dir / "epoch_policies"
    epoch_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(args.seed)
    eval_rng = np.random.default_rng(args.seed + 100003)
    policy = PPOResidualPolicy.load(args.policy_path) if args.continue_policy else PPOResidualPolicy()

    rows: list[dict[str, float | int | str]] = []
    best_row: dict[str, float | int | str] | None = None
    best_epoch_policy = epoch_dir / "epoch_000.npz"

    for epoch in range(1, args.epochs + 1):
        policy.train(rng, episodes=args.episodes, noise_std=VISION_NOISE_STD, max_offset=args.max_offset, epochs=1)
        eval_metrics = evaluate_policy(policy, eval_rng, args.validation_episodes, args.max_offset)
        epoch_policy_path = epoch_dir / f"epoch_{epoch:03d}.npz"
        policy.save(epoch_policy_path)
        row: dict[str, float | int | str] = {
            "epoch": epoch,
            "epochs_trained_total": policy.epochs_trained,
            "train_reward_mean": policy.reward_mean,
            **eval_metrics,
            "policy_path": str(epoch_policy_path),
        }
        rows.append(row)
        if best_row is None or float(row["validation_rmse_m"]) < float(best_row["validation_rmse_m"]):
            best_row = row
            best_epoch_policy = epoch_policy_path
        print(
            f"epoch {epoch:03d}/{args.epochs}: "
            f"val_rmse={float(row['validation_rmse_m']):.6f} m, "
            f"val_reward={float(row['validation_reward_mean']):.6f}"
        )

    assert best_row is not None
    args.best_policy_path.parent.mkdir(parents=True, exist_ok=True)
    args.policy_path.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(best_epoch_policy, args.best_policy_path)
    shutil.copy2(best_epoch_policy, args.policy_path)
    metrics_path = run_dir / "training_metrics.csv"
    write_metrics(metrics_path, rows)
    best_summary = {
        "best_epoch": int(best_row["epoch"]),
        "best_epoch_policy": str(best_epoch_policy),
        "best_policy_path": str(args.best_policy_path),
        "default_inference_policy_path": str(args.policy_path),
        "best_metrics": best_row,
    }
    (run_dir / "best_policy_summary.json").write_text(json.dumps(best_summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    chart_path = write_training_chart(rows, run_dir / "training_metrics.png")
    write_report(run_dir, rows, best_row, chart_path, args)
    print(f"Wrote PPO training run: {run_dir}")
    print(f"Wrote metrics CSV: {metrics_path}")
    print(f"Wrote chart: {chart_path}")
    print(f"Wrote report: {run_dir / 'training_report.md'}")
    print(f"Best epoch: {best_row['epoch']}")
    print(f"Best policy copied to: {args.best_policy_path}")
    print(f"Default inference policy updated: {args.policy_path}")


if __name__ == "__main__":
    main()

