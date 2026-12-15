#!/usr/bin/env python3
# Copyright 2026 Optimus Team
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""Offline Estimation benchmark: /odometry/filtered vs /ground_truth/odom."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
from typing import Any, Dict, List


def _ensure_imports() -> None:
    bench_dir = str(Path(__file__).resolve().parents[1])
    pkg_dir = str(Path(__file__).resolve().parents[2])
    for d in (bench_dir, pkg_dir):
        if d not in sys.path:
            sys.path.insert(0, d)


def _analyze_single_bag(bag_path: str) -> Dict[str, Any]:
    from bag_reader import find_nearest_by_time, read_bag_topics, yaw_from_quaternion
    from optimus_eval.metrics import (
        compute_estimation_error,
        EstimationSampleError,
        summarize_estimation_run,
    )

    gt_t: List[float] = []
    gt_states: List[tuple] = []
    est_samples: List[tuple] = []

    topics = ['/ground_truth/odom', '/odometry/filtered']
    t0 = None
    for topic, t_s, msg in read_bag_topics(bag_path, topics):
        if t0 is None:
            t0 = t_s
        rel_t = t_s - t0
        p = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)
        vx = float(msg.twist.twist.linear.x)
        vyaw = float(msg.twist.twist.angular.z)
        if topic == '/ground_truth/odom':
            gt_t.append(rel_t)
            gt_states.append((float(p.x), float(p.y), yaw, vx, vyaw))
        elif topic == '/odometry/filtered':
            pose_cov = (
                float(msg.pose.covariance[0]),
                float(msg.pose.covariance[7]),
                float(msg.pose.covariance[35]),
            )
            twist_cov = (
                float(msg.twist.covariance[0]),
                float(msg.twist.covariance[35]),
            )
            est_samples.append((rel_t, float(p.x), float(p.y), yaw, vx, vyaw, pose_cov, twist_cov))

    errors: List[EstimationSampleError] = []
    ts_list: List[float] = []
    err_xy_list: List[float] = []
    err_yaw_list: List[float] = []
    est_xy_path: List[tuple] = []
    gt_xy_path: List[tuple] = []

    for rel_t, ex, ey, eyaw, evx, evyaw, pcov, tcov in est_samples:
        gt = find_nearest_by_time(gt_t, gt_states, rel_t, max_dt_s=0.15)
        if gt is None:
            continue
        sample = compute_estimation_error(
            est_x=ex,
            est_y=ey,
            est_yaw=eyaw,
            gt_x=gt[0],
            gt_y=gt[1],
            gt_yaw=gt[2],
            est_vx=evx,
            est_vyaw=evyaw,
            gt_vx=gt[3],
            gt_vyaw=gt[4],
            pose_cov_diag=pcov,
            twist_cov_diag=tcov,
        )
        errors.append(sample)
        ts_list.append(rel_t)
        err_xy_list.append(sample.err_xy)
        err_yaw_list.append(sample.err_yaw)
        est_xy_path.append((ex, ey))
        gt_xy_path.append((gt[0], gt[1]))

    summary = summarize_estimation_run(errors)
    return {
        'summary': asdict(summary),
        't': ts_list,
        'err_xy': err_xy_list,
        'err_yaw': err_yaw_list,
        'est_xy': est_xy_path,
        'gt_xy': gt_xy_path,
    }


def _save_plot(out_path: Path, runs: List[Dict[str, Any]]) -> None:
    import matplotlib

    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, figsize=(10, 9))
    for idx, run in enumerate(runs):
        label = run['label']
        t = run['t']
        axes[0].plot(t, run['err_xy'], label=f'{label} XY err [m]')
        axes[1].plot(t, run['err_yaw'], label=f'{label} yaw err [rad]')
        if idx == 0 and run['gt_xy']:
            gx, gy = zip(*run['gt_xy'])
            axes[2].plot(gx, gy, 'k--', label='Ground Truth')
        if run['est_xy']:
            ex, ey = zip(*run['est_xy'])
            axes[2].plot(ex, ey, label=label)

    axes[0].set_ylabel('XY Error [m]')
    axes[0].set_title('Estimation Benchmark: /odometry/filtered vs /ground_truth/odom')
    axes[0].legend(loc='upper left')
    axes[0].grid(True, alpha=0.3)

    axes[1].set_ylabel('Yaw Error [rad]')
    axes[1].set_xlabel('Bag Time [s]')
    axes[1].legend(loc='upper left')
    axes[1].grid(True, alpha=0.3)

    axes[2].set_xlabel('odom x [m]')
    axes[2].set_ylabel('odom y [m]')
    axes[2].legend(loc='upper left')
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def analyze(args: argparse.Namespace) -> None:
    """Analyze one or more rosbag2 runs for state estimation accuracy."""
    _ensure_imports()
    labels = args.labels if args.labels else [Path(b).name for b in args.bags]
    if len(labels) != len(args.bags):
        raise SystemExit('--labels count must match --bags count')

    runs: List[Dict[str, Any]] = []
    for bag, label in zip(args.bags, labels):
        data = _analyze_single_bag(bag)
        data['label'] = label
        data['bag'] = bag
        runs.append(data)

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    summary_payload = [
        {'label': r['label'], 'bag': r['bag'], **r['summary']} for r in runs
    ]
    summary_path = out_dir / 'estimation_summary.json'
    summary_path.write_text(json.dumps(summary_payload, indent=2), encoding='utf-8')

    print('=== Estimation Benchmark Summary ===')
    header = (
        '| Label | Samples | RMSE XY [m] | Max XY [m] | RMSE Yaw [rad] | '
        'Max Yaw [rad] | Final Drift [m] | Cov Valid |'
    )
    print(header)
    print('|---|---|---|---|---|---|---|---|')
    for row in summary_payload:
        print(
            f"| {row['label']} | {row['sample_count']} | {row['rmse_xy_m']:.4f} | "
            f"{row['max_xy_m']:.4f} | {row['rmse_yaw_rad']:.4f} | "
            f"{row['max_yaw_rad']:.4f} | {row['final_drift_xy_m']:.4f} | "
            f"{row['cov_valid_ratio']:.2f} |"
        )
    print(f'Summary JSON: {summary_path}')

    if not args.no_plot and any(r['t'] for r in runs):
        plot_path = out_dir / 'estimation_analysis.png'
        _save_plot(plot_path, runs)
        print(f'Plot PNG:     {plot_path}')


def build_parser() -> argparse.ArgumentParser:
    """Create CLI argument parser."""
    parser = argparse.ArgumentParser(
        description='Analyze /odometry/filtered vs /ground_truth/odom from rosbag2 runs.'
    )
    parser.add_argument('--bags', nargs='+', required=True, help='One or more rosbag2 paths')
    parser.add_argument('--labels', nargs='*', help='Optional labels matching --bags')
    parser.add_argument('--out-dir', default='.', help='Output directory for JSON and PNG')
    parser.add_argument('--no-plot', action='store_true', help='Skip saving PNG figure')
    return parser


def main() -> None:
    """CLI entry point."""
    parser = build_parser()
    args = parser.parse_args()
    analyze(args)


if __name__ == '__main__':
    main()
