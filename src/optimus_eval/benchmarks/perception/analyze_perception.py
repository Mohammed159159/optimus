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

"""Offline Perception benchmark: lane error, latency, and obstacle precision/recall."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
from typing import List


def _ensure_imports() -> None:
    bench_dir = str(Path(__file__).resolve().parents[1])
    pkg_dir = str(Path(__file__).resolve().parents[2])
    for d in (bench_dir, pkg_dir):
        if d not in sys.path:
            sys.path.insert(0, d)


def _save_plot(
    out_path: Path,
    lane_t: List[float],
    lat_errs: List[float],
    head_errs: List[float],
    confs: List[float],
) -> None:
    import matplotlib

    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    axes[0].plot(lane_t, lat_errs, label='Lane lateral error [m]')
    axes[0].axhline(0.0, color='k', linestyle=':', alpha=0.5)
    axes[0].set_ylabel('Lateral Err [m]')
    axes[0].set_title('Perception Benchmark: Lane Error & Confidence vs Ground Truth')
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(lane_t, head_errs, 'g-', label='Lane heading error [rad]')
    axes[1].axhline(0.0, color='k', linestyle=':', alpha=0.5)
    axes[1].set_ylabel('Heading Err [rad]')
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(lane_t, confs, 'm-', label='Confidence')
    axes[2].set_ylabel('Confidence')
    axes[2].set_xlabel('Bag Time [s]')
    axes[2].set_ylim(-0.05, 1.05)
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def analyze(args: argparse.Namespace) -> None:
    """Analyze a recorded rosbag2 for Perception lane & obstacle accuracy."""
    _ensure_imports()
    from bag_reader import find_nearest_by_time, read_bag_topics, yaw_from_quaternion
    from optimus_eval.metrics import (
        compute_gt_lane_error,
        match_obstacles_frame,
        ObstacleBox,
        summarize_lane_perception,
        summarize_obstacle_perception,
        TASK2_GT_OBSTACLES,
        wrap_to_pi,
    )

    gt_t: List[float] = []
    gt_poses: List[tuple] = []
    lane_msgs: List[tuple] = []
    env_msgs: List[tuple] = []

    topics = ['/ground_truth/odom', '/perception/lane_state', '/environment/state']
    for topic, t_s, msg in read_bag_topics(args.bag, topics):
        if topic == '/ground_truth/odom':
            pos = msg.pose.pose.position
            ori = msg.pose.pose.orientation
            gt_t.append(t_s)
            gt_poses.append((float(pos.x), float(pos.y), yaw_from_quaternion(
                ori.x, ori.y, ori.z, ori.w
            )))
        elif topic == '/perception/lane_state':
            stamp_s = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            lane_msgs.append((t_s, stamp_s, msg))
        elif topic == '/environment/state':
            env_msgs.append((t_s, msg))

    t0 = gt_t[0] if gt_t else 0.0
    lane_t: List[float] = []
    est_lat: List[float] = []
    gt_lat: List[float] = []
    est_head: List[float] = []
    gt_head: List[float] = []
    confs: List[float] = []
    latencies: List[float] = []
    lat_errs_plot: List[float] = []
    head_errs_plot: List[float] = []

    for rx_s, stamp_s, msg in lane_msgs:
        query_t = stamp_s if stamp_s > 0.0 else rx_s
        gt = find_nearest_by_time(gt_t, gt_poses, query_t, max_dt_s=0.15)
        if gt is None:
            continue
        g_lat, g_head, _ = compute_gt_lane_error(
            gt[0], gt[1], gt[2], task=args.task, lane_width=args.lane_width
        )
        e_lat = float(msg.lateral_error)
        e_head = float(msg.heading_error)
        lane_t.append(rx_s - t0)
        est_lat.append(e_lat)
        gt_lat.append(g_lat)
        est_head.append(e_head)
        gt_head.append(g_head)
        confs.append(float(msg.confidence))
        lat_errs_plot.append(e_lat - g_lat)
        head_errs_plot.append(wrap_to_pi(e_head - g_head))
        if stamp_s > 0.0 and rx_s >= stamp_s:
            latencies.append(rx_s - stamp_s)

    lane_summary = summarize_lane_perception(
        est_lat,
        gt_lat,
        est_head,
        gt_head,
        confs,
        latencies,
        min_confidence=args.min_confidence,
    )

    matches = []
    if args.task == 2:
        for rx_s, env_msg in env_msgs:
            gt = find_nearest_by_time(gt_t, gt_poses, rx_s, max_dt_s=0.15)
            if gt is None:
                continue
            gt_x = gt[0]
            gt_visible = [
                o for o in TASK2_GT_OBSTACLES if -0.50 <= (o.x_front - gt_x) <= 3.50
            ]
            preds = [
                ObstacleBox(
                    x_front=float(o.x_front),
                    length=float(o.length),
                    y_center=float(o.y_center),
                    width=float(o.width),
                    lane_id=int(o.lane_id),
                    confirmed=bool(o.confirmed),
                )
                for o in env_msg.tracked_obstacles
            ]
            matches.append(match_obstacles_frame(preds, gt_visible, match_dist_m=args.match_dist))
    obs_summary = summarize_obstacle_perception(matches)

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    payload = {'lane': asdict(lane_summary), 'obstacles': asdict(obs_summary)}
    summary_path = out_dir / 'perception_summary.json'
    summary_path.write_text(json.dumps(payload, indent=2), encoding='utf-8')

    print('=== Perception Benchmark Summary ===')
    print(f'Bag:                   {args.bag}')
    print(f'Lane Samples:          {lane_summary.sample_count}')
    print(f'Valid Frame Ratio:     {lane_summary.valid_frame_ratio:.3f}')
    print(f'Lane Lateral RMSE:     {lane_summary.rms_lateral_err_m:.4f} m')
    print(f'Lane Heading RMSE:     {lane_summary.rms_heading_err_rad:.4f} rad')
    print(f'Mean / P95 Latency:    {lane_summary.mean_latency_ms:.1f} / '
          f'{lane_summary.p95_latency_ms:.1f} ms')
    print(f'Obstacle P / R / F1:   {obs_summary.precision:.3f} / {obs_summary.recall:.3f} / '
          f'{obs_summary.f1:.3f} (TP={obs_summary.tp}, FP={obs_summary.fp}, FN={obs_summary.fn})')
    print(f'Summary JSON:          {summary_path}')

    if not args.no_plot and lane_t:
        plot_path = out_dir / 'perception_analysis.png'
        _save_plot(plot_path, lane_t, lat_errs_plot, head_errs_plot, confs)
        print(f'Plot PNG:              {plot_path}')


def build_parser() -> argparse.ArgumentParser:
    """Create CLI argument parser."""
    parser = argparse.ArgumentParser(
        description='Analyze Perception lane & obstacle accuracy against /ground_truth/odom.'
    )
    parser.add_argument('--bag', required=True, help='Path to rosbag2 directory (MCAP/SQLite3)')
    parser.add_argument('--task', type=int, default=2, choices=[1, 2], help='Task mode (1 or 2)')
    parser.add_argument('--lane-width', type=float, default=0.40, help='Nominal lane width [m]')
    parser.add_argument('--match-dist', type=float, default=0.35, help='Obstacle match gate [m]')
    parser.add_argument(
        '--min-confidence', type=float, default=0.3, help='Min valid lane confidence'
    )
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
