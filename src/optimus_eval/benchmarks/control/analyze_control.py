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

"""Offline Control benchmark: tracking error vs /ground_truth/odom & multi-run sweeps."""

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
        compute_tracking_error,
        summarize_control_run,
        TrajPoint,
    )

    latest_points: List[TrajPoint] = []
    cmd_t: List[float] = []
    cmd_vw: List[tuple] = []
    odom_samples = []

    topics = ['/ground_truth/odom', '/planning/trajectory', '/cmd_vel_nav']
    t0 = None
    for topic, t_s, msg in read_bag_topics(bag_path, topics):
        if t0 is None:
            t0 = t_s
        rel_t = t_s - t0
        if topic == '/planning/trajectory':
            if msg.mode == 0 or not msg.points:
                latest_points = []
            else:
                latest_points = [
                    TrajPoint(
                        x=float(p.x),
                        y=float(p.y),
                        theta=float(p.theta),
                        v=float(p.v),
                        omega=float(p.omega),
                        curvature=float(p.curvature),
                        left_bound=float(p.left_bound),
                        right_bound=float(p.right_bound),
                        t_from_start=float(p.t_from_start),
                    )
                    for p in msg.points
                ]
        elif topic == '/cmd_vel_nav':
            cmd_t.append(rel_t)
            cmd_vw.append((float(msg.linear.x), float(msg.angular.z)))
        elif topic == '/ground_truth/odom' and latest_points:
            pos = msg.pose.pose.position
            ori = msg.pose.pose.orientation
            yaw = yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)
            odom_samples.append((rel_t, float(pos.x), float(pos.y), yaw, list(latest_points)))

    e_y_list: List[float] = []
    e_psi_list: List[float] = []
    v_cmd_list: List[float] = []
    v_ref_list: List[float] = []
    omega_cmd_list: List[float] = []
    ts_list: List[float] = []
    xy_list: List[tuple] = []

    for rel_t, gx, gy, gyaw, pts in odom_samples:
        err = compute_tracking_error(gx, gy, gyaw, pts)
        if err is None:
            continue
        cmd = find_nearest_by_time(cmd_t, cmd_vw, rel_t, max_dt_s=0.25)
        vc, wc = cmd if cmd is not None else (err.v_ref, 0.0)
        ts_list.append(rel_t)
        xy_list.append((gx, gy))
        e_y_list.append(err.e_y)
        e_psi_list.append(err.e_psi)
        v_cmd_list.append(vc)
        v_ref_list.append(err.v_ref)
        omega_cmd_list.append(wc)

    summary = summarize_control_run(
        e_y_list, e_psi_list, v_cmd_list, v_ref_list, omega_cmd_list, ts_list
    )
    return {
        'summary': asdict(summary),
        't': ts_list,
        'xy': xy_list,
        'e_y': e_y_list,
        'e_psi': e_psi_list,
        'v_cmd': v_cmd_list,
        'v_ref': v_ref_list,
        'omega_cmd': omega_cmd_list,
    }


def _save_plot(out_path: Path, runs: List[Dict[str, Any]]) -> None:
    import matplotlib

    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, figsize=(10, 9))
    for run in runs:
        label = run['label']
        t = run['t']
        axes[0].plot(t, run['e_y'], label=f'{label} e_y [m]')
        axes[1].plot(t, run['v_cmd'], label=f'{label} v_cmd [m/s]')
        if run['xy']:
            xs, ys = zip(*run['xy'])
            axes[2].plot(xs, ys, label=label)

    axes[0].set_ylabel('Lateral Error e_y [m]')
    axes[0].set_title('Control Benchmark: Tracking Error, Speed & Trajectory')
    axes[0].legend(loc='upper right')
    axes[0].grid(True, alpha=0.3)

    axes[1].set_ylabel('Linear Speed [m/s]')
    axes[1].set_xlabel('Bag Time [s]')
    axes[1].legend(loc='upper right')
    axes[1].grid(True, alpha=0.3)

    axes[2].set_xlabel('odom x [m]')
    axes[2].set_ylabel('odom y [m]')
    axes[2].legend(loc='upper right')
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def analyze(args: argparse.Namespace) -> None:
    """Analyze one or more rosbag2 recordings for Control performance."""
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
    summary_path = out_dir / 'control_summary.json'
    summary_path.write_text(json.dumps(summary_payload, indent=2), encoding='utf-8')

    print('=== Control Benchmark Summary ===')
    header = (
        '| Label | Samples | RMS e_y [m] | Max |e_y| [m] | '
        'RMS e_psi [rad] | RMS v_err [m/s] | Max v [m/s] | Max |w| [rad/s] |'
    )
    print(header)
    print('|---|---|---|---|---|---|---|---|')
    for row in summary_payload:
        print(
            f"| {row['label']} | {row['sample_count']} | {row['rms_e_y_m']:.4f} | "
            f"{row['max_abs_e_y_m']:.4f} | {row['rms_e_psi_rad']:.4f} | "
            f"{row['rms_v_err_mps']:.4f} | {row['max_v_mps']:.3f} | "
            f"{row['max_abs_omega_rps']:.3f} |"
        )
    print(f'Summary JSON: {summary_path}')

    if not args.no_plot and any(r['t'] for r in runs):
        plot_path = out_dir / 'control_analysis.png'
        _save_plot(plot_path, runs)
        print(f'Plot PNG:     {plot_path}')


def build_parser() -> argparse.ArgumentParser:
    """Create CLI argument parser."""
    parser = argparse.ArgumentParser(
        description='Analyze control tracking error & actuation from one or more rosbag2 runs.'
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
