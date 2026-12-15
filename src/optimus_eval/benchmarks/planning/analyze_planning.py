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

"""Offline Planning benchmark: FSM transition timeline, curvature, and corridor check."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
from typing import Dict, List

STATE_NAMES: Dict[int, str] = {
    0: 'IDLE',
    1: 'READY',
    2: 'STOPPED',
    3: 'ERROR',
    4: 'FOLLOW_RIGHT',
    5: 'SWITCH_LEFT',
    6: 'FOLLOW_LEFT',
    7: 'SWITCH_RIGHT',
    8: 'FINISH',
}


def _ensure_imports() -> None:
    bench_dir = str(Path(__file__).resolve().parents[1])
    pkg_dir = str(Path(__file__).resolve().parents[2])
    for d in (bench_dir, pkg_dir):
        if d not in sys.path:
            sys.path.insert(0, d)


def _save_plot(
    out_path: Path,
    status_t: List[float],
    status_state: List[int],
    status_s: List[float],
    traj_t: List[float],
    traj_kappa: List[float],
    traj_speed: List[float],
    traj_margin: List[float],
) -> None:
    import matplotlib

    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    axes[0].step(status_t, status_state, where='post', label='FSM State')
    axes[0].set_ylabel('State ID')
    axes[0].set_title('Planning Benchmark: FSM, Curvature & Corridor Feasibility')
    axes[0].grid(True, alpha=0.3)
    ax0_r = axes[0].twinx()
    ax0_r.plot(status_t, status_s, 'g--', label='progress_s [m]')
    ax0_r.set_ylabel('progress_s [m]', color='g')

    axes[1].plot(traj_t, traj_kappa, label='Peak |kappa| [1/m]')
    axes[1].set_ylabel('Peak |kappa| [1/m]')
    axes[1].grid(True, alpha=0.3)
    ax1_r = axes[1].twinx()
    ax1_r.plot(traj_t, traj_speed, 'r--', label='target_speed [m/s]')
    ax1_r.set_ylabel('Speed [m/s]', color='r')

    axes[2].plot(traj_t, traj_margin, label='Min corridor margin [m]')
    axes[2].axhline(0.0, color='r', linestyle=':', label='Feasibility limit (0.0 m)')
    axes[2].set_ylabel('Margin [m]')
    axes[2].set_xlabel('Bag Time [s]')
    axes[2].legend(loc='upper right')
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def analyze(args: argparse.Namespace) -> None:
    """Analyze a recorded MCAP/SQLite3 bag for Planning metrics and plots."""
    _ensure_imports()
    from bag_reader import read_bag_topics
    from optimus_eval.metrics import (
        evaluate_trajectory_horizon,
        FsmTransition,
        summarize_planning_run,
        TrajPoint,
    )

    transitions: List[FsmTransition] = []
    horizons = []
    last_state = None
    t0 = None
    status_t: List[float] = []
    status_state: List[int] = []
    status_s: List[float] = []
    traj_t: List[float] = []
    traj_kappa: List[float] = []
    traj_speed: List[float] = []
    traj_margin: List[float] = []

    for topic, t_s, msg in read_bag_topics(args.bag, ['/mission/status', '/planning/trajectory']):
        if t0 is None:
            t0 = t_s
        rel_t = t_s - t0
        if topic == '/mission/status':
            st = int(msg.state)
            status_t.append(rel_t)
            status_state.append(st)
            status_s.append(float(msg.progress_s))
            if st != last_state:
                last_state = st
                transitions.append(
                    FsmTransition(
                        t_s=rel_t,
                        state_id=st,
                        state_name=STATE_NAMES.get(st, f'STATE_{st}'),
                        progress_s=float(msg.progress_s),
                        status_message=str(msg.status_message),
                    )
                )
        elif topic == '/planning/trajectory':
            pts = [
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
            hm = evaluate_trajectory_horizon(
                pts, robot_width=args.robot_width, safety_margin=args.safety_margin
            )
            horizons.append(hm)
            if hm.num_points > 0:
                traj_t.append(rel_t)
                traj_kappa.append(hm.peak_abs_curvature)
                traj_speed.append(float(msg.target_speed))
                traj_margin.append(hm.min_corridor_margin_m)

    summary = summarize_planning_run(transitions, horizons, task=args.task)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    summary_path = out_dir / 'planning_summary.json'
    summary_path.write_text(json.dumps(asdict(summary), indent=2), encoding='utf-8')

    print('=== Planning Benchmark Summary ===')
    print(f'Bag:                 {args.bag}')
    print(f'Task:                {summary.task}')
    print(f'FSM Trace:           {" -> ".join(summary.observed_states) or "(none)"}')
    print(f'Sequence Verdict:    {"PASS" if summary.expected_sequence_ok else "FAIL"}')
    print(f'Lane Switches:       {summary.num_switches}')
    print(f'Peak |curvature|:    {summary.peak_curvature:.4f} 1/m')
    print(f'Min Corridor Margin: {summary.min_corridor_margin_m:.4f} m')
    print(f'Infeasible Horizons: {summary.infeasible_horizons}')
    print(f'Elapsed:             {summary.elapsed_s:.2f} s')
    print(f'Summary JSON:        {summary_path}')

    if not args.no_plot and status_t and traj_t:
        plot_path = out_dir / 'planning_analysis.png'
        _save_plot(
            plot_path,
            status_t,
            status_state,
            status_s,
            traj_t,
            traj_kappa,
            traj_speed,
            traj_margin,
        )
        print(f'Plot PNG:            {plot_path}')


def build_parser() -> argparse.ArgumentParser:
    """Create CLI argument parser."""
    parser = argparse.ArgumentParser(
        description='Analyze /mission/status and /planning/trajectory from a rosbag2 recording.'
    )
    parser.add_argument('--bag', required=True, help='Path to rosbag2 directory (MCAP/SQLite3)')
    parser.add_argument('--task', type=int, default=2, choices=[1, 2], help='Task mode (1 or 2)')
    parser.add_argument('--robot-width', type=float, default=0.24, help='Chassis width [m]')
    parser.add_argument('--safety-margin', type=float, default=0.02, help='Safety margin [m]')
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
