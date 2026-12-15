# Sub-Team Visualization, Debugging & Benchmarking Guide

Use the right location inside `optimus_eval` depending on what you are building:

1. **ROS 2 visualization / debug nodes (`ros2 run optimus_eval <name>`):**
   - `sim_evaluator_node` — Ground-truth outer-tape, obstacle-collision, and finish-timing evaluator (`/eval/*` + `[SCORECARD]`).
   - `sim_hud_node` — Live PyQt5 arcade scoreboard HUD.
   - `debug_viz_node` — Live Control (`e_y`, `e_psi`), Planning (`peak_curvature`, `min_corridor_margin`), Perception (`lane_err_y`, `lane_err_psi`), and Estimation (`estimation_err_xy`, `estimation_err_yaw`) metrics + `/eval/debug_markers` (`MarkerArray` tracking-error/estimation-error arrows, corridor walls, GT & filtered trails, Task 2 GT obstacle boxes).

2. **Recording benchmark bags (`benchmarks/record_eval_bag.sh`):**
   Record an MCAP bag with all topics needed by the offline analyzers (or select a single subsystem preset):
   ```bash
   # Record all Planning + Control + Perception + Estimation + /eval/* topics:
   ./src/optimus_eval/benchmarks/record_eval_bag.sh --mode all --task 2

   # Or record only one subsystem (planning | control | perception | estimation):
   ./src/optimus_eval/benchmarks/record_eval_bag.sh --mode control --task 2 --out bags/safe
   ```
   *(For raw camera + depth + IMU bags used in `dev_mode:=perception_bag` replay, use `./scripts/record_bag.sh`.)*

3. **Standalone Python scripts (offline bag analyzers, matplotlib plotters, benchmark sweeps):**
   Source ROS 2 Humble and your workspace (`source /opt/ros/humble/setup.bash && source install/setup.bash`), then run directly:
   - **Planning (`benchmarks/planning/analyze_planning.py`):**
     ```bash
     python3 src/optimus_eval/benchmarks/planning/analyze_planning.py \
       --bag bags/<run_dir> --task 2 --out-dir /tmp/eval_planning
     ```
   - **Control (`benchmarks/control/analyze_control.py`):**
     ```bash
     python3 src/optimus_eval/benchmarks/control/analyze_control.py \
       --bags bags/safe bags/fast bags/turbo --labels safe fast turbo \
       --out-dir /tmp/eval_control
     ```
   - **Perception (`benchmarks/perception/analyze_perception.py`):**
     ```bash
     python3 src/optimus_eval/benchmarks/perception/analyze_perception.py \
       --bag bags/<run_dir> --task 2 --out-dir /tmp/eval_perception
     ```
   - **Estimation (`benchmarks/estimation/analyze_estimation.py`):**
     ```bash
     python3 src/optimus_eval/benchmarks/estimation/analyze_estimation.py \
       --bags bags/ekf_rl bags/wheel_only --labels ekf_rl wheel_only \
       --out-dir /tmp/eval_estimation
     ```

4. **RViz2 & PlotJuggler layouts (`.rviz` / `.xml`):**
   - Installed into `share/optimus_eval/rviz/` and `share/optimus_eval/plotjuggler/`:
     - `planning_debug.rviz`, `control_debug.rviz`, `perception_debug.rviz`, `estimation_debug.rviz`
     - `planning_debug.xml`, `control_debug.xml`, `perception_debug.xml`, `estimation_debug.xml`
