# Sub-Team Visualization, Debugging & Benchmarking Guide

Use the right location inside `optimus_eval` depending on what you are building:

1. **ROS 2 visualization / debug nodes (`ros2 run optimus_eval <name>`):**
   - Put the Python module under `src/optimus_eval/optimus_eval/` (or a subpackage like `optimus_eval/viz/`) and register its entry point in `console_scripts` inside `src/optimus_eval/setup.py`.
   - **Rule of thumb:** Keep core node-owned RViz topics (`/environment/markers`, `/planning/path_viz`, `/perception/debug_image`) inside `optimus_perception` / `optimus_planning` per `docs/design/v2/architecture.md`. Put extra debug/comparison visualizers (especially anything touching `/ground_truth/odom`, like live tracking-error arrows or multi-run overlays) in `optimus_eval/optimus_eval/`.

2. **Standalone Python scripts (offline bag analyzers, matplotlib plotters, benchmark sweeps):**
   - Put them under the matching subfolder below and run them directly (`python3 src/optimus_eval/benchmarks/...`), since `setup.py` only installs `benchmarks/README.md` into `share/`:
     - `control/` — controller step-response scripts, tracking error vs. `/ground_truth/odom` benchmarks, `safe` / `fast` / `turbo` sweeps.
     - `planning/` — FSM transition timelines, S-curve curvature/clearance checks, trajectory horizon inspectors.
     - `perception/` — lane/obstacle precision/recall evaluators over MCAP rosbags (`scripts/replay_bag.sh`).

3. **RViz2 & PlotJuggler layouts (`.rviz` / `.xml`):**
   - Save them in `src/optimus_eval/rviz/` and `src/optimus_eval/plotjuggler/` — both directories are glob-installed into `share/optimus_eval/` by `setup.py`.
