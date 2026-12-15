# Debug RViz2 Configurations

Launch any layout with automatic simulation/wall-time detection via:

```bash
./scripts/rviz.sh            # interactive picker
./scripts/rviz.sh e2e_debug  # direct launch
```

| Layout | Purpose | Key Topics |
|---|---|---|
| `e2e_debug.rviz` | Default full-stack E2E view (`rviz:=true` in `sim_bringup.launch.py`) | `TF`, `/odometry/filtered`, `/ground_truth/odom`, `/planning/path_viz`, `/environment/markers`, `/perception/debug_image` |
| `perception_debug.rviz` | Perception & camera inspection | `TF`, `/environment/markers`, `/eval/debug_markers`, `/perception/debug_image`, `/camera/image_raw` |
| `perception_world_model.rviz` | 3D world-model lanes, obstacles, and EKF pose | `/environment/markers`, `/odometry/filtered` |
| `planning_debug.rviz` | Mission FSM & local trajectory inspection | `TF`, `/planning/path_viz`, `/environment/markers`, `/eval/debug_markers` |
| `control_debug.rviz` | Trajectory tracking vs. ground truth | `TF`, `/planning/path_viz`, `/ground_truth/odom`, `/eval/debug_markers` |
| `estimation_debug.rviz` | EKF vs. ground-truth odometry | `TF`, `/odometry/filtered`, `/ground_truth/odom`, `/eval/debug_markers` |
