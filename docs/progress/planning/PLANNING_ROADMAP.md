# Optimus Planning Sub-Team — Implementation Roadmap

## Overview
This roadmap outlines the remaining implementation work for the Planning sub-team, based on the codebase analysis and `docs/progress/README.md` backlog. The Mission FSM is complete and tested; the focus now shifts to trajectory generation and integration with control.

---

## Phase 1: TrajectoryGeneratorBase Backends (P0 — 1-2 weeks)

### 1.1 `step_offset` Strategy (Lowest Complexity)
**Concept**: Generate a horizon of trajectory points with constant curvature, offset by a step function.

**Implementation**:
```python
class StepOffsetTracker(TrajectoryGeneratorBase):
    def generate(self, mode, target_speed, track_y_offset, track_heading, progress_s, lane_width):
        points = []
        horizon = 20  # number of points
        dt = 0.1  # time step
        
        for i in range(horizon):
            t = i * dt
            s = progress_s + target_speed * t  # assume constant speed
            
            # Base heading (track heading + small correction based on lateral offset)
            theta = track_heading  # simplified: hold track heading
            
            # Simple S-curve lateral offset toward opposite lane during switch
            if mode in (TrajectoryMode.SWITCH_LEFT, TrajectoryMode.SWITCH_RIGHT):
                # Width of S-curve is lane_width
                progress_along_switch = t * target_speed / lane_width
                y_offset = lane_width / 4.0 * (1 - math.cos(math.pi * progress_along_switch))
                if mode == TrajectoryMode.SWITCH_LEFT:
                    y_offset = -y_offset  # sign convention
            
            # Raw bounds: lane center +/- lane_width/2
            left_bound = track_y_offset - lane_width/2.0
            right_bound = track_y_offset + lane_width/2.0
            
            points.append(TrajectoryPointData(
                x=s,
                y=y_offset,
                theta=theta,
                v=target_speed,
                omega=0.0,
                curvature=0.0,
                left_bound=left_bound,
                right_bound=right_bound,
                t_from_start=t,
            ))
        
        return points
```

### 1.2 `cubic_spline` Strategy (Medium Complexity)
**Concept**: Cubic spline through waypoints anchored to lane centerline.

**Waypoints**:
- Start waypoint: robot position in track frame
- Intermediate waypoints along track horizon
- End waypoint: robot position + lane change offset (if switching)

**Implementation outline**:
```python
import numpy as np
from scipy.interpolate import CubicSpline

class CubicSplineTracker(TrajectoryGeneratorBase):
    def generate(self, mode, target_speed, track_y_offset, track_heading, progress_s, lane_width):
        horizon = 20
        dt = 0.1
        points = []
        
        # Build waypoints in odom frame
        waypoints = []
        
        # Start waypoint (robot position)
        waypoints.append([0.0, 0.0])  # [x, y] in track frame
        
        # Intermediate waypoints along track
        for i in range(1, horizon):
            t = i * dt
            x = target_speed * t  # progress along track
            # Add slight lateral variation for drivability
            y = 0.0
            waypoints.append([x, y])
        
        # If switching, add target lane waypoint
        if mode in (TrajectoryMode.SWITCH_LEFT, TrajectoryMode.SWITCH_RIGHT):
            # Target lane center is lane_width away
            waypoints[-1][1] = lane_width if mode == TrajectoryMode.SWITCH_LEFT else -lane_width
        
        # Fit cubic spline
        xs = [wp[0] for wp in waypoints]
        ys = [wp[1] for wp in waypoints]
        cs_x = CubicSpline(xs, ys)
        cs_y = CubicSpline(xs, ys)  # actually need separate splines or vector-valued
        
        # Generate points
        for i in range(horizon):
            t = i * dt
            x = target_speed * t
            y = cs_y(x)
            theta = np.arctan2(cs_y(target_speed * t + dt) - y, dt)  # derivative
            v = target_speed
            omega = v * np.cos(theta) / (... )  # curvature from derivative
            
            left_bound = track_y_offset - lane_width/2.0
            right_bound = track_y_offset + lane_width/2.0
            
            points.append(TrajectoryPointData(
                x=x, y=y, theta=theta, v=v, omega=omega,
                curvature=omega/v if v != 0 else 0.0,
                left_bound=left_bound, right_bound=right_bound,
                t_from_start=t,
            ))
        
        return points
```

### 1.3 `quintic_spline` Strategy (Highest Complexity - DEFAULT)
**Concept**: Quintic spline with continuous curvature and acceleration.

**Why quintic?**: Allows specifying boundary conditions on position, velocity, and acceleration at waypoints, enabling smooth S-curves for lane changes without sudden jerk.

**Boundary conditions** at each waypoint:
- Position `p`
- Velocity `v` (along spline tangent)
- Acceleration `a` (spline curvature derivative)

**Implementation**: Use `scpy.interpolate.BSpline` with degree=5, or implement custom quintic spline segments.

**Key difference from cubic**: Quintic can match both first and second derivative boundaries, essential for:
- Smooth velocity transitions
- Bounded jerk for passenger comfort
- Corridor-MPC feasibility (no sudden bound changes)

---

## Phase 2: behavior_planner_node Integration (P1 — 1 week)

### 2.1 Instantiate TrajectoryGeneratorBase

In `behavior_planner_node.__init__()`:
```python
# After the TODO line, add:
from optimus_planning.core.trajectory_generator_base import TrajectoryGeneratorBase

# Factory pattern
_generator_map = {
    'step_offset': StepOffsetTracker(),
    'cubic_spline': CubicSplineTracker(),
    'quintic_spline': QuinticSplineTracker(),
}
self._traj_generator = _generator_map.get(
    self._planner_algo, 
    QuinticSplineTracker()  # default
)
```

### 2.2 Populate traj.points[] in _plan_loop()

Modify the `_plan_loop()` method:
```python
def _plan_loop(self) -> None:
    # ... existing code ...
    
    # Generate trajectory using the backend
    traj_data = self._traj_generator.generate(
        mode=self._fsm.current_trajectory_mode(),
        target_speed=self._target_speed,
        track_y_offset=env.track_y_offset if env else 0.0,
        track_heading=env.track_heading if env else 0.0,
        progress_s=env.progress_s if env else 0.0,
        lane_width=env.lane_width if env else self.config.default_lane_width_m,
    )
    
    # Populate LocalTrajectory message
    traj = LocalTrajectory()
    traj.header.stamp = now_msg
    traj.header.frame_id = 'odom'
    traj.mode = int(self._fsm.current_trajectory_mode())
    traj.target_speed = (
        0.0
        if traj.mode in (LocalTrajectory.MODE_STOP, LocalTrajectory.MODE_FINISH)
        else self._target_speed
    )
    traj.points = [
        TrajectoryPoint()  # convert TrajectoryPointData -> msg
        for traj_data in traj_data
    ]
    
    self._traj_pub.publish(traj)
    
    # Publish RViz Path marker
    viz_path = Path()
    viz_path.header = traj.header
    for point_data in traj_data:
        p = Point()
        p.x = point_data.x
        p.y = point_data.y
        p.z = 0.0
        viz_path.positions.append(p)  # assuming PointStamped or Path uses Point
    self._path_viz_pub.publish(viz_path)
```

### 2.3 TrajectoryPoint.msg Conversion

The `optimus_interfaces/msg/LocalTrajectory.msg` uses `TrajectoryPoint[] points`. Need to check the `TrajectoryPoint` message definition.

---

## Phase 3: Control Integration (P2 — 2-3 weeks, Control sub-team)

### 3.1 TrackerBase Backends

Implement in `optimus_control/include/optimus_control/`:
- `pid_tracker.hpp/cpp` — P or PID control on cross-track error
- `stanley_tracker.hpp/cpp` — Stanley steering: `omega = v * kappa_ref + omega_fb` where `kappa_ref` is from trajectory curvature, `omega_fb` is cross-track error feedback
- `pure_pursuit_tracker.hpp/cpp` — Pure Pursuit: find lookahead point on trajectory, compute curvature = 2*sin(alpha)/lookahead_distance
- `corridor_mpc_tracker.hpp/cpp` — Optional OSQP/acados LTV-MPC consuming left_bound/right_bound minus `effectiveHalfWidth()`

### 3.2 VelocitySmoother Implementation

Complete the skeleton at `optimus_control/include/optimus_control/velocity_smoother.hpp`:
1. **Saturate** `(v, omega)` to `+/- limits.v_max` and `+/- limits.omega_max`
2. **Ramp velocity changes** using `limits.a_max * dt` and `limits.alpha_max * dt`
3. **PRE-deadband feedback rule**: Always store PRE-deadband ramped `(v, omega)` in `last_cmd_`; apply `limits.v_deadband` clamping ONLY to returned output

### 3.3 motion_controller_node Integration

Complete the C++ node:
1. **Instantiate TrackerBase subclass** from `controller_type_` parameter (`pid | stanley | pure_pursuit | mpc`)
2. **Enforce watchdog staleness check** against `latest_odom_->header.stamp` and `latest_traj_->header.stamp` using `now`
3. **Trajectory mode & empty guard**: Before tracker lookup, check MODE_STOP/POINTS.EMPTY: reset tracker + smoother, publishZeroCmd() immediately
4. **Active modes**: Run `TrackerBase::compute()` → `VelocitySmoother::smooth()` → publish

---

## Phase 4: Verification & Integration Day (P3 — 1 week)

### 4.1 Unit Tests
```bash
colcon test --packages-select optimus_planning optimus_control
# Should pass:
# - test_mission_fsm.py (26 tests)
# - test_tracker_core.cpp (GTest: wrapToPi, effectiveHalfWidth, VelocitySmoother)
```

### 4.2 Closed-Loop Gazebo Verification
```bash
# Task 1: Single lane keeping
colcon build --packages-select optimus_bringup
ros2 launch optimus_bringup sim_bringup.launch.py dev_mode:=planning_only task:=1

# Task 2: Two-lane with obstacles
ros2 launch optimus_bringup sim_bringup.launch.py dev_mode:=planning_only task:=2
```

### 4.3 PlotJuggler Comparison
Launch with ground truth:
```bash
ros2 launch optimus_bringup sim_bringup.launch.py dev_mode:=disabled task:=1 enable_evaluator:=true
# Open PlotJuggler, compare /odometry/filtered vs /ground_truth/odom
```

### 4.4 Integration Day
```bash
./scripts/run.sh  # Full real stack, dev_mode:=disabled
# Tune speed presets (safe|fast|turbo) against optimus_eval metrics
```

---

## 📋 Success Criteria

| Milestone | Metric | Target |
|-----------|--------|--------|
| **M2 Planning Complete** | `colcon test` passes for `optimus_planning` | All 26 FSM tests + new trajectory generator tests |
| **Trajectory Output** | `/planning/trajectory` has `points[]` populated | ≥ 20 points at 20 Hz, odom frame |
| **RViz Visualization** | `/planning/path_viz` shows trajectory in RViz2 | Correct odom frame, matches mode |
| **Closed-Loop Run** | Gazebo task 1 & 2 complete without manual intervention | Full lap with lane keeps and switches |
| **Full Stack** | `./scripts/run.sh` completes task 1 in < 15s (safe profile) | Integration day target |

---

## 🛠️ Getting Started — First Implementation Step

1. **Create `step_offset` tracker** as the simplest backend
2. **Integrate into `behavior_planner_node`** — populate `traj.points[]` and `viz_path`
3. **Verify with `dev_mode:=planning_only`** in Gazebo — robot should at least maintain lane keeping
4. **Progress to `cubic_spline`**, then `quintic_spline`

The existing FSM tests provide a solid foundation; the immediate goal is getting real trajectory data flowing through the stack so control can follow.