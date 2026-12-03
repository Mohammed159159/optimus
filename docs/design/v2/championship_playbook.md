# Championship Playbook: Maximizing Chances of 1st Place

This playbook aligns every engineering trade-off directly to the MCT443s scoring rubric (PDF §7):
- **Task Success (§7.1):** Both Task 1 and Task 2 must succeed cleanly to qualify for speed bonuses.
- **Navigation Quality (§7.2):** Lane-keeping accuracy, obstacle avoidance, control stability; **every 3 wheel-tape touches = −1 mark penalty**.
- **Completion Time & 3-Run Format (§7.3):** 3 runs per task (≤5 min between runs); **best completion time of the 3 runs counts**, ranked by combined best time of Task 1 + Task 2.
- **Bonus Marks (§7.4):** Top 5 fastest teams earn **+5 / +4 / +3 / +2 / +1 marks**, plus **separate bonus marks for MATLAB/Simulink (§5.7)**.

---

## 1. Physics of Winning Task 2: Detection Range = Speed

For a smooth minimum-jerk (quintic) lane change of lateral displacement $\Delta y = 0.40\text{ m}$ over longitudinal switch distance $L_s$, peak path curvature is:

$$\kappa_{\max} \approx \frac{5.77\,\Delta y}{L_s^2}$$

| Switch Strategy | Switch Distance $L_s$ | Peak Curvature $\kappa_{\max}$ | Lateral Accel at $v = 1.5\text{ m/s}$ ($a_y = v^2\kappa_{\max}$) | Outcome |
|---|---|---|---|---|
| **Late switch** (short sensor range, e.g., `0.8 m`) | `0.60 m` | `6.41 m⁻¹` | `14.4 m/s²` (`1.47 g`) | **Instant skid / spinout** — forces crawling at `0.4 m/s` |
| **Early flying switch** (clean detection at `2.0–2.5 m`) | `1.50–1.80 m` | `0.71–1.03 m⁻¹` | `1.60–2.31 m/s²` (`0.16–0.24 g`) | **Zero braking, zero slip** — flies past Obstacle 1 & 2 at full cruise speed |

**Takeaway:** Tune depth perception (`obstacle_detector_node`) and camera pitch (`+15°`, upper ray `+10°` above horizon) to reliably confirm boxes and bags at **`2.0–2.8 m`** so `behavior_planner_node` can initiate a smooth `1.5–1.8 m` quintic S-curve without ever slowing down!

---

## 2. Geometry & Hardware Levers (When Buying Physical Parts)

Because `robot_width`, `wheel_separation`, and `safety_margin` are externalized in Xacro/YAML, exploit these two hardware choices before purchasing Milestone 2 components:

1. **Tighten Outer Width to `18–20 cm` (from `24 cm` baseline):**
   - Standard black electrical tape is `~1.9 cm` wide; if the 40 cm lane is measured center-to-center, inner clear width is `~38 cm`.
   - Shrinking outer wheel-to-wheel width from `24 cm` to `19–20 cm` increases lateral clearance per side from `7–8 cm` to **`9–10 cm` (+25–40% tape-touch margin)** and reduces front-chassis yaw sweep during switches.
2. **Championship Drivetrain (Avoid Yellow TT Motors & L298N!):**
   - Typical student kits use slow yellow plastic TT gearmotors (`~0.4 m/s`, heavy backlash → 25–35 s runs) and L298N drivers (drop 2–3 V in heat).
   - Use **12 V metal-gear DC motors with built-in Hall quadrature encoders** (e.g., JGA25-370 / JGB37-520 @ `400–600 RPM`, `65–70 mm` high-grip rubber wheels → `1.8–2.2 m/s` top speed), a **MOSFET driver** (TB6612FNG / Cytron MDD3A / DRV8871), and a **3S LiPo battery**, controlled by an **ESP32/STM32 200–500 Hz wheel-velocity PID loop**.
   - Use a smooth launch acceleration ramp (`0 → v_cruise` in `~0.7 s`) so the rear tires do not spin at start and corrupt wheel odometry.

---

## 3. Control Edge: Feedforward + Corridor-Constrained LTV-MPC

- **Primary Race Controller (C++, `100 Hz`):** **Pure Pursuit or Stanley + Curvature Feedforward**:
  $$\omega_{\text{cmd}} = v_{\text{ref}} \cdot \kappa_{\text{ref}} + \omega_{\text{feedback}}(e_y, e_\psi)$$
  Pure feedback (PID) always lags behind S-curve curvature and overshoots onto the outer tape; adding `TrajectoryPoint.curvature` feedforward eliminates 80%+ of lane-switch tracking error.
- **Turbo Stretch Controller (`TrackerBase` swap):** **Corridor-Constrained LTV-MPC (`OSQP` / `acados`, `< 1 ms` solve)** enforcing dynamic `left_bound` / `right_bound` soft constraints minus `(robot_width / 2.0 + safety_margin)` and yaw sweep so the vehicle hugs the fastest legal line without taking 3-touch penalties.

---

## 4. Exploiting the 3-Run Rule (`safe / fast / turbo` Presets)

Because **only your single fastest completed run per task counts** (with up to 5 minutes between runs), never gamble Run 1 on maximum speed and never leave speed on the table on Run 3:

| Run | Preset (`profile:=`) | Target Speed | Objective |
|---|---|---|---|
| **Run 1** | `safe` | `0.8–0.9 m/s` | **Bank the grade:** guaranteed Task Success + 0 tape touches + baseline time on the board |
| **Run 2** | `fast` | `1.3–1.5 m/s` | **Podium pace:** flying `1.6 m` quintic lane switches (~7–8 s total) |
| **Run 3** | `turbo` | `1.8–2.0+ m/s` | **Full send for 1st place (+5 marks):** push traction/MPC limits with zero risk to Task Success since Runs 1 & 2 are already banked |

- Use `./scripts/run.sh <task> <profile>` for a `< 30 s` no-reboot turnaround + interactive `[s]`/`[x]`/`[r]`/`[q]` control + automatic MCAP `rosbag2` capture.
- Inspect Run 1's peak lateral error and min tape clearance in PlotJuggler within 30 seconds before deciding how aggressive to push Run 2 and Run 3.
- Clarify with the TA/instructor before competition day whether the timer stops at **nose crossing `10.0 m`** (allow full speed through `10.0 m`, then smooth `MODE_FINISH` braking past `10.0 m`!) or requires stopping inside a finish box.

---

## 5. Automated Gazebo Ground-Truth Evaluator & Grading Edge

1. **Automated Benchmark Node (`optimus_simulation`):** Write a lightweight evaluation script subscribing to `/ground_truth/odom` and `/mission/status` that automatically outputs a score card after every Gazebo run:
   - Exact completion time (`x = 0.0` → `x = 10.0 m`)
   - Wheel-to-tape minimum clearance (left & right outer wheel edges computed from `robot_width`) and **exact simulated tape-touch count**
   - Max & RMS lateral tracking error
   - Minimum obstacle surface clearance (Task 2)
   This lets the team run rapid A/B sweeps across algorithms and speeds and paste publication-grade tables straight into Technical Report §9.1 #9–#10.
2. **Lock the MATLAB/Simulink Bonus (§5.7 / §7.4):** Even a clean, focused Simulink model matching `optimus` kinematics/controllers + cross-validation plots against Gazebo/real bags secures extra bonus marks independent of race-day luck.
3. **Win the §8 Code Defense:** Show live RViz2 `/environment/markers` (vision-anchored rails, confirmed obstacles, inflated keep-out boxes, planned S-curve, finish line) alongside the pure-Python `behavior_planner` FSM code—proving instantly that lane switches are 100% sensor-driven, mathematically clean, and repeatable.
