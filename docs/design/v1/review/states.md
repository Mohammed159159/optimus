### Shared Pre-Run & Safety States (Both Tasks)
1. **`IDLE`** — Initial/disarmed state; motors disabled, waiting for `/mission/reset`.
2. **`READY`** — Sensors, EKF, and lane lock verified at `(0, 0)`; holding `cmd_vel = 0`, waiting for `/mission/start`.
3. **`STOPPED`** *(or `STOPPED`)* — `/mission/stop`; commands zero velocity until `/mission/reset`.
4. **`ERROR`** — Entered on sensor/EKF timeout, fault; commands zero velocity until `/mission/reset`.

### Active Run States
| State | Task 1 (Single Lane) | Task 2 (Two-Lane + Obstacles) |
|---|---|---|
| **`FOLLOW_RIGHT`** | Follow the single 10 m lane to the end | Follow the right lane until Obstacle 1 is detected |
| **`SWITCH_LEFT`** | *(unused)* | Execute `+0.40 m` lane switch into the left lane |
| **`FOLLOW_LEFT`** | *(unused)* | Follow the left lane until Obstacle 2 is detected |
| **`SWITCH_RIGHT`** | *(unused)* | Execute `-0.40 m` lane switch back into the right lane |
| **`FINISH`** | Reached `10 m` finish line; smooth stop | Reached `10 m` finish line; smooth stop |

