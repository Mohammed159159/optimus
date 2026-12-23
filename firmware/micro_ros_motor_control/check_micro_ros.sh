#!/bin/bash
# Run in Ubuntu (WSL) or on the Jetson:  bash check_micro_ros.sh [/dev/ttyUSB0]
# Checks agent -> node -> topics, then spins the wheels slowly. WHEELS OFF THE GROUND.
HERE="$(cd "$(dirname "$0")" && pwd)"; LOG="$HERE/check_result.txt"; exec > >(tee "$LOG") 2>&1
DEV="${1:-$(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1)}"
fail() { echo "FAIL: $1"; exit 1; }
[ -n "$DEV" ] && [ -e "$DEV" ] || fail "no ESP32 serial port here. In WSL, attach it first with usbipd."
[ -r "$DEV" ] && [ -w "$DEV" ] || fail "no permission on $DEV. Run: sudo chmod a+rw $DEV"
D=$(ls /opt/ros 2>/dev/null | head -1); [ -n "$D" ] || fail "ROS 2 not found in /opt/ros"
source "/opt/ros/$D/setup.bash"
A=$(find "$HOME" -maxdepth 6 -type d -path '*/install/micro_ros_agent' 2>/dev/null | head -1)
[ -n "$A" ] && { source "$(dirname "$A")/local_setup.bash"; echo "Agent workspace: $(dirname "$(dirname "$A")")"; }
echo "ROS 2: $D   Port: $DEV   Domain: ${ROS_DOMAIN_ID:-0}"
if ros2 pkg prefix micro_ros_agent >/dev/null 2>&1; then
  setsid ros2 run micro_ros_agent micro_ros_agent serial --dev "$DEV" -b 115200 > /tmp/agent.log 2>&1 &
  P=$!; trap 'kill -- -$P 2>/dev/null' EXIT
elif command -v docker >/dev/null && docker info >/dev/null 2>&1; then
  C=$(docker run -d --rm --net=host --ipc=host --device "$DEV" "microros/micro-ros-agent:$D" serial --dev "$DEV" -b 115200) || fail "docker agent did not start"
  trap 'docker stop $C >/dev/null' EXIT
else fail "micro_ros_agent is not installed (no package, no running docker)"; fi

ok=0; for i in $(seq 30); do
  ros2 node list --no-daemon --spin-time 2 2>/dev/null | grep -q '^/motor_controller$' && { ok=1; break; }; sleep 1
done
[ $ok = 1 ] || { tail -20 /tmp/agent.log 2>/dev/null; fail "agent runs but /motor_controller did not appear (press EN on the ESP32 and retry)"; }
echo "PASS: node /motor_controller is connected"
ros2 node info --no-daemon --spin-time 3 /motor_controller
export PYTHONUNBUFFERED=1
ECHO="ros2 topic echo --qos-reliability best_effort"; T="/wheel_states sensor_msgs/msg/JointState"; bad=0
echo "--- one /wheel_states message"; timeout 10 $ECHO --once $T || fail "no /wheel_states data"
echo "PASS: /wheel_states is publishing"
R=$(timeout 8 ros2 topic hz /wheel_states 2>/dev/null | awk '/average rate/{r=$3} END{print r+0}')
if awk "BEGIN{exit !($R>=40)}"; then echo "PASS: publish rate $R Hz"; else echo "FAIL: publish rate $R Hz (expected about 50)"; bad=1; fi
summary() { python3 - "$1" "$2" <<'PY'
import re,sys
t=float(sys.argv[1]); tol=max(0.8,abs(t)*0.1)
r=[tuple(map(float,m)) for m in re.findall(r"\[(-?[\d.e+-]+), (-?[\d.e+-]+)\]",open(sys.argv[2]).read())]
if len(r)<20: print(f"FAIL: target {t}: only {len(r)} samples"); sys.exit(1)
ok=True
for i,n in enumerate(("left","right")):
    v=[x[i] for x in r]; g=min(v)>=t-tol and max(v)<=t+tol; ok&=g
    print(f"{'PASS' if g else 'FAIL'}: target {t:5.1f} rad/s  {n:5s} mean {sum(v)/len(v):6.2f}  min {min(v):6.2f}  max {max(v):6.2f}  ({len(v)} samples)")
sys.exit(not ok)
PY
}
for v in 5.0 12.0 -5.0; do
  timeout 9 ros2 topic pub -r 20 /wheel_cmd std_msgs/msg/Float32MultiArray "{data: [$v, $v]}" >/dev/null 2>&1 &
  Q=$!; sleep 4; timeout 4 $ECHO --field velocity $T > /tmp/vel.txt 2>/dev/null; summary "$v" /tmp/vel.txt || bad=1; wait $Q
done
sleep 1.5; timeout 3 $ECHO --field velocity $T > /tmp/vel.txt 2>/dev/null
echo "--- after commands stop (safety timeout)"; summary 0.0 /tmp/vel.txt || bad=1
[ $bad = 0 ] && echo "ALL CHECKS PASSED" || echo "SOME CHECKS FAILED"
