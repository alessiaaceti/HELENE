#!/bin/bash
# Headless, repeatable hand-guiding demo in simulation (gate in the loop).
#   run_handguiding_demo.sh <out_dir> [deadzone=0.08] [sensor_noise=0.05] [seed=1] [hand_force=1.0]
# Starts the simulation, moves the arm to a non singular pose in free space, starts the admittance
# teleop, runs the virtual operator and prints PASS/FAIL (exit code 0/1). Stops everything on exit.
OUT=${1:?out dir}; DZ=${2:-0.08}; NOISE=${3:-0.05}; SEED=${4:-1}; FORCE=${5:-1.0}
mkdir -p "$OUT"
# make sure no simulation process of a previous run is left (they break the next start)
pkill -9 -f "[i]gn gazebo" 2>/dev/null; pkill -9 -f "[m]ove_group" 2>/dev/null; pkill -9 -f "[s]ervo_node_main" 2>/dev/null
for i in $(seq 1 20); do pgrep -f "[i]gn gazebo" >/dev/null || break; sleep 1; done
sleep 3
source /opt/ros/humble/setup.bash
PKG=$(ros2 pkg prefix controller_helene)
export IGN_GAZEBO_RESOURCE_PATH=$(ros2 pkg prefix hw_description)/share:$PKG/share
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=$(ros2 pkg prefix ign_ros2_control)/lib
cleanup() {
  [ -n "${TPID:-}" ] && kill $TPID 2>/dev/null
  [ -n "${LPID:-}" ] && kill -INT $LPID 2>/dev/null
  sleep 4
  pkill -9 -f "[i]gn gazebo" 2>/dev/null; pkill -9 -f "[m]ove_group" 2>/dev/null
  pkill -9 -f "[s]ervo_node_main" 2>/dev/null; pkill -f "[c]ontroller_helene/lib" 2>/dev/null
  return 0
}
trap cleanup EXIT
ros2 launch controller_helene helene_simulation.launch.py rviz:=false gz_flags:='-r -s' servo_mode:=true \
  teleop:=false insertion:=false sim_sensor:=true sensor_noise:=$NOISE sensor_seed:=$SEED > "$OUT/launch.log" 2>&1 &
LPID=$!
sleep 40
python3 $PKG/lib/controller_helene/sim_go_to_start.py --q 0.0 0.5 1.0 0.0 1.0 -1.0 --timeout 70 > "$OUT/goto.log" 2>&1 \
  || { echo "FAIL: start pose not reached"; exit 2; }
$PKG/lib/controller_helene/helene_force_servo_teleop --ros-args -p use_sim_time:=true -p deadzone:=$DZ > "$OUT/teleop.log" 2>&1 &
TPID=$!
sleep 2
python3 $PKG/lib/controller_helene/sim_hand_guiding_demo.py --force $FORCE --seed $SEED --out "$OUT" > "$OUT/demo.log" 2>&1
RC=$?
tail -1 "$OUT/demo.log"
exit $RC
