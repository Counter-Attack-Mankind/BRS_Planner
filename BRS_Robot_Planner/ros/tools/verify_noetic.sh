#!/usr/bin/env bash
# Build and test whichever method wrapper(s) this package actually contains.
set -euo pipefail
export OMP_NUM_THREADS=1
set +u
source /opt/ros/noetic/setup.bash
set -u
ws="${1:-/ws}"
tools_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ws="$(cd "$ws" && pwd)"
cd "$ws"
catkin_make -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17
set +u
source devel/setup.bash
set -u
rosmsg show pocket_planner_msgs/PlannedPath
rossrv show pocket_planner_msgs/PlanPath
catkin_make install
set +u
source install/setup.bash
set -u
export ROS_MASTER_URI=http://127.0.0.1:11389
export ROS_HOSTNAME=127.0.0.1
master_pid=""
node_pid=""
cleanup() {
  if [[ -n "$node_pid" ]]; then kill "$node_pid" 2>/dev/null || true; fi
  if [[ -n "$master_pid" ]]; then kill "$master_pid" 2>/dev/null || true; fi
}
trap cleanup EXIT
roscore -p 11389 > /tmp/pocket_roscore.log 2>&1 &
master_pid=$!
for i in $(seq 1 50); do
  if rosparam list >/dev/null 2>&1; then break; fi
  sleep 0.1
done
rosparam list >/dev/null
found=0
for item in "brs_planner:brs" "ha_star_planner:ha_star"; do
  pkg="${item%%:*}"
  ns="${item##*:}"
  if pkg_dir="$(rospack find "$pkg" 2>/dev/null)"; then
    case "$pkg_dir" in
      "$ws/install/"*) ;;
      *) echo "Expected installed package, got $pkg_dir" >&2; exit 1 ;;
    esac
    found=$((found + 1))
    rosrun "$pkg" "${pkg}_node" "__ns:=/$ns" __name:=planner _plan_on_start:=false &
    node_pid=$!
    python3 "$tools_dir/test_ros_interface.py" "$pkg_dir/examples/02_forward_reverse.json" \
      --namespace "/$ns" --require-success
    kill "$node_pid"
    wait "$node_pid" 2>/dev/null || true
    node_pid=""
  fi
done
if [[ "$found" -eq 0 ]]; then echo "No planner wrapper found" >&2; exit 1; fi
echo "PASS: catkin Release build/install, messages, services and failure clearing for $found wrapper(s)"
echo "Vehicle execution is not exercised by these checks."
