#!/usr/bin/env bash
# Own one local planning-only MoveIt and one JSONL worker. Never starts a
# controller/comm/gripper process. The lock covers only this managed instance.
set -e
axis_vision_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
axis_ros_setup="${AXIS_HGGD_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
axis_ws_setup="${AXIS_HGGD_WS_SETUP:-$HOME/ESTUN_ros_ws/install/setup.bash}"
source "$axis_ros_setup" >&2
source "$axis_ws_setup" >&2
export ROS_DOMAIN_ID=52
export ROS_LOCALHOST_ONLY=1
export RCUTILS_LOGGING_USE_STDOUT=0
axis_plan_run="$axis_vision_dir/../run/hggd-planner"
mkdir -p "$axis_plan_run"
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/axis-hggd-plan-${UID}.lock"
if ! flock -w 10 9; then
  echo 'Another managed HGGD planning worker still owns domain 52; no duplicate planner started.' >&2
  exit 1
fi
axis_launch_pid=''
axis_worker_pid=''
axis_plan_cleanup() {
  trap - EXIT INT TERM HUP
  if [ -n "$axis_worker_pid" ] && kill -0 "$axis_worker_pid" 2>/dev/null; then
    kill -TERM "$axis_worker_pid" 2>/dev/null || true
  fi
  if [ -n "$axis_launch_pid" ] && kill -0 "$axis_launch_pid" 2>/dev/null; then
    # setsid below gives only our launch and its children this process group.
    kill -INT -- "-$axis_launch_pid" 2>/dev/null || true
    for axis_wait in {1..20}; do
      kill -0 "$axis_launch_pid" 2>/dev/null || break
      sleep .1
    done
    kill -TERM -- "-$axis_launch_pid" 2>/dev/null || true
    sleep .2
    kill -KILL -- "-$axis_launch_pid" 2>/dev/null || true
  fi
  wait "$axis_worker_pid" 2>/dev/null || true
  wait "$axis_launch_pid" 2>/dev/null || true
  printf 'state=stopped\nmanager=%s\nmoveit_launch=%s\nworker=%s\n' \
    "$$" "$axis_launch_pid" "$axis_worker_pid" >"$axis_plan_run/owner.txt"
}
trap axis_plan_cleanup EXIT
trap 'exit 143' TERM HUP
trap 'exit 130' INT
setsid bash "$axis_vision_dir/start_hggd_moveit_plan_only.sh" \
  >"$axis_plan_run/moveit-$$.log" 2>&1 9>&- &
axis_launch_pid=$!
# Preserve the service's JSONL input explicitly for the background child.
exec 3<&0
/usr/bin/python3 -u "$axis_vision_dir/hggd_plan_worker.py" --ros-domain-id 52 "$@" <&3 3<&- 9>&- &
axis_worker_pid=$!
printf 'state=running\nmanager=%s\nmoveit_launch=%s\nworker=%s\nlog=%s\n' \
  "$$" "$axis_launch_pid" "$axis_worker_pid" "$axis_plan_run/moveit-$$.log" >"$axis_plan_run/owner.txt"
wait "$axis_worker_pid"
