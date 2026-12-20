#!/usr/bin/env bash
# Build original and improved ROS nodes side by side in a dedicated catkin workspace.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
export UGP_WS="${UGP_WS:-$HOME/ego_ws}"
case " $* " in
  *" --help "*|*" -h "*)
    echo 'Usage: bash scripts/build.sh [--vanilla]'
    echo 'UGP_WS sets the workspace, JOBS sets the number of compilation jobs.'
    echo 'Use --vanilla for the unmodified upstream simulation only.'
    exit 0 ;;
esac
if [[ ! -r /opt/ros/noetic/setup.bash ]]; then
  echo 'Run scripts/install.sh on Ubuntu 20.04 amd64 first.' >&2
  exit 1
fi
# Catkin reads the caller's positional arguments. Isolate it so options such
# as --help reach this script's own parser.
load_ugp_environment() {
  source /opt/ros/noetic/setup.bash
}
load_ugp_environment
if [[ ! -f "$root/external/ego-planner/src/planner/plan_manage/src/planner_manager.cpp" ]]; then
  git -C "$root" submodule update --init --recursive --depth 1
fi
python3 "$root/scripts/assemble.py" "$UGP_WS" "$@"
cd "$UGP_WS"
catkin_make -DCMAKE_BUILD_TYPE=Release -j"${JOBS:-5}"
if [[ " $* " != *" --vanilla "* ]]; then
  ./devel/lib/ego_planner/guard_tests
  ./devel/lib/ego_planner/bend_tests
  ./devel/lib/ego_planner/terminal_tests
  ./devel/lib/ego_planner/envelope_tests
  ./devel/lib/ego_planner/layer_tests
  ./devel/lib/ego_planner/brake_tests
fi
