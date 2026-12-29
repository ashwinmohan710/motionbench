#!/usr/bin/env bash
# Runs inside the ros:jazzy container: builds the race and runs it over problems/problems.txt.
set -eo pipefail
apt-get update -qq
apt-get install -y -qq python3-colcon-common-extensions ros-jazzy-moveit ros-jazzy-moveit-resources-panda-moveit-config >/dev/null
source /opt/ros/jazzy/setup.bash
mkdir -p /tmp/ws && cd /tmp/ws
colcon build --base-paths /ws/ros --event-handlers console_cohesion+
source install/setup.bash
rm -f /ws/recordings/results.json
ros2 launch motion_bench race.launch.py problems:=/ws/problems/problems.txt out:=/ws/recordings/results.json \
  2>&1 | grep -E --line-buffered 'race|ERROR|Error' | tail -n 400
# the launch exits cleanly even if the planner failed, so check what it wrote
python3 - <<'PY'
import json
runs = json.load(open("/ws/recordings/results.json"))["runs"]
assert len(runs) == 240, f"only {len(runs)} of 240 runs"
for name in ("RRTConnect", "RRTstar", "PRM", "BKPIECE"):
    mine = [r for r in runs if r["planner"] == name]
    print(name, "solved", sum(r["ok"] for r in mine), "of", len(mine))
assert sum(r["ok"] for r in runs) > 120, "most runs failed, something is wrong"
PY
