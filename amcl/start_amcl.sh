#!/usr/bin/env bash
set -euo pipefail
THIS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MAP="${1:-/root/maps/limo_map.yaml}"
set +u
source /opt/ros/humble/setup.bash
ROOT=/home/myeongjae/download/LIMO_GAZEBO
if [[ -f "$ROOT/ws_limo_humble/install/setup.bash" ]]; then
  source "$ROOT/ws_limo_humble/install/setup.bash"
fi
if [[ ! -f "$MAP" ]]; then
  echo "ERROR: saved map YAML not found: $MAP" >&2
  exit 2
fi
# Check relative image path before attempting localization.
python3 - "$MAP" <<'PY'
import os, sys, yaml
p=sys.argv[1]
with open(p,encoding='utf8') as f: info=yaml.safe_load(f)
q=info['image']
image=q if os.path.isabs(q) else os.path.join(os.path.dirname(p),q)
if not os.path.isfile(image):
    sys.exit('ERROR: map image referenced by YAML does not exist: '+image)
print('Map OK:',p,'image:',image)
PY
for pkg in nav2_map_server nav2_amcl nav2_lifecycle_manager; do
  if ! ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
    echo "ERROR: ROS package '$pkg' is not installed." >&2
    echo "Inside Docker (root): apt-get update && apt-get install -y ros-humble-nav2-amcl ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager" >&2
    exit 3
  fi
done
if ros2 node list 2>/dev/null | grep -Eq '^/slam_toolbox$'; then
  echo 'ERROR: /slam_toolbox is still running. Stop slam_toolbox Localization FIRST; only one node may broadcast map -> odom.' >&2
  exit 4
fi
if ros2 node list 2>/dev/null | grep -Eq '^/amcl$|^/map_server$'; then
  echo 'ERROR: AMCL/map_server already running. Stop the old instance before starting another.' >&2
  exit 5
fi
printf '\n[AMCL] ROS_DOMAIN_ID=%s; map=%s\n' "${ROS_DOMAIN_ID:-default(0)}" "$MAP"
echo '[AMCL] Once active: RViz Fixed Frame=map; click 2D Pose Estimate, then align pose with actual Gazebo robot.'
echo '[AMCL] Do NOT drive until /map is displayed correctly and map->base_link TF aligns with robot.'
exec ros2 launch "$THIS/limo_amcl.launch.py" map:="$MAP" use_sim_time:=true
