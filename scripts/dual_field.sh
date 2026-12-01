#!/usr/bin/env bash
# Workstation commands. Never starts a movement test or arms a robot.
set -eu
action=${1:-help}
if [[ "$action" == hub ]]; then shift; exec ros2 run go2_exploration dual_hub.py "$@"; fi
if [[ "$action" == status ]]; then exec curl -fsS --max-time 2 http://127.0.0.1:8765/status; fi
if [[ "$action" == help ]]; then echo 'hub --site FILE [--record] | status | doctor | handset | slam | agent | bridge | record LABEL'; exit 0; fi
: "${DOG_IF:?Set the direct Ethernet interface}"
[[ "$DOG_IF" =~ ^[a-zA-Z0-9_.-]+$ && -d /sys/class/net/"$DOG_IF" && ! -d /sys/class/net/"$DOG_IF"/wireless && "$DOG_IF" != lo ]] || exit 2
[[ "$(cat /sys/class/net/"$DOG_IF"/carrier)" == 1 ]] || { echo 'No Ethernet carrier'; exit 2; }
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$DOG_IF\"/></Interfaces></General></Domain></CycloneDDS>"
case "$action" in
 handset) exec python3 "$(dirname "$0")/dual_handset_monitor.py" ;;
 doctor)
   ip -br -4 addr show dev "$DOG_IF"
   for pkg in unitree_go unitree_api rmw_cyclonedds_cpp go2_exploration go2_tf_bridge go2_slam_bringup slam_toolbox; do ros2 pkg prefix "$pkg" >/dev/null; done
   for topic in /utlidar/cloud_base /utlidar/robot_odom /lf/lowstate; do
      field=header.frame_id; if [[ "$topic" == /lf/lowstate ]]; then field=tick; fi
      echo "$topic"; timeout 10 ros2 topic echo "$topic" --once --qos-reliability best_effort --field "$field"
   done ;;
 record)
   : "${SITE:?Set measured site file}" "${ROLE:?Set r1 or r2}"
   [[ "$ROLE" == r1 || "$ROLE" == r2 ]] && [[ -r "$SITE" && $# == 2 ]] || exit 2
   export GO2_RECORD_DUAL=1 GO2_RECORD_POWER_STATE=1 GO2_ROBOT_ID="$ROLE"
   exec bash "$(dirname "$0")/record_d1.sh" "$2" ;;
 slam) exec ros2 launch go2_slam_bringup go2_slam.launch.py ;;
 ros) shift; exec ros2 "$@" ;;
 agent|bridge)
   : "${SITE:?Set measured site file}" "${ROLE:?Set r1 or r2}"
   mode=${MODE:-preview}
   opts=(-p "site:=$SITE" -p "role:=$ROLE" -p "probe_axis:=${PROBE_AXIS:-crawl}")
   if [[ "$action" == agent ]]; then
     if [[ -n "${CLEARANCE_SCAN:-}" ]]; then opts+=(-p "clearance_scan:=$CLEARANCE_SCAN"); fi
     exec ros2 run go2_exploration dual_agent.py --ros-args "${opts[@]}" -p "mode:=$mode" -p "floor_z:=${FLOOR_Z:--0.34}"
   fi
   drive=(-p velocity_topic:=/dual_field/cmd_vel -p linear_limit_m_s:=0.10 -p yaw_limit_rad_s:=0.25)
   if [[ "$mode" == preview ]]; then
     exec ros2 run go2_exploration guarded_velocity_bridge.py --ros-args "${drive[@]}" -p handset_source:=lowstate_preview
   fi
   : "${PERMIT:?Missing operator commissioning record}"
   exec ros2 run go2_exploration guarded_velocity_bridge.py --ros-args "${opts[@]}" "${drive[@]}" -p hardware_output:=true -p handset_source:=lowstate_field -p "permit:=$PERMIT" -p "field_mode:=$mode"
   ;;
 *) echo 'Unknown command'; exit 2 ;;
esac
