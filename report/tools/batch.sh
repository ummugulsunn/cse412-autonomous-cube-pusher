#!/bin/bash
# runs N headless missions with the evaluation recorder; results in ~/eval/run<i>.jsonl
source /opt/ros/jazzy/setup.bash; source ~/cse412_ws/install/setup.bash
mkdir -p ~/eval
killall_ros(){ pkill -INT -f "ros2 launch"; pkill -INT -f recorder.py; sleep 4; for p in "gz sim" "ruby.*gz" parameter_bridge robot_state_publisher "cube_pusher/lib" nav2 amcl map_server lifecycle_manager controller_server planner_server bt_navigator behavior_server recorder.py; do pkill -9 -f "$p"; done; sleep 2; }
for i in $(seq 1 ${1:-3}); do
  killall_ros
  ros2 launch cube_pusher navigation.launch.py gui:=false rviz:=false > ~/eval/nav$i.log 2>&1 &
  sleep 40
  python3 ~/eval/recorder.py ~/eval/run$i.jsonl > ~/eval/rec$i.log 2>&1 &
  sleep 2
  ros2 launch cube_pusher mission.launch.py > ~/eval/mission$i.log 2>&1 &
  for s in $(seq 1 100); do sleep 5; grep -q "MISSION END" ~/eval/mission$i.log && break; done
  sleep 3
  echo "run $i: $(grep -o 'MISSION END.*' ~/eval/mission$i.log)" >> ~/eval/summary.txt
done
killall_ros
echo ALLDONE >> ~/eval/summary.txt
