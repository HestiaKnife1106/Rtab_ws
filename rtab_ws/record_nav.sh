#!/bin/bash
# 錄製導航過程，事後用來分析車子為什麼沒走直線
#
# 用法：
#   1. 先照平常啟動 sensor.xml 和 navigation.launch.py
#   2. 另開終端機執行：bash ~/Downloads/rtab_ws_test/rtab_ws/record_nav.sh
#   3. 再執行 ros2 run navigatethroughposes path
#   4. 車子跑完（或出問題）後，在錄製的終端機按 Ctrl+C 停止
#
# 錄好的檔案放在 rtab_ws/bags/nav_日期_時間/
# 沒有錄相機影像和點雲（太大），一分鐘大約幾十 MB

source /opt/ros/jazzy/setup.bash
source ~/Downloads/rtab_ws_test/rtab_ws/install/setup.bash   # tracer_msgs 需要
# 跟車上其他節點用同一個 DDS 設定，不然可能收不到資料
export FASTRTPS_DEFAULT_PROFILES_FILE=~/Downloads/rtab_ws_test/rtab_ws/fastdds_shm.xml

OUT_DIR=~/Downloads/rtab_ws_test/rtab_ws/bags
mkdir -p "$OUT_DIR"
NAME="$OUT_DIR/nav_$(date +%Y%m%d_%H%M%S)"

echo "開始錄製到 $NAME ，按 Ctrl+C 停止"

ros2 bag record -o "$NAME" --topics \
  /tf /tf_static \
  /odom /tracer_status \
  /map /amcl_pose /particle_cloud /initialpose \
  /scan /velodyne_scan \
  /goal_pose /plan /plan_smoothed \
  /local_plan /transformed_global_plan /optimal_trajectory \
  /local_costmap/costmap /local_costmap/published_footprint \
  /global_costmap/costmap \
  /cmd_vel_nav /cmd_vel_smoothed /cmd_vel_filtered /cmd_vel \
  /collision_monitor_state \
  /navigate_to_pose/_action/feedback /navigate_to_pose/_action/status \
  /follow_path/_action/status \
  /rosout
