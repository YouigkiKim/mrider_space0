#!/usr/bin/env bash
# Usage: replay_ekf.sh BAG OUT_DIR
# Replay the bag's EKF inputs (/ackermann_steering_controller/odometry, /imu/data, and /tf_static: without base_link -> imu_link the EKF drops every IMU message) through robot_localization
# three times, each in its own ROS domain, with the three yaw configurations used on 2026-12-20:
#   wheel = ekf_indoor.yaml (wheel yaw rate + IMU absolute yaw + IMU yaw rate; the original file)
#   imu   = + ekf_imu_yaw.yaml  (IMU absolute yaw + rate only; used 08:00-17:20)
#   gyro  = + ekf_gyro_yaw.yaml (IMU yaw rate + wheel yaw rate backup; default since 4d51067)
# Writes OUT_DIR/ekf_<name>.csv (t, x, y, yaw, vx, wz).
set -eu
BAG=$1; OUT=$2; HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../../.." && pwd)
set +u; source /opt/ros/humble/setup.bash; source "$REPO/ros2_ws/install/setup.bash"; set -u
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1
BASE="$REPO/ros2_ws/src/mitt_localization/config/ekf_indoor.yaml"; RC="$REPO/ros2_ws/tools/real_car"
declare -A EXTRA=([wheel]="" [imu]="--params-file $RC/ekf_imu_yaw.yaml" [gyro]="--params-file $RC/ekf_gyro_yaw.yaml")
dom=81
for name in wheel imu gyro; do
  (
    export ROS_DOMAIN_ID=$dom
    # bag first, so /clock already runs when the EKF starts (otherwise its TF buffer is cleared on a time jump
    # and the one-shot /tf_static base_link -> imu_link is lost: every IMU message is then dropped)
    ros2 bag play "$BAG" --clock 200 --topics /ackermann_steering_controller/odometry /imu/data /tf_static \
      --qos-profile-overrides-path "$HERE/qos_reliable.yaml" > "$OUT/play_$name.log" 2>&1 & B=$!
    python3 "$HERE/record_odom.py" "$OUT/ekf_$name.csv" > "$OUT/rec_$name.log" 2>&1 & R=$!
    sleep 2
    ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node --params-file "$BASE" ${EXTRA[$name]} \
      -p use_sim_time:=true -p publish_tf:=false > "$OUT/ekf_$name.log" 2>&1 & E=$!
    sleep 2
    # the bag's base_link -> imu_link (vehicle 2: x 0.18725, z 0.162, no rotation), sent again after the EKF is up
    ros2 run tf2_ros static_transform_publisher --x 0.18725 --z 0.162 --frame-id base_link --child-frame-id imu_link \
      --ros-args -p use_sim_time:=true > "$OUT/stf_$name.log" 2>&1 & F=$!
    wait $B
    wait $R; kill $E $F; wait $E $F 2>/dev/null || true
    echo "$name done"
  ) &
  dom=$((dom+1))
done
wait
