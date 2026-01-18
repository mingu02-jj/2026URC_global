# gnss_heading (ROS 2, Humble)

**목적**: `/mr02b/ubx_nav_rel_pos_ned` (ublox_ubx_msgs/UBXNavRelPosNED)에서
`rel_pos_heading`을 꺼내 **robot_localization에 넣을 수 있는 yaw-only IMU**(`/imu/gnss_heading`)로 변환합니다.

## 1) global_ws에 넣기
```bash
cd ~/global_ws/src
# 이 폴더(gnss_heading)를 그대로 여기에 둡니다.
```

## 2) 빌드
```bash
cd ~/global_ws
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src -y --ignore-src --rosdistro humble
colcon build --symlink-install --packages-select gnss_heading
source install/setup.bash
```

## 3) 실행
```bash
ros2 launch gnss_heading heading_bridge.launch.py
```

## 4) 토픽 확인
```bash
ros2 topic hz /mr02b/ubx_nav_rel_pos_ned
ros2 topic echo /gnss_heading/yaw_deg
ros2 topic echo /gnss_heading/valid
```

## 5) robot_localization(EKF)에 넣기 (yaw만 fuse)
robot_localization config 벡터 순서:
(X,Y,Z, roll,pitch,yaw, dX,dY,dZ, droll,dpitch,dyaw, ddX,ddY,ddZ)

```yaml
imu_gnss: /imu/gnss_heading
imu_gnss_config: [false, false, false,
                  false, false, true,
                  false, false, false,
                  false, false, false,
                  false, false, false]
imu_gnss_differential: false
imu_gnss_relative: false
```

### 실전 권장 세팅
- 실전(대회)은 `min_carr_soln: 2`(FIXED) 권장
- 다른 IMU(ZED 등)는 yaw(절대)를 같이 fuse하지 말고, 보통 dyaw(각속도) 중심으로 구성하면 안정적입니다.
