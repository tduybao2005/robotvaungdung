# Topic xe mecanum

Thay `<ten_xe>` bằng tên xe chủ máy báo, `u1 u2 u3 u4` bằng số của bạn.

```bash
source /opt/ros/jazzy/setup.bash        # hoac humble
export ROS_DOMAIN_ID=5 XE=<ten_xe>
ros2 topic list
```

## Gửi

```bash
ros2 topic pub -r 10 -t 20 /$XE/cmd_vel std_msgs/msg/Float64MultiArray "{data: [u1, u2, u3, u4]}"
```

## Nhận

```bash
ros2 topic echo /$XE/phi --field data
ros2 topic echo /$XE/vel_robot --field data
ros2 topic echo /$XE/vel_global --field data
ros2 topic echo /$XE/pose --field data
ros2 topic echo /model/$XE/pose
ros2 topic echo /$XE/odom
ros2 topic echo /$XE/joint_states
ros2 topic echo /$XE/scan
ros2 topic echo /tf
ros2 topic echo /tf_static
```
