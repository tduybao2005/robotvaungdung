# Topic xe_that

| Xe | `ROS_DOMAIN_ID` |
|---|---|
| xe1 | 58 |
| xe7 | 60 |

## Gửi

| Topic | Kiểu | data |
|---|---|---|
| `/xe_that/vrobot` | `std_msgs/msg/Float64MultiArray` | `[x_dot, y_dot, theta_dot]` |

| data | min | max |
|---|---|---|
| `x_dot` | `-1` | `1` |
| `y_dot` | `-1` | `1` |
| `theta_dot` | `-7.449` | `7.449` |

Số nào nằm ngoài min / max thì lệnh đó bị bỏ và xe không chạy. Gửi lại số trong khoảng thì xe chạy bình thường.

## Nhận

| Topic | Kiểu | data |
|---|---|---|
| `/xe_that/pose_ban_do` | `std_msgs/msg/Float64MultiArray` | `[x, y, theta]` |
