# Định dạng mảng float32 của từng topic

Rút gọn từ `TOPIC_DIEU_KHIEN.md`: chỉ phần dữ liệu số (bỏ tên trường ROS), viết dưới
dạng mảng `float32[]` theo đúng thứ tự index — dùng cho bên không xài ROS 2 (chỉ cần
giải mã mảng số thô). Đơn vị góc **radian**.

> Message ROS 2 gốc dùng `float64[]` (`positions` trong `JointTrajectory`,
> `position` trong `JointState`). Ép về `float32` chỉ để gọn khi truyền qua kênh
> ngoài ROS — nếu bên nhận đi qua `rclpy`/`rclcpp` thật thì cứ dùng `float64` như
> chuẩn ROS, không cần ép kiểu.

## 1. Lệnh điều khiển khớp → `/arm_controller/joint_trajectory` (đủ 6 khớp)

```
float32[6]
  [0] joint_1
  [1] joint_2
  [2] joint_3
  [3] joint_4
  [4] joint_5   # luon 0.0
  [5] joint_6   # luon 0.0
```

`joint_names` gửi kèm phải có **đủ 6 tên** `joint_1`..`joint_6`. Thiếu tên nào là controller
từ chối toàn bộ lệnh (gửi 4 tên như tài liệu cũ cũng bị từ chối). `joint_5`, `joint_6` luôn
`0.0`, vì cánh tay thật không dùng 2 khớp này. Không có topic `/gripper_controller/joint_trajectory`.

## 2. Góc khớp đọc về → `/joint_states`

```
float32[6]
  [0] joint_1
  [1] joint_2
  [2] joint_3
  [3] joint_4
  [4] joint_5   # gan 0 (moi nguoi deu gui 0)
  [5] joint_6   # gan 0 (moi nguoi deu gui 0)
```

Lưu ý: thứ tự này đúng với trường `name` mặc định của `joint_state_broadcaster`
(`joint_1`..`joint_6`) — nếu bên nhận tự bridge topic thì vẫn nên đọc mảng `name`
đi kèm để khớp đúng index, không nên giả định thứ tự cố định tuyệt đối. Bản tin có
đủ 6 giá trị (cần cho `/tf` tính đúng toạ độ điểm cuối); chỉ 4 giá trị đầu thay đổi khi
mọi người giữ quy ước gửi `joint_5`, `joint_6` = 0.
