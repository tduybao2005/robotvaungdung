- mô phỏng được hình dạng robot (chiếc xe)
- có thể publish topic: vận tốc từng bánh xe (phi), vận tốc robot theo góc nhìn cục bộ (góc nhìn robot), vận tốc robot theo góc nhìn toàn cục  
- có thể subscribe các topic tương tự như publish nhưng từ gazebo 


Hãy giúp tôi thiết kế và viết code/hướng dẫn hoàn chỉnh cho hệ thống mô phỏng ROS2 Multi-Robot trên Gazebo, phục vụ cho việc học tập từ xa thông qua mạng ảo VPN.

Bối cảnh thực tế:
- Tôi KHÔNG dùng VPS/Server riêng. Tôi dùng MÁY CÁ NHÂN của mình làm máy chủ (Host) chạy Gazebo World.
- Tôi có sẵn một DOMAIN RIÊNG. Tôi muốn dùng domain này để thiết lập mạng VPN (qua Tailscale/Headscale hoặc giải pháp tương tự đơn giản nhất) để cấp IP ảo cố định kết nối máy cá nhân của tôi và máy các bạn trong nhóm lại với nhau.
- Các bạn trong nhóm chỉ cần cài app client, nhập cấu hình/mã khóa cực nhanh là có thể chui vào chung một mạng LAN ảo với máy tôi.

Yêu cầu cụ thể chi tiết:

1. Thiết lập Mạng & Kết nối từ xa (Dùng Domain riêng + Máy cá nhân làm Host):
- Hướng dẫn cách tối ưu nhất để dùng Domain riêng cài đặt/cấu hình mạng VPN (Tailscale/Headscale hoặc giải pháp tương đương) sao cho máy cá nhân của tôi làm Host mà không cần thuê VPS.
- Hướng dẫn các bạn trong nhóm cách cài đặt và kết nối vào mạng nhanh nhất (dùng Pre-auth key hoặc custom login link qua domain).
- Hướng dẫn cấu hình môi trường ROS2 (`ROS_DOMAIN_ID`, biến môi trường mạng) trên tệp `~/.bashrc` cho cả máy Host của tôi và máy Client của các bạn để các node ROS2 giao tiếp mượt mà qua IP ảo.

2. Cấu hình Gazebo World Multi-Robot (Chạy trên máy Host của tôi):
- Viết file Launch ROS2 (Python) để khởi động Gazebo với một môi trường World cố định.
- Tự động spawn sẵn nhiều robot vào thế giới đó ở các vị trí xuất phát khác nhau.
- Mỗi robot BẮT BUỘC phải phân tách rõ ràng bằng **Namespace** riêng (ví dụ: `/robot1`, `/robot2`) và thiết lập cấu hình Frame ID/TF tree chuẩn để không bị trùng lặp các topic 
