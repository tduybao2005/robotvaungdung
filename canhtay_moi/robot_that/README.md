# Điều khiển robot thật (PCA9685 qua CP2112)

| | |
|---|---|
| `bang_xung.py` | bảng dò xung servo trực tiếp — kéo thanh trượt là servo chạy ngay |
| `pca9685.py` | driver PCA9685 qua cầu USB–I2C CP2112 |
| `xung_base.json` | **sinh ra khi bạn bấm "LƯU MỐC HIỆN TẠI LÀM BASE"** |

```bash
cd /home/ncd/learnspaces/robot
canhtay/venv/bin/python canhtay_moi/robot_that/bang_xung.py
canhtay/venv/bin/python -m pytest canhtay_moi/robot_that -q
```

## Vì sao file này quan trọng với ROS2

`xung_base.json` là **cầu nối giữa mô phỏng và robot thật**: nó cho biết mỗi khớp ở góc 0
ứng với độ rộng xung bao nhiêu. Gói `canhtay_kit` đọc chính file này
(`canhtay_kit/xung.py`) để bảng chỉnh khớp hiện xung tương ứng với góc đang đặt.

Khớp nào chưa dò thì bảng hiện `chua do` thay vì đoán — đoán sai là servo đâm cơ khí.
