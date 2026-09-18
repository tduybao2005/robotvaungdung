# Hướng dẫn convert file SolidWorks (.SLDPRT / .SLDASM) sang STEP

> ## ✅ ĐÃ XONG (17/09/2026)
>
> File STEP đã có tại `canhtay_moi/nguon/2. 6 DOF ARM ASSEMBLY.step` (904 KB, Onshape xuất, STEP AP242).
> Bản vẽ kích thước 16 chi tiết đã sinh xong trong **`canhtay_moi/ban_ve/`** — mở
> `canhtay_moi/ban_ve/BANG_DO_DAC.md` để bắt đầu đo. Cách chạy lại: `canhtay_moi/README.md`.
>
> Giữ file này để tham chiếu nếu sau này cần convert thêm file SolidWorks khác.

Bạn đã tải về thư mục `canhtay_moi/nguon/arm-kit-1.snapshot.1/` gồm **26 file SolidWorks** của bộ kit cánh tay 6 DOF.
Mình không đọc trực tiếp được các file này. Tài liệu này chỉ cho bạn cách tự convert chúng sang định dạng
**STEP** — định dạng trung gian mà FreeCAD (và mọi phần mềm CAD khác) đều đọc được.

---

## 1. Vì sao không mở trực tiếp được?

Đây **không phải lỗi cài đặt** của bạn. Mình đã kiểm tra thật từng file và đo được:

- Cả **26 file** đều là container SolidWorks đời 2015 trở lên: dữ liệu bên trong đã bị **nén + mã hoá**.
- **Entropy 7.98 / 8.0** — gần như nhiễu ngẫu nhiên hoàn toàn, đúng đặc trưng của dữ liệu đã nén.
- **Không có header OLE** `D0CF11E0` ở đầu file (file SolidWorks đời cũ có header này, đọc được bằng thư viện mở).
- **Không có ảnh preview JPEG/PNG nhúng**, cũng **không có chuỗi ASCII** nào có nghĩa để bóc tách.
- FreeCAD 1.1.1 (bản đang cài trên máy bạn) **không có importer cho `.SLDPRT` / `.SLDASM`**. Không có
  addon hay công cụ mã nguồn mở nào đọc được định dạng này.

Kết luận: bắt buộc phải nhờ một phần mềm **có license đọc được SolidWorks** mở ra rồi xuất lại thành STEP.
Ba cách dưới đây đều **miễn phí**.

---

## 2. Cách A — Onshape (khuyên dùng, miễn phí, chạy ngay trên trình duyệt)

Không phải cài gì, chạy được trên cả Linux.

1. Tạo tài khoản free tại **https://onshape.com** (chọn gói *Free / Hobbyist*).
   > ⚠️ Lưu ý: bản free của Onshape để tài liệu ở chế độ **public** (ai có link đều xem được).
   > Nếu bản vẽ của bạn là tài liệu riêng tư thì cân nhắc dùng **Cách B** thay thế.
2. Vào trang chủ, bấm **Create → Document**, đặt tên ví dụ `arm-kit-1`.
3. Trong document vừa tạo, bấm **Insert → Import** (hoặc kéo thả file vào cửa sổ).
4. Chọn file **`2. 6 DOF ARM ASSEMBLY.SLDASM` trước tiên** — đây là file lắp ráp, nó sẽ **kéo theo tất cả
   các part con** nên bạn chỉ cần convert đúng 1 file là có đủ hình học của cả bộ kit.
5. Đợi Onshape xử lý xong (mỗi file vài chục giây, có thanh tiến trình ở góc phải).
6. Nhìn xuống **dãy tab ở đáy màn hình** — mỗi part/assembly được import sẽ là 1 tab.
   **Chuột phải vào tab** → chọn **Export**.
7. Trong hộp thoại Export:
   - **Format**: `STEP`
   - **STEP version**: `AP242` (nếu không có thì `AP214` cũng dùng được)
   - Bấm **Download**.
8. Muốn convert luôn cả 26 file riêng lẻ: ở bước **Insert → Import** bạn có thể **chọn nhiều file một lượt**
   (Ctrl+A trong hộp chọn file), sau đó export từng tab một.

---

## 3. Cách B — Autodesk Fusion 360 (Personal, miễn phí, cài trên máy)

Dùng khi bạn không muốn để file ở chế độ public.

1. Tải và cài **Fusion 360** bản *Personal Use* (miễn phí cho cá nhân) từ trang Autodesk.
2. Mở Fusion → panel bên trái **Data Panel** → bấm **Upload** → chọn file `.SLDPRT` / `.SLDASM`.
3. Đợi Fusion xử lý xong (trạng thái chuyển từ *Processing* sang bình thường), **double-click** để mở.
4. Vào **File → Export** → mục **Type** chọn **STEP Files (*.step)** → chọn thư mục lưu → **Export**.

---

## 4. Cách C — nếu bạn có sẵn SolidWorks

Nhanh nhất nếu máy nào đó của bạn (hoặc của bạn bè/trường) có cài SolidWorks:

1. Mở file trong SolidWorks.
2. **File → Save As**.
3. Mục **Save as type** chọn **STEP AP214 (*.step)** (hoặc AP242).
4. **Save**.

---

## 5. Đặt file STEP ở đâu?

Tạo thư mục mới trong repo:

```bash
cd /home/ncd/learnspaces/robot
mkdir -p canhtay_moi/nguon
```

Rồi đổ tất cả file `.step` vào đó. **Giữ nguyên tên file gốc, chỉ đổi phần đuôi.** Ví dụ:

| File gốc | File STEP đặt vào |
|---|---|
| `2. Base.SLDPRT` | `canhtay_moi/nguon/2. Base.step` |
| `2. 6 DOF ARM ASSEMBLY.SLDASM` | `canhtay_moi/nguon/2. 6 DOF ARM ASSEMBLY.step` |

Giữ nguyên tên (kể cả dấu cách và dấu chấm) để mình đối chiếu được với danh sách file gốc.

---

## 6. Bảng 26 file cần convert

Tick dần khi convert xong từng file:

- [ ] `1. cylinder.SLDPRT`
- [ ] `1. Disk 1 (edited).SLDPRT`
- [ ] `1. Disk.SLDPRT`
- [ ] `1.SLDPRT`
- [ ] `2. 6 DOF ARM ASSEMBLY.SLDASM`  ← **ưu tiên số 1**
- [ ] `2. 6 DOF ARM ASSEMBLY.SLDPRT`
- [ ] `2. Base.SLDPRT`
- [ ] `2. base support.SLDPRT`
- [ ] `2. support.SLDPRT`
- [ ] `3. Angle bracket.SLDPRT`
- [ ] `3. gear_link.SLDPRT`
- [ ] `4. gear link smal hole.SLDPRT`
- [ ] `4. intermidiate servo holder- independent.SLDPRT`
- [ ] `4. intermidiate servo holder.SLDPRT`
- [ ] `5. holder.SLDPRT`
- [ ] `5. mid link servo bracket.SLDPRT`
- [ ] `6. link1.SLDPRT`
- [ ] `6. servo 1. DS-339MG.SLDPRT`
- [ ] `7..SLDPRT`
- [ ] `7. top link servo bracket.SLDPRT`
- [ ] `8. gear link holder.SLDPRT`
- [ ] `8. mid link.SLDPRT`
- [ ] `9. gripper_new_base 2.SLDPRT`
- [ ] `Flange 2.SLDPRT`
- [ ] `Flange.SLDPRT`
- [ ] `Servo 3.SLDPRT`

> **Ngại làm đủ 26 file?** Không sao. Chỉ cần convert **`2. 6 DOF ARM ASSEMBLY.SLDASM`** là đủ,
> vì file lắp ráp đó đã chứa hình học của mọi chi tiết trong bộ kit.

---

## 7. Kiểm tra sau khi convert

Chạy ngay các lệnh này để chắc chắn file STEP hợp lệ:

```bash
cd /home/ncd/learnspaces/robot
ls -la canhtay_moi/nguon/
head -c 200 "canhtay_moi/nguon/2. Base.step"   # phai thay ISO-10303-21
```

File STEP hợp lệ **luôn** bắt đầu bằng dòng:

```
ISO-10303-21;
```

Nếu bạn thấy dòng đó → convert thành công.
Nếu thấy ký tự loạn xạ hoặc file rỗng (0 byte) → convert hỏng, làm lại.

Kiểm tra nhanh toàn bộ thư mục:

```bash
cd /home/ncd/learnspaces/robot
for f in canhtay_moi/nguon/*.step; do
  head -c 13 "$f" | grep -q "ISO-10303-21" && echo "OK   $f" || echo "HONG $f"
done
```

---

## 8. Convert xong thì làm gì tiếp?

Nhắn cho mình **"đã convert xong STEP"**.

Khi đó mình sẽ:

- Đọc hình học thật từ các file `.step` bằng FreeCAD.
- Dựng **bản vẽ kích thước từng chi tiết** (chiều dài, lỗ bắt vít, khoảng cách tâm trục) lấy đúng từ
  hình học thật của bộ kit, thay vì các con số đang ước lượng trong `cad/khung_robot/thong_so.py`.
- Đối chiếu số đo thật với mô hình URDF hiện tại và báo lại chỗ nào lệch.
