thông số robot hiện tại: 
- điểm base nằm ở vị trí (0,0,0) = MẶT TRÊN THỚT GỖ   [đơn vị mét, đo tại tư thế home q = 0]
- điểm base khớp 1: (0, 0, 0.0455)
- điểm base khớp 2: (0.021, 0, 0.061)
- điểm base khớp 3: (0.021, -0.104, 0.061)
- điểm base khớp 4: (0.021, -0.202, 0.061)
- điểm base khớp 5: (0.021, -0.202, 0.037)
- điểm base khớp 6: (0.021, -0.202, 0.037)   [trùng khớp 5: khớp 6 là trục đóng/mở kìm, không nằm trên chuỗi tới tool0]
- điểm đầu gripper (tool0 = tâm má kẹp): (0.021, -0.370, 0.037)

KHUNG v6 (17/09/2026): robot bắt thẳng lên THỚT GỖ TRÒN Ø350 × dày 40, đã bỏ bàn + cột nhôm 140
+ mica 5. Gốc toạ độ chuyển từ mặt bàn sang MẶT TRÊN thớt gỗ (thớt chiếm z ∈ [−0.040, 0]), nên
mọi số z ở trên đều bằng số cũ TRỪ 0.145.

QUY ƯỚC DẤU (khớp 2, 3, 4 — ba khớp song song): góc DƯƠNG = nâng tay LÊN, góc ÂM = hạ XUỐNG.
Trần dưới -25 độ của khớp 2 là CHẶN VA CHẠM (ở -29 độ tay chạm mặt bàn), không phải giới hạn servo
— servo còn dư xung tới khoảng -99 độ.

RTROBOT chạy xung trong khoảng (min: 500, max: 2500)
thông số đo được bằng phần mềm RTROBOT: 
- góc base (0 độ) khớp 1: 1545 (dùng chân S26 trên RTROBOT)
- góc base (0 độ) khớp 2: 1450 (dùng chân S27 trên RTROBOT); góc 90 độ của khớp 2: 500
- góc base (0 độ) khớp 3: 1060 (dùng chân S28 trên RTROBOT)
- góc base (0 độ) khớp 4: 1445 (dùng chân S30 trên RTROBOT)
*Lưu ý: khớp 5 và khớp 6 cố định, không dùng. Khớp 2 ĐÃ LẮP LẠI nên dùng được (xem dưới).
- góc 90 độ của khớp 1: 525 
- khớp 2: TRƯỚC ĐÂY không xoay lên được (0 độ nằm ngay đáy thang xung 500, xoay chiều âm thì đụng xuống dưới).
  Sau khi lắp lại: base 1450, chỉnh về xung 500 thì xoay được 90 độ. Giờ khớp này DÙNG ĐƯỢC.
- khớp 3: KHÔNG còn quay được tới 90 độ nữa. Từ 1060 (0 độ) quay tới 500 chỉ được khoảng 45 độ.

còn số liệu còn lại không thể quay qua được góc 90 độ nó bị giới hạn bởi xung và động cơ như sau:
- khớp 1: -80 độ (2500), 90 độ(525)
- khớp 2: -25 độ (1714), 0 độ (1450), 90 độ (500)
- khớp 3: -38 độ (2500), 45 độ (500)
- khớp 4: -87 độ (2500), 82 độ (500)
- khớp 5 (cố định ở xung 500), còn khớp 6 cố định (không dùng) tại vì không thay đổi gripper làm gì, khớp 5 thì chung hướng của 3 trục tọa độ với đầu gripper, còn khớp 6 thì dùng để đóng mở gripper nên không dùng (nhưng vẫn sẽ mô phỏng đầy đủ 6 khớp kèm với đường thẳng đúng với chiều dài từ khớp 6 tới đầu gripper) 


