thông số robot hiện tại: 
- điểm base nằm ở vị trí (0,0,0)
- điểm base khớp 1:
- điểm base khớp 2: 
- điểm base khớp 3: 
- điểm base khớp 4: 
- điểm base khớp 5:
- điểm base khớp 6:
- điểm đầu gripper:

RTROBOT chạy xung trong khoảng (min: 500, max: 2500)
thông số đo được bằng phần mềm RTROBOT: 
- góc base (0 độ) khớp 1: 1545 (dùng chân S26 trên RTROBOT)
- góc base (0 độ) khớp 2: 500 (dùng chân S27 trên RTROBOT) (min 500 không thể gập xuống nữa)
- góc base (0 độ) khớp 3: 1060 (dùng chân S28 trên RTROBOT)
- góc base (0 độ) khớp 4: 1445 (dùng chân S30 trên RTROBOT)
*Lưu ý: không dùng khớp 5 và khớp 6 (cố định)
- góc 90 độ của khớp 1: 525 
- khớp 2: không lên xoay qua chiều dương nên không dùng khớp này, mà nếu xoay qua chiều âm thì nó sẽ bị đụng xuống dưới 
- khớp 3: KHÔNG còn quay được tới 90 độ nữa. Từ 1060 (0 độ) quay tới 500 chỉ được khoảng 45 độ.

còn số liệu còn lại không thể quay qua được góc 90 độ nó bị giới hạn bởi xung và động cơ như sau:
- khớp 1: -80 độ (2500), 90 độ(525)
- khớp 2: cố định 
- khớp 3: -38 độ (2500), 45 độ (500)
- khớp 4: -87 độ (2500), 82 độ (500)
- khớp 5 (cố định ở xung 500), còn khớp 6 cố định (không dùng) tại vì không thay đổi gripper làm gì, khớp 5 thì chung hướng của 3 trục tọa độ với đầu gripper, còn khớp 6 thì dùng để đóng mở gripper nên không dùng (nhưng vẫn sẽ mô phỏng đầy đủ 6 khớp kèm với đường thẳng đúng với chiều dài từ khớp 6 tới đầu gripper) 


