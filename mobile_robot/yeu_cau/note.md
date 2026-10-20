góc nhìn toàn cục: 
- robot di chuyển trên mặt phẳng oxy, xoay quanh trục z

trục x của robot
- robot di chuyển theo trục x với góc nhìn robot (tiến lùi)
- góc giữa x robot (xR) và x toàn cục (xi) là theta
- tọa độ không gian của robot (theo góc nhìn robot) được định nghĩa dựa trên 3 cái [xR, yR, theta]
- xR trùng xi thì theta = 0
- xR xoay ngược chiều kim đồng hồ thì theta dương (góc nhìn mũi tên trục z hướng vào người, x ngang, y thẳng đứng). Cùng chiều kim đồng hồ là chiều âm

Chiều quay bánh xe: 
- cùng chiều kim đồng hồ là âm, ngược chiều kim đồng hồ là dương 
- tự định nghĩa số thứ tự bánh xe 
- góc nhìn để xác định âm dương: góc nhìn từ bên ngoài vào bánh xe, bánh xe xoay ngược chiều kim đồng hồ là dương, cùng chiều kim đồng hồ là âm.

định nghĩa: 
x 1 chấm trên đầu = vận tốc theo trục x
y 1 chấm trên đầu = vận tốc theo trục y
theta 1 chấm trên đầu = 0 

vận tốc của 1 bánh xe được biểu diễn cụ thể trong công thức như sau:
- vận tốc toàn cục: Vi = [vận tốc theo trục xi, vận tốc theo trục yi, theta 1 chấm]
- vận tốc góc nhìn robot = [vận tốc theo trục xr, vận tốc theo trục yr, theta 1 chấm]
- ở cả 2 công thức 1 chấm thì theta 1 chấm đều giống nhau 
- Vr = R(theta) * Vi
- Vi = R(theta)^-1 * Vr

Động học thuận: (vận tốc của từng bánh xe tạm gọi là phi)
- động học thuận là từ vận tốc của 4 bánh xe ra được vận tốc toàn cục (Vi) hoặc vận tốc của robot (Vr)
- 1 trong Vi/Vr = f(l, r, theta, [phi1, phi2, phi3, phi4]). Trong đó l là khoảng cách từ tâm robot tới tâm bánh xe, r là bán kính bánh xe. Phần định nghĩa này m hãy kiểm tra lại xem coi t nói đúng không. Tài liệu này t tham khảo ở sách Introduction to autonomous mobile robots book

Động học ngược: (vận tốc của từng bánh xe tạm gọi là phi)
- động học ngược là từ vận tốc toàn cục (Vi) hoặc vận tốc của robot (Vr) ta suy ngược lại được vận tốc của từng bánh xe 
- công thức thì vẫn giống như công thức ở phía động học thuận 

alpha = góc tạo bởi xR và l 
beta = góc tạo bởi đường thẳng vuông góc với bánh xe (là đường thẳng mà nhìn thẳng vào tâm bánh xe giống như mắt mình nhìn vào) và l 
Vì xR là đường thẳng mà robot cần phải tiến về phía trước, vì vậy nên 2 bánh xe bên phải sẽ có góc alpha âm và 2 bánh xe bên trái sẽ có góc alpha dương
đạo hàm yR bắt buộc = 0 tại vì robot chỉ di chuyển theo trục x nên vận tốc của robot (theo góc nhìn robot) chỉ tăng giá trị đạo hàm xR
đạo hàm yI thì vẫn có giá trị vận tốc robot ở góc nhìn toàn cục 
sử dụng thuật toán Swedish Wheel 
