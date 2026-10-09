# Giải động học ngược (IK) giải tích của canhtay_nhom7, từng bước

File này giải bài toán IK mà `dong_hoc_nguoc.py` dùng: cho điểm đầu bút $(x, y, z)$, tìm góc 4 khớp $q_1..q_4$ bằng **công thức đóng**, không lặp. Các bước:

1. từ bảng DH viết ma trận của từng hàng;
2. nhân ra **ma trận cuối** ${}^{0}T_{7}$, tức là các phương trình;
3. chọn **4 phương trình** cho 4 ẩn;
4. giải từng ẩn bằng đại số.

Mỗi bước có số thật của một điểm trên chữ D. Mọi dòng `>>>` trong file là ví dụ chạy được (`test_giai_ik.py` chạy lại toàn bộ bằng doctest).

Ký hiệu: $c_1 = \cos\theta_1$, $s_1 = \sin\theta_1$, $c_{23} = \cos(\theta_2+\theta_3)$, $c_\varphi = \cos\varphi$, … Độ dài tính bằng mm.

## 1. Bài toán

- Khớp 5 và khớp 6 luôn bằng 0 (quy ước gửi lệnh của nhóm). Chỉ còn 4 ẩn: $q_1, q_2, q_3, q_4$.
- Cho trước điểm đầu bút $p = (x, y, z)$ trên chữ "TDBAO", tìm $q_1..q_4$ sao cho đầu bút tới đúng $p$.
- Góc trong bảng DH: $\theta_i = q_i + \theta_{lệch,i}$. Góc gửi cho Gazebo là $q_i$ (= góc URDF).

## 2. Bảng DH (Modified DH / Craig, như DHViz) và ma trận một hàng

| i | α(i−1) (độ) | a(i−1) (mm) | d(i) (mm) | θ_lệch(i) (độ) | khớp |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 92.5970 | 0.000000 | q1 (đế) |
| 2 | −90 | 10.6250 | 0 | −89.796704 | q2 (vai) |
| 3 | 0 | 77.7865 | 0 | −0.203296 | q3 (khuỷu) |
| 4 | 0 | 101.9860 | 15.5630 | 90.000000 | q4 (cổ tay) |
| 5 | 90 | 27.2950 | 70.6860 | −91.910309 | q5 = 0 |
| 6 | 90 | 13.0722 | 5.0468 | 100.490408 | q6 = 0 |
| 7 | 0 | 86.6229 | 0 | 0 | cố định: gốc khung 7 = đầu bút |

Theo quy ước Craig, mỗi hàng là ${}^{i-1}T_i = R_x(\alpha_{i-1})\,T_x(a_{i-1})\,R_z(\theta_i)\,T_z(d_i)$. Nhân ra ta được:

$$
{}^{i-1}T_{i} =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i & 0 & a_{i-1}\\
\sin\theta_i\cos\alpha_{i-1} & \cos\theta_i\cos\alpha_{i-1} & -\sin\alpha_{i-1} & -d_i\sin\alpha_{i-1}\\
\sin\theta_i\sin\alpha_{i-1} & \cos\theta_i\sin\alpha_{i-1} & \cos\alpha_{i-1} & d_i\cos\alpha_{i-1}\\
0 & 0 & 0 & 1
\end{bmatrix}
$$

Trong code đây là hàm `_A_dh(i, q)` của `dong_hoc_nguoc.py`.

## 3. Bảy ma trận của canhtay_nhom7

Thay số của 4 hàng đầu vào. Ở đây $d_1 = 92.597$, $a_1 = 10.625$, $a_2 = 77.7865$, $a_3 = 101.986$, $d_4 = 15.563$.

$$
{}^{0}T_{1}=\begin{bmatrix}c_1&-s_1&0&0\\ s_1&c_1&0&0\\ 0&0&1&d_1\\ 0&0&0&1\end{bmatrix}\quad
{}^{1}T_{2}=\begin{bmatrix}c_2&-s_2&0&a_1\\ 0&0&1&0\\ -s_2&-c_2&0&0\\ 0&0&0&1\end{bmatrix}\quad
{}^{2}T_{3}=\begin{bmatrix}c_3&-s_3&0&a_2\\ s_3&c_3&0&0\\ 0&0&1&0\\ 0&0&0&1\end{bmatrix}\quad
{}^{3}T_{4}=\begin{bmatrix}c_4&-s_4&0&a_3\\ s_4&c_4&0&0\\ 0&0&1&d_4\\ 0&0&0&1\end{bmatrix}
$$

Hàng 5, 6, 7 có $q_5 = q_6 = 0$, nên cả ba là **số cố định**. Nhân chúng lại được một ma trận hằng ${}^{4}T_{7} = {}^{4}T_{5}\,{}^{5}T_{6}\,{}^{6}T_{7}$, trong code là `T_4_7`:

```pycon
>>> import numpy as np
>>> import dong_hoc_nguoc as dh
>>> for hang in dh.T_4_7:
...     print('  '.join('%11.6f' % v for v in hang))
   0.006069     0.032778    -0.999444    22.340986
  -0.983285     0.182071    -0.000000  -155.861033
   0.181970     0.982739     0.033335     2.866046
   0.000000     0.000000     0.000000     1.000000

```

Cột 4 của ma trận này, $(r_x, r_y, r_z) = (22.341, -155.861, 2.866)$ mm, là **vị trí đầu bút nhìn trong khung 4**. Gọi các phần tử của phần xoay 3×3 là $m_{ij}$.

## 4. Nhân ra ma trận cuối ${}^{0}T_{7}$: đây là ma trận chứa các phương trình

**Bước 1: nhân 4 ma trận đầu.** Khớp 2, 3, 4 có trục song song ($\alpha_2 = \alpha_3 = 0$), nên trong tích các góc của chúng cộng lại thành một góc:

$$\varphi = \theta_2 + \theta_3 + \theta_4$$

Nhân ${}^{0}T_{1}\,{}^{1}T_{2}\,{}^{2}T_{3}\,{}^{3}T_{4}$ (đã kiểm bằng sympy):

$$
{}^{0}T_{4}=
\begin{bmatrix}
c_1 c_\varphi & -c_1 s_\varphi & -s_1 & c_1\,(a_1 + a_2 c_2 + a_3 c_{23}) - d_4 s_1\\
s_1 c_\varphi & -s_1 s_\varphi & c_1 & s_1\,(a_1 + a_2 c_2 + a_3 c_{23}) + d_4 c_1\\
-s_\varphi & -c_\varphi & 0 & d_1 - a_2 s_2 - a_3 s_{23}\\
0 & 0 & 0 & 1
\end{bmatrix}
$$

**Bước 2: nhân thêm ma trận hằng ${}^{4}T_{7}$.** Ta được **ma trận cuối**:

$$
{}^{0}T_{7} = {}^{0}T_{4}\;{}^{4}T_{7} =
\begin{bmatrix}
r_{11} & r_{12} & r_{13} & p_x\\
r_{21} & r_{22} & r_{23} & p_y\\
r_{31} & r_{32} & r_{33} & p_z\\
0 & 0 & 0 & 1
\end{bmatrix}
$$

**Cột 4** là vị trí đầu bút. Đặt $E = d_4 + r_z = 15.563 + 2.866 = 18.429$ mm, là độ lệch ngang của cánh tay khỏi mặt phẳng chứa nó:

$$p_x = c_1\,(a_1 + a_2 c_2 + a_3 c_{23} + r_x c_\varphi - r_y s_\varphi) - E\,s_1$$

$$p_y = s_1\,(a_1 + a_2 c_2 + a_3 c_{23} + r_x c_\varphi - r_y s_\varphi) + E\,c_1$$

$$p_z = d_1 - a_2 s_2 - a_3 s_{23} - r_x s_\varphi - r_y c_\varphi$$

Thay số:

$$p_x = c_1\,(10.625 + 77.7865\,c_2 + 101.986\,c_{23} + 22.341\,c_\varphi + 155.861\,s_\varphi) - 18.429\,s_1$$

$$p_y = s_1\,(10.625 + 77.7865\,c_2 + 101.986\,c_{23} + 22.341\,c_\varphi + 155.861\,s_\varphi) + 18.429\,c_1$$

$$p_z = 92.597 - 77.7865\,s_2 - 101.986\,s_{23} - 22.341\,s_\varphi + 155.861\,c_\varphi$$

**Phần xoay 3×3** là hướng của khung đầu bút. Công thức chung: $r_{1j} = c_1(m_{1j}c_\varphi - m_{2j}s_\varphi) - m_{3j}s_1$, $r_{2j} = s_1(m_{1j}c_\varphi - m_{2j}s_\varphi) + m_{3j}c_1$, $r_{3j} = -(m_{1j}s_\varphi + m_{2j}c_\varphi)$. Thay số:

$$r_{11} = c_1\,(0.006069\,c_\varphi + 0.983285\,s_\varphi) - 0.181970\,s_1 \qquad r_{12} = c_1\,(0.032778\,c_\varphi - 0.182071\,s_\varphi) - 0.982739\,s_1 \qquad r_{13} = -0.999444\,c_1 c_\varphi - 0.033335\,s_1$$

$$r_{21} = s_1\,(0.006069\,c_\varphi + 0.983285\,s_\varphi) + 0.181970\,c_1 \qquad r_{22} = s_1\,(0.032778\,c_\varphi - 0.182071\,s_\varphi) + 0.982739\,c_1 \qquad r_{23} = -0.999444\,s_1 c_\varphi + 0.033335\,c_1$$

$$r_{31} = 0.983285\,c_\varphi - 0.006069\,s_\varphi \qquad r_{32} = -0.182071\,c_\varphi - 0.032778\,s_\varphi \qquad r_{33} = 0.999444\,s_\varphi$$

**Kiểm ma trận viết tay so với FK nhân ma trận DH của code**, trên 1000 tư thế ngẫu nhiên. Lệch tới 1e-5 là do các hệ số $m_{ij}$ đã làm tròn 6 chữ số:

```pycon
>>> import math
>>> def ma_tran_cuoi(q):
...     t1, t2, t3, t4 = q + dh._TH0[:4]
...     phi = t2 + t3 + t4
...     c1, s1, c2, s2 = math.cos(t1), math.sin(t1), math.cos(t2), math.sin(t2)
...     c23, s23, cf, sf = math.cos(t2 + t3), math.sin(t2 + t3), math.cos(phi), math.sin(phi)
...     ngang = 10.625 + 77.7865 * c2 + 101.986 * c23 + 22.341 * cf + 155.861 * sf
...     return np.array([
...         [c1 * (0.006069 * cf + 0.983285 * sf) - 0.181970 * s1, c1 * (0.032778 * cf - 0.182071 * sf) - 0.982739 * s1,
...          -0.999444 * c1 * cf - 0.033335 * s1, c1 * ngang - 18.429 * s1],
...         [s1 * (0.006069 * cf + 0.983285 * sf) + 0.181970 * c1, s1 * (0.032778 * cf - 0.182071 * sf) + 0.982739 * c1,
...          -0.999444 * s1 * cf + 0.033335 * c1, s1 * ngang + 18.429 * c1],
...         [0.983285 * cf - 0.006069 * sf, -0.182071 * cf - 0.032778 * sf, 0.999444 * sf,
...          92.597 - 77.7865 * s2 - 101.986 * math.sin(t2 + t3) - 22.341 * sf + 155.861 * cf]])
>>> rng = np.random.default_rng(0)
>>> lech = max(np.abs(ma_tran_cuoi(q) - dh.khung_dh([*q, 0.0, 0.0])[7][:3]).max()
...            for q in rng.uniform(-math.pi / 2, math.pi / 2, (1000, 4)))
>>> print('lech lon nhat %.4f (vi tri mm / phan tu xoay)' % lech)
lech lon nhat 0.0001 (vi tri mm / phan tu xoay)

```

## 5. Bốn phương trình để giải lấy từ đâu

Cho đầu bút tới đúng $p = (x, y, z)$ nghĩa là ma trận cuối phải có cột 4 bằng $p$.

| # | Phương trình | Lấy từ |
|---|---|---|
| (1) | pₓ = x | hàng 1, cột 4 của ⁰T₇ |
| (2) | p_y = y | hàng 2, cột 4 của ⁰T₇ |
| (3) | p_z = z | hàng 3, cột 4 của ⁰T₇ |
| (4) | φ = θ₂ + θ₃ + θ₄ = 151° | **phần xoay** của ⁰T₇: độ nghiêng của bút, do ta chọn |

**Vì sao chỉ có (1)(2)(3) thì chưa đủ.** Có 4 ẩn mà chỉ 3 phương trình, nên vô số nghiệm: cùng một điểm, cánh tay có thể với tới bằng nhiều tư thế, bút nghiêng nhiều kiểu.

**Vì sao phương trình thứ 4 phải lấy từ phần xoay, và chỉ lấy được 1.**
- Một ma trận cuối mô tả 6 thứ: 3 toạ độ vị trí và 3 góc hướng. Tay chỉ có 4 khớp nên không đạt được 6 điều kiện cùng lúc.
- Nhìn phần xoay ở mục 4: mọi $r_{ij}$ chỉ chứa $\theta_1$ và $\varphi$. Mà $\theta_1$ đã bị (1)(2) quyết định (tay phải quay về phía điểm cần tới).
- Vì vậy hướng bút còn đúng **1 bậc tự do là φ**. Hàng 3 của phần xoay ($r_{31}, r_{32}, r_{33}$) chỉ chứa φ: đó là **độ nghiêng của bút so với phương thẳng đứng**.
- Cụ thể, hướng bút là trục $z_5$ (trục kim). Trong khung 4 nó là $(0, -1, 0)$, đọc từ ${}^{4}T_{5}$. Đổi sang khung đế: $z_5 = -(\text{cột 2 của } {}^{0}R_{4}) = (c_1 s_\varphi,\ s_1 s_\varphi,\ c_\varphi)$.
- φ = 180° là bút thẳng đứng chĩa xuống; φ = 0 là bút chĩa thẳng lên (tư thế q = 0).
- Chọn phương trình (4): **bút nghiêng cố định φ = 151°** cho mọi điểm. Vì sao là 151°: mục 8.

Ngoài ra, $\theta_{lệch,2}+\theta_{lệch,3}+\theta_{lệch,4} = -89.796704 - 0.203296 + 90 = 0$, nên $\varphi = q_2 + q_3 + q_4$, tức có thể tính φ thẳng từ góc khớp gửi đi.

```pycon
>>> v = dh.khung_dh(np.radians([10.0, 30.0, 40.0, 50.0, 0.0, 0.0]))[5][:3, 2]     # truc z5 that
>>> c1, s1, sf, cf = (math.cos(math.radians(10)), math.sin(math.radians(10)),
...                   math.sin(math.radians(120)), math.cos(math.radians(120)))  # phi = 30 + 40 + 50
>>> print(np.allclose(v, [c1 * sf, s1 * sf, cf]), round(math.degrees(dh._TH0[1:4].sum()), 9) == 0)
True True

```

## 6. Giải từng ẩn

Đặt $\rho' = a_1 + u$ với

$$u = a_2 c_2 + a_3 c_{23} + r_x c_\varphi - r_y s_\varphi,\qquad v = a_2 s_2 + a_3 s_{23} + r_x s_\varphi + r_y c_\varphi .$$

Hệ (1)(2)(3) viết gọn thành:

$$x = c_1\,\rho' - E\,s_1 \qquad (1)$$

$$y = s_1\,\rho' + E\,c_1 \qquad (2)$$

$$z = d_1 - v \qquad (3)$$

Hình trong mặt phẳng cánh tay (mặt phẳng đứng chứa khớp 2, 3, 4): u nằm ngang hướng ra xa đế, v hướng **xuống**.

```
   khop 2 (vai) o----------------------------------> u (ngang, ra xa de)
                 \ a2 = 77.79
                  \           khop 4 (co tay) = (wu, wv)
          khop 3   o--------------o
           (khuyu)     a3 = 101.99  \
                                     \  khau cung 157.454 mm (khop 4 -> dau but), nghieng theo phi
                                      \
                                       * dau but = (u, v)
                                       |
                                       v  v (xuong)
```

Ví dụ số dùng suốt mục này: điểm đầu mảnh #15 (chữ D) $p = (224.987,\ 32.570,\ 0)$ mm, φ = 151°.

```pycon
>>> x, y, z = 224.987, 32.570, 0.0
>>> phi = math.radians(151.0)
>>> rx, ry, rz = dh.R_BUT
>>> print('%.4f %.4f %.4f %.4f %.4f' % (dh.D1, dh.A1, dh.A2, dh.A3, dh.E))
92.5970 10.6250 77.7865 101.9860 18.4290

```

### Bước 1: θ₁ từ (1) và (2)

- Bình phương (1) và (2) rồi cộng lại: $x^2 + y^2 = \rho'^2 + E^2$, suy ra $\rho' = \pm\rho$ với $\rho = \sqrt{x^2 + y^2 - E^2}$.
- Đặt $x = r\cos\beta,\ y = r\sin\beta$ với $\beta = \operatorname{atan2}(y, x)$, và $\rho' = r\cos\gamma,\ E = r\sin\gamma$ với $\gamma = \operatorname{atan2}(E, \rho')$.
- Khi đó (1) thành $\cos\beta = \cos(\theta_1 + \gamma)$, (2) thành $\sin\beta = \sin(\theta_1+\gamma)$.

$$\boxed{\theta_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(E,\ \rho)}$$

Đây đúng là công thức θ₁ của robot PUMA 560 trong sách Craig, vì PUMA cũng có vai lệch ngang. Nếu $E = 0$ thì nó rút về $\theta_1 = \operatorname{atan2}(y, x)$ quen thuộc.

```pycon
>>> rho = math.sqrt(x * x + y * y - dh.E ** 2)
>>> t1 = math.atan2(y, x) - math.atan2(dh.E, rho)
>>> print('rho = %.4f   atan2(y,x) = %.4f   atan2(E,rho) = %.4f   theta1 = %.4f do'
...       % (rho, math.degrees(math.atan2(y, x)), math.degrees(math.atan2(dh.E, rho)), math.degrees(t1)))
rho = 226.5840   atan2(y,x) = 8.2371   atan2(E,rho) = 4.6499   theta1 = 3.5873 do

```

### Bước 2: u và v

- Từ $\rho' = \rho$ suy ra $u = \rho - a_1$.
- Từ (3) suy ra $v = d_1 - z$.

```pycon
>>> u, v = rho - dh.A1, dh.D1 - z
>>> print('u = %.4f   v = %.4f' % (u, v))
u = 215.9590   v = 92.5970

```

### Bước 3: bỏ khâu cuối, vì φ đã biết

Hai số hạng chứa $r_x, r_y$ chỉ phụ thuộc φ, nên đã biết. Chuyển chúng sang vế trái:

$$w_u = u - (r_x c_\varphi - r_y s_\varphi) = a_2 c_2 + a_3 c_{23}$$

$$w_v = v - (r_x s_\varphi + r_y c_\varphi) = a_2 s_2 + a_3 s_{23}$$

$(w_u, w_v)$ là vị trí **khớp 4** (cổ tay) trong mặt phẳng, tính từ khớp 2. Phần còn lại là bài toán tay phẳng 2 khâu $a_2, a_3$ quen thuộc.

```pycon
>>> wu = u - (rx * math.cos(phi) - ry * math.sin(phi))
>>> wv = v - (rx * math.sin(phi) + ry * math.cos(phi))
>>> print('wu = %.4f   wv = %.4f   |w| = %.4f' % (wu, wv, math.hypot(wu, wv)))
wu = 159.9360   wv = -54.5533   |w| = 168.9839

```

### Bước 4: θ₃ (bình phương rồi cộng)

$$w_u^2 + w_v^2 = a_2^2 + a_3^2 + 2a_2a_3(c_2c_{23} + s_2s_{23}) = a_2^2 + a_3^2 + 2a_2a_3\,c_3$$

$$\boxed{\cos\theta_3 = \frac{w_u^2 + w_v^2 - a_2^2 - a_3^2}{2a_2a_3},\qquad \theta_3 = \pm\arccos(\cos\theta_3)}$$

Nếu $|\cos\theta_3| > 1$ thì điểm **ngoài tầm**: khoảng cách vai–cổ tay lớn hơn $a_2 + a_3$ hoặc nhỏ hơn $|a_2 - a_3|$.

```pycon
>>> c3 = (wu * wu + wv * wv - dh.A2 ** 2 - dh.A3 ** 2) / (2 * dh.A2 * dh.A3)
>>> t3 = math.acos(c3)
>>> print('cos(theta3) = %.6f   theta3 = %.4f do' % (c3, math.degrees(t3)))
cos(theta3) = 0.762857   theta3 = 40.2833 do

```

### Bước 5: θ₂ (khai triển cos/sin của tổng)

Thay $c_{23} = c_2c_3 - s_2s_3$ và $s_{23} = s_2c_3 + c_2s_3$:

$$w_u = (a_2 + a_3c_3)\,c_2 - (a_3s_3)\,s_2,\qquad w_v = (a_2 + a_3c_3)\,s_2 + (a_3s_3)\,c_2$$

Đặt $k_1 = a_2 + a_3c_3$, $k_2 = a_3s_3$ và $\delta = \operatorname{atan2}(k_2, k_1)$. Khi đó $w_u = k\cos(\theta_2 + \delta)$, $w_v = k\sin(\theta_2 + \delta)$, nên:

$$\boxed{\theta_2 = \operatorname{atan2}(w_v, w_u) - \operatorname{atan2}(a_3 s_3,\ a_2 + a_3 c_3)}$$

```pycon
>>> t2 = math.atan2(wv, wu) - math.atan2(dh.A3 * math.sin(t3), dh.A2 + dh.A3 * math.cos(t3))
>>> print('atan2(wv,wu) = %.4f   delta = %.4f   theta2 = %.4f do'
...       % (math.degrees(math.atan2(wv, wu)), math.degrees(math.atan2(dh.A3 * math.sin(t3), dh.A2 + dh.A3 * c3)),
...          math.degrees(t2)))
atan2(wv,wu) = -18.8342   delta = 22.9682   theta2 = -41.8024 do

```

### Bước 6: θ₄ từ phương trình (4)

$$\boxed{\theta_4 = \varphi - \theta_2 - \theta_3}$$

```pycon
>>> t4 = phi - t2 - t3
>>> print('theta4 = %.4f do' % math.degrees(t4))
theta4 = 152.5191 do

```

### Bước 7: đổi sang góc khớp gửi đi, rồi kiểm lại

$q_i = \theta_i - \theta_{lệch,i}$. Thay 4 góc vào FK, đầu bút phải về đúng $p$:

```pycon
>>> q = np.array([t1, t2, t3, t4]) - dh._TH0[:4]
>>> print('q =', np.round(np.degrees(q), 3), '  q2+q3+q4 = %.3f' % math.degrees(q[1:].sum()))
q = [ 3.587 47.994 40.487 62.519]   q2+q3+q4 = 151.000
>>> print('FK(q) = (%.6f, %.6f, %.6f)' % tuple(np.round(dh.diem_cuoi(q), 6) + 0.0),
...       ' lech < 1e-9 mm:', bool(np.linalg.norm(dh.diem_cuoi(q) - [x, y, z]) < 1e-9))
FK(q) = (224.987000, 32.570000, 0.000000)  lech < 1e-9 mm: True
>>> print(np.allclose(dh.dong_hoc_nguoc([x, y, z]), q))     # ham trong code ra dung cung ket qua
True

```

Hàm `dong_hoc_nguoc(p, phi)` trong `dong_hoc_nguoc.py` làm đúng 7 bước trên. Comment `(1)`..`(7)` trong hàm ứng với từng bước.

## 7. Hệ có mấy nghiệm, chọn nghiệm nào, khi nào không có nghiệm

Hai chỗ có dấu ± sinh ra **4 nghiệm**:
- $\rho' = \pm\rho$: với về phía trước, hoặc vặn đế 180° rồi với ra sau lưng;
- $\theta_3 = \pm\arccos$: khuỷu gập kiểu này hoặc kiểu ngược lại.

Với điểm ví dụ:

```pycon
>>> for dau_rho in (1, -1):
...     for dau_3 in (1, -1):
...         r = dau_rho * rho
...         a = math.atan2(y, x) - math.atan2(dh.E, r)
...         wu_ = (r - dh.A1) - (rx * math.cos(phi) - ry * math.sin(phi))
...         c = (wu_ ** 2 + wv ** 2 - dh.A2 ** 2 - dh.A3 ** 2) / (2 * dh.A2 * dh.A3)
...         if abs(c) > 1:
...             print('%+d rho, %+d theta3: cos(theta3) = %.3f > 1 -> khong co nghiem' % (dau_rho, dau_3, c))
...             continue
...         b3 = dau_3 * math.acos(c)
...         b2 = math.atan2(wv, wu_) - math.atan2(dh.A3 * math.sin(b3), dh.A2 + dh.A3 * math.cos(b3))
...         qq = np.array([a, b2, b3, phi - b2 - b3]) - dh._TH0[:4]
...         print('%+d rho, %+d theta3: q =' % (dau_rho, dau_3), np.round(np.degrees(qq), 3),
...               ' trong +-88 do:', bool(np.all(np.abs(qq) <= dh.GIOI_HAN)))
+1 rho, +1 theta3: q = [ 3.587 47.994 40.487 62.519]  trong +-88 do: True
+1 rho, -1 theta3: q = [ 3.587 93.931 -40.08  97.149]  trong +-88 do: False
-1 rho, +1 theta3: cos(theta3) = 4.570 > 1 -> khong co nghiem
-1 rho, -1 theta3: cos(theta3) = 4.570 > 1 -> khong co nghiem

```

Code chọn $\rho' = +\rho$ và $\theta_3 > 0$. Với mọi điểm của chữ TDBAO, đây là nghiệm duy nhất nằm trong giới hạn.

`dong_hoc_nguoc` báo `ValueError`, ghi rõ lý do, trong 3 trường hợp:
- $x^2 + y^2 \le E^2$: điểm sát trục khớp 1 quá, không có ρ;
- $|\cos\theta_3| > 1$: ngoài tầm;
- một góc khớp vượt **±88°**.

Giới hạn thật của khớp (URDF) là ±90°. Code chừa 2° vì node `cong_lenh` kẹp mọi góc vượt ±90°: nếu nghiệm nằm sát 90° thì chỉ cần sai số tính toán là lệnh bị kẹp, và đầu bút lệch khỏi chỗ IK tính. Ngoài ra, khớp chạm đúng giới hạn thì Gazebo/DART dễ kẹt.

## 8. Vì sao φ = 151° và vì sao chữ được xoay

- **Chữ chạy theo +x** (bản cũ: từ 139 tới 281 mm tính từ đế): không có φ cố định nào viết hết được. Gần đế cần φ khoảng 166–179°, xa đế cần φ ≤ 135°; nếu không, có khớp vượt ±90°. Bút thẳng đứng (φ = 180°) không đạt ở bất kỳ điểm nào.
- **Xoay chữ −90° quanh (210, 0)**: chữ chạy theo −y, đầu chữ hướng ra xa đế, khung x 194.5..225.5, y −70.8..70.8 mm. Khi đó mọi điểm cách đế gần như bằng nhau (ρ từ 194 tới 235 mm), nên một φ dùng được cho cả chữ. Dò φ trên cả đường bút:
  - φ ≤ 147.5°: q3 vượt 88°;
  - φ ≥ 152°: góc chữ T (225.0, 70.8) ngoài tầm, vì khuỷu phải duỗi thẳng hơn mức được;
  - **φ = 151°**: mọi góc khớp còn cách ±88° ít nhất 7.9°, và khuỷu chưa thẳng (q3 ≥ 20.2°).

```pycon
>>> Q = np.vstack([l.Q for l in dh.tinh_ca_chu()])
>>> print(len(Q), 'diem;  q min', np.round(np.degrees(Q.min(0)), 1), ' q max', np.round(np.degrees(Q.max(0)), 1))
2588 diem;  q min [-23.8  19.3  20.2  50.6]  q max [13.2 60.5 80.1 70.3]

```

## 9. Tóm tắt (đúng thứ tự code chạy)

| Bước | Công thức | Từ phương trình |
|---|---|---|
| 1 | ρ = √(x² + y² − E²), θ₁ = atan2(y, x) − atan2(E, ρ) | (1), (2) |
| 2 | u = ρ − a₁, v = d₁ − z | (1), (2), (3) |
| 3 | w_u = u − (r_x cos φ − r_y sin φ), w_v = v − (r_x sin φ + r_y cos φ) | (4) |
| 4 | cos θ₃ = (w_u² + w_v² − a₂² − a₃²) / (2a₂a₃), θ₃ = +arccos | (1)(2)(3) bình phương rồi cộng |
| 5 | θ₂ = atan2(w_v, w_u) − atan2(a₃ sin θ₃, a₂ + a₃ cos θ₃) | khai triển cos/sin của tổng |
| 6 | θ₄ = φ − θ₂ − θ₃ | (4) |
| 7 | qᵢ = θᵢ − θ_lệch,i; kiểm \|qᵢ\| ≤ 88° | |

Mọi hằng số ($d_1, a_1, a_2, a_3, E, r_x, r_y$) được code tính thẳng từ bảng DH, không gõ tay. Muốn đổi bảng DH thì chỉ sửa `BANG_DH_DO`.
