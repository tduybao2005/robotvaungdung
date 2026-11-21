"""
Bang DH (Modified / Craig) SUY TU chuoi URDF - khong go tay con so nao.

Vi sao suy chu khong go: bang DH cu trong canhtay/dong_hoc_v2.py duoc go tay tu thuoc
day, va no da lac hau tu luc mo hinh chuyen sang dung mesh CAD. Ban nay tinh lai tu
chinh <origin>/<axis> cua URDF moi lan goi, roi TU KIEM tra bang cach so FK hai duong
voi nhau (kiem_tra()). Hai ben lech qua 1e-9 m la nem loi ngay.

Quy uoc Craig:   T(i-1 -> i) = Rot(x, alpha[i-1]) . Tx(a[i-1]) . Rot(z, theta[i]) . Tz(d[i])

  z[i]      truc quay cua khop i
  x[i-1]    duong vuong goc chung tu z[i-1] sang z[i]
  a[i-1]    khoang cach z[i-1] -> z[i] do doc x[i-1]
  alpha[i-1] goc z[i-1] -> z[i] do quanh x[i-1]
  d[i]      khoang cach x[i-1] -> x[i] do doc z[i]
  theta[i]  goc x[i-1] -> x[i] do quanh z[i]   (= theta_lech[i] + q[i])

Chuoi DH khong tu no om het duoc URDF: con hai phep bien doi co dinh o hai dau -
T_DE (the gioi -> khung 0) va T_KIM (khung 6 -> TCP). Ca hai deu nam trong ket qua.

TRUC SONG SONG: khop 2 // khop 3 // khop 4 nen tich co huong z[i] x z[i+1] bang 0,
duong vuong goc chung KHONG duy nhat. Cho truong hop do lay duong noi ngan nhat giua
hai truc (thanh phan cua p[i+1] - p[i] vuong goc z[i]) - chon nay lam d[i+1] = 0.
"""
import math

import numpy as np

from canhtay_kit import dong_hoc as dh

# |z1 x z2| duoi nguong nay coi la hai truc SONG SONG.
# Do thang tren mo hinh: |z2 x z3| = 4.1e-8 (lech 2.4e-6 do - chi la sai so lam tron 6
# chu so cua <axis> trong URDF), con cap gan nhat con lai la |z3 x z4| = 3.3e-2 (1.89 do).
# Nguong 1e-6 nam gon giua hai gia tri do. De qua chat (1e-9) thi cap 2-3 roi vao nhanh
# giai he gan suy bien: d2 va d3 ra +-1 957 260 m tu triet tieu nhau - FK van dung nhung
# bang DH thanh vo nghia.
SONG_SONG = 1e-6


def _chuan(v):
    return np.asarray(v, float) / np.linalg.norm(v)


def _vuong_goc_chung(p1, z1, p2, z2):
    """(diem tren truc 1, diem tren truc 2, huong x) cua duong vuong goc chung.

    Truc song song thi duong vuong goc chung khong duy nhat: lay duong di qua p1.
    """
    n = np.cross(z1, z2)
    if np.linalg.norm(n) < SONG_SONG:
        w = (p2 - p1) - ((p2 - p1) @ z1) * z1          # phan vuong goc z1
        if np.linalg.norm(w) < SONG_SONG:
            return p1.copy(), p1.copy(), _chuan(np.cross(z1, [0.0, 0.0, 1.0])
                                                if abs(z1[2]) < 0.9
                                                else np.cross(z1, [1.0, 0.0, 0.0]))
        return p1.copy(), p1 + w, _chuan(w)
    # giai p1 + s.z1 + t.n = p2 + u.z2  ->  chan vuong goc tren moi truc
    s, t, u = np.linalg.solve(np.column_stack([z1, n, -z2]), p2 - p1)
    c1 = p1 + s * z1
    return c1, c1 + t * n, _chuan(n) * (1.0 if t >= 0 else -1.0)


def _goc_quanh(u, v, truc):
    """Goc co dau tu u sang v do quanh `truc` (u, v da vuong goc truc)."""
    return math.atan2(np.cross(u, v) @ truc, u @ v)


def tinh(khop=None):
    """Tra ve dict: bang DH + hai phep bien doi co dinh hai dau.

    {'alpha','a','d','theta_lech': 6 phan tu (rad/met), 'T_de', 'T_kim': ma tran 4x4}
    """
    khop = khop if khop is not None else dh.doc_khop()
    P, RL, Z = dh.khung(np.zeros(dh.SO_KHOP), khop)
    T_tcp = np.eye(4)
    T_tcp[:3, :3] = RL[-1] @ dh.R_TCP
    T_tcp[:3, 3] = P[-1] + RL[-1] @ dh.DIEM_TCP
    return tinh_tu_truc(P, Z, T_tcp)          # dung dh.khung, KHONG dung dh.tcp - tranh vong


def tinh_tu_truc(P, Z, T_tcp=None):
    """Bang DH tu DANH SACH TRUC KHOP - dung cho bat ky robot nao, khong rieng kit nay.

    P[i], Z[i] = mot diem tren truc khop i+1 va huong truc do, trong he the gioi, tai tu
    the q = 0. Tach ra khoi tinh() de chay duoc CUNG THUAT TOAN len mo hinh khac (vi du
    bang DHViz cu) roi so hai bang o CUNG MOT DANG CHUAN - khong thi hai cach tham so hoa
    khac nhau nhin nhu hai robot khac nhau du cung mot co cau.
    """
    P = [np.asarray(x, float) for x in P]
    Z = [_chuan(z) for z in Z]
    n = len(P)

    # goc khung va huong x cua tung khung, tai q = 0
    O, X = [None] * n, [None] * n
    for i in range(n - 1):
        c1, _, x = _vuong_goc_chung(P[i], Z[i], P[i + 1], Z[i + 1])
        O[i], X[i] = c1, x
    # khung cuoi: truc x giu nguyen huong khung truoc -> theta_lech[n-1] = 0
    X[n - 1] = X[n - 2]
    O[n - 1] = P[n - 1] + ((O[n - 2] - P[n - 1]) @ Z[n - 1]) * Z[n - 1]

    alpha, a, d, theta = [0.0] * n, [0.0] * n, [0.0] * n, [0.0] * n
    # khung 0 dat trung khung 1 (cung goc, cung huong) -> alpha[0] = a[0] = d[0] = 0
    O_truoc, X_truoc, Z_truoc = O[0], X[0], Z[0]
    for i in range(n):
        alpha[i] = _goc_quanh(Z_truoc, Z[i], X_truoc)
        a[i] = (O[i] - O_truoc) @ X_truoc
        d[i] = (O[i] - O_truoc) @ Z[i]
        theta[i] = _goc_quanh(X_truoc, X[i], Z[i])
        O_truoc, X_truoc, Z_truoc = O[i], X[i], Z[i]

    T_de = np.eye(4)
    T_de[:3, 0], T_de[:3, 2] = X[0], Z[0]
    T_de[:3, 1] = np.cross(Z[0], X[0])
    T_de[:3, 3] = O[0]
    # khung 0 = khung 1 luc q = 0, ma hang DH thu nhat da mang theta[0] roi, nen T_de
    # phai go phan do ra de khong tinh hai lan
    T_de = T_de @ np.linalg.inv(_hang(alpha[0], a[0], theta[0], d[0]))

    T_cuoi = np.eye(4)
    T_cuoi[:3, 0], T_cuoi[:3, 2] = X[n - 1], Z[n - 1]
    T_cuoi[:3, 1] = np.cross(Z[n - 1], X[n - 1])
    T_cuoi[:3, 3] = O[n - 1]
    return {'alpha': alpha, 'a': a, 'd': d, 'theta_lech': theta, 'T_de': T_de,
            'T_kim': np.eye(4) if T_tcp is None else np.linalg.inv(T_cuoi) @ T_tcp}


def _hang(alpha, a, theta, d):
    """Mot hang Craig: Rot(x,alpha).Tx(a).Rot(z,theta).Tz(d)."""
    ca, sa, ct, st = math.cos(alpha), math.sin(alpha), math.cos(theta), math.sin(theta)
    return np.array([[ct, -st, 0.0, a],
                     [st * ca, ct * ca, -sa, -sa * d],
                     [st * sa, ct * sa, ca, ca * d],
                     [0.0, 0.0, 0.0, 1.0]])


def fk(q, bang=None):
    """Dong hoc thuan DI BANG BANG DH. q = GOC NGUOI DUNG (xem dong_hoc.DAU).

    Bang DH luu theta THO theo <axis> cua URDF, con ca goi nay noi goc nguoi dung, nen
    phai nhan DAU o day. Go so vao DHViz thi PHAI TU NHAN DAU - DHViz khong biet gi ve no.
    """
    b = bang if bang is not None else tinh()
    T = b['T_de'].copy()
    for i in range(len(b['alpha'])):
        T = T @ _hang(b['alpha'][i], b['a'][i],
                      b['theta_lech'][i] + dh.DAU[i] * q[i], b['d'][i])
    return T @ b['T_kim']


def kiem_tra(bang=None, so_lan=200, hat=0):
    """So FK duong DH voi FK duong URDF tai `so_lan` tu the ngau nhien. Tra ve sai so max (m)."""
    b = bang if bang is not None else tinh()
    khop = dh.doc_khop()
    r = np.random.default_rng(hat)
    lech = 0.0
    for _ in range(so_lan):
        q = r.uniform(-math.pi, math.pi, dh.SO_KHOP)
        lech = max(lech, float(np.linalg.norm(fk(q, b)[:3, 3] - dh.tcp_urdf(q, khop))))
    return lech


def in_bang(bang=None):
    b = bang if bang is not None else tinh()
    n = len(b['alpha'])
    d = ['Bang DH (Craig / Modified) - suy tu URDF boi canhtay_kit/bang_dh.py',
         '',
         ' i | alpha(i-1) |   a(i-1)   |    d(i)    | theta_lech(i) | bien',
         '---+------------+------------+------------+---------------+---------']
    for i in range(n):
        d.append(' %d | %+9.4f  | %+10.6f | %+10.6f | %+12.4f  | q%d'
                 % (i + 1, math.degrees(b['alpha'][i]), b['a'][i], b['d'][i],
                    math.degrees(b['theta_lech'][i]), i + 1))
    d += ['', '(alpha, theta_lech tinh bang DO; a, d bang MET)', '',
          'T_de  (the gioi -> khung 0):', str(np.round(b['T_de'], 6)),
          '', 'T_kim (khung 6 -> TCP dau kim):', str(np.round(b['T_kim'], 6))]
    return '\n'.join(d)


if __name__ == '__main__':
    bang = tinh()
    print(in_bang(bang))
    print('\nSai so lon nhat so voi FK tu URDF, 200 tu the ngau nhien: %.3e m'
          % kiem_tra(bang))


# ---------------------------------------------------------------- dang DHViz

def _zxz(M):
    """Tach ma tran quay thanh Rz(t1).Rx(a).Rz(t2) - Euler z-x-z."""
    a = math.acos(max(-1.0, min(1.0, M[2, 2])))
    if abs(math.sin(a)) < 1e-9:                  # suy bien: gop hai goc z lam mot
        return math.atan2(M[1, 0], M[0, 0]), a, 0.0
    return math.atan2(M[0, 2], -M[1, 2]), a, math.atan2(M[2, 0], M[2, 1])


def _go_thanh_hai_hang(T):
    """Tach mot phep bien doi bat ky thanh HAI hang Craig.

    Mot hang Craig chi mang duoc 2 bac quay (Rot(x,alpha) roi Rot(z,theta)), ma phep
    quay tong quat can 3 - nen phai hai hang. Hang sau de a = d = 0 (thuan quay) cho
    he phuong trinh xac dinh.
    """
    R, t = T[:3, :3], T[:3, 3]
    a1 = float(t[0])
    d1 = float(math.hypot(t[1], t[2]))
    al1 = math.atan2(-t[1], t[2]) if d1 > 1e-12 else 0.0
    M = dh.rodrigues([1.0, 0.0, 0.0], -al1) @ R
    th1, al2, th2 = _zxz(M)
    return [(al1, a1, th1, d1), (al2, 0.0, th2, 0.0)]


def bang_dhviz(bang=None):
    """Bang DH dang NHAP THANG VAO DHViz: [(alpha, a, d, theta, bien)].

    THU TU COT theo dung bang cu cua user (canhtay/dong_hoc_v2.py DH_ROWS):
    alpha(i-1), a(i-1), d(i), theta(i) - KHONG phai alpha, a, theta, d.

    Khac tinh(): o day KHONG con T_de va T_kim roi ben ngoai. Chuoi bat dau ngay tai
    GOC THE GIOI (truc khop 1 cat mat tren thot) va ket thuc dung DIEM TCP, nen DHViz
    chi can bang nay la dung lai duoc ca canh tay.

      - T_de gop luon vao hang 1: truc khop 1 THANG DUNG di qua goc the gioi, nen
        alpha0 = a0 = 0 va ca T_de chui gon vao (theta1, d1).
      - T_kim khong gop vao hang 6 duoc (phep quay tong quat can 3 bac, mot hang chi
        mang 2) nen tra ra them HAI hang co dinh o cuoi.

    bien = so thu tu khop, hoac None neu hang do co dinh.
    """
    b = bang if bang is not None else tinh()
    n = len(b['alpha'])
    R0, t0 = b['T_de'][:3, :3], b['T_de'][:3, 3]
    if abs(t0[0]) > 1e-9 or abs(t0[1]) > 1e-9:
        raise RuntimeError('truc khop 1 khong di qua goc the gioi nen khong gop T_de '
                           'vao hang 1 duoc: %s' % b['T_de'])
    # z1 cung chieu +Z the gioi thi T_de = Rz(th0).Tz; NGUOC chieu (khop 1 da lat chieu
    # 20/09/2026, truc thanh 0 0 -1) thi T_de = Rx(pi).Rz(th0).Tz - van la MOT hang Craig,
    # chi khac alpha0 = pi thay vi 0. Rx(pi).Rz(th) co [0][0] = cos th, [1][0] = -sin th.
    if abs(R0[2, 2] - 1.0) < 1e-6:
        al0, th0 = 0.0, math.atan2(R0[1, 0], R0[0, 0])
    elif abs(R0[2, 2] + 1.0) < 1e-6:
        al0, th0 = math.pi, math.atan2(-R0[1, 0], R0[0, 0])
    else:
        raise RuntimeError('T_de khong phai Rz.Tz cung khong phai Rx(pi).Rz.Tz nen khong '
                           'gop vao hang 1 duoc: %s' % b['T_de'])
    hang = [(b['alpha'][i], b['a'][i], b['d'][i], b['theta_lech'][i], i + 1)
            for i in range(n)]
    # Phep gop chi dung khi hang 1 co alpha = a = 0, vi luc do Rz(th0).Tz(t0) moi di
    # xuyen qua duoc phan dau cua hang 1 ma khong sinh them bac tu do.
    if abs(hang[0][0]) > 1e-9 or abs(hang[0][1]) > 1e-9:
        raise RuntimeError('hang 1 co alpha/a khac 0 (%s) nen khong gop T_de vao duoc'
                           % (hang[0],))
    # d do trong he DA quay: hang Craig dat Tz(d) SAU Rot(x, al0), nen khi al0 = pi truc z
    # cua hang da lat, phai doi dau t0[2] thi moi ra dung t0. Bo quen buoc nay thi TCP lech
    # dung 2*t0[2] theo z (do that: 216.27 -> 31.07 mm).
    hang[0] = (al0, 0.0, hang[0][2] + float(t0[2]) * float(R0[2, 2]), hang[0][3] + th0, 1)
    for al, a, th, d in _go_thanh_hai_hang(b['T_kim']):
        hang.append((al, a, d, th, None))
    return hang


def fk_dhviz(q, hang=None):
    """FK di bang bang DHViz - de kiem lai. q = 6 GOC NGUOI DUNG (rad), xem dong_hoc.DAU."""
    h = hang if hang is not None else bang_dhviz()
    T = np.eye(4)
    for al, a, d, th, bien in h:
        T = T @ _hang(al, a, th + (0.0 if bien is None else
                                   dh.DAU[bien - 1] * q[bien - 1]), d)
    return T


def in_bang_dhviz(hang=None, don_vi='rad'):
    """In bang de go vao DHViz. don_vi = 'rad' (mac dinh, DHViz doi vay) hoac 'do'.

    DHViz chi nhan RADIAN cho theta nen mac dinh in radian, kem cot do de doi chieu
    bang mat. In du 6 chu so thap phan: 1e-6 rad = 0.00006 do, thua chinh xac.
    """
    h = hang if hang is not None else bang_dhviz()
    rad = don_vi == 'rad'
    d = ['Bang DH dang DHViz - nhap thang, khong can them gi hai dau',
         '',
         ' hang |  alpha(i-1)  |   a(i-1)   |    d(i)    |   theta(i)   | bien     | (do)',
         '------+--------------+------------+------------+--------------+----------+------------------']
    for i, (al, a, dd, th, bien) in enumerate(h, 1):
        d.append('  %2d  | %+12.6f | %+10.6f | %+10.6f | %+12.6f | %-8s | al %+9.4f  th %+9.4f'
                 % (i, al if rad else math.degrees(al), a, dd,
                    th if rad else math.degrees(th),
                    'q%d' % bien if bien else 'co dinh',
                    math.degrees(al), math.degrees(th)))
    d += ['',
          '(alpha, theta bang %s; a, d bang MET.' % ('RADIAN' if rad else 'DO'),
          ' theta(i) la GOC LECH - goc that la theta(i) + q(i), voi q = 0 la DIEM BASE.',
          ' Hai cot cuoi chi de doi chieu bang mat, dung go vao DHViz.)']
    return '\n'.join(d)
