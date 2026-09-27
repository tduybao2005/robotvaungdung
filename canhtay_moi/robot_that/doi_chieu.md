# Phieu doi chieu Gazebo <-> robot that

SINH TU DONG boi `canhtay_kit.doi_chieu` - dung sua tay, chay lai:

    python3 -m canhtay_kit.doi_chieu > canhtay_moi/robot_that/doi_chieu.md

Toa do tinh tu TAM MAT DE robot, don vi mm, truc nhu URDF.
Diem can do ngoai doi: **diem hai dau ham kim cham nhau** (kim da khep tu 22/09/2026).
Khop 5, 6 co dinh - khong dung toi. Tren bang Gazebo bam nut "Tu the kiem >"
de chay dung bo tu the nay, khoi go tay.

| # | tu the | k1 | k2 | k3 | k4 | xung 1 | xung 2 | xung 3 | xung 4 | x du kien | y du kien | z du kien | x do | y do | z do |
|--:|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| 1 | base - lam moc | +0 | +0 | +0 | +0 | 1690 | 2245 | 500 | 1135 | +298.7 | -19.7 | +217.8 | | | |
| 2 | chi khop 1: +30 | +30 | +0 | +0 | +0 | 1338 | 2245 | 500 | 1135 | +268.5 | +132.3 | +217.8 | | | |
| 3 | chi khop 1: -30 | -30 | +0 | +0 | +0 | 2042 | 2245 | 500 | 1135 | +248.8 | -166.4 | +217.8 | | | |
| 4 | chi khop 3: +30 (nang cang duoi) | +0 | +0 | +30 | +0 | 1690 | 2245 | 835 | 1135 | +245.6 | -19.7 | +369.5 | | | |
| 5 | chi khop 4: -30 (ngua kim len) | +0 | +0 | +0 | -30 | 1690 | 2245 | 500 | 1493 | +283.4 | -16.7 | +125.9 | | | |
| 6 | phoi hop ca bon khop | +20 | -15 | +40 | -20 | 1455 | 2064 | 947 | 1374 | +295.7 | +88.8 | +284.5 | | | |

## Cach doc ket qua

| trieu chung | ket luan |
|---|---|
| lech deu nhau o MOI tu the, ke ca tu the 1 | goc toa do khi do bi dat sai, khong phai robot |
| chi tu the 2 va 3 lech | base khop 1 sai. 1 mm o dau kim = 2.20 us |
| lech LON DAN khi goc ra xa base | sai DO DOC us/do, khong phai base |
| lech ngay o tu the 1 (base) | sai BASE |
| tu the 6 lech nhieu hon tong bon tu the truoc | co loi tich luy, xem lai chieu dai khau trong CAD |

