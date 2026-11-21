"""
Node ve_2d: doc diem cuoi /tcp_pose, ve lai duong di cua dau tay thanh hinh 2D nhin tu tren xuong
(x sang phai, y len tren, don vi mm) va phat len 1 trang web cho moi nguoi cung xem.

Dai viet |z| <= nguong_z_mm (mac dinh 10 mm: sai so tong 2 cm, user chot 06/10/2026):
  CHAM  |z| <= nguong  -> DANG VIET, to theo z (21 bac): den = dung mat, xanh duong = cao hon,
                          cam -> do tham = thap hon. Dem la net.
  DUOI  z < -nguong    -> tim "xuyen qua nguong" (khong dem la net)
  TREN  z > +nguong    -> xam dut "nhac but" (an duoc tren trang)
Diem luu [x, y, z] mm; mau tinh o trinh duyet tu z. Doan noi 2 diem lien tiep lay mau diem SAU.

Trang web: http://<IP may robot>:<cong>/   cong mac dinh = 8000 + ROS_DOMAIN_ID
(canhtay_kit_v2 ID 1 -> 8001, canhtay_nhom7 ID 2 -> 8002). Nut "Luot moi" (bam 2 lan) xoa het cho
nguoi sau viet. Xoa bang lenh: ros2 service call /ve_2d/xoa std_srvs/srv/Trigger
Khung xem: mo ra thay tron dia tam voi (tam_voi_mm; launch nhom7 345, kit_v2 400). Lan chuot / chum
2 ngon de zoom quanh cho tro, keo de doi, nhap dup zoom x2; nut Toan mat / Vua net / + / -.

Chay: gazebo.launch.py tu chay (ve_2d:=false de tat; cong_ve:=..., nguong_z_mm:=...).
FILE NAY Y HET TUNG BYTE o canhtay_nhom7 va canhtay_kit_v2/ghi_de/canhtay_kit (test_hai_ban_sao_y_het)
-> khong import gi cua goi.
"""
import json
import math
import os
import threading
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from geometry_msgs.msg import PointStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger

KHUNG = 'base_link'     # frame_id cua /tcp_pose o ca 2 canh tay; ban tin khung khac (LAN chung) bo
BUOC_MM = 0.2           # diem CUNG MUC cach diem truoc (xy) < 0.2 mm thi bo (/tcp_pose nhom7 ~1000 Hz)
BUOC_Z_MM = 0.5         # trong dai viet: z doi >= 0.5 mm thi van ghi (mau doi) du xy dung yen
TOI_DA = 100000         # so diem toi da 1 luot - day thi ngung ghi, trang bao bam "Luot moi"
TREN, CHAM, DUOI = 0, 1, 2      # muc: nhac but / trong dai viet / xuyen qua nguong
TAM_VOI_MM = 400.0   # ban kinh vung lam viec tren mat z = 0 (mm) - khung xem mac dinh


class BangVe:
    """Hinh ve cua luot hien tai. ROS callback ghi, cac luong HTTP doc -> moi truy cap qua _khoa."""

    def __init__(self, nguong_z_mm=10.0, buoc_mm=BUOC_MM, toi_da=TOI_DA):
        self.nguong = float(nguong_z_mm)
        self.buoc = float(buoc_mm)
        self.toi_da = int(toi_da)
        self._khoa = threading.Lock()
        self._ma = uuid.uuid4().hex[:8]     # doi moi lan node chay lai -> trang dang mo tu ve lai tu dau
        self.luot = 1
        self.diem = []                      # [x_mm, y_mm, z_mm]
        self.so_net = 0                     # so doan lien tuc CHAM
        self.z_thap_nhat = None             # z nho nhat (mm) cua luot, ke ca diem bi loc
        self.hien_tai = None                # [x, y, z] mm moi nhat (con tro)

    @property
    def phien(self):
        return '%s-%d' % (self._ma, self.luot)

    def muc(self, z_mm):
        if z_mm > self.nguong:
            return TREN
        if z_mm < -self.nguong:
            return DUOI
        return CHAM

    def them(self, x_m, y_m, z_m):
        """1 diem /tcp_pose (met). Tra True neu diem duoc ghi vao hinh."""
        if not all(math.isfinite(t) for t in (x_m, y_m, z_m)):
            return False
        # lam tron TRUOC khi phan muc -> trinh duyet (chi thay so da tron) phan muc giong het
        x, y, z = round(x_m * 1000.0, 2), round(y_m * 1000.0, 2), round(z_m * 1000.0, 1)
        m = self.muc(z)
        with self._khoa:
            self.hien_tai = [x, y, z]
            if self.z_thap_nhat is None or z < self.z_thap_nhat:
                self.z_thap_nhat = z
            if len(self.diem) >= self.toi_da:
                return False
            truoc = self.diem[-1] if self.diem else None
            m_truoc = self.muc(truoc[2]) if truoc else None
            if (m_truoc == m and math.hypot(x - truoc[0], y - truoc[1]) < self.buoc
                    and (m != CHAM or abs(z - truoc[2]) < BUOC_Z_MM)):
                return False
            if m == CHAM and m_truoc != CHAM:
                self.so_net += 1
            self.diem.append([x, y, z])
            return True

    def xoa(self):
        """Luot moi: bo het diem, tra phien moi."""
        with self._khoa:
            self.luot += 1
            self.diem = []
            self.so_net = 0
            self.z_thap_nhat = None
            return self.phien

    def lay(self, phien, tu):
        """Diem tu chi so `tu` cua luot `phien`; phien khac (vua xoa / node chay lai) -> tu dau."""
        with self._khoa:
            if phien != self.phien:
                tu = 0
            tu = max(0, min(int(tu), len(self.diem)))
            return {'phien': self.phien, 'luot': self.luot, 'tu': tu, 'diem': self.diem[tu:],
                    'tong': len(self.diem), 'so_net': self.so_net,
                    'day': len(self.diem) >= self.toi_da, 'hien_tai': self.hien_tai,
                    'z_thap_nhat': self.z_thap_nhat, 'nguong_z_mm': self.nguong}


class _MayChu(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_port = False    # 2 node cung cong phai bao loi, khong am tham chia cong


def tao_may_chu(bang, cong, ten, tam_voi_mm=TAM_VOI_MM):
    """May chu web chay nen. cong = 0 -> he dieu hanh tu chon (test). Cong ban -> OSError."""
    trang = TRANG.replace('@TEN@', ten).replace('@TAM_VOI@', '%g' % float(tam_voi_mm)).encode('utf-8')

    class XuLy(BaseHTTPRequestHandler):
        def _gui(self, ma, kieu, than):
            self.send_response(ma)
            self.send_header('Content-Type', kieu)
            self.send_header('Content-Length', str(len(than)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(than)

        def _json(self, d):
            self._gui(200, 'application/json', json.dumps(d).encode('utf-8'))

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == '/':
                self._gui(200, 'text/html; charset=utf-8', trang)
            elif u.path == '/du_lieu':
                q = parse_qs(u.query)
                try:
                    tu = int(q.get('tu', ['0'])[0])
                except ValueError:
                    tu = 0
                self._json(bang.lay(q.get('phien', [''])[0], tu))
            elif u.path == '/xoa':
                self._gui(405, 'text/plain; charset=utf-8', b'xoa phai dung POST')
            else:
                self._gui(404, 'text/plain; charset=utf-8', b'khong co')

        def do_POST(self):
            try:
                n = int(self.headers.get('Content-Length') or 0)
            except ValueError:
                n = 0
            if n > 0:
                self.rfile.read(n)
            if urlparse(self.path).path == '/xoa':
                self._json({'phien': bang.xoa()})
            else:
                self._gui(404, 'text/plain; charset=utf-8', b'khong co')

        def log_message(self, *a):      # khong in moi request ra terminal Gazebo
            pass

    may = _MayChu(('0.0.0.0', cong), XuLy)
    threading.Thread(target=may.serve_forever, daemon=True).start()
    return may


def cong_mac_dinh():
    """8000 + ROS_DOMAIN_ID: ID 1 (canhtay_kit_v2) -> 8001, ID 2 (canhtay_nhom7) -> 8002."""
    try:
        return 8000 + int(os.environ.get('ROS_DOMAIN_ID') or 0)
    except ValueError:
        return 8000


class Ve2D(Node):
    def __init__(self, **kw):
        super().__init__('ve_2d', **kw)
        ten = self.declare_parameter('ten', 'canh tay').value
        cong = self.declare_parameter('cong', 0).value or cong_mac_dinh()
        # dynamic_typing: 'nguong_z_mm:=5' (so nguyen) tu launch/CLI van nhan
        nguong = float(self.declare_parameter('nguong_z_mm', 10.0,
                                              ParameterDescriptor(dynamic_typing=True)).value)
        tam_voi = float(self.declare_parameter('tam_voi_mm', TAM_VOI_MM,
                                               ParameterDescriptor(dynamic_typing=True)).value)
        self.bang = BangVe(nguong)
        self.may = None
        try:
            self.may = tao_may_chu(self.bang, cong, ten, tam_voi)
            self.get_logger().info('trang ve 2D: http://<IP may nay>:%d/  (dai viet |z| <= %.2f mm, '
                                   'tam voi %.0f mm)' % (cong, nguong, tam_voi))
        except OSError as e:
            self.get_logger().error('khong mo duoc cong %d (%s): TAT trang web, phan khac van chay'
                                    % (cong, e))
        self.create_subscription(PointStamped, '/tcp_pose', self._nhan, 50)
        self.create_service(Trigger, '~/xoa', self._xoa)

    def _nhan(self, msg):
        if msg.header.frame_id == KHUNG:
            self.bang.them(msg.point.x, msg.point.y, msg.point.z)

    def _xoa(self, yeu_cau, tra_loi):
        tra_loi.success = True
        tra_loi.message = 'da xoa - phien %s' % self.bang.xoa()
        return tra_loi

    def destroy_node(self):
        if self.may is not None:
            self.may.shutdown()
            self.may.server_close()
            self.may = None
        return super().destroy_node()


def main():
    rclpy.init()
    node = Ve2D()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


TRANG = """<!doctype html>
<html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>@TEN@ - nét chữ z = 0</title>
<style>
  html, body { margin: 0; height: 100%; }
  body { display: flex; flex-direction: column; font: 14px system-ui, sans-serif; background: #fff; color: #222; }
  header { display: flex; flex-wrap: wrap; gap: 6px 16px; align-items: center; padding: 8px 12px; border-bottom: 1px solid #ddd; }
  h1 { font-size: 16px; margin: 0; }
  button { font-size: 15px; padding: 6px 14px; cursor: pointer; }
  button.xac_nhan { background: #c62828; color: #fff; border-color: #c62828; }
  button.bat { background: #bdbdbd; border-color: #757575; }
  #thang_mau { vertical-align: middle; border: 1px solid #ccc; }
  .loi { color: #c62828; font-weight: bold; }
  .phu { color: #666; }
  #chuot { min-width: 18em; min-height: 1.2em; white-space: nowrap; }   /* giu cho san: hien/an khong doi cao header */
  canvas#cv { flex: 1; min-height: 0; width: 100%; display: block; touch-action: none; cursor: grab; }
  canvas#cv.keo { cursor: grabbing; }
</style></head><body>
<header>
  <h1>@TEN@ - nét chữ trên mặt z = 0</h1>
  <button id="nut_xoa">Lượt mới (xoá hết)</button>
  <label><input type="checkbox" id="hien_nhac" checked> Hiện đường nhấc bút</label>
  <span><button id="toan_mat" class="bat" title="Thấy trọn vùng tay với tới">Toàn mặt</button>
        <button id="vua_net" title="Khung tự bám theo nét đang viết">Vừa nét</button>
        <button id="phong_to" title="Phóng to">＋</button>
        <button id="thu_nho" title="Thu nhỏ">−</button></span>
  <span>thấp −<span class="ng">?</span> mm <canvas id="thang_mau" width="210" height="12"></canvas>
        +<span class="ng">?</span> mm cao · đen = đúng mặt ·
        <b style="color:#4a148c">━</b> xuyên quá −<span class="ng">?</span> mm ·
        <b style="color:#9e9e9e">┄</b> nhấc bút</span>
  <span id="trang_thai">đang nối…</span>
  <span id="dau_tay" class="phu"></span>
  <span id="chuot" class="phu"></span>
</header>
<canvas id="cv"></canvas>
<script>
const cv = document.getElementById('cv'), nut = document.getElementById('nut_xoa'),
      nhac = document.getElementById('hien_nhac'), ch = document.getElementById('chuot'),
      tt = document.getElementById('trang_thai'), dt = document.getElementById('dau_tay');
const CHU_NUT = nut.textContent, XAM = '#9e9e9e', TIM = '#4a148c';
// ban kinh vung lam viec tren mat z = 0 (mm), tham so tam_voi_mm cua node
const TAM_VOI = @TAM_VOI@;
let phien = '', tu = 0, pts = [], d = null, cho = null;
// khung xem: tam (cx, cy) mm, ti le s px/mm. 'toan' = tron dia tam voi, 'net' = bam theo net,
// 'tay' = nguoi xem da zoom/keo -> khung dung yen khi co du lieu moi hay bam Luot moi
let che_do = 'toan', cx = 0, cy = 0, s = 1, cho_ve = 0, tren_truoc = null;

function ng() { return d ? d.nguong_z_mm : 10; }
function bac(z) { return Math.round(z / ng() * 10); }              // -10..10 trong dai viet
function mau_bac(k) {
  if (k === 0) return '#111111';                                   // dung mat
  if (k > 0) return 'hsl(205, 85%, ' + (25 + 4.5 * k) + '%)';      // cao hon: xanh duong dam -> nhat
  return 'hsl(' + (40 + 4 * k) + ', 90%, ' + (48 + 1.5 * k) + '%)'; // thap hon: cam -> do tham
}
function khoa(z) { return z > ng() ? 'tren' : (z < -ng() ? 'xuyen' : bac(z)); }
function mau(z) { const k = khoa(z); return k === 'tren' ? XAM : (k === 'xuyen' ? TIM : mau_bac(k)); }

(function ve_thang() {
  const c = document.getElementById('thang_mau'), g = c.getContext('2d'), w = c.width / 21;
  for (let k = -10; k <= 10; k++) { g.fillStyle = mau_bac(k); g.fillRect((k + 10) * w, 0, w + 0.5, c.height); }
})();

async function keo() {
  try {
    const r = await fetch('du_lieu?phien=' + encodeURIComponent(phien) + '&tu=' + tu, {cache: 'no-store'});
    d = await r.json();
    if (d.phien !== phien) { pts = []; phien = d.phien; }
    for (const p of d.diem) pts.push(p);
    tu = d.tu + d.diem.length;
    for (const e of document.querySelectorAll('.ng')) e.textContent = d.nguong_z_mm;
    let so_xuyen = 0, zmin = Infinity, zmax = -Infinity;
    for (const p of pts) {
      if (p[2] < -d.nguong_z_mm) so_xuyen++;
      else if (p[2] <= d.nguong_z_mm) { zmin = Math.min(zmin, p[2]); zmax = Math.max(zmax, p[2]); }
    }
    tt.className = '';
    tt.textContent = 'Lượt ' + d.luot + ' · ' + d.so_net + ' nét · ' + d.tong + ' điểm' +
      (zmin <= zmax ? ' · z trong nét từ ' + zmin.toFixed(1) + ' đến ' + zmax.toFixed(1) + ' mm' : '') +
      (so_xuyen ? ' · ' + so_xuyen + ' điểm xuyên quá, sâu nhất z = ' + d.z_thap_nhat.toFixed(1) + ' mm' : '') +
      (d.day ? ' · ĐẦY, bấm Lượt mới' : '');
    const h = d.hien_tai;
    dt.textContent = !h ? 'chưa nhận /tcp_pose' :
      'đầu tay x = ' + h[0].toFixed(1) + ', y = ' + h[1].toFixed(1) + ', z = ' + h[2].toFixed(1) + ' mm · ' +
      (h[2] > ng() ? 'nhấc bút' : (h[2] < -ng() ? 'XUYÊN QUÁ ' + ng() + ' mm' : 'đang viết'));
    ve();
  } catch (e) {
    tt.className = 'loi';
    tt.textContent = 'Mất kết nối tới máy robot - đang thử lại';
  }
  setTimeout(keo, 250);
}

function buoc_luoi(khoang) {            // 1, 2, 5 x 10^k mm, ~10 o tren canh dai
  const tho = khoang / 10, mu = Math.pow(10, Math.floor(Math.log10(tho)));
  for (const k of [1, 2, 5]) if (k * mu >= tho) return k * mu;
  return 10 * mu;
}

function kep_s(v) {                     // nua canh ngan cua khung: tu 2 mm (gan) toi 3 x TAM_VOI (xa)
  const ngan = Math.min(cv.clientWidth, cv.clientHeight) / 2;
  return Math.min(ngan / 2, Math.max(ngan / (3 * TAM_VOI), v));
}

function tinh_khung() {                 // che do 'toan' / 'net': tinh lai cx, cy, s theo canvas
  const ngan = Math.min(cv.clientWidth, cv.clientHeight) / 2;
  let nua = TAM_VOI * 1.08;             // 'toan': tron dia tam voi, le 8% o canh ngan
  cx = 0; cy = 0;
  const chon = che_do === 'net' ? pts.filter(p => p[2] <= ng()) : [];   // net + xuyen, bo nhac but
  if (chon.length) {
    let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
    for (const [x, y] of chon) {
      x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y);
    }
    nua = Math.max(x1 - x0, y1 - y0, 40) * 0.6;       // nua canh >= 20 mm, le x1.2
    cx = (x0 + x1) / 2; cy = (y0 + y1) / 2;
  }
  s = kep_s(ngan / nua);
}

function ve_sau() {                     // gom nhieu su kien chuot vao 1 lan ve moi khung hinh
  if (!cho_ve) cho_ve = requestAnimationFrame(() => { cho_ve = 0; ve(); });
}

function dat_che_do(m) {                // nut cua che do dang bat co class 'bat'; 'tay' thi khong nut nao
  che_do = m;
  document.getElementById('toan_mat').classList.toggle('bat', m === 'toan');
  document.getElementById('vua_net').classList.toggle('bat', m === 'net');
  ve_sau();
}

function mm_tai(px, py) {               // px trong canvas -> mm tren mat z = 0
  return [cx + (px - cv.clientWidth / 2) / s, cy - (py - cv.clientHeight / 2) / s];
}

function zoom_quanh(px, py, k) {        // zoom x k, diem mm duoi (px, py) dung yen
  if (!cv.clientWidth || !cv.clientHeight) return;
  if (che_do !== 'tay') tinh_khung();
  const [mx, my] = mm_tai(px, py), s2 = kep_s(s * k);
  cx = mx - (px - cv.clientWidth / 2) / s2;
  cy = my + (py - cv.clientHeight / 2) / s2;
  s = s2;
  dat_che_do('tay');
}

function keo_khung(dx, dy) {            // doi khung theo dung so px keo
  if (!dx && !dy) return;
  if (che_do !== 'tay') tinh_khung();
  cx -= dx / s;
  cy += dy / s;
  dat_che_do('tay');
}

function ve() {
  const dpr = window.devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) {
    cv.width = Math.round(W * dpr);
    cv.height = Math.round(H * dpr);
  }
  const g = cv.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.setLineDash([]);
  g.clearRect(0, 0, W, H);
  if (W === 0 || H === 0) return;
  const tren = cv.getBoundingClientRect().top;
  if (che_do !== 'tay') tinh_khung();               // 'tay': giu tam va ti le ke ca khi doi co cua so
  else if (tren_truoc !== null && tren !== tren_truoc) cy -= (tren - tren_truoc) / (2 * s);  // header doi cao (dong trang thai xuong dong): hinh dung yen tren man hinh
  tren_truoc = tren;
  const X = x => W / 2 + (x - cx) * s, Y = y => H / 2 - (y - cy) * s;
  const xa = cx - W / 2 / s, xb = cx + W / 2 / s, ya = cy - H / 2 / s, yb = cy + H / 2 / s;
  // vung tay voi toi (dia tam de): ngoai dia xam nhat, vien net dut + nhan - ve truoc luoi
  const R = TAM_VOI * s;
  g.fillStyle = '#f3f3f3'; g.fillRect(0, 0, W, H);
  g.fillStyle = '#fff';
  g.beginPath(); g.arc(X(0), Y(0), R, 0, 2 * Math.PI); g.fill();
  g.strokeStyle = '#bbb'; g.lineWidth = 1; g.setLineDash([6, 4]); g.stroke(); g.setLineDash([]);
  g.font = '11px system-ui, sans-serif';
  g.fillStyle = '#999';
  g.fillText('tầm với ≈ ' + TAM_VOI + ' mm', X(0) + R * 0.7071 + 4, Y(0) - R * 0.7071 - 4);
  const b = buoc_luoi(Math.max(xb - xa, yb - ya));
  g.lineWidth = 1;
  for (let i = Math.ceil(xa / b); i * b <= xb; i++) {          // duong doc x = i*b
    const x = i * b;
    g.strokeStyle = i === 0 ? '#2e7d32' : '#eee';               // x = 0 la truc y (xanh la)
    g.beginPath(); g.moveTo(X(x), 0); g.lineTo(X(x), H); g.stroke();
    g.fillStyle = '#888'; g.fillText(+x.toFixed(3), X(x) + 2, H - 4);
  }
  for (let i = Math.ceil(ya / b); i * b <= yb; i++) {          // duong ngang y = i*b
    const y = i * b;
    g.strokeStyle = i === 0 ? '#c62828' : '#eee';               // y = 0 la truc x (do)
    g.beginPath(); g.moveTo(0, Y(y)); g.lineTo(W, Y(y)); g.stroke();
    g.fillStyle = '#888'; g.fillText(+y.toFixed(3), 2, Y(y) - 2);
  }
  g.fillStyle = '#555';
  g.fillText('x (mm) →', W - 70, H - 18);
  g.fillText('↑ y (mm)', 6, 14);
  g.beginPath(); g.arc(X(0), Y(0), 4, 0, 2 * Math.PI); g.fill();
  g.fillText('đế (0, 0)', X(0) + 6, Y(0) - 6);
  // gom doan theo mau (doan i-1 -> i lay mau diem i) roi ve moi nhom 1 lan
  const nhom = new Map();
  for (let i = 1; i < pts.length; i++) {
    const k = khoa(pts[i][2]);
    if (!nhom.has(k)) nhom.set(k, []);
    nhom.get(k).push(i);
  }
  const thu_tu = [...nhom.keys()].sort((a, b) => {             // xam, tim, roi bac xa -> gan 0 (den nam tren cung)
    const hang = k => k === 'tren' ? 100 : (k === 'xuyen' ? 50 : Math.abs(k));
    return hang(b) - hang(a);
  });
  g.lineJoin = 'round'; g.lineCap = 'round';
  for (const k of thu_tu) {
    if (k === 'tren' && !nhac.checked) continue;
    g.strokeStyle = k === 'tren' ? XAM : (k === 'xuyen' ? TIM : mau_bac(k));
    g.lineWidth = k === 'tren' ? 1 : (k === 'xuyen' ? 2 : 2.5);
    g.setLineDash(k === 'tren' ? [5, 4] : []);
    g.beginPath();
    let cuoi = -2;                       // chi so diem cuoi da ve cua nhom: lien tiep thi noi tiep (net dut chay lien)
    for (const i of nhom.get(k)) {
      if (i - 1 !== cuoi) g.moveTo(X(pts[i - 1][0]), Y(pts[i - 1][1]));
      g.lineTo(X(pts[i][0]), Y(pts[i][1]));
      cuoi = i;
    }
    g.stroke();
  }
  g.setLineDash([]);
  const h = d && d.hien_tai;
  if (h) {                                                      // con tro: KHONG phai net ve
    g.lineWidth = 2;
    g.strokeStyle = mau(h[2]);
    g.beginPath(); g.arc(X(h[0]), Y(h[1]), 7, 0, 2 * Math.PI); g.stroke();
  }
}

nut.onclick = async () => {
  if (!cho) {                                                   // lan 1: chi doi nut, tranh bam nham
    nut.textContent = 'Bấm lần nữa để xoá';
    nut.classList.add('xac_nhan');
    cho = setTimeout(() => { cho = null; nut.textContent = CHU_NUT; nut.classList.remove('xac_nhan'); }, 3000);
    return;
  }
  clearTimeout(cho); cho = null;
  nut.textContent = CHU_NUT; nut.classList.remove('xac_nhan');
  try { await fetch('xoa', {method: 'POST'}); } catch (e) {}
};
nhac.onchange = ve;
window.onresize = ve;
if (window.ResizeObserver) new ResizeObserver(ve_sau).observe(cv);   // header doi cao -> canvas doi co -> ve lai ngay
document.getElementById('toan_mat').onclick = () => dat_che_do('toan');
document.getElementById('vua_net').onclick = () => dat_che_do('net');
document.getElementById('phong_to').onclick = () => zoom_quanh(cv.clientWidth / 2, cv.clientHeight / 2, 1.5);
document.getElementById('thu_nho').onclick = () => zoom_quanh(cv.clientWidth / 2, cv.clientHeight / 2, 1 / 1.5);

function vi_tri(e) {                    // toa do px cua su kien trong canvas
  const r = cv.getBoundingClientRect();
  return [e.clientX - r.left, e.clientY - r.top];
}
function hien_chuot(p) {
  if (!p) { ch.textContent = ''; return; }
  const [x, y] = mm_tai(p[0], p[1]);
  ch.textContent = 'chuột x = ' + x.toFixed(1) + ', y = ' + y.toFixed(1) + ' mm';
}
cv.addEventListener('wheel', e => {                             // lan chuot: zoom quanh diem duoi con tro
  e.preventDefault();
  const p = vi_tri(e), dy = e.deltaY * (e.deltaMode === 1 ? 16 : (e.deltaMode === 2 ? cv.clientHeight : 1));
  zoom_quanh(p[0], p[1], Math.exp(-dy * 0.0015));
  hien_chuot(p);
}, {passive: false});
cv.addEventListener('dblclick', e => { const p = vi_tri(e); zoom_quanh(p[0], p[1], 2); });
const tro = new Map();                                          // pointerId -> vi tri px (chuot trai / ngon tay dang an)
cv.addEventListener('pointerdown', e => {
  if (e.pointerType === 'mouse' && e.button !== 0) return;
  try { cv.setPointerCapture(e.pointerId); } catch (_) {}     // keo ra ngoai canvas van theo
  tro.set(e.pointerId, vi_tri(e));
  cv.classList.add('keo');
});
cv.addEventListener('pointermove', e => {
  const p = vi_tri(e), truoc = tro.get(e.pointerId);
  if (truoc && tro.size === 1) {
    keo_khung(p[0] - truoc[0], p[1] - truoc[1]);                // keo chuot / 1 ngon
  } else if (truoc && tro.size === 2) {                         // chum / mo 2 ngon
    let khac = null;
    for (const [id, q] of tro) if (id !== e.pointerId) khac = q;
    const d0 = Math.hypot(truoc[0] - khac[0], truoc[1] - khac[1]), d1 = Math.hypot(p[0] - khac[0], p[1] - khac[1]);
    keo_khung((p[0] - truoc[0]) / 2, (p[1] - truoc[1]) / 2);   // trung diem 2 ngon di nua buoc ngon nay
    if (d0 > 0 && d1 > 0) zoom_quanh((p[0] + khac[0]) / 2, (p[1] + khac[1]) / 2, d1 / d0);
  }
  if (truoc) tro.set(e.pointerId, p);
  hien_chuot(p);
});
function tha(e) {
  tro.delete(e.pointerId);
  if (!tro.size) cv.classList.remove('keo');
}
cv.addEventListener('pointerup', tha);
cv.addEventListener('pointercancel', tha);
cv.addEventListener('pointerleave', () => hien_chuot(null));
keo();
</script></body></html>
"""


if __name__ == '__main__':
    main()
