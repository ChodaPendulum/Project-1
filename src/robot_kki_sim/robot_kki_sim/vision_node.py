"""Pemrosesan SATU kamera depan (OpenCV, segmentasi warna HSV + klasifikasi bentuk) + BOUNDING BOX.
Klasifikasi tiap blob (warna + bentuk; 'round' = luas blob / luas lingkaran pembungkus):
  merah/hijau, bulat (round >= 0.75)   -> buoy_merah / buoy_hijau   (gate)
  hijau, tidak bulat                   -> kotak_surface             (surface imaging)
  biru, sangat bulat (round >= 0.80)   -> bola_docking
  biru, tidak bulat                    -> kotak_underwater          (underwater imaging)
Semua blob digambar dengan bounding box + label di /vision/front_debug (kotak tebal = objek terpilih).
Topic (Vector3): x = error horizontal [-1..1] (+ = kanan), y = valid (0/1), z = fraksi area (gate: lebar gate / lebar citra)
  /vision/gate  /vision/dock  /vision/surface  /vision/underwater
  /vision/detections (String JSON): [{label,color,x,y,w,h,cx,cy,area,selected}, ...]
Perintah foto: /vision/capture_cmd ('surface'|'underwater') -> simpan frame mentah, balas /vision/capture_done,
               dan publikasikan hasil foto ke RViz (/vision/captured_image, /vision/captured_latest, dll).
"""
import json
import math
import os
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import Vector3
from std_msgs.msg import String

try:
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
except (ImportError, AttributeError):
    QoSProfile = DurabilityPolicy = ReliabilityPolicy = HistoryPolicy = None

RANGES = {
    'red':   [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (180, 255, 255))],
    'green': [((40, 100, 60), (80, 255, 255))],
    'blue':  [((100, 120, 50), (130, 255, 255))],
}
BGR = {'red': (0, 0, 255), 'green': (0, 200, 0), 'blue': (255, 60, 0)}
KERNEL = np.ones((3, 3), np.uint8)
FONT = cv2.FONT_HERSHEY_SIMPLEX


def color_mask(hsv, name):
    m = None
    for lo, hi in RANGES[name]:
        part = cv2.inRange(hsv, np.array(lo), np.array(hi))
        m = part if m is None else cv2.bitwise_or(m, part)
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, KERNEL)


def blobs(mask, min_area):
    """Semua blob di mask (terbesar dulu) beserta fitur bentuknya."""
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        a = cv2.contourArea(c)
        m = cv2.moments(c)
        if a < min_area or m['m00'] == 0:
            continue
        x, y, w, h = cv2.boundingRect(c)
        (_, _), r = cv2.minEnclosingCircle(c)
        out.append(dict(cx=m['m10'] / m['m00'], cy=m['m01'] / m['m00'], area=a, box=(x, y, w, h),
                        aspect=h / max(w, 1), round=a / (math.pi * r * r + 1e-6)))
    out.sort(key=lambda b: -b['area'])
    return out


def classify(color, b):
    if color in ('red', 'green') and b['round'] >= 0.75 and 0.6 <= b['aspect'] <= 1.7:
        return f'buoy_{"merah" if color == "red" else "hijau"}'
    if color == 'green':
        return 'kotak_surface'
    if color == 'blue':
        return 'bola_docking' if (b['round'] >= 0.75 and 0.65 <= b['aspect'] <= 1.5) else 'kotak_underwater'
    return 'objek_merah'


def best_gate(reds, greens):
    """Pasangan buoy merah (kiri) + hijau (kanan) yang membentuk satu gate; skor = luas blob terkecil (yang terdekat menang)."""
    best = None
    for r in reds:
        for g in greens:
            sep = g['cx'] - r['cx']
            dia = math.sqrt(4 * (r['area'] + g['area']) / (2 * math.pi))          # diameter rata-rata (px)
            if sep < 2.0 * dia:                                                   # hijau harus di kanan & cukup jauh
                continue
            if not 0.4 < r['area'] / g['area'] < 2.5:                             # jarak sebanding
                continue
            if abs(g['cy'] - r['cy']) > 0.25 * sep + 8:                           # sejajar horizontal (satu kedalaman)
                continue
            score = min(r['area'], g['area'])
            if best is None or score > best[0]:
                best = (score, r, g)
    return best


def draw_box(img, b, color, label, thick=1):
    """Bounding box + label berlatar warna + titik pusat."""
    x, y, w, h = b['box']
    col = BGR[color]
    cv2.rectangle(img, (x, y), (x + w, y + h), col, thick)
    (tw, th), _ = cv2.getTextSize(label, FONT, 0.45, 1)
    ty = max(th + 4, y - 4)
    cv2.rectangle(img, (x, ty - th - 3), (x + tw + 4, ty + 3), col, -1)
    cv2.putText(img, label, (x + 2, ty), FONT, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.circle(img, (int(b['cx']), int(b['cy'])), 3, (0, 255, 255), -1)


def make_standby_image():
    """Tampilan standby di RViz sebelum robot mengambil foto capture."""
    canvas = np.full((480, 640, 3), 32, dtype=np.uint8)
    cv2.rectangle(canvas, (0, 0), (640, 48), (45, 35, 25), -1)
    cv2.putText(canvas, 'HASIL CAPTURE ROBOT KKI', (18, 33), FONT, 0.75, (255, 255, 255), 2)
    cv2.putText(canvas, 'Status: Menunggu target capture...', (20, 95), FONT, 0.55, (180, 180, 180), 1)

    # 1. UNDERWATER CARD
    cv2.rectangle(canvas, (25, 125), (305, 415), (45, 45, 45), -1)
    cv2.rectangle(canvas, (25, 125), (305, 415), (255, 140, 0), 2)
    cv2.rectangle(canvas, (25, 125), (305, 165), (55, 35, 15), -1)
    cv2.putText(canvas, '1. UNDERWATER IMAGING', (35, 153), FONT, 0.52, (255, 180, 100), 2)
    cv2.putText(canvas, '[ Belum Terfoto ]', (75, 275), FONT, 0.58, (150, 150, 150), 1)

    # 2. SURFACE CARD
    cv2.rectangle(canvas, (335, 125), (615, 415), (45, 45, 45), -1)
    cv2.rectangle(canvas, (335, 125), (615, 415), (50, 220, 50), 2)
    cv2.rectangle(canvas, (335, 125), (615, 165), (15, 50, 15), -1)
    cv2.putText(canvas, '2. SURFACE IMAGING', (350, 153), FONT, 0.52, (100, 255, 100), 2)
    cv2.putText(canvas, '[ Belum Terfoto ]', (390, 275), FONT, 0.58, (150, 150, 150), 1)

    # Footer
    cv2.rectangle(canvas, (0, 445), (640, 480), (25, 25, 25), -1)
    cv2.putText(canvas, 'Foto otomatis diperbarui saat robot mencapai waypoint capture.', (20, 468), FONT, 0.44, (200, 200, 200), 1)
    return canvas


def make_single_view(base_img, zone, path, timestamp):
    """Tampilan 1 hasil capture lengkap dengan header status, timestamp, dan lokasi file."""
    img = base_img.copy()
    h, w = img.shape[:2]
    accent = (255, 140, 0) if zone == 'underwater' else (50, 220, 50)

    # Top header bar
    cv2.rectangle(img, (0, 0), (w, 42), (25, 25, 25), -1)
    cv2.putText(img, f'HASIL CAPTURE: {zone.upper()}', (12, 28), FONT, 0.72, accent, 2)
    cv2.putText(img, 'STATUS: OK', (w - 145, 28), FONT, 0.6, (0, 255, 100), 2)
    cv2.line(img, (0, 42), (w, 42), accent, 2)

    # Bottom footer bar
    cv2.rectangle(img, (0, h - 26), (w, h), (20, 20, 20), -1)
    cv2.line(img, (0, h - 26), (w, h - 26), (60, 60, 60), 1)
    filename = os.path.basename(path)
    cv2.putText(img, f'{timestamp} | {filename}', (12, h - 8), FONT, 0.45, (200, 200, 200), 1)

    # Outer border
    cv2.rectangle(img, (0, 0), (w - 1, h - 1), accent, 2)
    return img


def make_composite_view(under_entry, surf_entry):
    """Tampilan komposit 2 target (underwater + surface) berdampingan untuk evaluasi di RViz."""
    canvas = np.full((480, 640, 3), 30, dtype=np.uint8)

    # Top header bar
    cv2.rectangle(canvas, (0, 0), (640, 45), (20, 20, 20), -1)
    cv2.putText(canvas, 'HASIL CAPTURE MISI (2/2 LENGKAP)', (15, 30), FONT, 0.72, (255, 255, 255), 2)
    cv2.putText(canvas, '[ SELESAI ]', (515, 30), FONT, 0.58, (50, 255, 50), 2)
    cv2.line(canvas, (0, 45), (640, 45), (80, 80, 80), 1)

    # 1. UNDERWATER
    cv2.rectangle(canvas, (12, 55), (318, 425), (40, 40, 40), -1)
    cv2.rectangle(canvas, (12, 55), (318, 85), (50, 30, 15), -1)
    cv2.putText(canvas, '1. UNDERWATER IMAGING', (20, 77), FONT, 0.55, (255, 160, 50), 2)
    cv2.rectangle(canvas, (12, 55), (318, 425), (255, 140, 0), 2)

    u_thumb = cv2.resize(under_entry['img'], (290, 218))
    canvas[95:313, 20:310] = u_thumb
    cv2.rectangle(canvas, (20, 95), (310, 313), (80, 80, 80), 1)

    cv2.putText(canvas, 'Status: OK (Terfoto)', (22, 340), FONT, 0.5, (50, 255, 50), 1)
    cv2.putText(canvas, f"Waktu : {under_entry.get('time', '-')}", (22, 365), FONT, 0.42, (200, 200, 200), 1)
    u_file = os.path.basename(under_entry.get('path', ''))
    cv2.putText(canvas, f"File  : {u_file[:28]}", (22, 390), FONT, 0.42, (200, 200, 200), 1)

    # 2. SURFACE
    cv2.rectangle(canvas, (322, 55), (628, 425), (40, 40, 40), -1)
    cv2.rectangle(canvas, (322, 55), (628, 85), (15, 45, 15), -1)
    cv2.putText(canvas, '2. SURFACE IMAGING', (330, 77), FONT, 0.55, (80, 230, 80), 2)
    cv2.rectangle(canvas, (322, 55), (628, 425), (50, 220, 50), 2)

    s_thumb = cv2.resize(surf_entry['img'], (290, 218))
    canvas[95:313, 330:620] = s_thumb
    cv2.rectangle(canvas, (330, 95), (620, 313), (80, 80, 80), 1)

    cv2.putText(canvas, 'Status: OK (Terfoto)', (332, 340), FONT, 0.5, (50, 255, 50), 1)
    cv2.putText(canvas, f"Waktu : {surf_entry.get('time', '-')}", (332, 365), FONT, 0.42, (200, 200, 200), 1)
    s_file = os.path.basename(surf_entry.get('path', ''))
    cv2.putText(canvas, f"File  : {s_file[:28]}", (332, 390), FONT, 0.42, (200, 200, 200), 1)

    # Footer
    cv2.rectangle(canvas, (0, 440), (640, 480), (20, 20, 20), -1)
    cv2.line(canvas, (0, 440), (640, 440), (80, 80, 80), 1)
    cv2.putText(canvas, 'Tersimpan di: ~/robot_captures', (15, 465), FONT, 0.48, (180, 180, 180), 1)

    return canvas


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        self.declare_parameter('min_area_px', 40.0)
        self.declare_parameter('capture_dir', '~/robot_captures')
        self.bridge = CvBridge()
        self.last_raw = None
        self.last_annotated = None
        self.create_subscription(Image, '/robot/front_cam', self.cb_front, 1)
        self.pub = {k: self.create_publisher(Vector3, f'/vision/{k}', 5)
                    for k in ('gate', 'dock', 'surface', 'underwater')}
        self.dbg = self.create_publisher(Image, '/vision/front_debug', 1)
        self.det_pub = self.create_publisher(String, '/vision/detections', 5)
        self.done_pub = self.create_publisher(String, '/vision/capture_done', 5)
        self.create_subscription(String, '/vision/capture_cmd', self.cb_capture, 5)

        # Publisher hasil capture ke RViz (dengan Transient Local QoS agar RViz langsung menampilkan gambar)
        if QoSProfile and DurabilityPolicy:
            cap_qos = QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST
            )
            self.cap_img_pub = self.create_publisher(Image, '/vision/captured_image', cap_qos)
            self.cap_latest_pub = self.create_publisher(Image, '/vision/captured_latest', cap_qos)
            self.cap_surf_pub = self.create_publisher(Image, '/vision/captured_surface', cap_qos)
            self.cap_under_pub = self.create_publisher(Image, '/vision/captured_underwater', cap_qos)
        else:
            self.cap_img_pub = self.create_publisher(Image, '/vision/captured_image', 1)
            self.cap_latest_pub = self.create_publisher(Image, '/vision/captured_latest', 1)
            self.cap_surf_pub = self.create_publisher(Image, '/vision/captured_surface', 1)
            self.cap_under_pub = self.create_publisher(Image, '/vision/captured_underwater', 1)

        self.captures = {}
        self.last_single_msg = None
        self.last_composite_msg = None
        self.last_surface_msg = None
        self.last_underwater_msg = None

        # Standby image awal
        standby_img = make_standby_image()
        self.standby_msg = self.bridge.cv2_to_imgmsg(standby_img, 'bgr8')
        self.standby_msg.header.frame_id = 'front_cam'
        self.cap_img_pub.publish(self.standby_msg)

        # Timer berkala agar RViz yang baru dibuka / subscriber volatile tetap menerima frame terbaru
        self.create_timer(1.0, self.cb_republish_captures)

    @staticmethod
    def vec(b, w, h):
        v = Vector3()
        if b:
            v.x = float((b['cx'] - w / 2) / (w / 2)); v.y = 1.0; v.z = float(b['area'] / (w * h))
        return v

    def cb_front(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.last_raw = img.copy()
        h, w = img.shape[:2]
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        ma = self.get_parameter('min_area_px').value

        cands = []                                   # (warna, label, blob)
        for color in ('red', 'green', 'blue'):
            for b in blobs(color_mask(hsv, color), ma):
                cands.append((color, classify(color, b), b))
        of = lambda lab: [b for _, l, b in cands if l == lab]
        largest = lambda lst: lst[0] if lst else None                # blobs() sudah terurut menurun

        sel = []                                     # blob terpilih (bounding box tebal)
        gate = Vector3()
        pair = best_gate(of('buoy_merah'), of('buoy_hijau'))
        if pair:
            _, r, g = pair
            mid = (r['cx'] + g['cx']) / 2
            gate.x = float((mid - w / 2) / (w / 2)); gate.y = 1.0; gate.z = float((g['cx'] - r['cx']) / w)
            sel += [id(r), id(g)]
            cv2.line(img, (int(mid), 0), (int(mid), h), (0, 255, 255), 1)
        self.pub['gate'].publish(gate)

        sb, ub = largest(of('kotak_surface')), largest(of('kotak_underwater'))
        # Jika ada beberapa bola docking (3 bola finish), pilih bola tengah (terdekat ke garis tengah cx = w/2)
        dock_balls = of('bola_docking')
        ball = min(dock_balls, key=lambda b: abs(b['cx'] - w / 2)) if dock_balls else None
        self.pub['surface'].publish(self.vec(sb, w, h))
        self.pub['underwater'].publish(self.vec(ub, w, h))
        self.pub['dock'].publish(self.vec(ball, w, h))
        sel += [id(b) for b in (sb, ub, ball) if b]

        dets = []
        for color, label, b in cands:                # bounding box SEMUA objek merah/hijau/biru
            chosen = id(b) in sel
            draw_box(img, b, color, label, 3 if chosen else 1)
            x, y, bw, bh = b['box']
            dets.append(dict(label=label, color=color, x=x, y=y, w=bw, h=bh, cx=round(b['cx'], 1),
                             cy=round(b['cy'], 1), area=round(b['area'], 1), selected=chosen))
        self.last_annotated = img.copy()
        self.det_pub.publish(String(data=json.dumps(dets)))
        self.dbg.publish(self.bridge.cv2_to_imgmsg(img, 'bgr8'))

    def cb_capture(self, msg):
        out = String()
        zone = msg.data.strip()
        if self.last_raw is None:
            out.data = f'FAIL:{zone}'
        else:
            d = os.path.expanduser(self.get_parameter('capture_dir').value)
            os.makedirs(d, exist_ok=True)
            t_str = time.strftime("%Y%m%d_%H%M%S")
            time_human = time.strftime("%Y-%m-%d %H:%M:%S")
            path = os.path.join(d, f'{zone}_{t_str}.png')
            cv2.imwrite(path, self.last_raw)
            out.data = f'OK:{path}'
            self.get_logger().info(f'Foto {zone} disimpan: {path}')

            # Buat tampilan single frame untuk RViz
            base_frame = self.last_annotated.copy() if self.last_annotated is not None else self.last_raw.copy()
            single_view = make_single_view(base_frame, zone, path, time_human)
            self.captures[zone] = {
                'img': single_view,
                'raw': self.last_raw.copy(),
                'path': path,
                'time': time_human
            }

            now = self.get_clock().now().to_msg()
            single_msg = self.bridge.cv2_to_imgmsg(single_view, 'bgr8')
            single_msg.header.stamp = now
            single_msg.header.frame_id = 'front_cam'
            self.last_single_msg = single_msg
            self.cap_latest_pub.publish(single_msg)

            if zone == 'surface':
                self.last_surface_msg = single_msg
                self.cap_surf_pub.publish(single_msg)
            elif zone == 'underwater':
                self.last_underwater_msg = single_msg
                self.cap_under_pub.publish(single_msg)

            # Jika kedua target sudah diambil, tampilkan komposit berdampingan
            if 'underwater' in self.captures and 'surface' in self.captures:
                comp_img = make_composite_view(self.captures['underwater'], self.captures['surface'])
            else:
                comp_img = single_view

            comp_msg = self.bridge.cv2_to_imgmsg(comp_img, 'bgr8')
            comp_msg.header.stamp = now
            comp_msg.header.frame_id = 'front_cam'
            self.last_composite_msg = comp_msg
            self.cap_img_pub.publish(comp_msg)

        self.done_pub.publish(out)

    def cb_republish_captures(self):
        """Republish berkala agar RViz yang start belakangan tetap menerima frame capture."""
        now = self.get_clock().now().to_msg()
        if self.last_composite_msg is not None:
            self.last_composite_msg.header.stamp = now
            self.cap_img_pub.publish(self.last_composite_msg)
        elif getattr(self, 'standby_msg', None) is not None:
            self.standby_msg.header.stamp = now
            self.cap_img_pub.publish(self.standby_msg)

        if self.last_single_msg is not None:
            self.last_single_msg.header.stamp = now
            self.cap_latest_pub.publish(self.last_single_msg)
        if self.last_surface_msg is not None:
            self.last_surface_msg.header.stamp = now
            self.cap_surf_pub.publish(self.last_surface_msg)
        if self.last_underwater_msg is not None:
            self.last_underwater_msg.header.stamp = now
            self.cap_under_pub.publish(self.last_underwater_msg)


def main():
    rclpy.init()
    n = VisionNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()
