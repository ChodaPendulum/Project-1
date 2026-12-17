"""State machine misi robot darat differential drive + 1 kamera depan.
WAIT -> RUN (via / gate / capture berurutan) -> dock -> DONE
- gate   : menuju titik tengah gate; jika kamera melihat pasangan BOLA merah-hijau, heading dikoreksi (visual servo).
- capture: berhenti, PUTAR DI TEMPAT menghadap kotak, pusatkan kotak di citra (cari dgn sweep bila belum terlihat),
           tunggu deteksi stabil, simpan foto.
- dock   : robot masuk ke start plane dari utara, berhenti di samping bola biru (bola ada di sisi barat/kiri).
Output: /model/robot/cmd_vel (Twist body-frame: linear.x, angular.z) -> plugin DiffDrive.
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from robot_kki_sim import course


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class MissionNode(Node):
    BOW = 0.3   # pusat robot -> ujung depan sasis (m)

    def __init__(self):
        super().__init__('mission_node')
        d = self.declare_parameter
        d('v_max', 0.8); d('v_min', 0.2); d('w_max', 1.5); d('kp_yaw', 1.6)
        d('gate_radius', 0.9); d('via_radius', 1.0); d('capture_radius', 0.3)
        d('use_vision_for_gates', True); d('hfov', 1.5); d('vision_timeout', 0.6)
        d('zone_min_area', 0.004); d('zone_stable_frames', 8); d('capture_timeout', 15.0)
        d('dock_touch_dist', 0.28)      # jarak haluan-pusat bola saat menempel = radius 0.25
        d('dock_area_touch', 0.0)       # >0: anggap menyentuh bila fraksi area bola >= nilai ini (0 = nonaktif)
        d('finish_decel', 0.1)          # m/s^2, perlambatan konstan menuju finish (kecil = lebih gradual)
        d('finish_touch_speed', 0.12)   # m/s, kecepatan saat haluan menyentuh bola
        d('odom_is_relative', True)     # DiffDrive: odometri mulai dari (0,0) pada pose awal
        d('start_delay', 5.0)

        self.route = course.route()
        # perlambatan finish aktif setelah foto surface (segmen menuju dermaga)
        self.finish_idx = next(i for i, w in enumerate(self.route) if w['name'] == 'capture_surface') + 1
        self.idx, self.state = 0, 'WAIT'
        self.t0, self.pose = None, None
        self.vis, self.cap, self.captured, self.cap_done = {}, None, {}, None
        self.stall = None

        self.cmd_pub = self.create_publisher(Twist, '/model/robot/cmd_vel', 10)
        self.cap_pub = self.create_publisher(String, '/vision/capture_cmd', 5)
        self.state_pub = self.create_publisher(String, '/mission/state', 5)
        self.create_subscription(Odometry, '/model/robot/odometry', self.on_odom, 20)
        for k in ('gate', 'dock', 'surface', 'underwater'):
            self.create_subscription(Vector3, f'/vision/{k}', lambda m, k=k: self.on_vis(k, m), 5)
        self.create_subscription(String, '/vision/capture_done', lambda m: setattr(self, 'cap_done', m.data), 5)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'Misi siap: {len(self.route)} waypoint.')

    # ------------------------------------------------------------ helper
    def p(self, n):
        return self.get_parameter(n).value

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        self.pose = course.odom_to_world(x, y, yaw, self.p('odom_is_relative'))

    def on_vis(self, k, m):
        self.vis[k] = (m, self.now())

    def fresh(self, k):
        e = self.vis.get(k)
        if e and e[0].y > 0.5 and self.now() - e[1] < self.p('vision_timeout'):
            return e[0]
        return None

    def bearing(self, err_x):
        """error piksel ternormalisasi (+ = kanan) -> sudut (rad, + = kiri/CCW)."""
        return -math.atan(err_x * math.tan(self.p('hfov') / 2))

    def send(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd_pub.publish(t)

    def stop(self):
        self.send(0.0, 0.0)

    def finish_limit(self):
        """Batas kecepatan menuju finish: v = sqrt(v_touch^2 + 2*a*sisa_jarak) -> perlambatan konstan a,
        sehingga robot melambat mulus dan berhenti tepat di FINISH_STOP di samping bola."""
        if self.idx < self.finish_idx:
            return float('inf')
        x, y, yaw = self.pose
        fx, fy = course.FINISH_STOP
        rem = max(0.0, math.hypot(fx - x, fy - y))
        vt = self.p('finish_touch_speed')
        return math.sqrt(vt * vt + 2.0 * self.p('finish_decel') * rem)

    def drive(self, tx, ty, v_cap, heading=None):
        x, y, yaw = self.pose
        v_cap = min(v_cap, self.finish_limit())
        des = heading if heading is not None else math.atan2(ty - y, tx - x)
        err = wrap(des - yaw)
        w = clip(self.p('kp_yaw') * err, -self.p('w_max'), self.p('w_max'))
        v = v_cap * max(0.0, math.cos(err)) ** 2
        if abs(err) > 1.0:
            v = 0.0                        # selisih heading besar -> putar di tempat dulu
        elif abs(err) < 0.5:
            v = max(v, min(self.p('v_min'), v_cap))
        self.send(v, w)

    def advance(self):
        wp = self.route[self.idx]
        self.get_logger().info(f"Tercapai: {wp['name']} ({self.idx + 1}/{len(self.route)})")
        self.idx += 1
        self.cap = None
        if self.idx >= len(self.route):
            self.state = 'DONE'

    # ------------------------------------------------------------ loop utama
    def tick(self):
        name = self.route[min(self.idx, len(self.route) - 1)]['name']
        self.state_pub.publish(String(data=f"{self.state}:{name}|foto={','.join(self.captured)}"))
        if self.pose is None:
            return
        if self.t0 is None:
            self.t0 = self.now()
        if self.state == 'WAIT':
            self.stop()
            if self.now() - self.t0 > self.p('start_delay'):
                self.state = 'RUN'
                self.get_logger().info('MISI DIMULAI')
            return
        if self.state == 'DONE':
            self.stop()
            return

        wp = self.route[self.idx]
        x, y, yaw = self.pose
        dist = math.hypot(wp['x'] - x, wp['y'] - y)
        kind = wp['kind']
        if kind == 'via':
            if dist < self.p('via_radius'):
                return self.advance()
            self.drive(wp['x'], wp['y'], self.p('v_max'))
        elif kind == 'gate':
            if dist < self.p('gate_radius'):
                return self.advance()
            heading = None
            g = self.fresh('gate')
            if g and self.p('use_vision_for_gates') and dist < 6.0:
                heading = wrap(yaw + self.bearing(g.x))
            self.drive(wp['x'], wp['y'], self.p('v_max'), heading)
        elif kind == 'capture':
            self.do_capture(wp, dist)
        elif kind == 'dock':
            self.do_dock(wp)

    # ------------------------------------------------------------ imaging (1 kamera -> putar badan)
    def do_capture(self, wp, dist):
        x, y, yaw = self.pose
        if self.cap is None:
            self.cap = dict(phase='approach', n=0, t=0.0, face=0.0)
        c, zone = self.cap, wp['zone']
        if c['phase'] == 'approach':
            if dist < self.p('capture_radius'):
                fx, fy = wp['face']
                c['face'], c['phase'] = math.atan2(fy - y, fx - x), 'align'
                self.stop()
                return
            self.drive(wp['x'], wp['y'], min(self.p('v_max'), self.p('v_min') + 0.35 * dist))
        elif c['phase'] == 'align':                      # putar di tempat menghadap kotak
            err = wrap(c['face'] - yaw)
            if abs(err) < 0.1:
                c['phase'], c['t'] = 'detect', self.now()
                self.stop()
            else:
                self.send(0.0, clip(self.p('kp_yaw') * err, -1.0, 1.0))
        elif c['phase'] == 'detect':
            z = self.fresh(zone)
            elapsed = self.now() - c['t']
            if z and z.z >= self.p('zone_min_area'):
                c['n'] = c['n'] + 1 if abs(z.x) < 0.25 else 0
                self.send(0.0, clip(0.8 * self.bearing(z.x), -0.4, 0.4))     # pusatkan objek di citra
            else:
                c['n'] = 0
                target = c['face'] + 0.35 * math.sin(0.8 * elapsed)           # sweep +-20 deg mencari objek
                self.send(0.0, clip(self.p('kp_yaw') * wrap(target - yaw), -0.5, 0.5))
            timeout = elapsed > self.p('capture_timeout')
            if c['n'] >= self.p('zone_stable_frames') or timeout:
                if timeout:
                    self.get_logger().warn(f'Zona {zone} tidak terdeteksi, foto tetap diambil (timeout).')
                self.stop()
                self.cap_done = None
                self.cap_pub.publish(String(data=zone))
                c['phase'], c['t'] = 'saving', self.now()
        elif c['phase'] == 'saving':
            self.stop()
            if self.cap_done or self.now() - c['t'] > 2.0:
                self.captured[zone] = self.cap_done
                self.get_logger().info(f'Imaging {zone} selesai: {self.cap_done}')
                self.advance()

    # ------------------------------------------------------------ docking / finish
    def do_dock(self, wp):
        """Robot masuk ke start plane dari utara lalu berhenti tepat di samping bola biru.
        Titik stop = FINISH_STOP = (25.5, 2.2) = tengah start plane; bola ada di barat (kiri robot)."""
        x, y, yaw = self.pose
        fx, fy = course.FINISH_STOP
        dist = math.hypot(fx - x, fy - y)

        # Deteksi macet: robot tidak bergerak di dekat finish -> dianggap sudah di posisi
        now = self.now()
        if self.stall is None or math.hypot(x - self.stall[0], y - self.stall[1]) > 0.01:
            self.stall = (x, y, now)
        stalled = (now - self.stall[2] > 2.5) and dist < 0.8

        # Kondisi selesai: robot sudah di area start plane (di samping bola)
        finish_radius = self.p('dock_touch_dist') + 0.22   # ~0.5 m dari FINISH_STOP
        if dist < finish_radius or stalled:
            self.stop()
            self.state = 'DONE'
            self.get_logger().info(
                f'FINISH: robot berhenti di samping bola di ({x:.2f},{y:.2f}). '
                f'Foto: {self.captured}. MISI SELESAI.')
            return

        # Navigasi ke FINISH_STOP:
        # Saat mendekati (dist < 1.5 m), kunci heading selatan (yaw = -pi/2)
        # agar robot turun lurus dari via_finish_approach ke start plane
        v_cap = min(self.p('v_max'), self.finish_limit())
        if dist < 1.5:
            heading = -math.pi / 2     # menghadap selatan untuk turun ke start plane
        else:
            heading = None             # navigasi bebas menuju FINISH_STOP
        self.drive(fx, fy, v_cap, heading)


def main():
    rclpy.init()
    n = MissionNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        n.stop()
    n.destroy_node()
    rclpy.shutdown()
