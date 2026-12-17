"""Visualisasi RViz2 (frame 'world' = frame lapangan, origin pojok kiri-bawah arena).
TF      : world->odom (statis, pose start) , odom->base_link (dari odometri)
/viz/arena         MarkerArray  lantai, garis batas, 20 buoy bola, kotak hijau/biru, dermaga, bola docking, label
/viz/route_markers MarkerArray  semua waypoint (via=abu, gate=kuning, capture=magenta, dock=putih) + nomor
/viz/planned_path  Path         rute rencana (garis menyambung waypoint)
/viz/trail         Path         jejak aktual robot
/viz/dynamic       MarkerArray  badan robot, panah heading, frustum kamera, waypoint aktif + garis target,
                                status misi, sinar deteksi kamera (gate diestimasi dari lebar gate di citra)
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from geometry_msgs.msg import Vector3
from robot_kki_sim import course

CAM_X, CAM_Z = 0.2, 0.35        # posisi kamera pada robot (samakan dengan world_gen.py)
RED, GREEN, BLUE = (0.9, 0.05, 0.05), (0.05, 0.8, 0.1), (0.05, 0.2, 0.95)
KIND_COLOR = {'via': (0.6, 0.6, 0.6), 'gate': (1.0, 0.85, 0.0), 'capture': (1.0, 0.2, 1.0), 'dock': (1.0, 1.0, 1.0)}
RAY_COLOR = {'gate': (1.0, 1.0, 0.0), 'dock': (0.0, 1.0, 1.0), 'surface': (0.2, 1.0, 0.2), 'underwater': (0.3, 0.5, 1.0)}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class VizNode(Node):
    def __init__(self):
        super().__init__('viz_node')
        self.declare_parameter('hfov', 1.5)
        self.declare_parameter('odom_is_relative', True)
        self.route = course.route()
        self.pose = None
        self.state, self.name, self.foto = 'WAIT', self.route[0]['name'], ''
        self.vis = {}

        self.tf_static = StaticTransformBroadcaster(self)
        self.tf = TransformBroadcaster(self)
        self.publish_static_tf()

        self.p_arena = self.create_publisher(MarkerArray, '/viz/arena', 1)
        self.p_route = self.create_publisher(MarkerArray, '/viz/route_markers', 1)
        self.p_plan = self.create_publisher(Path, '/viz/planned_path', 1)
        self.p_trail = self.create_publisher(Path, '/viz/trail', 1)
        self.p_dyn = self.create_publisher(MarkerArray, '/viz/dynamic', 5)
        self.trail = Path()
        self.trail.header.frame_id = 'world'

        self.create_subscription(Odometry, '/model/robot/odometry', self.on_odom, 20)
        self.create_subscription(String, '/mission/state', self.on_state, 5)
        for k in RAY_COLOR:
            self.create_subscription(Vector3, f'/vision/{k}', lambda m, k=k: self.vis.__setitem__(k, (m, self.now())), 5)
        self.create_timer(1.0, self.publish_static)      # diulang agar RViz yang start belakangan tetap mendapat peta
        self.create_timer(0.1, self.publish_dynamic)
        self.create_timer(0.25, lambda: self.p_trail.publish(self.trail))

    # ------------------------------------------------------------ util
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def stamp(self):
        return self.get_clock().now().to_msg()

    def mk(self, ns, i, typ, x, y, z, sx, sy, sz, rgb, a=1.0, frame='world', yaw=0.0, text=None, pts=None, life=0.0):
        m = Marker()
        m.header.frame_id, m.header.stamp = frame, self.stamp()
        m.ns, m.id, m.type, m.action = ns, i, typ, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
        m.color = ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=float(a))
        if text is not None:
            m.text = text
        if pts:
            m.points = [Point(x=float(px), y=float(py), z=float(pz)) for px, py, pz in pts]
        m.lifetime.sec, m.lifetime.nanosec = int(life), int((life % 1) * 1e9)
        return m

    # ------------------------------------------------------------ TF
    def publish_static_tf(self):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = self.stamp(), 'world', 'odom'
        if self.get_parameter('odom_is_relative').value:
            sx, sy, syaw = course.START
            t.transform.translation.x, t.transform.translation.y = sx, sy
            t.transform.rotation.z, t.transform.rotation.w = math.sin(syaw / 2), math.cos(syaw / 2)
        else:
            t.transform.rotation.w = 1.0
        self.tf_static.sendTransform(t)

    def on_odom(self, m):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = self.stamp(), 'odom', 'base_link'
        p, q = m.pose.pose.position, m.pose.pose.orientation
        t.transform.translation.x, t.transform.translation.y = p.x, p.y
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q.x, q.y, q.z, q.w
        self.tf.sendTransform(t)
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = p.x, p.y
        if self.get_parameter('odom_is_relative').value:     # sama persis dengan mission_node.on_odom
            sx, sy, syaw = course.START
            x, y = sx + x * math.cos(syaw) - y * math.sin(syaw), sy + x * math.sin(syaw) + y * math.cos(syaw)
            yaw = wrap(yaw + syaw)
        self.pose = (x, y, yaw)
        last = self.trail.poses[-1].pose.position if self.trail.poses else None
        if last is None or math.hypot(x - last.x, y - last.y) > 0.05:
            ps = PoseStamped()
            ps.header.frame_id, ps.header.stamp = 'world', self.stamp()
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.trail.poses.append(ps)
            if len(self.trail.poses) > 6000:
                del self.trail.poses[:1000]

    def on_state(self, m):
        head, _, foto = m.data.partition('|foto=')
        self.state, _, self.name = head.partition(':')
        self.foto = foto

    # ------------------------------------------------------------ peta statis
    def build_arena(self):
        ms, a = [], course.ARENA
        # Lantai abu-abu
        ms.append(self.mk('lantai', 0, Marker.CUBE, a / 2, a / 2, -0.02, a, a, 0.02, (0.75, 0.75, 0.75)))
        # Garis batas arena putih (cocok dengan garis SDF di z=0.005, tebal 0.1 m)
        ms.append(self.mk('batas', 0, Marker.LINE_STRIP, 0, 0, 0, 0.10, 0, 0, (1, 1, 1),
                          pts=[(0, 0, 0.01), (a, 0, 0.01), (a, a, 0.01), (0, a, 0.01), (0, 0, 0.01)]))
        sx, sy, syaw = course.START
        # Tanda panah START
        ms.append(self.mk('start', 0, Marker.ARROW, 0, 0, 0, 0.12, 0.3, 0.3, (0.2, 0.9, 0.2),
                          pts=[(sx, sy, 0.05), (sx + 1.2 * math.cos(syaw), sy + 1.2 * math.sin(syaw), 0.05)]))
        ms.append(self.mk('label', 0, Marker.TEXT_VIEW_FACING, sx, sy + 1.8, 0.6, 0, 0, 0.5, (0, 0.7, 0), text='START'))
        # 10 pasang buoy (skala sesuai Gazebo: BUOY_R=0.2 -> diameter 0.4)
        for n, ((rx, ry), (gx, gy)) in enumerate(course.GATES, 1):
            ms.append(self.mk('buoy_merah', n, Marker.SPHERE, rx, ry, 0.2, 0.4, 0.4, 0.4, RED))
            ms.append(self.mk('buoy_hijau', n, Marker.SPHERE, gx, gy, 0.2, 0.4, 0.4, 0.4, GREEN))
            ms.append(self.mk('label', 10 + n, Marker.TEXT_VIEW_FACING,
                              (rx + gx) / 2, (ry + gy) / 2, 0.8, 0, 0, 0.4,
                              (0.1, 0.1, 0.1), text=f'G{n}'))
        # Kotak surface (hijau): box 0.5x0.5x0.5, center z=0.25 -> cocok SDF
        bx, by = course.SURFACE_BOX
        ms.append(self.mk('kotak', 1, Marker.CUBE, bx, by, 0.25, 0.5, 0.5, 0.5, GREEN))
        ms.append(self.mk('label', 40, Marker.TEXT_VIEW_FACING, bx, by, 0.85, 0, 0, 0.4, (0, 0.4, 0), text='SURFACE\nIMAGING'))
        # Kotak underwater (biru): box 0.6x0.6x0.25, center z=0.125 -> cocok SDF
        ux, uy = course.UNDERWATER_BOX
        ms.append(self.mk('kotak', 2, Marker.CUBE, ux, uy, 0.125, 0.6, 0.6, 0.25, BLUE))
        ms.append(self.mk('label', 41, Marker.TEXT_VIEW_FACING, ux, uy, 0.65, 0, 0, 0.4, (0, 0.1, 0.6), text='UNDERWATER\nIMAGING'))
        # Start plane: cocokkan dengan SDF (z=0.004, sz=0.006 + border putih z=0.003, sz=0.006)
        dx, dy, pw, pl = course.START_PLANE
        ms.append(self.mk('start_plane_border', 0, Marker.CUBE, dx, dy, 0.003,
                          pw + 0.06, pl + 0.06, 0.006, (0.95, 0.95, 0.95)))
        ms.append(self.mk('start_plane', 0, Marker.CUBE, dx, dy, 0.004,
                          pw, pl, 0.006, (0.7, 0.7, 0.7)))
        ms.append(self.mk('label', 42, Marker.TEXT_VIEW_FACING, dx, dy, 0.7, 0, 0, 0.45, (0.1, 0.1, 0.1), text='START / FINISH'))
        # 3 bola biru finish: radius 0.25 -> diameter 0.5, center z=0.25 -> cocok SDF
        for idx, (bx, by) in enumerate(course.DOCK_BALLS, 1):
            ms.append(self.mk('bola', idx, Marker.SPHERE, bx, by, 0.25, 0.5, 0.5, 0.5, BLUE))
        # Titik FINISH_STOP (marker kecil kuning di mana robot berhenti)
        ms.append(self.mk('finish_stop', 0, Marker.CYLINDER,
                          course.FINISH_STOP[0], course.FINISH_STOP[1], 0.005,
                          0.6, 0.6, 0.01, (1.0, 0.8, 0.0), 0.85))
        return MarkerArray(markers=ms)

    def build_route(self):
        ms = []
        for i, wp in enumerate(self.route):
            c = KIND_COLOR[wp['kind']]
            ms.append(self.mk('wp', i, Marker.SPHERE, wp['x'], wp['y'], 0.05, 0.25, 0.25, 0.25, c))
            ms.append(self.mk('wp_label', i, Marker.TEXT_VIEW_FACING, wp['x'], wp['y'] + 0.45, 0.2, 0, 0, 0.3,
                              (0.1, 0.1, 0.1), text=f"{i + 1}:{wp['name']}"))
        return MarkerArray(markers=ms)

    def build_plan(self):
        path = Path()
        path.header.frame_id, path.header.stamp = 'world', self.stamp()
        pts = [(course.START[0], course.START[1])] + [(w['x'], w['y']) for w in self.route]
        for x, y in pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(x), float(y), 0.03
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        return path

    def publish_static(self):
        self.p_arena.publish(self.build_arena())
        self.p_route.publish(self.build_route())
        self.p_plan.publish(self.build_plan())

    # ------------------------------------------------------------ marker dinamis
    def build_dynamic(self):
        x, y, yaw = self.pose
        hf = self.get_parameter('hfov').value
        ms = [
            self.mk('robot', 0, Marker.CUBE, 0, 0, 0.15, 0.6, 0.4, 0.15, (1.0, 0.55, 0.0), frame='base_link'),
            self.mk('robot', 1, Marker.ARROW, 0, 0, 0, 0.07, 0.15, 0.2, (0.8, 0.1, 0.1), frame='base_link',
                    pts=[(0.3, 0, 0.15), (0.9, 0, 0.15)]),
        ]
        R = 5.0   # frustum kamera (garis pandang horizontal)
        l, r = (CAM_X + R * math.cos(hf / 2), R * math.sin(hf / 2)), (CAM_X + R * math.cos(hf / 2), -R * math.sin(hf / 2))
        o = (CAM_X, 0, CAM_Z)
        ms.append(self.mk('frustum', 0, Marker.LINE_LIST, 0, 0, 0, 0.03, 0, 0, (0.2, 0.6, 1.0), 0.8, frame='base_link',
                          pts=[o, (*l, CAM_Z), o, (*r, CAM_Z), (*l, CAM_Z), (*r, CAM_Z)]))
        # waypoint aktif + garis target
        wp = next((w for w in self.route if w['name'] == self.name), None)
        if wp and self.state in ('WAIT', 'RUN'):
            ms.append(self.mk('aktif', 0, Marker.SPHERE, wp['x'], wp['y'], 0.1, 0.5, 0.5, 0.5, (1, 1, 1), 0.6))
            ms.append(self.mk('aktif', 1, Marker.LINE_LIST, 0, 0, 0, 0.04, 0, 0, (1, 1, 0), pts=[(x, y, 0.1), (wp['x'], wp['y'], 0.1)]))
        txt = f"{self.state}: {self.name}\nfoto: {self.foto or '-'}"
        ms.append(self.mk('status', 0, Marker.TEXT_VIEW_FACING, x, y, 1.1, 0, 0, 0.4, (0, 0, 0), text=txt))

        # Indikator visual 3D untuk target imaging yang sudah terfoto
        foto_list = [f.strip() for f in self.foto.split(',') if f.strip()]
        if 'underwater' in foto_list:
            ux, uy = course.UNDERWATER_BOX
            ms.append(self.mk('capture_status', 1, Marker.TEXT_VIEW_FACING, ux, uy, 1.1, 0, 0, 0.4, (0.1, 0.9, 0.2), text='[FOTO UNDERWATER OK]'))
            ms.append(self.mk('capture_ring', 1, Marker.CYLINDER, ux, uy, 0.005, 1.0, 1.0, 0.01, (0.1, 0.8, 1.0), 0.7))
        if 'surface' in foto_list:
            bx, by = course.SURFACE_BOX
            ms.append(self.mk('capture_status', 2, Marker.TEXT_VIEW_FACING, bx, by, 1.3, 0, 0, 0.4, (0.1, 0.9, 0.2), text='[FOTO SURFACE OK]'))
            ms.append(self.mk('capture_ring', 2, Marker.CYLINDER, bx, by, 0.005, 1.0, 1.0, 0.01, (0.1, 1.0, 0.2), 0.7))
        if self.state == 'DONE':
            fx, fy = course.FINISH_STOP
            ms.append(self.mk('capture_status', 3, Marker.TEXT_VIEW_FACING, fx, fy, 1.5, 0, 0, 0.55, (1.0, 0.8, 0.0), text='FINISH!'))

        # sinar deteksi kamera
        cx, cy = x + CAM_X * math.cos(yaw), y + CAM_X * math.sin(yaw)
        for i, (k, col) in enumerate(RAY_COLOR.items()):
            e = self.vis.get(k)
            if not e or e[0].y < 0.5 or self.now() - e[1] > 0.6:
                continue
            v = e[0]
            b = yaw - math.atan(v.x * math.tan(hf / 2))
            d = min(15.0, max(0.5, 1.0 / (v.z * math.tan(hf / 2)))) if k == 'gate' and v.z > 0 else 3.0
            ex, ey = cx + d * math.cos(b), cy + d * math.sin(b)
            ms.append(self.mk('deteksi', i, Marker.LINE_LIST, 0, 0, 0, 0.03, 0, 0, col, 0.9, pts=[(cx, cy, CAM_Z), (ex, ey, 0.2)], life=0.5))
            ms.append(self.mk('deteksi_titik', i, Marker.SPHERE, ex, ey, 0.2, 0.3, 0.3, 0.3, col, 0.9, life=0.5))
            ms.append(self.mk('deteksi_label', i, Marker.TEXT_VIEW_FACING, ex, ey, 0.6, 0, 0, 0.3, col, text=f'{k} (kamera)', life=0.5))
        return MarkerArray(markers=ms)

    def publish_dynamic(self):
        if self.pose is not None:
            self.p_dyn.publish(self.build_dynamic())


def main():
    rclpy.init()
    n = VizNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()
