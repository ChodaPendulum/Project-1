"""Tes viz_node tanpa ROS/RViz: rclpy, msgs, tf2 di-stub; memeriksa isi marker, path, TF, dan transformasi pose."""
import sys, types, math

class Obj:
    def __init__(s, **k): s.__dict__.update(k)
class Vec(Obj):
    def __init__(s, x=0.0, y=0.0, z=0.0, w=1.0): s.x, s.y, s.z, s.w = x, y, z, w
class Header(Obj):
    def __init__(s): s.frame_id, s.stamp = '', None
class Marker:
    ADD, CUBE, SPHERE, ARROW, LINE_STRIP, LINE_LIST, TEXT_VIEW_FACING = 0, 1, 2, 0, 4, 5, 9
    def __init__(s):
        s.header, s.ns, s.id, s.type, s.action = Header(), '', 0, 0, 0
        s.pose = Obj(position=Vec(), orientation=Vec()); s.scale = Vec(); s.color = None
        s.text, s.points, s.lifetime = '', [], Obj(sec=0, nanosec=0)
class PoseStamped:
    def __init__(s): s.header = Header(); s.pose = Obj(position=Vec(), orientation=Vec())
class Path:
    def __init__(s): s.header, s.poses = Header(), []
class TransformStamped:
    def __init__(s): s.header, s.child_frame_id = Header(), ''; s.transform = Obj(translation=Vec(), rotation=Vec())
class Clk:
    t = 100.0
    def now(s): return Obj(nanoseconds=int(Clk.t * 1e9), to_msg=lambda: 'stamp')
class Pub:
    def __init__(s): s.sent = []
    def publish(s, m): s.sent.append(m)
class Node:
    def __init__(s, n): s.pr = {}; s.pubs = {}
    def declare_parameter(s, n, v): s.pr[n] = v
    def get_parameter(s, n): return Obj(value=s.pr[n])
    def create_publisher(s, t, topic, q): s.pubs[topic] = Pub(); return s.pubs[topic]
    def create_subscription(s, *a): pass
    def create_timer(s, *a): pass
    def get_clock(s): return Clk()
class TFB:
    def __init__(s, node): s.sent = []
    def sendTransform(s, t): s.sent.append(t)
def mod(name, **kw):
    m = types.ModuleType(name); m.__dict__.update(kw); sys.modules[name] = m
mod('rclpy'); mod('rclpy.node', Node=Node)
mod('geometry_msgs'); mod('geometry_msgs.msg', Point=Vec, PoseStamped=PoseStamped, TransformStamped=TransformStamped, Vector3=Vec)
mod('nav_msgs'); mod('nav_msgs.msg', Odometry=object, Path=Path)
mod('std_msgs'); mod('std_msgs.msg', ColorRGBA=lambda r, g, b, a: (r, g, b, a), String=object)
mod('visualization_msgs'); mod('visualization_msgs.msg', Marker=Marker, MarkerArray=lambda markers: Obj(markers=markers))
mod('tf2_ros', StaticTransformBroadcaster=TFB, TransformBroadcaster=TFB)
from robot_kki_sim import viz_node as Z, course as C

n = Z.VizNode()
ar, rt, pl = n.build_arena(), n.build_route(), n.build_plan()
buoys = [m for m in ar.markers if m.ns.startswith('buoy')]
assert len(buoys) == 20 and all(m.type == Marker.SPHERE for m in buoys), 'buoy bola x20'
assert len(rt.markers) == 2 * len(C.route()) and len(pl.poses) == len(C.route()) + 1
st = n.tf_static.sent[0]
assert (st.header.frame_id, st.child_frame_id) == ('world', 'odom') and abs(st.transform.translation.x - C.START[0]) < 1e-9

# odometri relatif (0,0) -> pose dunia harus = START
odom = Obj(pose=Obj(pose=Obj(position=Vec(0, 0, 0), orientation=Vec(0, 0, 0, 1))))
n.on_odom(odom)
x, y, yaw = n.pose
assert abs(x - C.START[0]) < 1e-9 and abs(y - C.START[1]) < 1e-9 and abs(yaw - C.START[2]) < 1e-9
odom.pose.pose.position = Vec(1.0, 0, 0); n.on_odom(odom)          # maju 1 m -> ke utara
assert abs(n.pose[0] - C.START[0]) < 1e-9 and abs(n.pose[1] - (C.START[1] + 1)) < 1e-9
assert n.tf.sent[-1].child_frame_id == 'base_link' and len(n.trail.poses) == 2

# status misi + deteksi gate di kamera
n.on_state(Obj(data='RUN:gate_4|foto=underwater'))
n.vis['gate'] = (Vec(0.1, 1.0, 0.2), Clk().now().nanoseconds * 1e-9)
d = n.build_dynamic().markers
ns = [m.ns for m in d]
assert {'robot', 'frustum', 'aktif', 'status', 'deteksi'} <= set(ns), ns
status = next(m for m in d if m.ns == 'status').text
assert 'RUN: gate_4' in status and 'underwater' in status
ray = next(m for m in d if m.ns == 'deteksi')
print('viz OK | marker arena:', len(ar.markers), '| waypoint marker:', len(rt.markers), '| dinamis:', len(d),
      '| jarak estimasi gate: %.1f m' % math.hypot(ray.points[1].x - ray.points[0].x, ray.points[1].y - ray.points[0].y))
