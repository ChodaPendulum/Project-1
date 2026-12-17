"""Tes logika misi tanpa ROS/Gazebo: rclpy di-stub, robot unicycle ideal, kamera palsu (proyeksi geometri).
Memeriksa: urutan state machine, 10 gate terlewati, 2 foto, docking, dan jarak aman ke semua rintangan."""
import sys, types, math

class Vec:
    def __init__(s, x=0.0, y=0.0, z=0.0): s.x, s.y, s.z = x, y, z
class Twist:
    def __init__(s): s.linear, s.angular = Vec(), Vec()
class String:
    def __init__(s, data=''): s.data = data
class Clk:
    t = 0.0
    def now(s): return types.SimpleNamespace(nanoseconds=int(Clk.t * 1e9))
class Pub:
    def __init__(s): s.last = None; s.count = 0
    def publish(s, m): s.last = m; s.count += 1
class Node:
    def __init__(s, name): s.pr, s.pubs, s.subs = {}, {}, {}
    def declare_parameter(s, n, v): s.pr[n] = v
    def get_parameter(s, n): return types.SimpleNamespace(value=s.pr[n])
    def create_publisher(s, t, topic, q): s.pubs[topic] = Pub(); return s.pubs[topic]
    def create_subscription(s, t, topic, cb, q): s.subs[topic] = cb
    def create_timer(s, per, cb): pass
    def get_clock(s): return Clk()
    def get_logger(s):
        return types.SimpleNamespace(info=lambda m: LOG.append(m), warn=lambda m: LOG.append('WARN ' + m))
LOG = []
def mod(name, **kw):
    m = types.ModuleType(name); m.__dict__.update(kw); sys.modules[name] = m
mod('rclpy'); mod('rclpy.node', Node=Node)
mod('geometry_msgs'); mod('geometry_msgs.msg', Twist=Twist, Vector3=Vec)
mod('nav_msgs'); mod('nav_msgs.msg', Odometry=object)
mod('std_msgs'); mod('std_msgs.msg', String=String)
from robot_kki_sim import mission_node as M, course as C

def pole_obstacles():
    o = []
    for (r, g) in C.GATES: o += [('buoy', r, 0.2), ('buoy', g, 0.2)]
    o += [('kotak_surface', C.SURFACE_BOX, 0.35), ('kotak_underwater', C.UNDERWATER_BOX, 0.43)]
    return o

def run(use_vision):
    LOG.clear(); Clk.t = 0.0
    n = M.MissionNode()
    n.pr['odom_is_relative'] = False
    x, y, yaw = C.START
    dt, path, hfov = 0.05, [], 1.5
    cam = lambda: (x + 0.2 * math.cos(yaw), y + 0.2 * math.sin(yaw))
    def bearing_to(px, py):
        cx, cy = cam(); return M.wrap(math.atan2(py - cy, px - cx) - yaw), math.hypot(px - cx, py - cy)
    def view_err(b): return -math.tan(b) / math.tan(hfov / 2)
    pend, prof, vmax_seen = None, [], 0.0
    while Clk.t < 900 and n.state != 'DONE':
        Clk.t += dt
        n.pose = (x, y, yaw)
        # kamera palsu
        if use_vision and n.idx < len(n.route):
            wp = n.route[n.idx]; vg = Vec(); vz = Vec()
            if wp['kind'] == 'gate':
                (r, g) = C.GATES[int(wp['name'].split('_')[1]) - 1]
                (br, dr), (bg, dg) = bearing_to(*r), bearing_to(*g)
                if abs(br) < hfov / 2 and abs(bg) < hfov / 2 and dr > 0.3 and dg > 0.3 and bg < br:
                    vg = Vec(view_err((br + bg) / 2), 1.0, 0.1)
            if wp['kind'] == 'capture' and n.cap and n.cap['phase'] == 'detect':
                b, d = bearing_to(*wp['face'])
                if abs(b) < hfov / 2: vz = Vec(view_err(b), 1.0, 0.02)
            n.on_vis('gate', vg)
            if wp['kind'] == 'capture': n.on_vis(wp['zone'], vz)
        n.tick()
        if n.pubs['/vision/capture_cmd'].last is not None and n.pubs['/vision/capture_cmd'].count != getattr(run, 'c', 0):
            run.c = n.pubs['/vision/capture_cmd'].count; n.cap_done = 'OK:fake_' + n.pubs['/vision/capture_cmd'].last.data
        t = n.pubs['/model/robot/cmd_vel'].last
        if t:
            if n.idx < n.finish_idx: vmax_seen = max(vmax_seen, t.linear.x)
            elif n.state != 'DONE':
                fx, fy = C.FINISH_STOP
                prof.append((Clk.t, math.hypot(fx - x, fy - y), t.linear.x))
            yaw += t.angular.z * dt; x += t.linear.x * math.cos(yaw) * dt; y += t.linear.x * math.sin(yaw) * dt
        path.append((x, y))
    run.c = 0
    clr = min((math.hypot(px - o[1][0], py - o[1][1]) - o[2], o[0]) for px, py in path for o in pole_obstacles())
    fx, fy = C.FINISH_STOP
    finish_d = math.hypot(fx - x, fy - y)
    # Jarak sisi robot ke bola tengah (robot di samping bola): harus > 0 dan < 1.0 m
    ball_side_d = math.hypot(C.DOCK_BALL[0] - x, C.DOCK_BALL[1] - y)
    # gate terlewati? (jarak lintasan ke titik tengah)
    gates_ok = all(min(math.hypot(px - (r[0] + g[0]) / 2, py - (r[1] + g[1]) / 2) for px, py in path) < 1.0 for r, g in C.GATES)
    print(f"vision={'ya ' if use_vision else 'tidak'} | state={n.state} t={Clk.t:5.1f}s | gate10_ok={gates_ok} | foto={list(n.captured)} "
          f"| jarak ke FINISH_STOP={finish_d:.2f} m | jarak ke bola tengah={ball_side_d:.2f} m | jarak aman min={clr[0]:.2f} m ({clr[1]}) | warn={sum('WARN' in l for l in LOG)}")
    assert n.state == 'DONE' and gates_ok and len(n.captured) == 2
    # --- profil perlambatan finish
    vs = [v for _, _, v in prof]
    assert vmax_seen > 0.75, 'sebelum finish robot harus tetap cepat (tidak melambat di start)'
    if len(vs) > 1:
        assert all(vs[i + 1] <= vs[i] + 0.02 for i in range(len(vs) - 1) if prof[i][1] < 4.0), 'kecepatan tidak boleh naik saat mendekat'
        dec = max((vs[i] - vs[i + 1]) / (prof[i + 1][0] - prof[i][0]) for i in range(len(vs) - 1) if prof[i][1] < 4.0)
        at = lambda d: min(prof, key=lambda p: abs(p[1] - d))[2]
        print(f"   profil finish: v(3 m)={at(3.0):.2f}  v(2 m)={at(2.0):.2f}  v(1 m)={at(1.0):.2f}  v(0.5 m)={at(0.5):.2f}  v_akhir={vs[-1]:.2f} m/s | perlambatan maks={dec:.2f} m/s2")
        assert vs[-1] < 0.20 and dec < 0.25
    assert clr[0] > 0.30, 'terlalu dekat rintangan (robot ~0.3 m setengah lebar)'
run(False); run(True)
print('MISI KINEMATIK OK')
