"""Generator world Gazebo: lantai arena 30x30 m, 20 buoy bola, kotak imaging, dermaga, bola docking,
robot differential drive (2 roda + 2 caster) dengan 1 kamera depan.
Pakai:  ros2 run robot_kki_sim generate_world worlds/kki_arena.sdf
"""
import sys
from robot_kki_sim import course as C

RED, GREEN, BLUE = (0.9, 0.05, 0.05), (0.05, 0.8, 0.1), (0.05, 0.2, 0.95)
GRAY, WHITE, FLOOR, DARK = (0.55, 0.55, 0.55), (0.95, 0.95, 0.95), (0.62, 0.62, 0.62), (0.15, 0.15, 0.15)
CAM_HFOV = 1.5      # rad (~86 deg) -> samakan dengan parameter 'hfov' di mission.yaml
WHEEL_R, TRACK = 0.1, 0.5
BUOY_R = 0.2


def box(sx, sy, sz):
    return f'<box><size>{sx} {sy} {sz}</size></box>'


def sphere(r):
    return f'<sphere><radius>{r}</radius></sphere>'


def cyl(r, l):
    return f'<cylinder><radius>{r}</radius><length>{l}</length></cylinder>'


def mat(c):
    return f'<material><ambient>{c[0]} {c[1]} {c[2]} 1</ambient><diffuse>{c[0]} {c[1]} {c[2]} 1</diffuse></material>'


def static_model(name, x, y, z, geom, rgb, collide=True):
    col = f'<collision name="c"><geometry>{geom}</geometry></collision>' if collide else ''
    return (f'<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose><link name="l">{col}'
            f'<visual name="v"><geometry>{geom}</geometry>{mat(rgb)}</visual></link></model>\n')


FRICTION = '<surface><friction><ode><mu>{m}</mu><mu2>{m}</mu2></ode></friction></surface>'


def wheel(side, y):
    return f'''
      <link name="{side}_wheel"><pose>0 {y} {WHEEL_R} -1.5707 0 0</pose>
        <inertial><mass>1</mass><inertia><ixx>0.0028</ixx><iyy>0.0028</iyy><izz>0.005</izz></inertia></inertial>
        <collision name="c"><geometry>{cyl(WHEEL_R, 0.06)}</geometry>{FRICTION.format(m=1.0)}</collision>
        <visual name="v"><geometry>{cyl(WHEEL_R, 0.06)}</geometry>{mat(DARK)}</visual>
      </link>
      <joint name="{side}_wheel_joint" type="revolute"><parent>chassis</parent><child>{side}_wheel</child>
        <axis><xyz expressed_in="__model__">0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>'''


def robot_model():
    sx, sy, syaw = C.START
    return f'''
    <model name="robot"><pose>{sx} {sy} 0 0 0 {syaw}</pose>
      <link name="chassis"><pose>0 0 0.15 0 0 0</pose>
        <inertial><mass>10</mass><inertia><ixx>0.17</ixx><iyy>0.3</iyy><izz>0.4</izz></inertia></inertial>
        <collision name="body_c"><geometry>{box(0.6, 0.4, 0.15)}</geometry></collision>
        <visual name="body_v"><geometry>{box(0.6, 0.4, 0.15)}</geometry>{mat((0.25, 0.25, 0.3))}</visual>
        <!-- 2 caster bola tanpa gesekan (depan & belakang) -->
        <collision name="caster_f"><pose>0.22 0 -0.05 0 0 0</pose><geometry>{sphere(0.1)}</geometry>{FRICTION.format(m=0)}</collision>
        <collision name="caster_b"><pose>-0.22 0 -0.05 0 0 0</pose><geometry>{sphere(0.1)}</geometry>{FRICTION.format(m=0)}</collision>
        <!-- SATU-SATUNYA kamera: di depan, menunduk sedikit (0.15 rad) agar kotak di lantai terlihat -->
        <sensor name="front_cam" type="camera"><pose>0.2 0 0.2 0 0.15 0</pose><always_on>1</always_on>
          <update_rate>15</update_rate><topic>/robot/front_cam</topic>
          <camera><horizontal_fov>{CAM_HFOV}</horizontal_fov>
            <image><width>640</width><height>480</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>40</far></clip></camera></sensor>
      </link>{wheel('left', TRACK / 2)}{wheel('right', -TRACK / 2)}
      <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
        <left_joint>left_wheel_joint</left_joint><right_joint>right_wheel_joint</right_joint>
        <wheel_separation>{TRACK}</wheel_separation><wheel_radius>{WHEEL_R}</wheel_radius>
        <odom_publish_frequency>30</odom_publish_frequency>
        <max_linear_velocity>1.5</max_linear_velocity><max_angular_velocity>3.0</max_angular_velocity>
        <max_linear_acceleration>2.0</max_linear_acceleration><max_angular_acceleration>6.0</max_angular_acceleration>
      </plugin>
    </model>'''


def build():
    p = []
    p.append(static_model('lantai', 15, 15, -0.05, box(36, 36, 0.1), FLOOR))
    a = C.ARENA   # garis batas arena (visual saja)
    for n, (x, y, sx, sy) in {'n': (a / 2, a, a, .1), 's': (a / 2, 0, a, .1),
                              'w': (0, a / 2, .1, a), 'e': (a, a / 2, .1, a)}.items():
        p.append(static_model(f'garis_{n}', x, y, 0.005, box(sx, sy, 0.01), WHITE, False))
    for i, ((rx, ry), (gx, gy)) in enumerate(C.GATES, 1):     # 10 pasang buoy BOLA (radius 0.2 m, di lantai)
        p.append(static_model(f'buoy_merah_{i}', rx, ry, BUOY_R, sphere(BUOY_R), RED))
        p.append(static_model(f'buoy_hijau_{i}', gx, gy, BUOY_R, sphere(BUOY_R), GREEN))
    p.append(static_model('kotak_surface_hijau', *C.SURFACE_BOX, 0.25, box(0.5, 0.5, 0.5), GREEN))
    p.append(static_model('kotak_underwater_biru', *C.UNDERWATER_BOX, 0.125, box(0.6, 0.6, 0.25), BLUE))
    dx, dy, w, l = C.START_PLANE
    # Start plane menggantikan balok dermaga (plane tipis di lantai, tanpa collision agar roda robot menggelinding mulus)
    p.append(static_model('start_plane_border', dx, dy, 0.003, box(w + 0.06, l + 0.06, 0.006), WHITE, False))
    p.append(static_model('start_plane', dx, dy, 0.004, box(w, l, 0.006), (0.7, 0.7, 0.7), False))
    # 3 bola biru di finish sepanjang sisi barat start plane
    for idx, (bx, by) in enumerate(C.DOCK_BALLS, 1):
        p.append(static_model(f'bola_docking_biru_{idx}', bx, by, 0.25, sphere(0.25), BLUE))
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
  <world name="kki_arena">
    <physics name="fisika" type="ode"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <gravity>0 0 -9.8</gravity>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.7 0.8 0.95 1</background><shadows>false</shadows></scene>
    <light type="directional" name="matahari"><cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.3 0.2 -1</direction></light>
{''.join(p)}{robot_model()}
  </world>
</sdf>
'''


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'kki_arena.sdf'
    with open(out, 'w') as f:
        f.write(build())
    print('world ditulis ke', out)


if __name__ == '__main__':
    main()
