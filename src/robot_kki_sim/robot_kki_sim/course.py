"""Geometri lapangan (meter) - satu-satunya sumber kebenaran untuk world & misi.
Frame dunia: origin di pojok kiri-bawah arena 30x30 m, x ke timur, y ke utara.
Koordinat DIESTIMASI dari gambar panduan -> sesuaikan dengan gambar teknis resmi.
Lintasan berlawanan jarum jam; buoy bola hijau di sisi kanan robot, merah di kiri.
"""
import math

ARENA = 30.0
START = (25.5, 2.2, math.pi / 2)          # x, y, yaw (menghadap utara di atas start plane)

START_PLANE = (25.5, 2.2, 1.4, 2.0)       # x, y, lebar (x), panjang (y) (plane start/finish)
DOCK_BOX = START_PLANE                     # alias kompatibilitas
DOCK_BALLS = [
    (24.4, 1.6),                          # bola biru finish (selatan)
    (24.4, 2.2),                          # bola biru finish (tengah)
    (24.4, 2.8),                          # bola biru finish (utara)
]
DOCK_BALL = DOCK_BALLS[1]                  # bola tengah sebagai referensi deteksi kamera
# Robot BERHENTI DI SAMPING bola (di atas start plane, sisi timur/kanan bola):
# pusat robot = x_bola + r_bola(0.25) + setengah_lebar_robot(0.3) + gap(0.05) = 25.0
FINISH_STOP = (25.5, 2.2)                  # titik stop di tengah start plane (bola ada di kiri robot)
SURFACE_BOX = (7.7, 2.0)                  # kotak hijau (surface imaging)
UNDERWATER_BOX = (5.1, 6.2)               # kotak biru di LANTAI (pengganti zona underwater)


def _gates():
    g = []
    for y in (10.0, 13.0, 16.0):                       # sisi kanan, ke utara (3)
        g.append(((24.5, y), (26.5, y)))
    for x in (18.0, 16.0, 14.0, 12.0):                 # sisi atas, ke barat (4)
        g.append(((x, 22.0), (x, 24.0)))
    for y in (18.0, 15.0, 12.0):                       # sisi kiri, ke selatan (3)
        g.append(((5.5, y), (3.5, y)))
    return g


GATES = _gates()


def route():
    """kind: via | gate | capture | dock.  capture: robot berhenti lalu MEMUTAR BADAN menghadap 'face'."""
    r = []

    def add(name, kind, x, y, **kw):
        r.append(dict(name=name, kind=kind, x=x, y=y, **kw))

    def gate(i):
        (rx, ry), (gx, gy) = GATES[i]
        add(f'gate_{i + 1}', 'gate', (rx + gx) / 2, (ry + gy) / 2)

    for i in range(0, 3):
        gate(i)
    add('via_kanan_atas_1', 'via', 24.0, 20.0)
    add('via_kanan_atas_2', 'via', 21.0, 23.0)
    for i in range(3, 7):
        gate(i)
    add('via_kiri_atas', 'via', 4.5, 21.0)
    for i in range(7, 10):
        gate(i)
    add('via_kiri_bawah', 'via', 3.5, 9.0)
    add('capture_underwater', 'capture', 3.2, 6.2, zone='underwater', face=UNDERWATER_BOX)
    add('via_bawah_1', 'via', 3.2, 4.0)
    add('capture_surface', 'capture', 7.7, 4.0, zone='surface', face=SURFACE_BOX)
    add('via_bawah_2', 'via', 12.0, 3.2)
    add('via_bawah_3', 'via', 16.0, 2.6)
    add('via_bawah_4', 'via', 20.0, 2.2)
    # via_finish_approach: robot naik ke utara bola untuk masuk ke start plane dari atas
    add('via_finish_approach', 'via', 24.5, 4.0)
    # dock: robot berhenti di tengah start plane, bola ada di sisi barat (kiri)
    add('dock', 'dock', FINISH_STOP[0], FINISH_STOP[1])
    return r


def odom_to_world(x, y, yaw, relative=True):
    """Pose odometri (DiffDrive mulai dari 0,0 pada pose awal) -> frame dunia arena."""
    if not relative:
        return x, y, yaw
    sx, sy, syaw = START
    c, s = math.cos(syaw), math.sin(syaw)
    w = math.atan2(math.sin(yaw + syaw), math.cos(yaw + syaw))
    return sx + x * c - y * s, sy + x * s + y * c, w
