"""Tes deteksi tanpa ROS: buoy bola vs kotak (warna sama), gate terdekat, bounding box."""
import sys, types, numpy as np, cv2
for m in ('rclpy', 'rclpy.node', 'cv_bridge', 'sensor_msgs', 'sensor_msgs.msg', 'geometry_msgs', 'geometry_msgs.msg', 'std_msgs', 'std_msgs.msg'):
    sys.modules[m] = types.ModuleType(m)
sys.modules['rclpy.node'].Node = object
sys.modules['cv_bridge'].CvBridge = object
sys.modules['sensor_msgs.msg'].Image = object
sys.modules['geometry_msgs.msg'].Vector3 = object
sys.modules['std_msgs.msg'].String = object
from robot_kki_sim import vision_node as V

img = np.full((480, 640, 3), 150, np.uint8)                          # lantai abu-abu (BGR)
cv2.circle(img, (120, 262), 14, (0, 0, 230), -1)                     # buoy merah dekat
cv2.circle(img, (250, 264), 14, (30, 200, 20), -1)                   # buoy hijau dekat  -> gate terdekat
cv2.circle(img, (330, 200), 6, (0, 0, 230), -1)                      # buoy merah jauh (gate berikutnya)
cv2.circle(img, (380, 201), 6, (30, 200, 20), -1)                    # buoy hijau jauh
cv2.rectangle(img, (400, 300), (460, 360), (30, 200, 20), -1)        # kotak hijau (surface)
cv2.rectangle(img, (60, 380), (215, 440), (240, 50, 10), -1)         # kotak biru DATAR (underwater)
cv2.circle(img, (560, 400), 40, (240, 50, 10), -1)                   # bola biru (docking)
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
cands = [(c, V.classify(c, b), b) for c in ('red', 'green', 'blue') for b in V.blobs(V.color_mask(hsv, c), 40)]
labels = sorted(l for _, l, _ in cands)
print('label:', labels)
of = lambda lab: [b for _, l, b in cands if l == lab]
assert labels.count('buoy_merah') == 2 and labels.count('buoy_hijau') == 2, 'buoy bola'
assert len(of('kotak_surface')) == 1 and abs(of('kotak_surface')[0]['cx'] - 430) < 3, 'kotak hijau bukan buoy'
assert len(of('kotak_underwater')) == 1 and abs(of('kotak_underwater')[0]['cx'] - 137) < 3, 'kotak biru datar'
assert len(of('bola_docking')) == 1 and abs(of('bola_docking')[0]['cx'] - 560) < 3, 'bola docking'
_, r, g = V.best_gate(of('buoy_merah'), of('buoy_hijau'))
assert abs(r['cx'] - 120) < 3 and abs(g['cx'] - 250) < 3, 'gate terdekat harus dipilih'
for c, l, b in cands:                                                 # bounding box semua objek merah/hijau/biru
    V.draw_box(img, b, c, l, 3)
assert (img[:, :, 0] != 150).any()
cv2.imwrite('/tmp/vision_test.png', img)
print('vision OK | round: kotak biru=%.2f bola=%.2f buoy kecil=%.2f kotak hijau=%.2f' % (
    of('kotak_underwater')[0]['round'], of('bola_docking')[0]['round'], r and of('buoy_merah')[1]['round'], of('kotak_surface')[0]['round']))
