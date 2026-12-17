# robot_kki_sim — Robot darat differential drive + 1 kamera depan (KKI 2026)
Target: ROS 2 Jazzy + Gazebo Harmonic. (Humble + Fortress: ganti `gz-sim-*`/`gz::sim` -> `ignition-gazebo-*`/`ignition::gazebo`, `gz.msgs` -> `ignition.msgs`.)

    sudo apt install ros-$ROS_DISTRO-ros-gz ros-$ROS_DISTRO-cv-bridge ros-$ROS_DISTRO-rviz2 python3-opencv
    cd ~/robot_kki_ws && colcon build --symlink-install && source install/setup.bash
    ros2 launch robot_kki_sim sim.launch.py              # Gazebo + misi + RViz2
    ros2 launch robot_kki_sim sim.launch.py rviz:=false  # tanpa RViz

## RViz2 (Fixed Frame: world)
| Display | Topic | Isi |
|---|---|---|
| Peta lapangan | /viz/arena | lantai 30x30 m, 20 buoy bola, kotak hijau/biru, start plane, 3 bola finish |
| Rute rencana, Waypoint | /viz/planned_path, /viz/route_markers | garis rute + 21 waypoint bernomor |
| Jejak robot | /viz/trail | lintasan aktual |
| Robot dan deteksi | /viz/dynamic | badan robot, frustum kamera, waypoint aktif, status misi, sinar deteksi, status terfoto |
| Kamera depan (deteksi) | /vision/front_debug | gambar kamera + bounding box semua objek merah/hijau/biru |
| Hasil capture | /vision/captured_image | hasil foto capture (standby -> 1 target -> komposit 2 target berdampingan) |
| Capture opsional | /vision/captured_latest, /vision/captured_surface, /vision/captured_underwater | foto resolusi penuh (640x480) per target (tersedia di Display RViz) |

Bounding box: tipis = kandidat, tebal = objek terpilih. Label: buoy_merah, buoy_hijau, kotak_surface, kotak_underwater, bola_docking.
Daftar deteksi (JSON): `ros2 topic echo /vision/detections`. Foto misi: ~/robot_captures.

Tes tanpa Gazebo (dari folder paket): `PYTHONPATH=. python3 test/test_vision.py`, `test_mission_kinematic.py`, `test_viz.py`.
Geometri lapangan: robot_kki_sim/course.py (lalu `ros2 run robot_kki_sim generate_world worlds/kki_arena.sdf`).
`hfov` di config/mission.yaml harus sama dengan CAM_HFOV di world_gen.py. Kotak biru "underwater" diletakkan di lantai.
Start & Finish: robot mulai di atas start plane menghadap utara, finish dengan menyentuh bola biru tengah di antara 3 bola finish secara lurus.

## Perlambatan dan Pendekatan Finish
Setelah foto surface, kecepatan dibatasi v = sqrt(v_touch² + 2·a·sisa_jarak) (perlambatan konstan).
Pada jarak akhir (< 1.2 m), heading dikunci lurus ke arah dermaga (yaw = 0.0 rad) dan rotasi dinolkan pada sentuhan akhir (< 0.4 m) untuk mencegah robot berbelok sebelum menyentuh bola finish.
Parameter di `config/mission.yaml` (node `mission_node`): `finish_decel` (default 0.1 m/s², kecil = lebih gradual) dan `finish_touch_speed` (default 0.12 m/s).
