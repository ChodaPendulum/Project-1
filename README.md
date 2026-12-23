# Project-1 RET502 — 'Path Planning Implementation Using Gazebo Simulation'

Simulasi **robot darat *differential drive*** dengan **1 kamera depan** menggunakan **ROS 2 Jazzy** dan **Gazebo Harmonic** untuk menjalankan misi otonom berdasarkan jalur pada arena KKI 2026 berukuran `30 × 30 meter`.

## Daftar Isi
- [Gambaran Umum & Alur Misi](#gambaran-umum--alur-misi)
- [Arsitektur Sistem & Node](#arsitektur-sistem--node)
- [Geometri Arena & Rute](#geometri-arena--rute-coursepy)
- [Topik ROS 2 & Visualisasi RViz2](#topik-ros-2--visualisasi-rviz2)
- [Prasyarat & Instalasi](#prasyarat--instalasi)
- [Cara Menjalankan Simulasi](#cara-menjalankan-simulasi)
---

## Gambaran Umum & Alur Misi

Robot bergerak **berlawanan arah jarum jam (*counter-clockwise*)** di arena `30 × 30 m` (origin di pojok kiri-bawah, sumbu `+x` ke Timur, `+y` ke Utara) dengan **21 waypoint** berurutan:

1. **Start (Dermaga / *Start Plane*)**: Robot mulai di koordinat `(25.5, 2.2)` menghadap Utara (`yaw = π/2 rad`) dengan jeda awal `start_delay: 5.0 s`.
2. **Navigasi 10 Pasang Buoy Merah–Hijau**: Melewati 10 gerbang buoy (3 di sisi kanan, 4 di sisi atas, 3 di sisi kiri). Buoy **merah** berada di sisi kiri robot dan buoy **hijau** di sisi kanan robot. Jika pasangan bola terdeteksi kamera pada jarak `< 6.0 m`, heading dikoreksi secara *visual servoing*.
3. **Zona *Imaging* (1 Kamera Depan)**:
   - **Underwater Imaging** (`kotak_underwater`, biru di lantai `(5.1, 6.2)`): Robot berhenti di waypoint `(3.2, 6.2)`, memutar badan menghadap kotak, melakukan *sweep* `±20°` bila belum terlihat, menunggu deteksi stabil (`8` frame), lalu menyimpan foto.
   - **Surface Imaging** (`kotak_surface`, hijau `(7.7, 2.0)`): Robot melakukan prosedur yang sama di waypoint `(7.7, 4.0)` lalu menyimpan foto ke `~/robot_captures`.
4. **Pendekatan & Finish (*Docking*)**: Setelah foto *surface* selesai, kecepatan dibatasi dengan kurva perlambatan konstan:
   $$v = \sqrt{v_{\text{touch}}^2 + 2 \cdot a \cdot s_{\text{sisa}}}$$
   Robot masuk ke *start plane* dari arah Utara (`via_finish_approach` di `(24.5, 4.0)`), mengunci heading ke Selatan (`yaw = -π/2 rad`) pada jarak `< 1.5 m`, lalu berhenti tepat di samping 3 bola biru finish di `(25.5, 2.2)`.

---

## Arsitektur Sistem & Node

Paket `robot_kki_sim` terdiri dari modul-modul berikut:

| File / Node | Peran Utama |
| :--- | :--- |
| `course.py` | Sumber kebenaran tunggal untuk geometri arena, posisi 10 gerbang buoy, kotak imaging, *start plane*, 3 bola finish, daftar 21 waypoint, dan konversi `odom_to_world`. |
| `world_gen.py` (`generate_world`) | Generator file SDF 1.9 (`worlds/kki_arena.sdf`) berisi arena, 20 buoy bola (`r = 0.2 m`), kotak hijau & biru, 3 bola finish (`r = 0.25 m`), serta model robot *differential drive* (`TRACK = 0.5 m`, `WHEEL_R = 0.1 m`, kamera `640×480 @ 15 Hz`, `CAM_HFOV = 1.5 rad`). |
| `vision_node.py` (`vision_node`) | Segmentasi warna HSV + klasifikasi bentuk OpenCV untuk membedakan `buoy_merah`, `buoy_hijau`, `kotak_surface`, `kotak_underwater`, dan `bola_docking`. Mempublikasikan vektor deteksi, overlay *bounding box*, dan menyimpan hasil foto misi. |
| `mission_node.py` (`mission_node`) | *State machine* misi (`WAIT` → `RUN` → `DONE`) dengan mode `via`, `gate`, `capture`, dan `dock`. Menggabungkan odometri dan *visual servoing* serta profil perlambatan finish. |
| `viz_node.py` (`viz_node`) | Mempublikasikan marker arena, rute rencana, jejak aktual robot, frustum kamera, dan status misi ke RViz2. |

### Klasifikasi Objek di `vision_node.py`
Setiap kontur hasil segmentasi HSV (merah dua rentang *Hue*, hijau, biru) dievaluasi nilai kebulatannya (*roundness* = luas blob / luas lingkaran pembungkus) dan rasio aspek:
- **Merah / Hijau bulat** (`round >= 0.75`, `0.6 <= aspect <= 1.7`) → `buoy_merah` / `buoy_hijau`
- **Hijau tidak bulat** → `kotak_surface`
- **Biru bulat** (`round >= 0.75`, `0.65 <= aspect <= 1.5`) → `bola_docking`
- **Biru tidak bulat** → `kotak_underwater`

---

## Geometri Arena & Rute (`[invalid URL]`)

| Elemen | Koordinat / Ukuran |
| :--- | :--- |
| Arena | `30.0 × 30.0 m` |
| Start Plane & Finish Stop | `(25.5, 2.2)`, ukuran `1.4 × 2.0 m` |
| 3 Bola Biru Docking | `(24.4, 1.6)`, `(24.4, 2.2)`, `(24.4, 2.8)` |
| Kotak Surface (Hijau) | `(7.7, 2.0)` — ukuran `0.5 × 0.5 × 0.5 m` |
| Kotak Underwater (Biru) | `(5.1, 6.2)` — ukuran `0.6 × 0.6 × 0.25 m` |
| Gate Sisi Kanan (1–3) | `y = 10, 13, 16` (`x` merah `24.5`, hijau `26.5`) |
| Gate Sisi Atas (4–7) | `x = 18, 16, 14, 12` (`y` merah `22.0`, hijau `24.0`) |
| Gate Sisi Kiri (8–10) | `y = 18, 15, 12` (`x` merah `5.5`, hijau `3.5`) |

---

## Topik ROS 2 & Visualisasi RViz2

### Bridge Gazebo Harmonic ↔ ROS 2 Jazzy
- `/clock` (`rosgraph_msgs/msg/Clock`)
- `/robot/front_cam` (`sensor_msgs/msg/Image`)
- `/model/robot/odometry` (`nav_msgs/msg/Odometry`)
- `/model/robot/cmd_vel` (`geometry_msgs/msg/Twist`)

### Display RViz2 (`Fixed Frame: world`)
| Display | Topik | Keterangan |
| :--- | :--- | :--- |
| Peta lapangan | `/viz/arena` | Lantai 30×30 m, 20 buoy, kotak hijau/biru, *start plane*, 3 bola finish |
| Rute rencana & Waypoint | `/viz/planned_path`, `/viz/route_markers` | Garis rute dan 21 waypoint bernomor |
| Jejak robot | `/viz/trail` | Lintasan aktual robot |
| Robot & deteksi | `/viz/dynamic` | Badan robot, frustum kamera, waypoint aktif, status misi |
| Kamera depan (deteksi) | `/vision/front_debug` | Citra kamera + *bounding box* (tipis = kandidat, tebal = terpilih) |
| Hasil capture | `/vision/captured_image` | Komposit status *standby* → 1 target → 2 target berdampingan |
| Capture resolusi penuh | `/vision/captured_surface`, `/vision/captured_underwater` | Foto `640×480` per target |
| Daftar deteksi (JSON) | `/vision/detections` | Output JSON bounding box & label (`ros2 topic echo /vision/detections`) |

---

## Prasyarat & Instalasi

- **OS**: Ubuntu 24.04 LTS
- **ROS 2**: Jazzy Jalisco
- **Gazebo**: Harmonic

Instal dependensi:

```bash
sudo apt update
sudo apt install -y ros-$ROS_DISTRO-ros-gz ros-$ROS_DISTRO-cv-bridge ros-$ROS_DISTRO-rviz2 python3-opencv
```

---

## Cara Menjalankan Simulasi

### Clone Repo ke Directory Local
```bash
git clone https://github.com/USERNAME/NAMA-REPO.git
```

### Masuk ke Directory Root Proyek
```bash
cd ~/Project-1
```

### Build Package dan Jalankan Simulasi
```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_kki_sim .sim.launch.py
