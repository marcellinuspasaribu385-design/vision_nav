# 🚤 vision_nav — Navigasi Otonom Berbasis Kamera (ROS 2 + Gazebo)

Paket ROS 2 untuk simulasi kendaraan otonom (ASV) di Gazebo yang **menyelesaikan misi hanya dengan kamera**, tanpa koordinat waypoint tetap. Robot melewati 10 gerbang pelampung merah–hijau, memotret balok biru dan hijau, lalu parkir di area finish yang ditandai 3 bola biru.

> Proyek ini dibuat sebagai **Project-1** dan disimulasikan dengan lapangan berukuran 6 × 6 m.

---

## 📋 Daftar Isi
1. [Fitur Utama](#-fitur-utama)
2. [Alur Misi](#-alur-misi)
3. [Arsitektur Sistem](#-arsitektur-sistem)
4. [Struktur Folder](#-struktur-folder)
5. [Kebutuhan Sistem](#-kebutuhan-sistem)
6. [Instalasi & Build](#-instalasi--build)
7. [Cara Menjalankan](#-cara-menjalankan)
8. [Topik ROS 2](#-topik-ros-2)
9. [Konfigurasi](#-konfigurasi)
10. [Hasil](#-hasil)
11. [Catatan & Pengembangan Selanjutnya](#-catatan--pengembangan-selanjutnya)

---

## ✨ Fitur Utama
- **Deteksi warna HSV** (OpenCV) untuk pelampung merah, hijau, biru, dan piringan finish.
- **Proyeksi piksel → koordinat dunia** memakai tinggi, kemiringan (tilt), dan parameter intrinsik kamera.
- **Perencanaan jalur A\*** pada *occupancy grid* (resolusi 5 cm) yang dibangun ulang dari hasil persepsi.
- **Pure pursuit** untuk mengikuti jalur, dengan *re-plan* berkala.
- **State machine misi**: gerbang → foto balok biru → memutari balok biru → foto balok hijau → parkir.
- **Visualisasi RViz** jejak lintasan robot (*ground truth*) untuk evaluasi.
- Semua log dan foto hasil misi disimpan otomatis ke folder `output/`.

## 🗺️ Alur Misi

```mermaid
flowchart LR
    A[Start] --> B[Cari gerbang<br/>merah-hijau]
    B --> C[Lewati gerbang<br/>x10]
    C --> D[Foto balok BIRU]
    D --> E[Memutar lewat<br/>belakang balok biru]
    E --> F[Foto balok HIJAU]
    F --> G[Parkir di 3 bola<br/>biru finish]
    G --> H[Selesai]
```

## 🧠 Arsitektur Sistem

Program berjalan dalam siklus **Perceive → Localize → Plan → Navigate** pada 30 Hz:

```mermaid
flowchart TD
    CAM[/camera/image_raw/] --> V[vision.py<br/>deteksi blob HSV]
    ODOM[/uas_ros/odom/] --> M[main.py<br/>node ROS 2]
    V --> P[perception.py<br/>simpan hasil deteksi]
    P --> MS[mission.py<br/>state machine]
    MS --> GN[gate_nav.py<br/>navigasi gerbang]
    MS --> CM[cube_mission.py<br/>foto & parkir]
    GN --> PL[planner.py<br/>A* grid]
    GN --> M
    CM --> M
    M --> CMD[/cmd_vel/]
```

| File | Fungsi |
|------|--------|
| `scripts/main.py` | Node ROS 2 utama: menerima kamera & odometri, menjalankan misi, mengirim `/cmd_vel`, menyimpan foto. |
| `scripts/config.py` | Semua parameter: ukuran lapangan, kamera, rentang warna HSV, parameter misi & kontrol. |
| `scripts/vision.py` | Deteksi blob warna dan konversi piksel ke koordinat dunia (`pixel_to_world`). |
| `scripts/perception.py` | Penyimpan hasil deteksi terbaru untuk modul lain. |
| `scripts/mission.py` | State machine tingkat atas (fase gerbang → fase foto & finish). |
| `scripts/gate_nav.py` | Memetakan pelampung, menentukan titik tengah gerbang, merencanakan & mengikuti jalur. |
| `scripts/cube_mission.py` | Misi foto balok biru/hijau dan parkir di finish. |
| `scripts/planner.py` | Occupancy grid dan algoritma A\*. |
| `scripts/ground_truth_tf.py` | Mengambil pose asli robot dari Gazebo → TF dan jejak lintasan `/ground_truth_path` untuk RViz. |
| `launch/gazebo.launch.py` | Menjalankan Gazebo, spawn robot, bridge ROS–Gazebo, ground truth, dan RViz. |
| `model/robot2.xacro` | Model robot diferensial dengan kamera depan (640×480, FOV 1.35 rad) dan IMU. |
| `world/field.sdf` | Lapangan: pelampung gerbang, balok biru & hijau, dan 3 bola finish. |
| `parameters/bridge_parameters.yaml` | Pemetaan topik Gazebo ↔ ROS 2. |

## 📁 Struktur Folder
```
vision_nav/
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── gazebo.launch.py
├── model/
│   ├── robot2.xacro, robot.urdf, field.xacro
│   └── meshes/            # file STL robot
├── world/
│   └── field.sdf
├── parameters/
│   └── bridge_parameters.yaml
├── rviz/
│   └── asv_view.rviz
├── scripts/               # kode misi (Python)
├── src/
│   └── vision_nav_node.cpp
└── docs/                  # tempat screenshot / video hasil
```

## 💻 Kebutuhan Sistem
- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge`)
- Python 3.12, OpenCV, NumPy, `cv_bridge`, `xacro`, RViz2

Instal dependensi:
```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-cv-bridge ros-jazzy-xacro \
                 ros-jazzy-robot-state-publisher ros-jazzy-rviz2 python3-opencv python3-numpy
```

## 🔧 Instalasi & Build
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/marcellinuspasaribu385-design/vision_nav.git vision_nav
cd ~/ros2_ws
colcon build --packages-select vision_nav
source install/setup.bash
```

## ▶️ Cara Menjalankan

**Terminal 1 — simulasi Gazebo + RViz:**
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch vision_nav gazebo.launch.py
```
Tunggu sekitar 15 detik sampai robot muncul di lapangan.

**Terminal 2 — program misi:**
```bash
source ~/ros2_ws/install/setup.bash
cd ~/ros2_ws/src/vision_nav/scripts
python3 main.py
```
Robot akan bergerak sendiri. Foto (`foto_biru.png`, `foto_hijau.png`) dan log (`nav_log.txt`, `misi_log.txt`) tersimpan di folder `output/`.

> 💡 Untuk menguji misi foto saja tanpa melewati gerbang, ubah `START_PHASE = 'foto'` di `scripts/config.py`.

## 📡 Topik ROS 2
| Topik | Tipe | Arah |
|-------|------|------|
| `/camera/image_raw` | `sensor_msgs/Image` | Gazebo → ROS |
| `/uas_ros/odom` | `nav_msgs/Odometry` | Gazebo → ROS |
| `/imu` | `sensor_msgs/Imu` | Gazebo → ROS |
| `/joint_states` | `sensor_msgs/JointState` | Gazebo → ROS |
| `/clock` | `rosgraph_msgs/Clock` | Gazebo → ROS |
| `/cmd_vel` | `geometry_msgs/Twist` | ROS → Gazebo |
| `/ground_truth_path` | `nav_msgs/Path` | dipublikasikan untuk RViz |

## ⚙️ Konfigurasi
Parameter penting di `scripts/config.py`:

| Parameter | Nilai | Keterangan |
|-----------|-------|------------|
| `NUM_GATES` | 10 | Jumlah gerbang yang harus dilewati |
| `START_POSE` | (2.4, −2.1, 90°) | Posisi awal robot |
| `COLOR_RANGES` | HSV | Rentang warna, sesuaikan dengan pencahayaan |
| `CAMERA_OFFSET_Z` | 0.088 m | Tinggi kamera (harus sesuai model robot) |
| `CAMERA_PITCH_RAD` | 0.08 rad | Kemiringan kamera ke bawah |
| `PLANNER` | `astar` | Algoritma perencana jalur |
| `GATE_WIDTH_NOMINAL` | 0.43 m | Perkiraan lebar gerbang |
| `PHOTO_DISTANCE` | 0.55 m | Jarak robot ke balok saat memotret |

## 📸 Hasil
Tambahkan screenshot atau video simulasi ke folder `docs/`, lalu tampilkan di sini:

```markdown
![Simulasi Gazebo](docs/gazebo.png)
![Lintasan di RViz](docs/rviz_path.png)
![Foto balok biru](docs/foto_biru.png)
```

## 📝 Catatan & Pengembangan Selanjutnya
- `launch/gazebo.launch.py` memanggil `ground_truth_tf.py` dengan path `/home/kia/ros2_ws/...`. Jika nama user atau lokasi workspace berbeda, ubah path tersebut.
- `main.py` dijalankan dari folder `scripts/` karena mengimpor modul lain di folder yang sama.
- Rentang HSV dan parameter kamera perlu dikalibrasi ulang bila model atau pencahayaan Gazebo diubah.
- Rencana: menambahkan planner Theta\* + APF, dan menjalankan `main.py` langsung dari file launch.

## 👤 Pembuat
**Marcellinus Dionisius Pasaribu** — GitHub: [@marcellinuspasaribu385-design](https://github.com/marcellinuspasaribu385-design)
