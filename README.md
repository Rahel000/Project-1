# Simulasi Robot Project1 – Simulasi Navigasi Otonom (ROS 2 + Gazebo)

Simulasi robot beroda (differential drive) yang berjalan otomatis melewati lintasan berisi gerbang bola merah-hijau, berhenti untuk memotret balok biru dan balok hijau menggunakan kamera, lalu menuju garis finish di samping kotak start. Dibuat dengan **ROS 2 Jazzy** dan **Gazebo Harmony**, dengan visualisasi di **RViz**.

> Project 1 – ISI_NAMA_MATA_KULIAH | ISI_NAMA | ISI_NIM | ISI_KELAS

## Demo

🎥 **Video simulasi:** ISI_LINK_VIDEO

| Gazebo (lapangan) | RViz (visualisasi) |
|---|---|
| ![Gazebo](docs/images/ss_gazebo.png) | ![RViz](docs/images/ss_rviz.png) |

## Fitur

- Robot berjalan **otomatis** begitu simulasi dimulai, tanpa kendali manual.
- Mengikuti lintasan melewati **10 gerbang bola merah-hijau** dengan metode *pure pursuit*.
- Berhenti di balok **biru** dan **hijau**, merapikan posisi memakai **kamera**, lalu **memotret** balok.
- Menuju **garis finish** di samping kotak start dan berhenti di sana.
- Seluruh gerakan divisualisasikan di **RViz** (rute, jejak robot, tampilan kamera, hasil foto).

## Lapangan

Lapangan berukuran **30 × 30 meter**:

| Objek | Warna | Keterangan |
|---|---|---|
| Kotak start/finish | Merah | Di sisi kanan bawah |
| Bola gerbang (dalam loop) | Merah | 10 buah, sisi dalam lintasan |
| Bola gerbang (luar loop) | Hijau | 10 buah, sisi luar lintasan |
| Balok target 1 | Biru | Titik berhenti dan foto pertama |
| Balok target 2 | Hijau | Titik berhenti dan foto kedua |

Jarak antar bola dalam satu gerbang adalah 2 meter. Koordinat semua objek didefinisikan di satu file (`track_def.py`), sehingga Gazebo, RViz, dan rute robot selalu sama.

## Robot

Robot berbentuk kotak (0,5 × 0,35 × 0,2 m) dengan dua roda penggerak (differential drive), satu roda caster, dan satu **kamera depan** (640 × 480, 30 fps). Model dibuat dengan URDF/xacro.

## Cara Kerja

### Node program

| Node | Fungsi |
|---|---|
| `mission_node` | Pengendali utama. Mengatur kapan robot jalan, berhenti, dan foto, lalu mengirim perintah gerak ke `/cmd_vel`. |
| `color_detector` | Membaca gambar kamera dan mengenali bola, balok, serta kotak start dari warnanya (HSV, OpenCV). |
| `image_capture_node` | Menyimpan foto balok ke folder `~/captured_blocks` saat diminta `mission_node`. |
| `rviz_visualizer` | Menggambar arena, rute, dan jejak robot di RViz. |
| `ros_gz_bridge` | Menghubungkan Gazebo dengan ROS (kamera, odometri, TF, `/cmd_vel`). |

### Alur misi

```mermaid
flowchart LR
    A[WAIT<br/>tunggu 2 detik] --> B[DRIVE<br/>ikuti rute]
    B --> C[ALIGN<br/>hadap balok]
    C --> D[VISUAL<br/>rapikan posisi<br/>pakai kamera]
    D --> E[SETTLE<br/>diam sebentar]
    E --> F[CAPTURE<br/>simpan foto]
    F -->|masih ada tujuan| B
    F -->|semua selesai| G[DONE<br/>berhenti di finish]
```

1. **Start.** Robot start dari kotak merah, menghadap ke atas, lalu bergerak berlawanan arah jarum jam.
2. **Melewati gerbang.** `mission_node` menjalankan robot mengikuti rute yang melewati tepat di tengah setiap gerbang bola (*pure pursuit*). Kecepatan otomatis berkurang di tikungan dan saat mendekati titik berhenti. Jika arah robot terlalu melenceng, robot berhenti dan berputar di tempat dulu.
3. **Balok biru.** Robot berhenti dan menghadap balok. `color_detector` mendeteksi balok, lalu `mission_node` merapikan posisi sampai jarak sekitar **0,85 m**. Setelah itu `image_capture_node` menyimpan foto dan mengirim konfirmasi.
4. **Balok hijau.** Setelah konfirmasi, robot lanjut ke balok hijau dan mengulang proses yang sama.
5. **Finish.** Robot menuju garis finish di samping kotak start dan berhenti saat jaraknya kurang dari **8 cm** dari titik finish.

Jika sebuah balok tidak terdeteksi atau waktunya habis, program mencatat peringatan dan tetap melanjutkan misi supaya robot tidak macet.

## Kebutuhan Sistem

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmony (lewat paket `ros_gz`)

Instal dependensi:

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-rviz2 ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-cv-bridge \
  ros-jazzy-vision-msgs python3-opencv
```

## Cara Menjalankan

```bash
# 1. Clone repo
git clone https://github.com/ISI_USERNAME_GITHUB/robot-lintasan-a.git
cd robot-lintasan-a/robot_ws

# 2. Build
source /opt/ros/jazzy/setup.bash
colcon build

# 3. Jalankan simulasi
source install/setup.bash
ros2 launch robot_lintasan_a robot_sim.launch.py
```

Gazebo dan RViz terbuka bersamaan, dan robot mulai berjalan sendiri sekitar 2 detik kemudian.

### Opsi launch

| Argumen | Default | Fungsi |
|---|---|---|
| `autostart` | `true` | Robot langsung jalan otomatis |
| `cruise_speed` | `2.0` | Kecepatan jelajah (m/s) |
| `finish_after_blue` | `true` | Lanjut ke garis finish setelah balok |
| `spawn_x`, `spawn_y`, `spawn_yaw` | `10.70`, `-11.00`, `1.5708` | Posisi awal robot |

Contoh, jalan lebih pelan agar mudah di-screenshot:

```bash
ros2 launch robot_lintasan_a robot_sim.launch.py cruise_speed:=1.0
```

Hasil foto balok tersimpan di folder `~/captured_blocks`.

## Struktur Folder

```
robot-lintasan-a/
├── README.md
├── docs/images/                  # screenshot untuk dokumentasi
└── robot_ws/src/robot_lintasan_a/
    ├── launch/robot_sim.launch.py   # menjalankan seluruh simulasi
    ├── urdf/robot_box.urdf.xacro    # model robot + kamera
    ├── worlds/lintasan_a.world      # lapangan Gazebo
    ├── rviz/lintasan_a.rviz         # konfigurasi tampilan RViz
    ├── robot_lintasan_a/
    │   ├── mission_node.py          # node pengendali misi
    │   ├── mission_logic.py         # logika state machine dan rute
    │   ├── color_detector_node.py   # deteksi objek lewat kamera
    │   ├── image_capture_node.py    # simpan foto balok
    │   ├── rviz_visualizer.py       # visualisasi di RViz
    │   ├── viz_logic.py             # logika pendukung visualisasi
    │   ├── track_def.py             # definisi koordinat lapangan
    │   ├── track_publisher.py       # publish marker lintasan
    │   └── gen_world.py             # pembuat file world
    ├── test/                        # unit test
    ├── package.xml
    └── setup.py
```

## Pengujian

```bash
cd robot_ws
colcon test --packages-select robot_lintasan_a
colcon test-result --verbose
```

## Hasil

Robot berhasil berjalan sesuai track yang diinginkan: melewati seluruh gerbang bola, berhenti dan memotret balok biru serta balok hijau, lalu berhenti di garis finish di samping kotak start.

## Penulis

**ISI_NAMA** – ISI_NIM
ISI_PROGRAM_STUDI, Politeknik Negeri Batam
