# Simulasi Arsitektur Robot Menggunakan Gazebo, RViz dan ROS 2

Project 1 – **RET502 Arsitektur Sistem Robot Cerdas**
Program Studi Teknologi Rekayasa Robotika, Politeknik Negeri Batam, 2026

| Nama | NIM |
|---|---|
| Aldi Faber Sulaeman Pakpahan | 4222401002 |
| Nur Hafidzatun Nabila | 4222401012 |
| Rahel Evanggelisa Mahanaim S | 4222401022 |

Simulasi robot beroda (differential drive) berkamera depan yang berjalan otomatis melewati sepuluh gerbang bola merah-hijau, berhenti untuk memotret balok biru dan balok hijau, lalu kembali dan berhenti di dekat kotak start/finish. Dibuat dengan **ROS 2 Jazzy** dan **Gazebo Harmony**, dengan visualisasi di **RViz**.

## Demo

🎥 **Video simulasi (screen record Gazebo dan RViz):** https://drive.google.com/file/d/1Iut_WbrL4vDnKm4Cf8pMCo7DPY9Gcfsn/view?usp=drive_link

**1. Lapangan di Gazebo saat robot di posisi start**

![Gazebo](docs/images/ss_gazebo.png)

**2. Tampilan RViz saat robot di posisi finish**

![RViz](docs/images/ss_rviz.png)

**3. Robot mendeteksi bola sebagai objek**

![Deteksi bola](docs/images/ss_deteksi_bola.png)

**4. Robot mendeteksi balok biru dan melakukan capture**

![Capture balok biru](docs/images/ss_capture_biru.png)

**5. Robot mendeteksi balok hijau dan melakukan capture**

![Capture balok hijau](docs/images/ss_capture_hijau.png)

## Deskripsi Tugas

1. Membuat simulasi arsitektur robot menggunakan Gazebo dan ROS.
2. Robot melintas dari titik start sampai docking ke finish dengan melewati obstacle.
3. Memvisualisasikan setiap pergerakan robot dengan RViz.
4. Mendemokan hasil project.
5. Mendokumentasikan hasil project dan membuat laporan.

## Lapangan

Arena berukuran **30 × 30 meter** dengan lantai datar:

| Objek | Warna | Keterangan |
|---|---|---|
| Kotak start/finish | Merah | Kotak tinggi di pojok kanan bawah |
| Bola gerbang | Merah dan hijau | 10 pasang (20 bola), satu merah dan satu hijau berdampingan per gerbang |
| Balok target 1 | Biru | Titik berhenti dan foto pertama |
| Balok target 2 | Hijau | Titik berhenti dan foto kedua |

Gerbang tersebar di **4 gerbang sisi atas, 3 sisi kiri, dan 3 sisi kanan**, dengan jarak antar bola dalam satu gerbang 2 meter. Koordinat semua objek didefinisikan di satu file (`track_def.py`), sehingga Gazebo, RViz, dan rute robot selalu sama.

## Robot

Robot berbentuk kotak (0,5 × 0,35 × 0,2 m) dengan dua roda penggerak (differential drive), satu roda caster, dan satu **kamera depan** (640 × 480, 30 fps). Kamera ini satu-satunya "mata" robot untuk mengenali benda di sekitarnya. Model dibuat dengan URDF/xacro.

## Penjelasan Simulasi

Simulasi ini adalah misi robot beroda kecil yang jalan sendiri di arena datar di Gazebo, dan semua yang terjadi dipantau lewat RViz. Seluruh sistem dijalankan lewat satu perintah launch yang membuka Gazebo, RViz, dan semua node. Robot langsung berjalan otomatis sekitar 2 detik setelah simulasi dimulai, tanpa kendali manual.

Di balik layar ada lima node ROS yang bekerja bersamaan:

| Node | Fungsi |
|---|---|
| `ros_gz_bridge` | Penerjemah antara Gazebo dan ROS: gambar kamera dan data odometri dari Gazebo bisa dibaca node lain, dan perintah gerak dari ROS sampai ke robot. |
| `color_detector` | Menerima gambar kamera, mencari warna tertentu dengan OpenCV, lalu menandai mana bola, balok, dan kotak start. Hasilnya tampil di panel "Kamera + deteksi" di RViz. |
| `mission_node` | Otak robot. Membaca posisi robot dan hasil deteksi, memutuskan robot harus jalan, berhenti, atau minta foto, lalu mengirim kecepatan ke `/cmd_vel`. |
| `image_capture_node` | Menyimpan foto balok ke folder `~/captured_blocks` saat diminta `mission_node`, lalu memberi konfirmasi bahwa foto sudah tersimpan. |
| `rviz_visualizer` | Menggambar arena, bola, balok, dan jejak robot di tampilan atas RViz. |

## Alur Jalan Robot

Robot mulai dari samping kotak merah di pojok kanan bawah arena. Begitu simulasi dijalankan, `mission_node` membawanya naik lewat sisi kanan dan melewati tiga gerbang di sana. Robot mengatur arah setirnya dengan metode **pure pursuit**, yaitu selalu mengejar satu titik di jalur yang letaknya sedikit di depannya, sehingga gerakannya mulus dan tetap di tengah celah gerbang. Kecepatan otomatis dikurangi di tikungan dan saat mendekati titik berhenti. Setelah itu robot berbelok ke kiri melewati empat gerbang di sisi atas, lalu turun lewat sisi kiri dan melewati tiga gerbang terakhir. Sepanjang jalan, `color_detector` terus mengirim hasil deteksi, dan jejak robot digambar sebagai garis biru muda yang makin panjang di RViz.

Setelah gerbang terakhir, robot sampai di dekat **balok biru** (sekitar detik ke-28 sampai ke-39 waktu simulasi). `mission_node` menghentikan robot, memutarnya menghadap balok, lalu memakai hasil deteksi kamera untuk merapikan posisinya sampai jaraknya sekitar 0,85 meter. Begitu posisinya pas, `mission_node` mengirim permintaan capture. `image_capture_node` menyimpan foto dan mengirim konfirmasi, dan di RViz panel "Capture balok" untuk sisi biru berubah menjadi **TERCAPTURE**. `mission_node` menunggu konfirmasi itu dulu sebelum menjalankan robot lagi, sehingga tidak ada foto yang terlewat.

Setelah itu robot menuju **balok hijau** yang letaknya agak ke kanan-bawah dari balok biru, dan prosesnya diulang persis sama (sekitar detik ke-48 sampai ke-55): berhenti, menghadap balok, merapikan jarak, minta foto, tunggu konfirmasi. Panel capture sisi hijau ikut berubah menjadi TERCAPTURE. Setelah kedua foto selesai, robot berjalan menyusuri bagian bawah arena kembali ke kotak merah. Di kamera, kotak merah makin lama makin besar sampai akhirnya robot berhenti di sampingnya (jarak ke titik finish kurang dari 8 cm).

Jika sebuah balok tidak terdeteksi atau waktunya habis, program mencatat peringatan dan tetap melanjutkan misi supaya robot tidak macet.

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

## Kebutuhan Sistem

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmony (lewat paket `ros_gz`)

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-rviz2 ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-cv-bridge \
  ros-jazzy-vision-msgs python3-opencv
```

## Cara Menjalankan

```bash
# 1. Clone repo
git clone https://github.com/Rahel000/Project-1.git
cd Project-1/robot_ws

# 2. Build
source /opt/ros/jazzy/setup.bash
colcon build

# 3. Jalankan simulasi
source install/setup.bash
ros2 launch robot_lintasan_a robot_sim.launch.py
```

Gazebo dan RViz terbuka bersamaan, dan robot mulai berjalan sendiri sekitar 2 detik kemudian. Hasil foto balok tersimpan di `~/captured_blocks`.

### Opsi launch

| Argumen | Default | Fungsi |
|---|---|---|
| `autostart` | `true` | Robot langsung jalan otomatis |
| `cruise_speed` | `2.0` | Kecepatan jelajah (m/s) |
| `finish_after_blue` | `true` | Lanjut ke garis finish setelah balok |
| `spawn_x`, `spawn_y`, `spawn_yaw` | `10.70`, `-11.00`, `1.5708` | Posisi awal robot |

Contoh, jalan lebih pelan:

```bash
ros2 launch robot_lintasan_a robot_sim.launch.py cruise_speed:=1.0
```

## Struktur Folder

```
Project-1/
├── README.md
├── docs/images/                  # screenshot dokumentasi
└── robot_ws/src/robot_lintasan_a/
    ├── launch/robot_sim.launch.py   # menjalankan seluruh simulasi
    ├── urdf/robot_box.urdf.xacro    # model robot + kamera
    ├── worlds/lintasan_a.world      # lapangan Gazebo
    ├── rviz/lintasan_a.rviz         # konfigurasi tampilan RViz
    ├── robot_lintasan_a/
    │   ├── mission_node.py          # node pengendali misi
    │   ├── mission_logic.py         # state machine dan rute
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

## Kesimpulan

Simulasi robot lintasan A berhasil menjalankan seluruh misi secara otomatis dari awal sampai akhir. Robot differential drive berkamera depan mulai dari samping kotak start merah, melewati sepuluh gerbang bola merah-hijau di arena 30 × 30 meter, memotret balok biru dan balok hijau, lalu kembali dan berhenti di dekat titik finish. Semua itu berjalan dengan satu perintah launch yang membuka Gazebo, RViz, dan semua node, tanpa kendali manual. Dari video, misi selesai dalam sekitar 66 detik waktu simulasi dan kedua foto balok tersimpan, ditandai TERCAPTURE di RViz.

Keberhasilan ini muncul dari pembagian tugas yang jelas antar lima node, dan dari penggunaan pure pursuit yang membuat robot tetap di tengah celah gerbang dengan gerakan yang mulus. Untuk balok, robot berhenti dulu, menghadap balok, dan merapikan jarak lewat hasil deteksi kamera sebelum meminta foto, lalu `mission_node` baru melanjutkan perjalanan setelah menerima konfirmasi bahwa foto tersimpan.

Untuk pengembangan berikutnya, sistem bisa dibuat lebih tangguh, misalnya agar tidak bergantung pada posisi bola dan balok yang sudah ditentukan, atau agar tetap berjalan baik saat pencahayaan atau warna objek berubah.
