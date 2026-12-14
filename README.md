# TALON — Target-Aligned Loiter & Ordnance Navigation

**Final Project Robotika · Kelompok 1**

## Video demo

https://github.com/user-attachments/assets/becca8a8-832a-45fb-b2c9-97745afa2f6a

**Durasi 03:00** · Aktifkan suara di pemutar untuk mendengar penjelasan tiap anggota.

[Unduh MP4 (14,9 MB)](https://github.com/luminolous/TALON/raw/refs/heads/main/docs/video/talon-demo-3-menit.mp4) · [Lihat presentasi](docs/presentasi/robotika-fp-kelompok-1.pdf) · [Unduh PDF](https://github.com/luminolous/TALON/raw/refs/heads/main/docs/presentasi/robotika-fp-kelompok-1.pdf) (10 halaman, 28 MB)

<details>
<summary>Urutan demo dan waktu mulai</summary>

| Waktu | Bagian                            |
| ----- | --------------------------------- |
| 00:00 | Pembukaan dan lingkungan simulasi |
| 00:39 | Sensor dan visualisasi di RViz2   |
| 01:14 | GPS dan IMU                       |
| 01:54 | Controller Cascaded PID           |
| 02:24 | Aktuator                          |
| 02:56 | Penutup                           |

</details>

![Drone VTOL di antara gedung dalam simulasi Gazebo dan visualisasi titik sensor di RViz2](docs/images/gazebo-rviz2.jpeg)

*Gazebo menampilkan lingkungan Gray House di sebelah kiri. RViz2 menampilkan data sensor di sebelah kanan.* [Buka gambar ukuran penuh](docs/images/gazebo-rviz2.jpeg)

## Overview

TALON adalah proyek simulasi VTOL dengan ROS 2 Jazzy dan Gazebo Harmonic. Satu launch menyatukan environment Gray House yang berasal dari project Unity, drone dengan lima motor, sensor, navigasi, penghindaran obstacle, hatch servo, pelepasan payload, serta RViz2. Seluruh target dan pelepasan payload berjalan di simulasi Gazebo.

## Objective

Menemukan hingga 4 target tank Leopard2 secara otonom memakai pola pencarian *lawnmower* di ketinggian pengintai (`24 m`), menghindari gedung dengan 3D LiDAR, turun ke ketinggian drop (`14 m`) sambil mengunci target menggunakan kamera infrared (*virtual gimbal* + multi-target clustering), membuka hatch untuk menjatuhkan amunisi (magazine 4 butir), mengingat target yang sudah diserang agar tidak mengulang, lalu pulang otomatis (*Return to Launch* + *auto-land*). Gazebo melaporkan kontak payload sebagai `HIT` atau `MISS`.

## Deskripsi Singkat Proyek

Saat launch, VTOL muncul di pad terbuka, naik, terbang lurus menuju gedung Gray House, menghindari gedung dengan LiDAR, lalu melanjutkan ke waypoint tepat di atas tank. Kamera thermal membantu memusatkan target. GPS dan IMU memberi posisi ENU, orientasi, dan kecepatan untuk kontrol PID. Setelah IR lock dan hover stabil, node dropper membuka hatch servo, melepas payload, lalu menunggu kontak untuk konfirmasi hasil.

## Environment

World utama adalah `src/talon_gazebo/worlds/gray_house.sdf`, dengan aset Gazebo hasil ekspor dari Unity:

- Terrain pasir dari heightmap dan material di `models/desert_ground`.
- Kota Gray House bertekstur dari mesh di `models/gray_house`.
- Sky dome di `models/desert_sky`.
- **4 Tank Leopard2** (`leopard2`, `leopard2_2`, `leopard2_3`, `leopard2_4`) tersebar di area `(60..116, 15..80)` dengan patroli bolak-balik otomatis (`tank_patrol.py`, dapat dimatikan dengan `enable_tank_patrol:=false`).
- **VTOL TALON** muncul di `(-50, -50, 0.35)` meter pada pad asal yang terbuka.
- **Pola pencarian AOI (*Lawnmower*)**: default `search_mode:=true` membuat 8 waypoint menyapu area `(55..122, 10..85)` di ketinggian `24 m` AGL (`124 m` WGS84). Visualisasi kotak AOI, rute scan, dan penanda target yang sudah diserang tampil di RViz2 lewat `/mission/markers`.

Launch membuat salinan sementara world, sehingga posisi tank bisa ditimpa dengan argumen `target_x` dan `target_y` tanpa mengedit world asli. Posisi spawn dapat diatur dengan `spawn_x`, `spawn_y`, dan `spawn_z`. Pastikan koordinat pilihan tetap di atas tanah dan di luar collision kota. Posisi awal sudah dipilih di luar area bangunan; spawn yang diubah perlu diperiksa di Gazebo sebelum demo otonom.

Unity project sumber ada di `unity/Robonika Environmnet`. Gazebo menggunakan salinan hasil ekspor yang tersimpan dalam package `talon_gazebo`; perubahan di Unity tidak otomatis tersinkron ke Gazebo. Detail collision beberapa objek kota memakai volume sederhana sehingga tidak selalu mengikuti mesh visual dengan presisi.

## Struktur Workspace dan Perannya

| Path                                          | Peran                                                                                              |
| --------------------------------------------- | -------------------------------------------------------------------------------------------------- |
| `src/talon_description`                  | Model VTOL SDF, URDF/Xacro, mesh, TF2, dan konfigurasi RViz.                                       |
| `src/talon_gazebo/worlds`                | World Gray House, arena kontrol, surveillance, dan empty.                                          |
| `src/talon_gazebo/models`                | Terrain, kota, sky, Leopard2, dan payload.                                                         |
| `src/talon_gazebo/config`                | Bridge ROS–Gazebo dan konfigurasi lima motor individual.                                          |
| `src/talon_gazebo/launch`                | Menjalankan Gazebo, spawn VTOL, dan bridge Gazebo.                                                 |
| `src/talon_bringup/launch/sim.launch.py` | Entry point untuk simulasi terintegrasi dan opsi komponen.                                         |
| `src/talon_bringup/scripts`              | Fusion GPS–IMU, waypoint navigator, LiDAR avoidance/localization, IR detector, dan dropper.       |
| `src/talon_control`                      | Flight controller PID, feedback, allocator motor, parameter, tools, serta hasil pengujian kontrol. |
| `unity/Robonika Environmnet`                | Project Unity sumber environment; tidak dibutuhkan untuk menjalankan Gazebo.                       |
| `docs/images`                               | [Tampilan Gazebo dan RViz2](docs/images/gazebo-rviz2.jpeg) serta gambar dokumentasi sensor.         |
| `docs/presentasi`                           | [Slide final project Kelompok 1](docs/presentasi/robotika-fp-kelompok-1.pdf) dalam format PDF.      |
| `docs/video`                                | [Demo TALON](docs/video/talon-demo-3-menit.mp4) berdurasi tiga menit dengan teks bahasa Indonesia.  |

## Arsitektur dan Mekanisme

### 1. Environment

Gazebo memuat terrain, Gray House, Leopard2, serta model VTOL dan payload. Rute demo mengarahkan drone menyeberangi gedung pada lintasan awal, lalu menuju tank. LiDAR mengubah kecepatan/arah saat mendeteksi collision gedung. Waypoint akhir dihitung dari koordinat tank world ditambah `target_offset_x/y`; default `(0, 0)` menaruhnya tepat di atas tank agar demo cepat dan lock IR tidak menunggu pencarian panjang. GPS waypoint memakai koordinat WGS84 dari origin world.

### 2. Sensor

- **LiDAR atas dan bawah** menerbitkan `/scan/points` dan `/down_scan/points`. LiDAR atas dipakai untuk penghindaran obstacle; LiDAR bawah menyediakan clearance/dukungan lokalisasi.
- **Infrared / thermal camera** menghadap bawah pada `/ir_camera/image`. `ir_target_detector` menerbitkan `/ir/target_detected`, `/ir/target_count`, `/ir/target_locked`, `/ir/target_offset`, dan `/ir/debug_image`.
- **IMU** menerbitkan sikap, laju sudut, dan percepatan pada `/imu`.
- **GPS** menerbitkan WGS84 fix pada `/gps/fix`.
- **GPS–IMU fusion** mengubah fix ke ENU lokal dan menerbitkan `/gps_imu/odom`, `/gps_imu/path`, serta `/gps_imu/home`.
- **Radar** belum terpasang sebagai sensor aktif. Obstacle avoidance saat ini memakai LiDAR.

### 3. Controller

`gps_waypoint_nav` menerbangkan drone menuju titik pendekatan, memberi status misi, menghitung jarak ke waypoint, lalu memakai offset centroid IR untuk koreksi akhir dan lock. `lidar_obstacle_avoidance` menyaring perintah navigasi sebelum masuk ke `/cmd_vel`; apabila ada obstacle, filter memperlambat atau mengubah perintah dan mengatur clearance.

Flight controller PID bertingkat menggunakan data IMU serta odometry. PID kecepatan menentukan percepatan yang diminta, kendali sikap mengubahnya menjadi target roll/pitch, lalu pengendali laju memakai giroskop untuk koreksi motor. Estimasi posisi dapat memakai `/gps_imu/odom` dengan `use_fused_odom:=true`. Paket controller juga berisi penanganan data sensor/perintah usang, pendaratan, fault, diagnostics, dan tools pengujian; detail serta grafik ada di `src/talon_control/docs/hasil-v02.md`.

Secara default lokalisasi/pemetaan SLAM LiDAR nonaktif untuk mengurangi beban komputer saat demo. Sensor LiDAR dan obstacle avoidance tetap aktif. Aktifkan pemetaan dengan `enable_localization:=true` bila dibutuhkan; pemetaan menambah beban CPU.

### 4. Aktuator

- **Motor 0–3** adalah rotor pengangkat dan pengendali roll/pitch/yaw.
- **Motor 4** adalah pusher untuk dorongan maju dan idle saat hover.
- **Servo 3** mengendalikan `ammo_hatch_joint` lewat `/servo_3`.
- **Payload** belum menjadi entity Gazebo selama VTOL terbang, sehingga tidak menggantung atau bertabrakan dengan badan drone. Node `ammo_dropper` membuat entity amunisi saat IR target terkunci, controller hover, odometry stabil, dan perintah gerak berhenti. Sensor kontak Gazebo menerbitkan `/ammo/contact`; hasil misi ada pada `/mission/impact_status` (`WAITING_FOR_IMPACT`, `HIT`, atau `MISS`). Status pelepasan ada di `/mission/drop_status` dan `/mission/ammunition_dropped`.

Allocator membaca parameter fisik model dan menghasilkan perintah untuk lima motor. Keempat rotor utama mengangkat VTOL; motor kelima memberi thrust maju saat diperlukan.

## Cara Menjalankan

### Persiapan dan build

Lingkungan yang digunakan: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, `ros_gz`, RViz2, dan Xacro.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### Jalankan sistem terintegrasi

```bash
ros2 launch talon_bringup sim.launch.py
```

Default mengaktifkan Gazebo GUI, RViz2, lima motor, GPS–IMU, GPS waypoint, LiDAR avoidance, kamera IR, controller, dan dropper. Lokalisasi SLAM nonaktif untuk menjaga simulasi lebih responsif.

Argumen penting:

```bash
# Misi penuh otonom: Lawnmower search 4 tank patroli -> descend & drop -> RTL & auto-land
ros2 launch talon_bringup sim.launch.py

# Ubah spawn drone (meter dalam world)
ros2 launch talon_bringup sim.launch.py spawn_x:=-50 spawn_y:=-50 spawn_z:=0.35

# Matikan patroli tank (tank diam) atau matikan RTL
ros2 launch talon_bringup sim.launch.py enable_tank_patrol:=false enable_rtl:=false

# Mode smoke test cepat 1 target langsung (tanpa lawnmower)
ros2 launch talon_bringup sim.launch.py search_mode:=false \
  spawn_x:=-50 spawn_y:=-50 target_x:=-35 target_y:=-35 \
  demo_obstacle_waypoint:=false enable_tank_patrol:=false

# Aktifkan pemetaan LiDAR (lebih berat)
ros2 launch talon_bringup sim.launch.py enable_localization:=true

# Tanpa GUI untuk menghemat resource
ros2 launch talon_bringup sim.launch.py headless:=true use_rviz:=false
```

Waypoint akhir berada tepat pada koordinat tank (offset `0, 0`). Karena posisi drone dan tank dikembalikan ke lokasi asal aset, jarak lintasan sekitar 190 m; batas demo 40 detik tidak realistis untuk rute ini. Default `cruise_speed` adalah 1.0 m/s untuk menjaga kestabilan controller; waktu jelajah minimum sekitar 190 detik simulasi, dan avoidance/hover/drop menambah durasi. Waktu dinding dapat lebih lama jika real-time factor di bawah 1. `obstacle_waypoint_x/y` mengatur titik setelah gedung; `demo_obstacle_waypoint:=false` melewati titik antara. `spawn_z` adalah koordinat world, bukan ketinggian takeoff. `takeoff_altitude` mengatur climb relatif ke GPS home; `waypoint_altitude` adalah altitude WGS84 absolut (default world sekitar 100 m, sehingga `104` berarti sekitar 3.65 m di atas home demo). Untuk memindahkan tank, ubah `target_x/y`; navigator menghitung ulang target waypoint dari lokasi tank.

Untuk smoke test end-to-end yang singkat (tanpa rute obstacle), gunakan posisi tank sementara yang dekat dengan pad:

```bash
ros2 launch talon_bringup sim.launch.py spawn_x:=-50 spawn_y:=-50 \
  target_x:=-35 target_y:=-35 demo_obstacle_waypoint:=false \
  target_offset_x:=0 target_offset_y:=0 cruise_speed:=1.0 \
  takeoff_altitude:=4 waypoint_altitude:=104
```

Skenario ini telah diverifikasi dari takeoff sampai `HIT`; tank kembali ke posisi world asal pada launch berikutnya tanpa argumen posisi.

### Lihat model VTOL saja di RViz

Untuk melihat model robot dan TF tanpa Gazebo, jalankan:

```bash
ros2 launch talon_description display.launch.py use_gui:=false
```

RViz memakai URDF/Xacro dari `talon_description` dan menampilkan RobotModel, TF, serta grid. Opsi `use_gui:=true` membuka joint-state slider, bukan simulasi penerbangan. Tutup dengan Ctrl+C.

## Demo dan Tes Sistem

Jalankan launch default. Buka terminal kedua untuk memantau topik dan status:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic echo /controller/status
ros2 topic echo /gps/cmd_vel
ros2 topic echo /ir/target_count
ros2 topic echo /ir/target_locked
ros2 topic echo /mission/drop_status
ros2 topic echo /mission/impact_status
```

Terminal launch menampilkan transisi `SEARCHING`, `APPROACHING`, `HOVERING / WAITING FOR DROP`, lock IR, pelepasan, lalu konfirmasi `HIT`/`MISS`. Log navigator juga memberi jarak ke waypoint terdekat dan jumlah target IR aktif.

1. **Environment dan spawn:** Gazebo menampilkan terrain, kota bertekstur, tank, dan drone di area terbuka. View awal diarahkan ke posisi spawn. Jika kamera perlu dikunci ke drone, pilih `standard_vtol` di Entity Tree, klik kanan, lalu pilih **Follow**. RViz juga mengunci view ke frame `base_link`, jadi model tetap terpusat saat terbang.
2. **Sensor dan integrasi:** pastikan tiap stream menerima data:

   ```bash
   ros2 topic echo /scan/points --once
   ros2 topic echo /down_scan/points --once
   ros2 topic echo /imu --once
   ros2 topic echo /gps/fix --once
   ros2 topic echo /gps_imu/odom --once
   ros2 topic echo /ir_camera/image --once
   ```

   Untuk thermal false-color gunakan `rqt_image_view` pada `/ir/debug_image`.
3. **Terbang dan obstacle avoidance:** drone harus lepas landas, terbang lurus ke gedung, lalu belok/climb saat LiDAR mendeteksi obstacle sebelum lanjut ke tank. Bandingkan `/gps/cmd_vel` sebagai arahan navigator dengan `/cmd_vel` setelah filter LiDAR. Periksa `/controller/diagnostics` serta `/motor_0`…`/motor_4`; rotor 0–3 aktif untuk lift dan motor 4 untuk dorongan maju.
4. **Uji deteksi IR dari waypoint dekat target:** waypoint target default tepat di atas tank supaya run demo singkat. IR tetap harus berubah dari `SEARCHING` ke `DETECTED` lalu `LOCKED`; lihat `/ir/target_offset` atau `/ir/debug_image` untuk koreksi akhir.
5. **Uji hover, hatch, dan hasil drop:** setelah lock stabil, status drop bertransisi ke `HATCH_OPENING`, `SPAWNING_PAYLOAD`, lalu `DROPPED`. Payload muncul di bawah VTOL dan jatuh. `/mission/impact_status` berakhir `HIT` jika collision mengenai Leopard2; jika menyentuh tanah/objek lain atau tak ada kontak dalam batas waktu, status `MISS`.
6. **Uji visual navigasi di RViz:** tampilkan `/gps_imu/path`, TF, dan RobotModel. Lokalisasi LiDAR dapat diaktifkan terpisah untuk melihat `/map`, tetapi tidak diperlukan oleh GPS waypoint dan akan memakai resource tambahan.

Topik berguna lainnya: `/mission/markers` (AOI, rute scan, & target diserang di RViz2), `/mission/ammo_remaining`, `/mission/hit_count`, `/gps_imu/path`, `/map` (jika SLAM aktif), `/controller/setpoint`, `/controller/error`, `/controller/diagnostics`, `/mission/ammunition_dropped`, dan `/servo_3`.

### Mode kontrol manual

Gunakan satu publisher kendali saja. Untuk pengujian manual, nonaktifkan navigator dan filter LiDAR supaya tidak berebut `/cmd_vel`:

```bash
ros2 launch talon_bringup sim.launch.py \
  enable_avoidance:=false enable_gps_nav:=false enable_localization:=false
```

Pada terminal kedua, panggil takeoff lalu beri command singkat:

```bash
ros2 service call /controller/takeoff std_srvs/srv/Trigger '{}'
ros2 topic pub -r 10 --times 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.5}}'
ros2 service call /controller/land std_srvs/srv/Trigger '{}'
```

Hentikan sesi dengan Ctrl+C. Untuk pembandingan atau regresi controller, tools dan data versi 0.2 ada di `src/talon_control/tools` dan `src/talon_control/docs/hasil-v02.md`; jalankan hanya pada world kontrol datar dan sesi simulasi baru.

### Kendalikan tank Leopard2

Payload baru muncul sebagai entity saat drop; hatch rata dengan badan saat tertutup dan tampak bergerak saat servo membukanya. Launch memuat panel **Tank Control** di Gazebo. Klik **Arm keyboard**, arahkan fokus ke viewport 3D Gazebo, lalu tahan tombol:

- `W` / `S`: maju / mundur.
- `A` / `D`: belok kiri / kanan.
- `Space`: rem.
- Klik **Disarm keyboard** untuk melepas kontrol. Panel otomatis disarm saat fokus aplikasi berpindah.

Jika panel tidak terlihat, buka menu plugin Gazebo dan aktifkan **Tank Keyboard**. Alternatif lewat ROS memakai command watchdog:

```bash
ros2 topic pub -r 10 --times 20 /tank/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.8}, angular: {z: 0.2}}'
ros2 topic echo /tank/odom --once
```

Command berhenti setelah publisher berhenti; rem keyboard menghentikan tank dan menunggu odometry memastikan kecepatannya nol sebelum melepas rem.

### Uji perubahan cruising speed dan target altitude

Parameter navigator bisa diubah saat simulasi berjalan. Contoh turunkan cruising speed dan naikkan altitude waypoint:

```bash
ros2 param set /gps_waypoint_nav cruise_speed 1.0
ros2 param set /lidar_obstacle_avoidance cruise_speed 1.0
ros2 param set /gps_waypoint_nav waypoint_altitude 105.0
ros2 param get /gps_waypoint_nav cruise_speed
ros2 param get /lidar_obstacle_avoidance cruise_speed
ros2 param get /gps_waypoint_nav waypoint_altitude
```

`waypoint_altitude` langsung memperbarui waypoint aktif. Periksa pengaruhnya melalui perintah navigator, setpoint controller, dan odometry:

```bash
ros2 topic echo /gps/cmd_vel --once
ros2 topic echo /cmd_vel --once
ros2 topic echo /controller/setpoint --once
ros2 topic echo /gps_imu/odom --once
ros2 topic echo /controller/status --once
```

Set `cruise_speed` pada kedua node ke nilai yang sama (maksimum controller 2.2 m/s). Speed terlihat pada komponen `linear.x` di `/gps/cmd_vel` dan `/cmd_vel`; saat obstacle dekat, filter LiDAR memang mengurangi command. Altitude saat ini terlihat pada `/gps_imu/odom.pose.pose.position.z` dalam meter relatif terhadap home. `/controller/setpoint` menunjukkan koreksi kecepatan vertikal yang dipakai untuk mencapai altitude baru.
