# Robonika — Drone Surveillance and Targeting

## Overview

Robonika adalah simulasi drone VTOL berbasis ROS 2 Jazzy dan Gazebo Harmonic. Workspace menggabungkan environment Gray House hasil ekspor dari Unity, drone `standard_vtol`, sensor, navigasi, obstacle avoidance, controller PID, aktuator, dan RViz2 dalam satu launch.

## Objective

Mendeteksi dan mengunci tank dengan kamera infrared, menavigasi drone menuju target sambil menjaga jarak dari obstacle, hover di atas target, lalu menjatuhkan payload melalui hatch servo. Target minimum dan batas waktu demo mengikuti ketentuan pengajar.

## Deskripsi Singkat Proyek

Saat simulasi dimulai, drone muncul di pad kosong di sisi barat daya kota agar tidak beririsan dengan collision gedung. GPS–IMU fusion membentuk estimasi posisi lokal ENU. Navigator membawa drone ke waypoint tank; filter LiDAR memeriksa dan membatasi perintah tersebut. Flight controller mengendalikan empat motor pengangkat dan motor pendorong kelima. Kamera thermal mendeteksi tank dari atas. Jika target terkunci dan drone berhenti hover di waypoint, node dropper membuka hatch servo dan melepas satu payload.

## Environment

World default `gray_house.sdf` menggunakan aset Gazebo yang diekspor dari Unity:

- `desert_ground`: terrain heightmap dan material pasir.
- `gray_house`: mesh kota bertekstur beserta collision box perkiraan.
- `desert_sky`: sky dome.
- `leopard2`: tank target di sekitar koordinat world `(115.74, 45.89)` meter.
- `standard_vtol`: drone yang spawn di pad kosong sekitar `(-50, -50)` meter.

Scene Unity sumber berada di `unity/Robonika Environmnet/Assets/Scenes/GrayHouse.unity`. Gazebo membaca hasil ekspor di `src/robonika_gazebo/models`; perubahan di Unity tidak otomatis masuk ke Gazebo. Sebagian detail visual kota memakai collision box sederhana, sehingga tidak semua detail kecil memiliki collision. `surveillance.sdf` dan `control_test.sdf` disediakan untuk pengujian alternatif.

## Struktur Workspace dan Perannya

| Path | Peran |
|---|---|
| `src/robonika_description` | SDF drone dan sensor, mesh, Xacro/URDF, TF2, serta konfigurasi RViz2. |
| `src/robonika_gazebo/worlds` | Gray House default, world surveillance, control test, dan world kosong. |
| `src/robonika_gazebo/models` | Aset hasil ekspor Unity: Gray House, terrain, sky, Leopard2, serta model payload terpisah. |
| `src/robonika_gazebo/config` | Konfigurasi bridge ROS–Gazebo dan lima plugin motor individual. |
| `src/robonika_gazebo/launch` | Menjalankan Gazebo, memasukkan model drone, dan mengaktifkan bridge. |
| `src/robonika_bringup/launch/sim.launch.py` | Entry point yang menyalakan simulasi, node ROS, dan RViz2. |
| `src/robonika_bringup/scripts` | Fusion GPS–IMU, navigasi GPS, obstacle avoidance dan lokalisasi LiDAR, deteksi IR, dropper payload, serta guard kendali tank. |
| `src/robonika_control` | Controller PID bertingkat, allocator lima motor, parameter, dan dokumentasi kontrol. |
| `unity/Robonika Environmnet` | Project Unity sumber environment dan aset. Bukan bagian dari proses runtime Gazebo. |
| `docs/images` | Gambar referensi visualisasi dan output thermal. |

## Arsitektur dan Mekanisme

### 1. Environment

Gazebo memuat terrain, kota Gray House, sky dome, dan tank Leopard2. Saat ini world hanya memuat satu tank target. Drone muncul di pad terbuka `(-50, -50, 0.35)`; kamera awal Gazebo diarahkan ke area spawn. Koordinat home GPS otomatis diambil dari lokasi drone ketika simulasi mulai.

### 2. Sensor

- **LiDAR 3D atas dan bawah** menerbitkan `/scan/points` dan `/down_scan/points`. Data dipakai untuk obstacle avoidance, clearance vertikal, dan pemetaan/lokalisasi.
- **Kamera thermal/infrared menghadap bawah** menerbitkan `/ir_camera/image`. `ir_target_detector` menerbitkan deteksi, lock, offset centroid, dan gambar debug di `/ir/target_detected`, `/ir/target_locked`, `/ir/target_offset`, dan `/ir/debug_image`.
- **IMU** menerbitkan orientasi, kecepatan sudut, dan percepatan di `/imu`.
- **GPS** menerbitkan fix WGS84 di `/gps/fix`.
- **GPS–IMU fusion** mengubah fix menjadi koordinat ENU lokal dan menerbitkan `/gps_imu/odom`, pose, path, dan titik home.

Radar belum tersedia sebagai sensor/node aktif di workspace saat ini. Obstacle avoidance yang terintegrasi menggunakan LiDAR.

### 3. Controller

`gps_waypoint_nav` menerbangkan drone naik ke ketinggian aman, lalu mengarahkan waypoint GPS ke tank. Node menerbitkan `/gps/cmd_vel`. `lidar_obstacle_avoidance` menjadi filter keselamatan tunggal dan menerbitkan `/cmd_vel`; saat jalur aman, ia meneruskan komando GPS, sedangkan saat ada obstacle ia memperlambat, berhenti, mengubah arah, atau mengatur clearance vertikal.

Flight controller PID bertingkat membaca IMU dan estimasi posisi, orientasi, serta kecepatan. Ia mengatur laju motor untuk mengikuti `/cmd_vel`, menjaga hover, mengendalikan yaw, dan mendarat. TF2 dipakai node LiDAR untuk mengaitkan pose terhadap frame peta.

### 4. Aktuator

- **Motor 0–3** adalah empat rotor pengangkat dan pengendali sikap.
- **Motor 4** adalah pusher untuk menambah thrust maju; motor ini idle saat hover atau pengereman.
- **Servo 3** mengendalikan `ammo_hatch_joint` melalui `/servo_3`. `ammo_dropper` menunggu deteksi dan lock IR, perintah navigasi berhenti, dan odometry menunjukkan hover stabil selama 2 detik. Hatch terbuka 0.8 detik, lalu node menerbitkan `/mission/release_payload`; plugin Gazebo `DetachableJoint` melepas model payload dari drone dan hatch ditutup.

Payload saat ini adalah objek simulasi tunggal. Belum ada model damage, status target hancur, penghitung target, atau timer misi otomatis; keberhasilan drop tidak otomatis berarti tank dihancurkan.

## Cara Menjalankan

### Persiapan dan build

Gunakan Ubuntu 24.04 dengan ROS 2 Jazzy, Gazebo Harmonic, `ros_gz`, RViz2, Xacro, dan dependensi package. Dari root workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### Menjalankan semua komponen

```bash
ros2 launch robonika_bringup sim.launch.py
```

Launch default memulai world Gray House, model dan lima motor drone, bridge sensor/aktuator, node controller, GPS–IMU, navigasi GPS, LiDAR, kamera IR, dropper, dan RViz2.

Pilihan launch:

```bash
# Tanpa GUI Gazebo dan RViz2
ros2 launch robonika_bringup sim.launch.py headless:=true use_rviz:=false

# World sederhana untuk uji kontrol manual
ros2 launch robonika_bringup sim.launch.py \
  world:="$(ros2 pkg prefix --share robonika_gazebo)/worlds/control_test.sdf" \
  enable_avoidance:=false enable_gps_nav:=false enable_localization:=false

# Uji kontrol manual di Gray House
ros2 launch robonika_bringup sim.launch.py \
  enable_avoidance:=false enable_gps_nav:=false enable_localization:=false
```

Untuk kontrol manual, jalankan dari terminal kedua setelah source setup:

```bash
ros2 service call /controller/takeoff std_srvs/srv/Trigger '{}'
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.5}, angular: {z: 0.2}}'
```

Hentikan publisher dengan Ctrl+C agar drone mengerem dan hover. Mendaratkan drone:

```bash
ros2 service call /controller/land std_srvs/srv/Trigger '{}'
```

Jangan menjalankan publisher `/cmd_vel` manual bersamaan dengan navigasi otomatis.

## Demo dan Tes Sistem

Jalankan demo otomatis dengan launch default. Buka terminal kedua dan source workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

### 1. Cek environment dan posisi awal

Di Gazebo harus terlihat terrain, kota bertekstur, tank, dan drone di pad kosong sisi barat daya kota. RViz2 menampilkan model drone dan TF. Aset Gray House harus tampak sebagai mesh Unity, bukan hanya geometri primitif.

```bash
ros2 node list
```

Node utama: `flight_controller`, `gps_imu_fusion`, `gps_waypoint_nav`, `lidar_obstacle_avoidance`, `lidar_localization`, `ir_target_detector`, dan `ammo_dropper`.

### 2. Cek sensor dan bridge

```bash
ros2 topic echo /scan/points --once
ros2 topic echo /down_scan/points --once
ros2 topic echo /imu --once
ros2 topic echo /gps/fix --once
ros2 topic echo /gps_imu/odom --once
ros2 topic echo /ir_camera/image --once
```

Setiap topic harus menerima pesan. Gambar debug IR dapat ditampilkan dengan `rqt_image_view` pada `/ir/debug_image` atau melalui panel yang sesuai di RViz2.

### 3. Cek takeoff, navigasi, dan obstacle avoidance

```bash
ros2 topic echo /controller/status
ros2 topic echo /gps/cmd_vel
ros2 topic echo /cmd_vel
ros2 topic echo /controller/diagnostics
```

Status berubah ke `AUTONOMOUS`. Drone naik ke ketinggian waypoint, kemudian bergerak menuju posisi GPS tank. Filter LiDAR berada di antara `/gps/cmd_vel` dan `/cmd_vel`; saat ada obstacle, kedua command dapat berbeda karena perintah GPS disesuaikan demi clearance. Lihat lintasan ENU serta map LiDAR:

```bash
ros2 topic echo /gps_imu/path --once
ros2 topic echo /map --once
```

Pantau empat rotor pengangkat dan pusher:

```bash
ros2 topic echo /motor_0
ros2 topic echo /motor_1
ros2 topic echo /motor_2
ros2 topic echo /motor_3
ros2 topic echo /motor_4
```

Keempat rotor utama berputar saat terbang. Motor 4 aktif saat komando gerak maju; nilainya kembali nol saat hover atau pengereman. Hentikan setiap stream dengan Ctrl+C.

### 4. Cek target IR dan pelepasan payload

Ketika drone tiba di atas tank, kamera bawah harus mendeteksi target dan mengunci centroid di tengah citra:

```bash
ros2 topic echo /ir/target_detected
ros2 topic echo /ir/target_locked
ros2 topic echo /ir/target_offset
ros2 topic echo /mission/drop_status
ros2 topic echo /mission/ammunition_dropped
```

Setelah lock IR dan hover stabil bertahan selama dwell, status berubah melalui `HATCH_OPENING` ke `DROPPED`; `/mission/ammunition_dropped` menjadi `true` dan satu payload jatuh. `/servo_3` adalah kanal kendali servo hatch dan terhubung ke joint Gazebo.

### 5. Cek TF2 dan kendali tank

```bash
ros2 run tf2_ros tf2_echo map base_link
ros2 topic echo /tank/odom
```

World Gray House menyediakan panel **Tank Control** di GUI Gazebo. Pilih **Arm keyboard**, fokuskan jendela Gazebo, lalu gunakan `W`/`S` untuk maju/mundur, `A`/`D` untuk berbelok, dan `Space` untuk rem. Tank dikendalikan terpisah dari drone.

Detail topic, parameter, dan controller tersedia di [`src/robonika_control/README.md`](src/robonika_control/README.md).

## Lisensi dan Kredit Aset

- Gray House: [The Gray House — Konstantin](https://sketchfab.com/3d-models/the-house-in-which-the-gray-house-ff5836706fd74b30adff32d355c99b82); halaman aset menyebut CC BY 4.0 dan kredit tekstur Denis Loginovskiy.
- Sandy Gravel, Asphalt 04, dan Kloofendal 43d Clear: [Poly Haven](https://polyhaven.com/license), CC0.
- Model dan tekstur Leopard2 mengikuti ketentuan aset Unity yang disertakan; lihat `unity/Robonika Environmnet/Assets/Kucher/Tank Leopard2/Documentation.pdf`.
