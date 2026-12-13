# robonika

Workspace ROS 2 Jazzy & Gazebo Sim (Harmonic / `ros_gz`) untuk simulasi drone surveillance (`standard_vtol`).

## Struktur Package

- `src/robonika_description` — Model `standard_vtol` (SDF + mesh), URDF/Xacro untuk TF2/RViz2, dan konfigurasi RViz2
- [`src/robonika_control`](src/robonika_control/README.md) — Pengendali PID bertingkat untuk mode multicopter, panduan demo, dan hasil pengujian Gazebo.
- `src/robonika_gazebo` — World SDF Gazebo (`surveillance.sdf`), konfigurasi `ros_gz_bridge`, dan `gazebo.launch.py`
- `src/robonika_bringup` — Launch utama (`sim.launch.py`) beserta node Python `lidar_localization.py`, `lidar_obstacle_avoidance.py`, `gps_imu_fusion.py`, `gps_waypoint_nav.py`, dan `ir_target_detector.py`

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Controller PID untuk simulasi

Setelah workspace dibangun dan `install/setup.bash` di-source, satu perintah berikut
menjalankan world surveillance, model drone, bridge sensor/aktuator, controller PID,
node navigasi dan deteksi IR, serta RViz2:

```bash
ros2 launch robonika_bringup sim.launch.py
```

Mode PID dan lima kanal motor aktif secara default. Untuk memakai controller velocity
bawaan Gazebo sebagai pembanding, jalankan `direct_motors:=false`. Navigasi GPS
memerlukan `enable_avoidance:=false enable_gps_nav:=true`; hindari mengaktifkan keduanya
bersamaan karena sama-sama mengirim `/cmd_vel`. Tambahkan `headless:=true use_rviz:=false`
untuk server-only. Untuk lepas landas dan mendarat manual, ikuti
[panduan controller](src/robonika_control/README.md).

Workspace saat ini belum memuat sensor radar atau mekanisme servo untuk melepas
amunisi, dan belum ada node penilaian target/jumlah target dalam batas waktu. Sensor
LiDAR, kamera IR, IMU, GPS, empat rotor angkat serta motor pendorong kelima sudah ada
di simulasi; kanal pendorong kelima memang dipertahankan mati dalam mode multicopter.
Jadi launch gabungan menjalankan stack simulasi dan surveillance yang tersedia, tetapi
belum menjalankan misi penghancuran target end-to-end.

Untuk menguji pengereman, gangguan samping dan kehilangan sensor tanpa GUI, jalankan
`wsl.exe -d Ubuntu-24.04 --exec bash tools/run_pid_wsl.sh --check-control`.
Lihat [hasil pengukuran dan batas pengujian versi 0.2](src/robonika_control/docs/hasil-v02.md).

## Sistem LiDAR 3D (Lokalisasi & Obstacle Avoidance)

Model `standard_vtol` telah dimodifikasi untuk simulasi ROS 2 + Gazebo Sim:

- **LiDAR 3D Multi-Layer** (`lidar_link`, terpasang pada tiang fisik `lidar_mast_visual` di atas badan pesawat `z = 0.225 m` agar bebas dari *winglet* `x8_wing`): 180 sampel horizontal (360°) × 16 channel vertikal (`-50°` ke bawah hingga `+15°` ke atas), jangkauan `0.20–35.0 m`, 10 Hz, mempublikasikan `/scan/points` (`sensor_msgs/PointCloud2`) dan `/scan`.
- **Downward Belly LiDAR** (`down_lidar_link`, menempel langsung di bawah perut pesawat `z = -0.082 m` menghadap lurus ke bawah `-Z`): sapuan kerucut `±25°` (16×16 channel), jangkauan `0.12–40.0 m`, 15 Hz, mempublikasikan `/down_scan/points` dan `/down_scan` untuk mendeteksi objek, gedung, tank, dan permukaan tanah tepat di bawah drone.
- **IMU & Odometry Gazebo**: sensor `imu_sensor` (`/imu`) dan plugin `OdometryPublisher` (`/odom`, TF `odom -> base_link`).
- **Controller Terstabilisasi**: plugin `gz::sim::systems::MulticopterVelocityControl` pada `standard_vtol` yang mengendalikan `rotor_0`–`rotor_3` via `/cmd_vel` (`geometry_msgs/Twist`) dan `/drone_enable` (`std_msgs/Bool`). *(Plugin `LiftDrag` sayap tetap dan `MulticopterMotorModel` pada `rotor_puller` dinonaktifkan sementara selama mode hover/multicopter.)*
- **TF2 Tree (REP-105)**: `map -> odom` (`lidar_localization`) -> `base_link` (`OdometryPublisher`) -> `lidar_link` & `down_lidar_link` (`robot_state_publisher`).
- **Node `lidar_localization.py`**: memisahkan titik tanah dan objek 3D dari `/scan/points` + `/down_scan/points`, membangun peta voxel 3D (`/map_3d`) serta *OccupancyGrid* 2D (`/map`), menjalankan *correlative scan-to-map matching* berbasis *Euclidean Distance Transform*, lalu mempublikasikan TF `map -> odom`, `/localized_pose`, dan `/drone_path`.
- **Node `lidar_obstacle_avoidance.py`**: melakukan *3D obstacle avoidance* — memeriksa halangan di *vertical collision slab* (`±vertical_clearance`), koridor selebar sayap, tolakan 360°, serta *vertical clearance* di bawah (`min_under_clearance`) dan atas (`min_above_clearance`) sambil bernavigasi antar *waypoint*.

## Menjalankan

1. **Preview model robot di RViz2 saja:**
   ```bash
   ros2 launch robonika_description display.launch.py
   ```

2. **Simulasi di Gazebo saja:**
   ```bash
   ros2 launch robonika_gazebo gazebo.launch.py
   ```

3. **Simulasi lengkap (Gazebo + PID + LiDAR localization/avoidance + GPS/IMU + IR + RViz2):**
   ```bash
   ros2 launch robonika_bringup sim.launch.py
   ```

## Environment Gray House

Unity scene `Assets/Scenes/GrayHouse.unity` adalah sumber layout. Model Gazebo
tersedia di `src/robonika_gazebo/models/gray_house/`. Build paket Gazebo, lalu
jalankan world tanpa spawn robot:

```bash
colcon build --symlink-install --packages-up-to robonika_gazebo
source install/setup.bash
ros2 launch robonika_gazebo gazebo.launch.py spawn_robot:=false \
  world:="$(ros2 pkg prefix --share robonika_gazebo)/worlds/gray_house.sdf"
```

Tambahkan `headless:=true` untuk uji server tanpa GUI.

World Gray House memakai panorama turunan HDRI sebagai latar visual, bukan
sebagai sumber cahaya. Cahaya dan bayangan berasal dari lampu arah `warm_sun`.

### Terrain Unity dan Gazebo

`Desert Terrain` adalah Unity Terrain yang dapat dibentuk memakai **Paint
Terrain → Raise or Lower Terrain**. Ground bawaan model dihapus dari scene;
terrain yang sama membentuk lantai gurun dan pegunungan di sekeliling kota.
Gazebo menggunakan heightmap dengan permukaan visual dan collision yang sesuai.
HDRI hanya menjadi latar langit.

Terrain Unity dan heightmap Gazebo adalah aset terpisah, bukan sinkronisasi
runtime. Setelah sculpt ulang di Unity, ekspor ulang heightmap 16-bit ke
`src/robonika_gazebo/models/desert_ground/heightmap.png`, lalu restart Gazebo.
Di workstation ini tersedia menu lokal **Robonika → Gray House → Export Terrain
to Gazebo**; tool editor tersebut tidak disertakan dalam repo. Terrain harus
tetap beresolusi 513 × 513, ukuran 2400 × 220 × 2400 meter, dan posisi
`(-1200, 0, -1200)` di Unity. Ekspor lokal menormalisasi tinggi PNG dan
menyesuaikan `size.z` serta `pos.z` pada SDF agar skala elevasinya cocok.
Shading kedua engine tidak harus identik; tank
Unity adalah preview terpisah dari model Gazebo.

Objek Gray House memakai nama kategori sederhana seperti `Tall Building 1`,
`Road 1`, dan `Metal Object 1`. Objek yang fungsinya tidak diketahui diberi
nama `Small Object` atau `Large Object`.

### Kendali tank simulasi

World Gray House menyertakan plugin kendali keyboard di GUI Gazebo. Klik tombol
**Arm keyboard** pada panel **Tank Control** untuk mengaktifkan kendali; plugin
mulai dalam keadaan nonaktif agar tombol tidak mengganggu navigasi GUI atau
pengetikan. Saat aktif, tahan `W`/`S` untuk maju/mundur dan `A`/`D` untuk
berbelok; kombinasi tombol, misalnya `W+A` atau `W+D`, mengendalikan gerak
sekaligus. Lepas `W`/`S` untuk memperlambat gerak seperti biasa; `Space`
mengaktifkan **brake** yang lebih kuat sampai tank berhenti. Setelah mengerem,
lepaskan lalu tekan ulang tombol arah untuk bergerak lagi. Jarak berhenti tetap
bergantung pada physics, gesekan, dan permukaan.

Kendali hanya menerima tombol ketika plugin aktif dan fokus berada di GUI
Gazebo; kehilangan fokus otomatis menonaktifkan kendali dan mengirim berhenti.
Aktifkan hanya satu pengendali tank pada satu waktu. Perintah plugin melewati
`/tank/keyboard_cmd` → bridge ROS `/tank/cmd_vel` → watchdog tank yang sudah ada
→ `/tank/drive` → Gazebo `/tank/cmd_vel`. Sinyal rem melewati
`/tank/keyboard_brake` → ROS `/tank/brake`. Watchdog tetap menghentikan tank
bila aliran perintah terputus. Kendali ini terpisah dari command drone `/cmd_vel`;
odometri tersedia di `/tank/odom`.

Plugin dibangun sebagai `libTankKeyboard.so` terhadap Gazebo GUI 8 dan Qt 5.
Saat diluncurkan melalui `gazebo.launch.py`, direktori `lib` paket ditambahkan
ke `GZ_GUI_PLUGIN_PATH` agar Gazebo dapat memuat plugin dari instalasi workspace.

Collision gedung dan objek dekat permukaan memakai kotak perkiraan, bukan
permukaan mesh presisi. Bagian terpisah dari satu objek dipecah menjadi
beberapa collider agar ruang di antaranya tidak otomatis tertutup. Detail
tipis atau melayang tidak semuanya mempunyai collision; LiDAR tetap
menggunakan mesh visual.

### LiDAR

World mengaktifkan sistem sensor `ogre2`. Sensor `gpu_lidar` melihat geometri
visual Gazebo, sedangkan tabrakan kendaraan memakai elemen collision. Keduanya
harus ada dan tidak otomatis saling menggantikan. Implementasi drone pada branch
`lidar_dev` menggunakan `/scan/points` dan `/down_scan/points`, dengan jangkauan
maksimum masing-masing 35 m dan 40 m. Cabang tersebut belum digabung ke branch
ini; integrasikan sensor dan bridge-nya dari branch tersebut untuk pemakaian
bersama. Objek hanya terdeteksi saat berada di jangkauan dan bidang pandang,
tidak terhalang, dan memiliki geometri visual yang bisa dirender.

FBX dan tekstur Gray House serta paket Kucher disertakan di project Unity.

### Kredit aset

- [The Gray House — Konstantin](https://sketchfab.com/3d-models/the-house-in-which-the-gray-house-ff5836706fd74b30adff32d355c99b82)
  mencantumkan [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)
  dan kredit aset bertekstur kepada Denis Loginovskiy. Modifikasi Robonika:
  UV dan material tanah/jalan, export mesh statis, dan collision sederhana.
- [Sandy Gravel](https://polyhaven.com/a/sandy_gravel),
  [Asphalt 04](https://polyhaven.com/a/asphalt_04), dan
  [Kloofendal 43d Clear (Pure Sky)](https://polyhaven.com/a/kloofendal_43d_clear_puresky)
  oleh Poly Haven, [CC0](https://polyhaven.com/license). Panorama Kloofendal
  dikonversi ke JPEG untuk sky dome visual Gazebo Harmonic.
4. **Simulasi headless (tanpa GUI Gazebo & tanpa RViz2):**
   ```bash
   ros2 launch robonika_bringup sim.launch.py headless:=true use_rviz:=false
   ```

5. **Kontrol Manual dengan Keyboard (`teleop_twist_keyboard`):**

   Jalankan simulasi dengan controller otomatis dimatikan (Terminal 1):
   ```bash
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch robonika_bringup sim.launch.py enable_avoidance:=false
   ```

   Jalankan teleop keyboard di Terminal 2 (pastikan jendela Terminal 2 aktif/fokus):
   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```

   Tombol kontrol `teleop_twist_keyboard`:
   - `t` / `b` : naik (`+z`) / turun (`-z`) — tekan `t` untuk *takeoff*
   - `i` / `,` : maju (`+x`) / mundur (`-x`)
   - `j` / `l` : putar yaw ke kiri (`+angular.z`) / ke kanan (`-angular.z`)
   - `u` / `o` / `m` / `.` : maju/mundur sambil berbelok kiri/kanan
   - `Shift` + `J` / `L` (dan `U`/`I`/`O`/`M`/`<`/`>`) : mode *strafing* geser samping kiri/kanan (`+y` / `-y`)
   - `k` (atau tombol lain) : berhenti / *hover* (`0`)
   - `q` / `z` : naikkan / turunkan kecepatan maksimum 10% (`w`/`x` hanya linear, `e`/`c` hanya angular)

6. **Periksa sensor, map 3D, dan TF2:**
   ```bash
   ros2 topic echo /scan/points --once
   ros2 topic echo /down_scan/points --once
   ros2 topic echo /localized_pose --once
   ros2 run tf2_ros tf2_echo map base_link
   ros2 run tf2_tools view_frames
   ```

## Parameter Runtime

Parameter node *avoidance* dapat diubah saat simulasi berjalan:

```bash
ros2 param set /lidar_obstacle_avoidance target_altitude 3.0
ros2 param set /lidar_obstacle_avoidance cruise_speed 1.2
ros2 param set /lidar_obstacle_avoidance stop_distance 4.0
ros2 param set /lidar_obstacle_avoidance waypoints_flat "[10.0, 4.0, 20.0, 0.0, 0.0, 0.0]"
```

## Integrasi GPS + IMU & GPS Waypoint

- **Sensor & Bridge**: `navsat_sensor` (`/gps/fix`, `sensor_msgs/msg/NavSatFix`) dan `imu_sensor` (`/imu`, `sensor_msgs/msg/Imu`) terintegrasi dengan `surveillance.sdf` (`gz-sim-navsat-system`, `<spherical_coordinates>`).
- **Node `gps_imu_fusion.py`**: menggabungkan `/gps/fix` dan `/imu` menjadi estimasi lokal ENU pada `/gps_imu/odom`, `/gps_imu/pose`, `/gps_imu/path`, serta menyimpan titik awal di `/gps_imu/home`.
- **Node `gps_waypoint_nav.py`**: menavigasi drone berdasarkan daftar waypoint GPS (`waypoints_flat` atau topic `/gps_waypoint`).

Menjalankan simulasi dengan **GPS Waypoint Navigation**:
```bash
ros2 launch robonika_bringup sim.launch.py enable_gps_nav:=true enable_avoidance:=false
```

Mengirim waypoint GPS tambahan saat simulasi berjalan:
```bash
ros2 topic pub --once /gps_waypoint sensor_msgs/msg/NavSatFix "{latitude: -7.79545, longitude: 110.36965, altitude: 105.0}"
```

## Membaca Informasi Node, Topic & Parameter

```bash
# Daftar node aktif dan detail subscriber/publisher
ros2 node list
ros2 node info /gps_imu_fusion
ros2 node info /gps_waypoint_nav

# Stream data sensor & hasil fusion secara live (tekan Ctrl+C untuk berhenti)
ros2 topic echo /gps/fix
ros2 topic echo /imu
ros2 topic echo /gps_imu/odom
ros2 topic echo /gps_imu/pose

# Cek frekuensi publish topic
ros2 topic hz /gps/fix /imu /gps_imu/odom

# Cek daftar dan nilai parameter node
ros2 param list /gps_waypoint_nav
ros2 param get /gps_waypoint_nav waypoints_flat
```

## Sensor Infrared (Targeting)

- **Kamera Thermal (`ir_camera_link`)**: terpasang di bawah perut drone (`x = 0.10 m, z = -0.085 m`) menghadap lurus ke bawah (`pitch = +90°`), resolusi `320×240` (`L8`, 10 Hz), FOV horizontal default `80°` (`1.396 rad`, dapat diubah di `src/robonika_description/models/standard_vtol/model.sdf`).
- **Tanda Panas Target**: model tank `leopard2` (`src/robonika_gazebo/models/leopard2/model.sdf`) serta `target_tank_1` & `target_tank_2` (`surveillance.sdf`) dilengkapi plugin `gz::sim::systems::Thermal` bersuhu `420 K` agar kontras terhadap lingkungan (~300 K).
- **Bridge**: `/ir_camera/image` (`sensor_msgs/msg/Image`) dan `/ir_camera/camera_info` (`sensor_msgs/msg/CameraInfo`).
- **Node `ir_target_detector.py`** (aktif secara default lewat `enable_ir:=true` di `sim.launch.py`):
  - `/ir/target_detected` (`std_msgs/Bool`) — `true` jika target panas terdeteksi di FOV kamera.
  - `/ir/target_locked` (`std_msgs/Bool`) — `true` jika centroid target berada di dalam zona tengah (*lock zone*, siap jatuhkan amunisi).
  - `/ir/target_offset` (`geometry_msgs/Point`) — error ternormalisasi target relatif terhadap pusat drone (`x`: depan/belakang `[-1, 1]`, `y`: kiri/kanan `[-1, 1]`, `z`: rasio luas piksel panas).
  - `/ir/debug_image` (`sensor_msgs/Image`, `rgb8`) — visualisasi heatmap *ironbow* dengan crosshair, kotak *lock zone*, dan bounding box target (otomatis tampil di panel `IRTargeting` pada RViz2).

Pengujian & tuning parameter saat simulasi berjalan:

```bash
ros2 topic echo /ir/target_detected
ros2 topic echo /ir/target_locked
ros2 topic echo /ir/target_offset
ros2 param set /ir_target_detector intensity_threshold 180
ros2 param set /ir_target_detector lock_tolerance 0.15
```

### Tangkapan Layar IR Targeting

Tampilan RViz2 dengan panel `IRTargeting` mendeteksi tank target beserta peta 3D LiDAR:

![RViz2 IR Targeting](docs/images/rviz_ir_targeting.png)

Output `/ir/debug_image` saat target berada tepat di pusat *lock zone* (`target_locked = true`, bingkai & reticle hijau):

![IR Debug Target Locked](docs/images/ir_debug_locked.png)
