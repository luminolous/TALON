# robonika

Workspace ROS 2 Jazzy & Gazebo Sim (Harmonic / `ros_gz`) untuk simulasi drone surveillance (`standard_vtol`).

## Struktur Package

- `src/robonika_description` — Model `standard_vtol` (SDF + mesh), URDF/Xacro untuk TF2/RViz2, dan konfigurasi RViz2
- `src/robonika_gazebo` — World SDF Gazebo (`surveillance.sdf`), konfigurasi `ros_gz_bridge`, dan `gazebo.launch.py`
- `src/robonika_bringup` — Launch utama (`sim.launch.py`) beserta node Python `lidar_localization.py`, `lidar_obstacle_avoidance.py`, `gps_imu_fusion.py`, dan `gps_waypoint_nav.py`

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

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

3. **Simulasi lengkap (Gazebo + LiDAR 3D SLAM + 3D Obstacle Avoidance + RViz2):**
   ```bash
   ros2 launch robonika_bringup sim.launch.py
   ```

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
