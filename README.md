# robonika

Workspace ROS 2 Jazzy & Gazebo Sim (Harmonic / `ros_gz`) untuk simulasi drone surveillance (`standard_vtol`).

## Struktur Package

- `src/robonika_description` — Model `standard_vtol` (SDF + mesh), URDF/Xacro untuk TF2/RViz2, dan konfigurasi RViz2
- `src/robonika_gazebo` — World SDF Gazebo (`surveillance.sdf`), konfigurasi `ros_gz_bridge`, dan `gazebo.launch.py`
- `src/robonika_bringup` — Launch utama (`sim.launch.py`) beserta node Python `lidar_localization.py` dan `lidar_obstacle_avoidance.py`

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Sistem LiDAR (Lokalisasi & Obstacle Avoidance)

Model `standard_vtol` telah disesuaikan untuk berjalan di Gazebo Sim + ROS 2:

- **LiDAR 360°** (`gpu_lidar`) pada `lidar_link` (`/scan`, 720 sampel, jangkauan 0.30–30.0 m, 10 Hz).
- **IMU & Odometry Gazebo**: sensor `imu_sensor` (`/imu`) dan plugin `OdometryPublisher` (`/odom`, TF `odom -> base_link`).
- **Controller Terstabilisasi**: plugin `gz::sim::systems::MulticopterVelocityControl` pada `standard_vtol` yang mengendalikan 4 rotor VTOL (`rotor_0`–`rotor_3`) melalui `/cmd_vel` (`geometry_msgs/Twist`) dan `/drone_enable` (`std_msgs/Bool`).
- **TF2 Tree (REP-105)**: `map -> odom` (`lidar_localization`) -> `base_link` (Gazebo `OdometryPublisher`) -> `lidar_link` (`robot_state_publisher`).
- **Node `lidar_localization.py`**: melakukan *correlative scan-to-map matching* dan pemetaan *log-odds OccupancyGrid* (`/map`), mempublikasikan TF `map -> odom`, `/localized_pose`, dan `/drone_path`.
- **Node `lidar_obstacle_avoidance.py`**: membaca `/scan` (dengan `qos_profile_sensor_data`) dan pose terlokalisasi (`TF2 map -> base_link`) untuk lepas landas ke `target_altitude`, patroli waypoint, dan menghindar halangan multi-sektor secara reaktif melalui `/cmd_vel`.

## Menjalankan

1. **Preview model robot di RViz2 saja:**
   ```bash
   ros2 launch robonika_description display.launch.py
   ```

2. **Simulasi di Gazebo saja:**
   ```bash
   ros2 launch robonika_gazebo gazebo.launch.py
   ```

3. **Simulasi lengkap (Gazebo + LiDAR SLAM + Obstacle Avoidance + RViz2):**
   ```bash
   ros2 launch robonika_bringup sim.launch.py
   ```

4. **Simulasi headless (tanpa GUI Gazebo & tanpa RViz2):**
   ```bash
   ros2 launch robonika_bringup sim.launch.py headless:=true use_rviz:=false
   ```

5. **Simulasi tanpa controller otomatis (untuk pengujian manual):**
   ```bash
   ros2 launch robonika_bringup sim.launch.py enable_avoidance:=false
   ```

6. **Periksa sensor, map, dan TF2:**
   ```bash
   ros2 topic echo /scan --once
   ros2 topic echo /localized_pose --once
   ros2 run tf2_ros tf2_echo map base_link
   ros2 run tf2_tools view_frames
   ```

7. **Kirim perintah manual ke controller Gazebo:**
   ```bash
   ros2 topic pub --once /drone_enable std_msgs/msg/Bool "{data: true}"
   ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
     "{linear: {x: 0.8, z: 0.4}, angular: {z: 0.0}}"
   ```

Parameter utama node avoidance dapat diubah saat runtime, misalnya:

```bash
ros2 param set /lidar_obstacle_avoidance stop_distance 3.5
ros2 param set /lidar_obstacle_avoidance cruise_speed 1.0
ros2 param set /lidar_obstacle_avoidance target_altitude 1.8
```
