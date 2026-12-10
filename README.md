# robonika

Workspace ROS 2 Jazzy & Gazebo Sim (Harmonic / `ros_gz`) untuk project robotika.

## Struktur Package

- `src/robonika_description` — Model robot (URDF/Xacro), konfigurasi RViz2, dan `display.launch.py`
- `src/robonika_gazebo` — World SDF Gazebo, konfigurasi `ros_gz_bridge`, dan `gazebo.launch.py`
- `src/robonika_bringup` — Launch utama (`sim.launch.py`) yang menjalankan Gazebo + RViz2

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Menjalankan

1. **Preview model robot di RViz2 saja:**
   ```bash
   ros2 launch robonika_description display.launch.py
   ```

2. **Simulasi di Gazebo saja:**
   ```bash
   ros2 launch robonika_gazebo gazebo.launch.py
   ```

3. **Simulasi lengkap (Gazebo + RViz2):**
   ```bash
   ros2 launch robonika_bringup sim.launch.py
   ```
