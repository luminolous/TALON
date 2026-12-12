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

World Gray House menyertakan target Leopard2 dengan roda tersembunyi dan kendali
diferensial. Di terminal lain yang sudah `source install/setup.bash`, jalankan:

```bash
ros2 run robonika_gazebo tank_teleop.py
```

Tahan `W`/`S` untuk maju/mundur, `A`/`D` untuk berbelok atau berputar di tempat;
`Space` berhenti dan `Q` keluar. Fokus harus berada di terminal kontrol.
Kontrol memakai `/tank/cmd_vel`, terpisah dari `/cmd_vel` drone. Perintah harus
dikirim terus-menerus; ketika tidak ada perintah selama 0,4 detik, watchdog
mengirim perintah berhenti. Odometri tersedia di `/tank/odom`.

Collision gedung dan objek dekat permukaan memakai kotak perkiraan, bukan
permukaan mesh presisi. Detail tipis atau melayang tidak semuanya mempunyai
collision; LiDAR tetap menggunakan mesh visual.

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
