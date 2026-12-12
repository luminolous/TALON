# Flight controller Robonika

Package ini mengendalikan `standard_vtol` dalam simulasi Gazebo Harmonic dengan ROS 2 Jazzy. Mode multicopter memakai empat rotor vertikal. Motor pendorong kelima tetap diam. Transisi ke penerbangan sayap tetap dan penggunaan pada perangkat fisik berada di luar cakupan pengujian.

## Demo dari Windows

Buka PowerShell di root repo `robonika`. Perintah ini memakai Ubuntu 24.04 di WSL, ROS 2 Jazzy, Gazebo, `rsync` dan dependensi build project yang sudah terpasang.

```powershell
wsl.exe -d Ubuntu-24.04 --exec bash tools/run_pid_wsl.sh use_rviz:=false
```

Skrip menyalin `src/` ke cache Linux terpisah berdasarkan lokasi repo, membangun keempat package lalu membuka Gazebo dengan navigasi LiDAR. Edit file di repo asli, lalu jalankan ulang skrip untuk menyinkronkan perubahan. Lokasi build dicetak saat skrip mulai. Gunakan satu sesi simulasi per ROS domain. Hentikan dengan Ctrl+C.

## Pilihan mode di Ubuntu

Dari workspace Linux, jalankan build sekali setelah perubahan. Untuk terminal kedua, cukup jalankan kedua perintah `source` dari workspace yang sama. Pengguna skrip WSL bisa memakai direktori build yang dicetak oleh skrip.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to robonika_bringup
source install/setup.bash
```

Pilih satu perintah per sesi.

```bash
# PID dengan navigasi LiDAR, otomatis lepas landas
ros2 launch robonika_bringup sim.launch.py direct_motors:=true

# PID dengan navigasi waypoint GPS
ros2 launch robonika_bringup sim.launch.py direct_motors:=true \
  enable_avoidance:=false enable_gps_nav:=true

# PID manual, menunggu permintaan takeoff
ros2 launch robonika_bringup sim.launch.py direct_motors:=true \
  enable_avoidance:=false enable_gps_nav:=false

# Controller bawaan Gazebo sebagai pembanding
ros2 launch robonika_bringup sim.launch.py
```

Tambahkan `headless:=true use_rviz:=false` jika ingin menjalankan tanpa GUI. Pada skrip WSL, argumen setelah nama skrip diteruskan ke `sim.launch.py`. Skrip sudah menambahkan `direct_motors:=true`.

**Demo manual** — Setelah drone menyentuh lantai dan sensor siap, jalankan dari terminal kedua.

```bash
ros2 service call /controller/takeoff std_srvs/srv/Trigger '{}'
ros2 topic echo /controller/status
```

Tunggu `HOVER`, lalu tekan Ctrl+C di terminal kedua untuk menghentikan `echo`. Target layanan takeoff adalah 1,6 m **di atas posisi awal**. Gunakan `teleop_twist_keyboard` dengan pengulangan pesan selama tombol ditekan atau kirim perintah singkat berikut.

```bash
ros2 topic pub -r 10 --times 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.5}}'
ros2 service call /controller/land std_srvs/srv/Trigger '{}'
```

Setelah perintah berakhir, drone mengerem dan menahan posisi. Periksa urutan `LANDING` → `DISARMED` sebelum mengulang. Pendaratan mengasumsikan elevasi tanah sama dengan lokasi awal. Gunakan arena datar tanpa penghalang untuk demo ini.

## Cara kerja

1. [Launch utama](../robonika_bringup/launch/sim.launch.py) menolak kombinasi GPS waypoint dan penghindaran LiDAR yang keduanya menulis ke `/cmd_vel`. GPS–IMU fusion boleh tetap aktif untuk estimasi. Jika ada lebih dari satu penerbit `/cmd_vel` saat terbang, node mengabaikan perintah tersebut dan menahan posisi.
2. [Launch Gazebo](../robonika_gazebo/launch/gazebo.launch.py) memasang konfigurasi motor dari `feat/direct-motors` saat model dibuat. File SDF asli tetap utuh. Mode PID menghilangkan plugin `MulticopterVelocityControl` dari model yang dijalankan. Jalankan melalui `sim.launch.py` agar node PID ikut aktif.
3. [Flight](robonika_control/flight.py) mengatur mode, menyimpan titik hover, serta mengubah target gerak horizontal yang relatif terhadap arah hadap menjadi target kecepatan dunia. Navigasi sudah mengatur ketinggian dengan `linear.z`, jadi controller mengikuti perintah vertikal itu. Saat kecepatan kembali nol, posisi terakhir menjadi referensi.
4. [Cascade](robonika_control/cascade.py) membandingkan kecepatan target dan terukur. PID kecepatan memberi target percepatan, yang diubah menjadi gaya angkat serta target roll dan pitch. Pengendali proporsional orientasi memberi target laju rotasi. PID laju rotasi membandingkannya dengan giroskop IMU untuk menghasilkan momen koreksi.
5. [MotorAllocator](robonika_control/motor_allocator.py) membaca massa, titik berat, posisi rotor, arah putaran, dan konstanta motor dari SDF. Saat batas motor tercapai, alokasi mempertahankan gaya angkat dan mengecilkan koreksi momen secara seragam. Tiap kanal menggunakan `actuator_msgs/msg/Actuators.velocity[0]` dalam rad/s.
6. [PID](robonika_control/pid.py) memakai turunan pengukuran dengan filter dan membatasi akumulasi integral saat saturasi. [Parameter YAML](config/controller.yaml) dibaca saat node dimulai. Ubah konfigurasi lalu jalankan ulang simulasi untuk menguji parameter lain.

### Sinyal yang bisa diamati

| Topic atau layanan | Arti |
|---|---|
| `/cmd_vel` | Kecepatan maju, kiri dan vertikal dalam m/s serta laju yaw dalam rad/s |
| `/drone_enable` | Nilai true mengizinkan perintah naik. Nilai false saat terbang meminta pendaratan |
| `/odom`, `/imu` | Posisi, orientasi, kecepatan, dan laju rotasi untuk umpan balik |
| `/controller/takeoff`, `/controller/land` | Layanan `std_srvs/srv/Trigger` untuk lepas landas manual dan mendarat |
| `/controller/status` | DISARMED, READY, TAKEOFF, HOVER, MANUAL, AUTONOMOUS, LANDING, atau FAULT |
| `/controller/setpoint`, `/controller/error` | Kecepatan referensi dan selisih referensi terhadap pengukuran di kerangka dunia, beserta laju yaw |
| `/controller/diagnostics` | Kesiapan data, konflik perintah, saturasi, atau penyebab fault |

Secara default, controller menerima kecepatan lokal badan dari `/odom` dan mengubahnya ke kerangka dunia. Opsi `use_fused_odom:=true` memilih estimasi `/gps_imu/odom` yang dihitung dalam koordinat ENU oleh node fusion repo ini. Aktifkan `enable_gps_imu` dan gunakan world dengan GPS jika memilih opsi ini. Estimasi fusion bergantung pada sensor dan titik awalnya. Angka uji hover di bawah memakai `/odom`.

**Perilaku saat data hilang.** Perintah yang berumur lebih dari 0,5 detik simulasi memicu hover saat mengikuti kecepatan. Saat data IMU atau odometri kedaluwarsa lebih dari 0,3 detik dalam penerbangan, waktu mundur, data tidak valid, atau kemiringan berlebihan, mode FAULT mengunci keluaran motor di nol hingga simulasi dimulai ulang. Drone virtual dapat jatuh saat FAULT. Jeda waktu simulasi tidak menambah integral PID. Setelah mendarat, sinyal aktif berkala dari navigator tidak dapat langsung menerbangkan drone lagi.

## Hasil uji Gazebo

![Perbandingan respons pada empat tahap pengujian](docs/control.png)

Satu sesi baru per controller di `control_test.sdf` menggunakan Gazebo 8.15, ROS 2 Jazzy dan WSL Ubuntu 24.04. Keduanya menerima urutan perintah dari [flight_test.py](tools/flight_test.py). Script menaikkan drone ke koordinat z = 1,60 m, lalu meminta kecepatan nol selama 60 detik simulasi. Pengukuran mencakup 3.000 sampel odometri per sesi pada interval detik ke-7 hingga sebelum detik ke-67.

| Ukuran | Bawaan Gazebo | PID Robonika |
|---|---:|---:|
| Waktu stabil dalam toleransi ±10 cm sejak perintah naik | 3,62 s | 2,06 s |
| Overshoot saat naik | 8,30% | 0,75% |
| Rata-rata tinggi saat hover | 1,568 m | 1,594 m |
| RMSE tinggi saat hover | 3,65 cm | 0,59 cm |
| Selisih tinggi maksimum saat hover | 6,24 cm | 0,96 cm |
| Jarak horizontal maksimum dari awal hover | 28,97 m | 0,00043 m |

Controller bawaan bertugas mengikuti kecepatan. PID Robonika menambahkan penahanan posisi dan memperhitungkan titik berat model yang dilengkapi sensor. Perbandingan ini mengukur dua sistem lengkap pada satu konfigurasi simulasi. Hasilnya belum mewakili kondisi berangin, pengujian perangkat fisik, atau jaminan akurasi GPS.

Dalam uji terpisah, lima siklus takeoff, hover dan landing manual selesai berurutan.
Di `surveillance.sdf`, navigator GPS melaporkan tiga dari tiga waypoint tercapai dan
controller kembali ke `HOVER` dengan umpan balik `/odom`. Jalur GPS memakai estimasi
fusion untuk navigasi. Uji dengan `use_fused_odom:=true` dan uji LiDAR masing-masing
memeriksa sensor, lepas landas, dan gerakan horizontal melebihi dua meter. Kedua
uji singkat itu tidak mengukur keberhasilan seluruh rute atau jumlah tabrakan.

## Mengulang pengujian

Di root workspace Linux, gunakan terminal yang sudah memuat ROS dan hasil build. Uji unit dan konfigurasi launch dapat berjalan tanpa membuka Gazebo.

```bash
colcon test --packages-select robonika_control --return-code-on-test-failure
colcon test-result --verbose
```

Untuk uji arena datar, buka terminal 1 dan jalankan satu mode. Mulai sesi baru sebelum setiap percobaan.

```bash
world="$(ros2 pkg prefix --share robonika_gazebo)/worlds/control_test.sdf"
ros2 launch robonika_bringup sim.launch.py headless:=true use_rviz:=false \
  world:="$world" enable_avoidance:=false enable_gps_imu:=false \
  enable_localization:=false direct_motors:=true
```

Di terminal 2, jalankan satu pengujian yang sesuai. File CSV dan grafik tersimpan di direktori terminal 2. Untuk mengolah grafik dibutuhkan NumPy dan Matplotlib.

```bash
tools="$(ros2 pkg prefix --share robonika_control)/tools"

# Sesi PID
python3 "$tools/flight_test.py" pid.csv

# Sesi plugin bawaan dengan direct_motors:=false
python3 "$tools/flight_test.py" gazebo.csv

# Sesudah kedua rekaman tersedia
python3 "$tools/compare.py" gazebo.csv pid.csv --out control.png

# Sesi PID baru, lima siklus manual
python3 "$tools/check_cycles.py"
```

Untuk menguji integrasi, jalankan mode LiDAR atau GPS pada world standar, lalu panggil `python3 "$tools/check_navigation.py" lidar` atau `python3 "$tools/check_navigation.py" gps` dari terminal 2. Uji ini hanya mengamati data, sehingga navigator tetap menjadi satu-satunya sumber perintah gerak.
