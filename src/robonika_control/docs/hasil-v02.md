# Uji controller multicopter versi 0.2

![Perbandingan kecepatan maju dan pergeseran horizontal di Gazebo](control-v02.png)

## Cara membaca hasil

Pengujian memakai ROS 2 Jazzy dan Gazebo Harmonic di Ubuntu 24.04 WSL. Setiap kolom merekam satu sesi baru di [control_test.sdf](../../robonika_gazebo/worlds/control_test.sdf) dengan model yang sama. Versi awal memakai kode kontrol dan estimasi dari `ff4819a`. Kedua versi mendapat plugin pengujian dan urutan perintah yang sama. Semua pengukuran gerak berasal dari `/odom` simulasi, termasuk saat controller menggunakan GPS–IMU.

[Program uji](../tools/stress_test.py) meminta lepas landas setinggi 1,6 m, maju 0,8 m/s, bergeser ke kiri 0,6 m/s dan berputar 0,5 rad/s. Setiap perintah gerak berlangsung tiga detik. Pada detik ke-28, Gazebo memberi gaya 3,5 N sepanjang sumbu Y dunia selama satu detik, kemudian drone dibiarkan pulih sampai detik ke-39 sebelum diminta mendarat.

| Ukuran | Odometri awal | Odometri 0.2 | GPS–IMU awal | GPS–IMU 0.2 |
|---|---:|---:|---:|---:|
| Kecepatan maju rata-rata | 0,835 m/s | 0,806 m/s | 1,324 m/s | 0,805 m/s |
| Kecepatan balik setelah maju | 0,261 m/s | 0,006 m/s | 0,791 m/s | 0,011 m/s |
| Jarak pengereman setelah maju | 36,1 cm | 32,7 cm | 83,6 cm | 31,0 cm |
| Waktu berhenti setelah maju | 2,92 s | 0,96 s | belum | 0,96 s |
| Kecepatan balik setelah geser kiri | 0,175 m/s | 0,005 m/s | 0,600 m/s | 0,025 m/s |
| Laju putar balik setelah berputar | 0,108 rad/s | 0,006 rad/s | 0,099 rad/s | 0,005 rad/s |
| Pergeseran maksimum akibat dorongan | 24,2 cm | 14,0 cm | 30,4 cm | 14,0 cm |
| Waktu pulih dalam radius 5 cm | 3,22 s | 0,94 s | 8,42 s | 0,94 s |
| Galat tinggi maksimum dari detik ke-5 hingga sebelum ke-39 | 1,56 cm | 0,72 cm | 3,41 cm | 0,98 cm |

Grafik dan tabel menampilkan sesi pertama untuk setiap kombinasi. Pada pengulangan versi 0.2, waktu berhenti setelah maju tercatat 0,96 s dengan odometri Gazebo dan 0,94 s dengan GPS–IMU. Waktu pulih setelah dorongan masing-masing 0,94 s dan 0,92 s. Kedua sesi tiap mode memenuhi batas pengujian.

Kecepatan maju merupakan rata-rata satu detik terakhir sebelum perintah dilepas. Kecepatan balik adalah besar kecepatan mundur tertinggi setelah pelepasan. Jarak pengereman diukur dari lokasi saat perintah dilepas hingga titik terjauh searah gerak. Waktu berhenti dihitung sampai besar kecepatan maju tetap di bawah atau sama dengan 0,05 m/s hingga manuver berikutnya. Tanda “belum” berarti kondisi itu belum tercapai dalam jendela pengamatan.

Pergeseran dihitung sebagai jarak horizontal dari posisi tepat saat dorongan dimulai. Waktu pulih dihitung sejak gaya dihentikan sampai jarak itu bertahan dalam radius 5 cm hingga pendaratan diminta. Area berwarna pada grafik bawah menunjukkan durasi dorongan. Gaya sesaat ini hanya menguji satu arah dan besaran gangguan.

## Sensor dan pendaratan

Di setiap sesi, penguji meneruskan hanya topik yang akan diganggu melalui perantara ROS. Gangguan dimulai saat hover pada detik ke-7. Kecuali saat semua data dihentikan, aliran normal dipulihkan setelah 1,5 detik. Penguji memantau `/odom` asli secara terpisah dan menolak pergeseran horizontal di atas 30 cm.

Batas ini ditambahkan setelah percobaan awal dengan semua pesan melewati perantara memperlihatkan pergeseran 76 cm sebelum gangguan dimulai. Dalam uji akhir pemutusan satu sensor, jarak horizontal maksimum dari titik awal berada di bawah 1 cm. Pengukuran ini berlaku untuk skenario hover yang diuji.

| Skenario | Hasil pada versi 0.2 |
|---|---|
| IMU tertunda 80 ms | Tetap `HOVER` dengan bantuan laju rotasi dari `/odom`, kembali ke IMU saat pulih, lalu mendarat atas permintaan |
| GPS terputus | Mulai mendarat memakai `/odom` setelah 0,32 s, mencapai `DISARMED` pada detik ke-12,94 |
| IMU terputus | Mulai mendarat memakai laju rotasi dari `/odom` setelah 0,34 s, mencapai `DISARMED` pada detik ke-12,94 |
| Odometri Gazebo terputus | Mulai mendarat memakai `/gps_imu/odom` setelah 0,32 s, mencapai `DISARMED` pada detik ke-13,00 |
| Ketiga masukan terputus | `FAULT` tercatat setelah 0,36 s. Gazebo menerima permintaan jeda dan waktu odometri berhenti selama pengamatan satu detik |

Pengujian kehilangan sensor tunggal juga memeriksa laju turun maksimum 0,6 m/s dan selisih tinggi saat menyentuh tanah kurang dari atau sama dengan 5 cm. Untuk mendarat dengan sumber posisi lain, controller memerlukan data yang masih valid serta kalibrasi saat di tanah. Pada pengujian GPS, sumber utama adalah `/gps_imu/odom`. Pada pengujian lainnya sumber utama adalah `/odom`.

## Hover panjang dan pengulangan

[flight_test.py](../tools/flight_test.py) menggunakan perintah kecepatan vertikal untuk mencapai koordinat dunia z = 1,60 m. Ini pengujian terpisah dari layanan takeoff yang meminta kenaikan 1,60 m relatif terhadap lantai. Selama hover 60 detik, 3.000 sampel odometri menghasilkan tinggi rata-rata 1,5954 m, RMSE 0,47 cm dan galat maksimum 0,75 cm.

Pada sesi ini, tinggi masuk dan bertahan dalam toleransi ±10 cm pada 2,14 detik sejak perintah naik. Catatan versi awal adalah 2,06 detik. Kenaikan berlangsung 0,08 detik lebih lambat dengan overshoot terukur turun dari 0,75% menjadi 0,00%. RMSE versi awal sebesar 0,59 cm.

[check_cycles.py](../tools/check_cycles.py) menyelesaikan lima siklus lepas landas, hover dan pendaratan berturut-turut. Kenaikan yang tercatat dua detik setelah masuk `HOVER` adalah 1,593 m. Selisih ketinggian setelah pendaratan berada di kisaran 0–1 mm menurut pembulatan log.

Angka ini menggambarkan sesi simulasi di lantai datar. Beban komputer dan waktu pengiriman pesan dapat memengaruhi hasil. Tes ini tidak mencakup angin berkelanjutan, medan bertingkat, rute navigasi penuh, transisi sayap tetap, ataupun penerbangan fisik.

## Mengulang pengujian

Dari root repo di PowerShell, jalankan `wsl.exe -d Ubuntu-24.04 --exec bash tools/run_pid_wsl.sh --check-control`. Skrip memeriksa tes Python, dua sesi manuver dengan dorongan, dan lima sesi gangguan sensor. [Program penilaian](../tools/stress_report.py) menyimpan batas kelulusan pada `BOUNDS`. Batas itu dipilih untuk model dan arena uji ini. Jika salah satu tes gagal, skrip mengembalikan kode keluar selain nol. Perintah terpisah untuk uji hover panjang dan lima siklus tersedia di [panduan controller](../README.md#mengulang-pengujian).

Di workspace Linux yang sudah memuat hasil build, setiap perintah di bawah membuka dan menutup sesinya sendiri. Gunakan domain ROS yang kosong.

```bash
scripts="$(ros2 pkg prefix --share robonika_control)/tools"
python3 "$scripts/stress_test.py" odom.csv
python3 "$scripts/stress_test.py" fused.csv --fused
python3 "$scripts/stress_report.py" odom.csv fused.csv --check
for loss in delay gps imu odom all; do
    python3 "$scripts/stress_test.py" "sensor-$loss.csv" --loss "$loss"
done
```

Jika rekaman versi awal tersedia, buat ulang grafik dengan urutan file berikut.

```bash
python3 "$scripts/stress_report.py" before.csv odom.csv before_fused.csv fused.csv --plot control-v02.png
```
