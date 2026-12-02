# Huraken Line Follower Robot Simulation (ROS 2 Humble & Gazebo)

Simulasi robot *line follower* kecepatan tinggi menggunakan **ROS 2 Humble** dan **Gazebo Classic** untuk Proyek Akhir Mata Kuliah Robotika — Kelompok 11. Robot dilengkapi dengan 9 sensor inframerah (IR) berbasis kamera pada frekuensi `60 Hz` serta kontroler PID dengan pengereman non-linear eksponensial untuk melintasi berbagai geometri lintasan secara stabil dalam beberapa putaran berturut-turut.

## Anggota Kelompok 11

| No | Nama | NIM |
| :---: | :--- | :--- |
| 1 | [Nama Anggota 1] | [NIM 1] |
| 2 | [Nama Anggota 2] | [NIM 2] |
| 3 | [Nama Anggota 3] | [NIM 3] |
| 4 | [Nama Anggota 4] | [NIM 4] |

<!-- Hapus komentar ini dan ganti path gambar jika ingin menambahkan screenshot Gazebo -->
<!-- ![Preview Simulasi Gazebo](docs/preview_track.png) -->

---

## Fitur Utama & Arsitektur Sistem

* **Model Robot (`urdf/huraken_robot.urdf.xacro`)**
  * Penggerak *differential drive* (`diff_drive_controller`) yang dikendalikan melalui topik `/cmd_vel`.
  * Array **9 sensor IR** di bagian depan (`/ir_0/image_raw` hingga `/ir_8/image_raw`) dengan `update_rate` sebesar **`60 Hz`**.
* **Generator Lintasan (`worlds/generate_track.py`)**
  * Menghasilkan file dunia Gazebo (`worlds/line_track.world`) secara prosedural dari daftar *waypoint*.
  * Mencakup elemen tantangan lengkap: garis hitam di latar putih (`BLK`), zona inversi garis putih di latar hitam (`WHT`), garis putus-putus (`GAP`), lembah/tikungan tajam V, lengkungan halus, dan persimpangan (`CRS`).
* **Kontroler PID & State Machine (`huraken_sim/pid_line_follower.py`)**
  * Berjalan pada *control loop* **`60 Hz`** dengan dukungan *live parameter tuning* melalui `ros2 param set`.
  * **Pengereman Eksponensial:** Mengatur kecepatan linear secara adaptif berdasarkan besar error agar robot melaju penuh di trek lurus dan mengerem halus di tikungan:
    $$v = v_{\min} + (v_{\text{base}} - v_{\min}) \cdot e^{-k \cdot e^2}$$
  * **6 Mode Operasi:**
    * `BLK` — Mengikuti garis hitam di atas lantai putih.
    * `WHT` — Mengikuti garis putih di atas alas hitam (inversi otomatis).
    * `TRN` — Penahan transisi singkat saat berpindah antara zona `BLK` dan `WHT`.
    * `CRS` — Melaju lurus melewati persimpangan (seluruh 9 sensor membaca hitam).
    * `GAP` — Meluncur lurus melompati celah garis putus-putus.
    * `REC` — Mode pemulihan (*recovery*) ketika seluruh sensor kehilangan garis di tikungan tajam.

---

## Struktur Direktori

```text
Projek-Akhir-Robotika-kel-11/
├── config/
│   └── pid_params.yaml            # Konfigurasi parameter PID dan kecepatan
├── huraken_sim/
│   ├── __init__.py
│   └── pid_line_follower.py       # Node ROS 2 kontroler PID & state machine
├── launch/
│   └── huraken_gazebo.launch.py   # Launch file Gazebo & spawn robot
├── urdf/
│   └── huraken_robot.urdf.xacro   # Deskripsi fisik robot, roda, dan 9 sensor IR
├── worlds/
│   ├── generate_track.py          # Skrip Python generator lintasan SDF
│   └── line_track.world           # File world Gazebo hasil generate
├── package.xml
├── setup.py
└── README.md
```

---

## Prasyarat & Instalasi

### Prasyarat
* Ubuntu 22.04 (atau Docker container ROS 2 Humble)
* ROS 2 Humble Hawksbill
* Gazebo Classic 11 (`ros-humble-gazebo-ros-pkgs`, `ros-humble-xacro`)
* Python 3

### Langkah Build
```bash
# 1. Masuk ke folder src di workspace ROS 2
mkdir -p ~/robotika_ws/src
cd ~/robotika_ws/src

# 2. Clone repositori
git clone [https://github.com/](https://github.com/)<username>/Projek-Akhir-Robotika-kel-11.git

# 3. Build paket dengan symlink-install
cd ~/robotika_ws
colcon build --symlink-install --packages-select huraken_sim

# 4. Source workspace
source install/setup.bash
```

---

## Cara Menjalankan Simulasi

Buka **dua terminal** di dalam lingkungan ROS 2 Humble:

### Terminal 1 — Jalankan Gazebo & Spawn Robot
```bash
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
source ~/robotika_ws/install/setup.bash

ros2 launch huraken_sim huraken_gazebo.launch.py
```

### Terminal 2 — Jalankan Node Kontroler PID
```bash
source /opt/ros/humble/setup.bash
source ~/robotika_ws/install/setup.bash

ros2 run huraken_sim pid_controller --ros-args --params-file ~/robotika_ws/src/Projek-Akhir-Robotika-kel-11/config/pid_params.yaml
```

*(Untuk mengulang dari posisi awal tanpa menutup Gazebo, tekan `Ctrl + R` di jendela Gazebo lalu jalankan ulang Terminal 2.)*

---

## Konfigurasi Parameter & Live Tuning

Parameter utama disimpan di `config/pid_params.yaml`:

| Parameter | Nilai Default | Fungsi |
| :--- | :---: | :--- |
| `kp` | `1.80` | Penguatan proporsional untuk koreksi arah belok |
| `ki` | `0.00` | Penguatan integral (dinonaktifkan untuk mencegah *windup*) |
| `kd` | `0.35` | Penguatan derivatif untuk meredam osilasi dan *overshoot* |
| `base_speed` | `1.00` | Kecepatan linear maksimum di trek lurus (m/s) |
| `min_speed` | `0.25` | Kecepatan linear minimum saat tikungan tajam (m/s) |
| `speed_drop_gain` | `0.45` | Konstanta $k$ pada kurva pengereman eksponensial |
| `max_angular` | `7.00` | Batas kecepatan sudut maksimum (rad/s) |
| `ir_threshold` | `120.0` | Ambang intensitas piksel (`0–255`) deteksi garis gelap |
| `control_rate` | `60.0` | Frekuensi eksekusi loop kontrol PID (Hz) |

### Live Tuning Tanpa Restart
Saat node `pid_controller` berjalan, parameter dapat diubah langsung dari terminal lain:
```bash
ros2 param set /pid_line_follower base_speed 1.15
ros2 param set /pid_line_follower kd 0.40
```

---

## Modifikasi Lintasan

Untuk mengubah bentuk lintasan, edit daftar koordinat `WAYPOINTS` di `worlds/generate_track.py`, lalu jalankan ulang generator:
```bash
cd ~/robotika_ws/src/Projek-Akhir-Robotika-kel-11
python3 worlds/generate_track.py
```
Restart `huraken_gazebo.launch.py` agar perubahan pada `worlds/line_track.world` langsung termuat (tidak perlu `colcon build` ulang jika memakai `--symlink-install`).

---

## Troubleshooting

* **Model atau plugin Gazebo gagal dimuat:** Pastikan `source /usr/share/gazebo/setup.sh` sudah dijalankan sebelum `ros2 launch`.
* **Simulasi berjalan lambat (*Real Time Factor* < 0.85):** Kurangi resolusi 9 kamera sensor IR di `urdf/huraken_robot.urdf.xacro` (misalnya dari `8x8` menjadi `4x4`) untuk meringankan beban CPU.
* **Robot tidak bergerak saat node PID aktif:** Pastikan tidak ada node lain yang mempublikasikan ke `/cmd_vel` dan periksa aliran data sensor dengan `ros2 topic hz /ir_0/image_raw`.