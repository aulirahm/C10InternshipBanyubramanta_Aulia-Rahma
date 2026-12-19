


### 1. Deskripsi Komponen Proyek

Proyek `FinalProject` ini menggabungkan deskripsi model 3D wahana bawah air di Gazebo yang berisi map/Arena/Objek menggunakan model KKI 2026 dengan sistem kendali berbasis **ROS 2**, **MAVROS**, dan **ArduSub SITL**:

---

### 2. Cara Kerja Bridge Node (`joy_to_ardusub`)

*Node* `joy_to_ardusub` berlangganan (*subscribe*) ke *topic* `/joy` (`sensor_msgs/msg/Joy`), membaca indeks `axes[...]` dan `buttons[...]` dari joystick, lalu mengonversinya menjadi pesan kendali manual yang dipublikasikan ke `/mavros/manual_control/send` (`mavros_msgs/msg/ManualControl`).

* **Peran MAVROS**: Menerima pesan dari `/mavros/manual_control/send` dan meneruskannya dalam format protokol MAVLink ke ArduSub SITL melalui port UDP `14551`.
* **Peran ArduSub SITL (`-f vectored --model JSON`)**:
  * `-f vectored` memilih konfigurasi *frame* *thruster* vektor sehingga *motor mixing* menyesuaikan susunan *thruster* pada robot.
  * `--model JSON` menghubungkan fisika dan aktuator antara SITL dengan plugin ArduPilot pada simulator Gazebo.
  * `--out=udp:127.0.0.1:14551` memisahkan jalur komunikasi MAVROS dari port default QGroundControl (`14550`) agar keduanya tidak bentrok saat dijalankan bersamaan.
* **Syarat Pergerakan Motor (`MANUAL` & `ARM`)**: Pada firmware ArduSub (`mode_manual.cpp`), perintah kendali hanya akan menghasilkan perubahan sinyal PWM *thruster* apabila robot berada dalam mode `MANUAL` dan statusnya sudah `armed: true`. Saat stik digerakkan dalam kondisi *armed*, nilai PWM pada `/mavros/rc/out` berubah dari posisi netral (`1500`) menuju rentang `1100–1900`, yang kemudian dikirim ke Gazebo untuk menggerakkan model robot.

---

## Alur Sistem

Alur kendali penuh menghubungkan input *joystick* melalui ROS 2  dan MAVROS menuju ArduSub SITL hingga menggerakkan model kapal di simulator Gazebo:

```mermaid
graph LR
    A[Joystick <br/> /dev/input/js*] --> B[joy_node]
    B -->|/joy <br/> sensor_msgs/Joy| C[joy_to_ardusub <br/> C++ Bridge Node]
    C -->|/mavros/manual_control/send| D[MAVROS <br/> apm.launch]
    D <-->|UDP 14551| E[ArduSub SITL <br/> -f vectored]
    E <-->|--model JSON| F[Simulator Gazebo <br/> Model Kapal/ROV]
    E -.->|UDP 14550| G[QGroundControl <br/> Opsional]
    D -.->|Monitoring| H[/mavros/state & <br/> /mavros/rc/out]
```
---
## Struktur Package 

```text
FinalProject/
├── joy_to_ardusub/       # Package ROS 2 C++ bridge node (joy -> ArduSub/MAVROS)
│   ├── src/              # Source code C++ bridge node
│   ├── CMakeLists.txt
│   ├── LICENSE
│   └── package.xml
├── launch/               # Launch file untuk menjalankan simulasi Gazebo & robot
├── materials/            # Material dan tekstur visual model 3D
├── meshes/               # Aset mesh 3D robot (dari divisi mekanik kelompok 4 — Navikara)
├── urdf/                 # Deskripsi model robot (URDF/XACRO)
├── CMakeLists.txt
├── package.xml
└── README.md
```

---

## How to Run

### 0. Build Workspace ROS 2 (C++ Bridge Node)

Build terlebih dahulu *package* `joy_to_ardusub` sebelum menjalankan simulasi:

```bash
cd /FinalProject/joy_to_ardusub
source /opt/ros/jazzy/setup.bash
colcon build joy_to_ardusub joy_to_ardusub_node
source install/setup.bash
```

---

### Langkah 1 — Jalankan Simulator Kapal
```bash
source install/setup.bash
ros2 launch banyu_description sim.launch.py
```
---

### Langkah 2 — Jalankan ArduSub SITL 

Masuk ke direktori `ArduSub`, lalu jalankan `sim_vehicle.py` dengan `--out` mengarah ke port MAVROS (`14551`):

```bash
cd ~/ardupilot/ArduSub
../Tools/autotest/sim_vehicle.py -v ArduSub -f vectored --model JSON -L RATBeach --out=udp:127.0.0.1:14551
```

---

### Langkah 3 — Jalankan MAVROS dengan `apm.launch` 

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch mavros apm.launch fcu_url:=udp://:14551@
```

Buka terminal baru untuk memverifikasi koneksi ke SITL:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /mavros/state
```

Pastikan output menampilkan `connected: true` sebelum lanjut ke langkah berikutnya.

---

### Langkah 4 — Jalankan Joystick Node

Pastikan perangkat joystick terdeteksi oleh Linux (`ls /dev/input/js*`), lalu jalankan `joy_node`:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run joy joy_node
```

Verifikasi pembacaan input stik dan catat indeks `axes[...]` serta `buttons[...]` yang berubah saat digerakkan/ditekan:

```bash
ros2 topic echo /joy
```

---

### Langkah 5 — Jalankan Bridge Node C++ `joy_to_ardusub` (Terminal 4)

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run joy_to_ardusub joy_to_ardusub_node
```

---

### Langkah 6 — Set Mode `MANUAL` dan `ARM` (Terminal 5 atau Tombol Joystick)

Motor ArduSub hanya akan merespons input kendali saat status sudah `armed` (sesuai `mode_manual.cpp:20-34`). Jalankan *service* berikut untuk mengatur mode dan *arming*:

```bash
source /opt/ros/jazzy/setup.bash

# 1. Set mode ke MANUAL
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: 'MANUAL'}"

# 2. Arming
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
```
---

Untuk mematikan motor setelah pengujian selesai, lakukan *disarm*:
```bash
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: false}"
```
