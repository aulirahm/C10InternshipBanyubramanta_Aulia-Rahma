# Tugas ArduSub dan Mavros

Repositori ini mendokumentasikan praktik integrasi sistem kendali bawah air menggunakan **ROS 2**, **MAVROS**, dan **ArduSub (SITL)**. Fokus utama proyek ini adalah memahami alur kendali dari input *joystick* hingga sinyal PWM keluaran aktuator, meliputi verifikasi koneksi, *arming* & pergantian *flight mode*, pengujian *RC override*, serta pembuatan *package* **MAVLink Bridge Node**.

---

## Alur Sistem

Alur kendali penuh pada sistem AUV/ROV bergerak dari input pengguna hingga aktuator:

**Joystick → ROS 2 → MAVROS → Pixhawk (ArduSub SITL) → ESC → Thruster**

```mermaid
graph LR
    A[Joystick / Fake /joy] -->|sensor_msgs/Joy| B[MAVLink Bridge Node <br/> ROS 2 + Safety]
    B -->|/mavros/rc/override <br/> OverrideRCIn| C[MAVROS]
    C <-->|MAVLink via UDP 14551| D[ArduSub SITL / Pixhawk]
    D -->|PWM /mavros/rc/out| E[ESC & Thruster]
    D -.->|Status & Telemetry| F[QGroundControl / <br/> /mavros/state]
```

### Struktur Package (`mavlink_bridge`)

```text
joy_control/
├── CMakeLists.txt  
├── package.xml
└── src/
    └── controller_node.cpp 
```

---

### Tugas 

1. Setelah menjalankan ArduSub SITL dan meluncurkan `apm.launch` pada port `udp://:14551@`, koneksi dinyatakan berhasil apabila *topic* `/mavros/state` menampilkan `connected: true`.
  <img width="788" height="662" alt="Screenshot From 2026-12-16 22-20-17" src="https://github.com/user-attachments/assets/c1432b9a-ad95-45b8-841d-c80b6babe9da" />

2. Melalui *service* ROS 2, mode diubah ke `MANUAL`, lalu robot di-*arm* (`armed: true`) dan di-*disarm* kembali (`armed: false`). Perubahan status `mode` dan `armed`.
   
<img width="788" height="662" alt="Screenshot From 2026-12-16 22-22-31" src="https://github.com/user-attachments/assets/324fbbaf-098e-4aea-8ee3-2719176b74b7" />

3. Apa yang terjadi jika *publish* dihentikan? Setelah melewati batas waktu, ArduSub otomatis membatalkan *override* sehingga nilai PWM di `/mavros/rc/out` kembali ke posisi netral (**1500 µs**) dan *thruster* berhenti.

## How to Run

### 1. Build Package Workspace

Sebelum menjalankan simulasi, *build* terlebih dahulu *package* **MAVLink Bridge Node** agar siap dijalankan pada tahap akhir:

```bash
cd ~/ros2_ws
colcon build --packages-select <joycontrol>
source install/setup.bash
```

---

### 2. Menjalankan SITL & MAVROS (Verifikasi Koneksi)

Buka tiga terminal terpisah dan biarkan **Terminal 1** serta **Terminal 2** tetap berjalan selama seluruh pengujian berlangsung.

**Terminal 1 — Jalankan ArduSub SITL:**
```bash
sim_vehicle.py -v ArduSub --out=udp:127.0.0.1:14551 --console
```

**Terminal 2 — Jalankan MAVROS:**
```bash
ros2 launch mavros apm.launch fcu_url:=udp://:14551@
```

**Terminal 3 — Pantau status koneksi (`/mavros/state`):**
```bash
ros2 topic echo /mavros/state
```
Pastikan output menampilkan `connected: true`. Biarkan terminal ini tetap terbuka untuk memantau perubahan mode dan status *arming* di langkah berikutnya.

---

### 3. Arming dan Pergantian Mode

Buka terminal lain untuk menjalankan perintah *service*, lalu amati perubahan `mode` dan `armed` secara langsung di **Terminal 3**.

**a. Ganti mode ke `MANUAL`:**
```bash
ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: 'MANUAL'}"
```

**b. Arm robot:**
```bash
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
```

**c. Disarm robot (verifikasi perubahan `armed: false`):**
```bash
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: false}"
```
---

### 5. Menjalankan MAVLink Bridge Node

**Terminal 1 — Jalankan MAVLink Bridge Node:**
```bash
source ~/ros2_ws/install/setup.bash
ros2 run joy_control controller_node
```

**Terminal 2 — Kirim input joystick**
* *Dengan joystick fisik:*
  ```bash
  ros2 run joy joy_node
  ```

 ### Dokumentasi

 [screen-capture (2).webm](https://github.com/user-attachments/assets/8bb816e1-33fc-4000-a308-08d48b270cad)

