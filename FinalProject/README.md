# Final Project Individu 


Repositori ini berisi seluruh hasil pengerjaan tugas dan *Final Project* pada program magang **Banyubramanta**. Cakupan proyek meliputi dasar **ROS 2**, simulasi di **Gazebo**, integrasi autopilot **ArduSub SITL & MAVROS**, serta kendali penuh model 3D kapal ROV menggunakan joystick di Gazebo yang berisi map/Arena/Objek menggunakan model KKI 2026.

---

## Dependensi

Pastikan perangkat lunak dan *package* berikut sudah terpasang sebelum menjalankan proyek:

* **Sistem Operasi & ROS 2:** Ubuntu 24.04 LTS dengan **ROS 2 Jazzy**
* **Build Tools:** `colcon` (`python3-colcon-common-extensions`), `cmake`, dan compiler C++
* **Input Joystick:** `ros-jazzy-joy` (beserta joystick fisik, atau *publish* manual ke `/joy`)
* **Pixhawk & Komunikasi MAVLink:**
  * ArduSub SITL** (Pixhawk Virtual)
  * **MAVROS** (`ros-jazzy-mavros`, `ros-jazzy-mavros-extras`)

## Alur Sistem

* *Node* `joy_to_ardusub` berlangganan (*subscribe*) ke *topic* `/joy` (`sensor_msgs/msg/Joy`), membaca indeks `axes[...]` dan `buttons[...]` dari joystick, lalu mengonversinya menjadi pesan kendali manual yang dipublikasikan ke `mavros/manual_control/send`
* MAVROS**: Menerima pesan dari `/mavros/manual_control/send` dan meneruskannya dalam format protokol MAVLink ke ArduSub SITL melalui port UDP `14551`.
* ArduSub SITL memilih konfigurasi *frame* *thruster* disesuaikan susunan *thruster* pada robot.
---

Alur kendali penuh menghubungkan input *joystick* melalui ROS 2  dan MAVROS menuju ArduSub SITL hingga menggerakkan model kapal di  Gazebo:

```mermaid
graph LR
    A["Joystick"] --> B["joy_node"]
    B -->|"/joy"| C["joy_to_ardusub <br/> Bridge Node"]
    C -->|"/mavros/manual_control/send"| D["MAVROS <br/> apm.launch"]
    D <-->|"UDP 14551"| E["ArduSub SITL"]--> F["Kapal/ROV"]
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

### 0. Build Workspace ROS 2

Build terlebih dahulu *package* `joy_to_ardusub` sebelum menjalankan simulasi:

```bash
cd /FinalProject/joy_to_ardusub
source /opt/ros/jazzy/setup.bash
colcon build joy_to_ardusub joy_to_ardusub_node
source install/setup.bash
```

---

### Langkah 1 — Jalankan Gazebo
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

### Langkah 5 — Jalankan Bridge Node

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run joy_to_ardusub joy_to_ardusub_node
```

---

### Langkah 6 — Set Mode `MANUAL` dan `ARM`

Motor ArduSub hanya akan merespons input kendali saat status sudah `armed`. Jalankan *service* berikut untuk mengatur mode dan *arming*:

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

#### Pendeteksian Yolov5
Apabila ingin menggunakan pendeteksian bisa menggunakan `/model/best.pt` dengan langkah langkah berikut:

```bash
# Instalasi yolov5 terlebih dahulu
git clone https://github.com/ultralytics/yolov5
cd yolov5
pip install -r requirements.txt 
```

```bash
# Instalasi yolov5 terlebih dahulu
git clone https://github.com/ultralytics/yolov5
cd yolov5
pip install -r requirements.txt 
```

```bash
python3 detect.py --weights /model/best.pt --source 0
```

```bash
# Untuk melihat hasilnya
ros2 run rqt_image_view  rqt_image_view 
```

[screen-capture (4).webm](https://github.com/user-attachments/assets/1dbe477d-bcc4-486d-8a17-53f6518d1a0d)

