<div align="center">
    
# Tugas Programming ROS2
    
</div>

Repositori ini merupakan proyek sederhana untuk mempelajari dasar-dasar **ROS 2**. Di dalamnya terdapat sebuah *package* ROS 2 bernama `controller` yang berisi *node* untuk membaca input dari **joystick** dan mengubahnya menjadi perintah pergerakan `x`, `y`, `depth`, serta `yaw` yang dipublikasikan ke *topic* `/cmd_vel`.



## Alur Sistem

Data dari *joystick* diteruskan melalui *topic* `/joy` ke *node* `controller`, lalu dikonversi menjadi pesan kecepatan pada *topic* `/cmd_vel`.

```mermaid
graph LR
    A[Joystick Xbox] --> B[joy_node]
    B -->|/joy| C[controller_node]
    C -->|/cmd_vel| D[Perintah gerak]
```

1. *Node* dari *package* `joy` memublikasikan data ke *topic* `/joy`.
2. *Node* di dalam *package* `controller` melakukan *subscribe* ke `/joy`, memproses nilainya ke gerak robot, lalu memublikasikan hasilnya ke *topic* `/cmd_vel`.

## Penjelasan
### Struktur Package
```text
controller/
├── CMakeLists.txt
├── package.xml
└── src/
    └── controller_node.cpp 
```
### Spesifikasi Topic & Mapping Kontrol

*Node* ini menerjemahkan pesan `sensor_msgs/msg/Joy` menjadi `geometry_msgs/msg/Twist` dengan pemetaan pergerakan berikut:

| Gerakan | Field `/cmd_vel` (`Twist`) | Input Joystick Xbox | 
| :--- | :--- | :--- |
| **x** (Surge) | `linear.x` | Left Stick (Atas / Bawah) | 
| **y** (Sway) | `linear.y` | Left Stick (Kiri / Kanan) |
| **depth** (Heave) | `linear.z` | Right Stick (Atas / Bawah) atau LT / RT |
| **yaw** | `angular.z` | Right Stick (Kiri / Kanan) |
---
## How to Run

### 1. Prasyarat

Pastikan **ROS 2** sudah terpasang, kemudian instal *package* `joy` untuk membaca input joystick Xbox:

```bash
sudo apt update
sudo apt install ros-jazzy-joy
```

Hubungkan joystick ke perangkat dan pastikan terdeteksi oleh sistem:

```bash
ls /dev/input/js*
```

### 2. Clone & Build Workspace

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <URL_REPOSITORI_KAMU>

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select controller
source install/setup.bash
```

### 3. Menjalankan Node

Buka dua terminal terpisah (pastikan sudah menjalankan `source /opt/ros/jazzy/setup.bash` dan `source ~/ros2_ws/install/setup.bash` di masing-masing terminal):

**Terminal 1 — Jalankan driver joystick (`joy_node`):**
```bash
ros2 run joy joy_node
```

**Terminal 2 — Jalankan node controller:**
```bash
ros2 run controller controller_node
```

### 4. Verifikasi Output

Buka **Terminal 3** untuk memantau keluaran perintah pada *topic* `/cmd_vel` saat joystick digerakkan:

```bash
ros2 topic echo /cmd_vel
```

Jika berhasil, nilai `linear` (`x`, `y`, `z`) dan `angular` (`z`) akan berubah secara *real-time* mengikuti pergerakan stik Xbox.
