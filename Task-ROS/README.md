# Tugas Programming ROS2

Ini adalah proyek sederhana untuk belajar dasar-dasar ROS 2.
Pada repositori ini Sebuah package ROS 2 bernama controller yang berisi sebuah node untuk membaca input dari joystick Xbox dan mengirimkan perintah pergerakan x, y, depth, dan yaw ke topic /cmd_vel.

---

## Alur Sistem

Data dari *joystick* diteruskan melalui *topic* `/joy` ke *node* `controller`, lalu dikonversi menjadi pesan kecepatan pada *topic* `/cmd_vel`.

```mermaid
graph LR
    A[Joystick Xbox] -->|USB / Bluetooth| B[joy_node]
    B -->|/joy <br/> sensor_msgs/msg/Joy| C[controller_node]
    C -->|/cmd_vel <br/> geometry_msgs/msg/Twist| D[AUV / ROV / Monitor]
```

1. *Node* dari *package* `joy` memublikasikan data ke *topic* `/joy`.
2. *Node* di dalam *package* `controller` melakukan *subscribe* ke `/joy`, memproses nilainya ke gerak robot, lalu memublikasikan hasilnya ke *topic* `/cmd_vel`.
---
3. **Verifikasi**: Perintah gerak pada `/cmd_vel` dapat dipantau langsung melalui terminal atau dikonsumsi oleh *node* aktuator/simulasi.
