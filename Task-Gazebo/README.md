<div align="center">
  
# Tugas Programming Gazebo

</div>
Repositori ini mendokumentasikan praktik simulasi robot menggunakan **Gazebo**, **ROS 2**, **ArduSub SITL**, dan **MAVROS**. 

### 1. Apakah kotak naik atau tenggelam dan kenapa?

ρ<sub>air</sub> = 1000 kg/m³
  
Dengan volume kotak 0.4 × 0.3 × 0.2 = 0.024 m³ (memindahkan 0.024 × 1000 = 24 kg air) dan massa kotak 23 kg:

> V<sub>tercelup</sub> / V<sub>total</sub> = 23 / 24 ≈ **0.9583** (sekitar **95.8%**)

Dengan tinggi kotak yaitu h = 0.2 m:

* **Bagian tercelup:** `23 / 24 × 0.2` ≈ **0.1917 m**
* **Bagian muncul di atas permukaan air:** `0.2 - 0.1917` ≈ **0.0083 m**

Karena Gazebo menampilkan posisi titik tengah model, bukan permukaan atasnya. Dengan setengah tinggi kotak `h / 2 = 0.10 m`:

> Z<sub>pusat</sub> = 0.0083 - 0.10 = **-0.0917 m**

Sehingga, bisa disimpulkan kotak bergerak naik.
<img width="1050" height="932" alt="Screenshot From 2026-12-19 19-34-23" src="https://github.com/user-attachments/assets/866e60b2-f6b8-48b9-baa3-05b69074dec2" />

### 2. Ubah massa box.sdf supaya kotak melayang netral 
Agar kotak **melayang netral** (tidak naik dan tidak turun) di kedalaman 0,5 m, nilai `<mass>` pada tag `<inertial>` di `box.sdf` diubah dari `23` menjadi **`24`**:

Dari perhitungan sebelumnya, kotak bermassa **23 kg** terdorong naik dari kedalaman *spawn* (`Z = -0.5 m`) hingga stabil di `Z = -0.0917 m` karena masih terdapat selisih **1 kg** lebih ringan dibandingkan massa air yang dipindahkan (**24 kg**).

Agar kotak **melayang netral** (tidak naik ke permukaan maupun tenggelam ke dasar), massa kotak harus disamakan dengan massa air yang dipindahkan:

> m<sub>netral</sub> = ρ<sub>air</sub> × V = 1000 × 0.024 = **24 kg**
<img width="1920" height="1048" alt="Screenshot From 2026-12-19 19-52-54" src="https://github.com/user-attachments/assets/bc0e9f88-8cdc-46d6-acaf-6cc364006f00" />

### 3. Perbedaan SDF, URDF, dan XACRO

| Aspek | SDF (Simulation Description Format) | URDF (Unified Robot Description Format) | XACRO (XML Macros) |
| :--- | :--- | :--- | :--- |
| **Fungsi Utama** | Format native Gazebo untuk mendeskripsikan dunia (*world*), lingkungan, fisika, dan banyak robot. | Format standar ROS untuk mendeskripsikan satu struktur kinematika robot (*link* & *joint*). | Preprocessor berbasis makro untuk menulis file URDF yang lebih ringkas dan modular. |
| **Kemampuan** | Mendukung plugin fisika (seperti *buoyancy*), pencahayaan, *closed-loop joint*, dan banyak model sekaligus. | Hanya mendukung struktur pohon (*tree*), tidak bisa mendeskripsikan *world*, dan rentan repetitif. | Mendukung variabel, ekspresi matematika, `<xacro:macro>`, dan pemisahan file (`<xacro:include>`). |
| **Kapan Dipakai** | Saat membuat lingkungan simulasi Gazebo (`world.sdf`) atau menguji model/plugin fisika langsung di Gazebo. | Saat butuh file deskripsi robot final untuk *pipeline* ROS (`robot_state_publisher`, TF, RViz). | Saat membangun model robot kompleks dengan banyak komponen berulang (misal AUV `vaquita.xacro` dengan banyak thruster dan sensor). |

---

### 3. Kenapa robot tenggelam atau butuh thruster vertikal bekerja lebih keras.

Saat massa `base_link` pada `vaquita.xacro` ditambah :
* Gaya berat bertambah sebesar, sedangkan gaya apung ($F_b$) tetap sama.
* Akibatnya, robot langsung tenggelam. dan untuk menaikkannya lagi harus terus-menerus memerintahkan thruster menghasilkan gaya dorong ke atas, sehingga *thruster* bekerja lebih keras.

---
<img width="1920" height="1048" alt="Screenshot From 2026-12-18 16-08-29" src="https://github.com/user-attachments/assets/d9909b86-4a0e-4952-a9c4-5fe8a398eeda" />

[screen-capture (3).webm](https://github.com/user-attachments/assets/1c43a76b-253c-406b-948a-b2cd8b1f6173)

1. **Kenapa *collision* robot dibuat berupa kotak, bukan *mesh* yang sama dengan visual?**
  Jika collision memakai mesh visual yang kompleks, Buoyancy sering gagal menghitung volumenya; selain itu, perhitungan tumbukan antar-mesh  lebih berat. Penggunaan kotak biasa memberikan volume yang pasti, sehingga simulasi akan berjalan lebih lancar.

2. **Apa yang terjadi kalau *frame* di Gazebo (susunan *thruster*) tidak cocok dengan *frame* yang dipilih di ArduSub?**
   ArduSub menggunakan matriks *mixing* motor yang sudah dipetakan secara spesifik terhadap posisi, sudut, dan arah dorong tiap *thruster* pada *frame* terpilih. Jika susunan di Gazebo berbeda, perintah kendali akan menghasilkan vektor gaya dan torsi yang salah—misalnya perintah maju justru membuat robot berputar (*yaw*), miring (*roll/pitch*), atau menyelam tak terkendali. Pada mode *closed-loop* (seperti *Depth Hold* atau *Stabilize*), ketidaksesuaian arah koreksi bahkan dapat memicu *positive feedback* sehingga robot berosilasi liar.

3. **Kenapa *topic* kamera di Gazebo tidak langsung muncul di ROS 2?**
   Gazebo dan ROS 2 menggunakan *middleware* komunikasi serta format pesan yang berbeda: Gazebo berjalan di atas **Gazebo Transport** (`gz.msgs.Image`), sedangkan ROS 2 menggunakan **DDS** (`sensor_msgs/msg/Image`). Karena keduanya tidak saling berkomunikasi secara langsung, dibutuhkan *node* `ros_gz_bridge` sebagai penerjemah agar *topic* dari Gazebo dapat dipublikasikan dan dibaca di ekosistem ROS 2.
