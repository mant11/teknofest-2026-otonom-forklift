# TEKNOFEST 2026 — Sanayide Robotik Uygulamalar Yarışması | Otonom Forklift ROS 2 Humble & Gazebo Fortress Altyapısı

![Ubuntu 22.04.5 LTS](https://img.shields.io/badge/OS-Ubuntu_22.04.5_LTS-E95420?logo=ubuntu&logoColor=white)
![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble_Hawksbill-22314E?logo=ros&logoColor=white)
![Gazebo Fortress](https://img.shields.io/badge/Gazebo-Fortress_(Ignition)-F58220)
![License Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)

Bu depo, **TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması Şartnamesi** kapsamındaki tüm mekanik ölçü sınırlarını (**Şekil-2 Palet/Yük** ve **Şekil-3 Robot Sınırları**), **2D LiDAR Haritalama (SLAM)**, **Dijkstra Rota Optimizasyonu**, **Endüstriyel PLC Haberleşmesi ve Kontrollü Kapı Geçişi (`q5`/`q6`)**, **1.5m Renkli Şerit Takibi**, **OpenCV `solvePnP` 3B QR Kod Konum Hesaplama**, **Yön Duyarlı LiDAR Güvenli Duruş**, **8-Durumlu (`a..h`) Operatör Kullanıcı Arayüzü (GUI)**, **Donanım Anahtarlı (`OTOMATİK/MANUEL`) Manuel Kontrol Kilidi** ve **`<%20` Batarya Otomatik Şarj Kabiliyeti** görevlerini uçtan uca karşılayan modüler **ROS 2 Humble + Gazebo Fortress** çalışma alanıdır.

---

## 📚 Sunumlar, Raporlar ve Teknik Diyagramlar

### 1. Sunum ve Donanım Kontrol Raporu PDF Dosyaları (`docs/sunumlar/` & `docs/donanim/`)

| Kategori | Doküman Adı | Sayfa / Format | İçerik Özeti | Doğrudan GitHub Bağlantısı |
| :--- | :--- | :---: | :--- | :---: |
| **Mimari & Görev Sunumu** | `sistem_ve_gorev_sunumu.pdf` | 10 Slayt (16:9) | ROS 2 & Gazebo Fortress mimarisi, `tf2` ağacı, 11 görevin detaylı akışı, 8-durumlu görev makinesi, 7 kritik simülasyon/mantık hatası denetimi ve 4 terminalli başlatma kılavuzu | [📄 Sunumu Aç](./docs/sunumlar/sistem_ve_gorev_sunumu.pdf) |
| **Donanım & Uyumluluk Raporu** | `donanim_kontrol_listesi.pdf` | 8 Sayfa (16:9) | Şartname madde bazlı fiziksel donanım (BOM) eşleştirmesi, güç/enerji bütçesi, tork/devir hesapları, port/kablolama (`AWG`) tablosu ve 15 maddelik satın alma onay formu | [📋 Raporu Aç](./docs/donanim/donanim_kontrol_listesi.pdf) |

---

### 2. Teknik Mimari, Simülasyon ve Donanım Diyagramları (`docs/diyagramlar/`)

| No | Diyagram Başlığı | Dosya Yolu | Kapsadığı Teknik Detaylar | Doğrudan Bağlantı |
| :---: | :--- | :--- | :--- | :---: |
| **1** | **ROS 2 Humble & Gazebo Fortress Sistem Mimarisi** | `docs/diyagramlar/ros2_sistem_mimarisi.png` | 6 paketli yapı, `ros_gz_bridge`, `ign_ros2_control`, algılama, PLC ve GUI veri akışı | [🖼️ Diyagramı Aç](./docs/diyagramlar/ros2_sistem_mimarisi.png) |
| **2** | **`tf2` Koordinat Ağacı ve Araç/Palet Geometrisi** | `docs/diyagramlar/tf2_agaci_ve_arac_geometrisi.png` | `map->odom->base_footprint->base_link` ağacı, Şekil-2 palet cebi ve Şekil-3 ölçü doğrulaması | [🖼️ Diyagramı Aç](./docs/diyagramlar/tf2_agaci_ve_arac_geometrisi.png) |
| **3** | **8-Durumlu (`a..h`) Görev Durum Makinesi ve Kilitler** | `docs/diyagramlar/durum_makinesi_ve_guvenlik_kilitleri.png` | 8 zorunlu durum geçişi, `OTOMATİK/MANUEL` anahtar kilidi, E-Stop ve `<%20` otomatik şarj akışı | [🖼️ Diyagramı Aç](./docs/diyagramlar/durum_makinesi_ve_guvenlik_kilitleri.png) |
| **4** | **Fabrika Parkuru (`14m x 9m`) ve 23 Düğümlü Graf** | `docs/diyagramlar/fabrika_parkuru_ve_hibrit_navigasyon.png` | `START, CHARGER, D1..D6, q1..q9, A1..A3, B1..B3` haritası, `1.5m` şeritler ve Senaryo Adım 6 | [🖼️ Diyagramı Aç](./docs/diyagramlar/fabrika_parkuru_ve_hibrit_navigasyon.png) |
| **5** | **20 Hz Hibrit Kontrol Döngüsü ve Görüntü İşleme** | `docs/diyagramlar/hibrit_kontrol_ve_goruntu_isleme.png` | Koridor Cross-Track PID + `1.5m` HSV şerit takibi + `solvePnP` 3B QR konum ve tolerans başarımı | [🖼️ Diyagramı Aç](./docs/diyagramlar/hibrit_kontrol_ve_goruntu_isleme.png) |
| **6** | **Simülasyon ve Mantık Denetimi (7 Kritik Hata)** | `docs/diyagramlar/simulasyon_ve_mantik_denetim_matrisi.png` | Tespit edilip giderilen 7 kritik TF, fizik, kamera FOV, LiDAR ve durum makinesi hatası | [🖼️ Diyagramı Aç](./docs/diyagramlar/simulasyon_ve_mantik_denetim_matrisi.png) |
| **7** | **Donanım Güç Dağıtım ve Acil Stop Blok Şeması** | `docs/diyagramlar/donanim_guc_dagitim_ve_acil_stop.png` | `25.6V 20Ah LiFePO4`, `40A` Smart BMS, `80A` E-Stop kontaktörü, `100A` ideal şarj diyotu, `AWG` kesitleri | [🖼️ Diyagramı Aç](./docs/diyagramlar/donanim_guc_dagitim_ve_acil_stop.png) |
| **8** | **Sensör, Haberleşme ve Port Tahsisi Diyagramı** | `docs/diyagramlar/donanim_sensor_port_ve_haberlesme.png` | Mini-PC port haritası, STM32 yerli kontrol PCB opto-izolasyon yapısı ve Saha Wi-Fi 2-MAC mimarisi | [🖼️ Diyagramı Aç](./docs/diyagramlar/donanim_sensor_port_ve_haberlesme.png) |
| **9** | **Fiziksel Yerleşim, Kütle Merkezi (CoG) ve FOV** | `docs/diyagramlar/donanim_fiziksel_yerlesim_cog_ve_fov.png` | Üstten donanım yerleşimi, CoG devrilme dengesi, LiDAR $360^\circ$ ve şasi altı kamera FOV analizi | [🖼️ Diyagramı Aç](./docs/diyagramlar/donanim_fiziksel_yerlesim_cog_ve_fov.png) |

---

### 3. Teknik Diyagram Önizlemeleri

#### A) ROS 2 Humble & Gazebo Fortress Sistem, Node, Topic ve Servis Mimarisi
![ROS 2 Sistem Mimarisi](./docs/diyagramlar/ros2_sistem_mimarisi.png)

#### B) `tf2` Koordinat Çerçeveleri Ağacı ve Şekil-2 / Şekil-3 Fiziksel Uyum Şeması
![tf2 Ağacı ve Araç Geometrisi](./docs/diyagramlar/tf2_agaci_ve_arac_geometrisi.png)

#### C) Gazebo Fortress Fabrika Parkuru (`14m x 9m`), 23 Düğümlü Topolojik Graf ve Senaryo Adım 6
![Fabrika Parkuru ve Hibrit Navigasyon](./docs/diyagramlar/fabrika_parkuru_ve_hibrit_navigasyon.png)

#### D) 8-Durumlu (`a..h`) Görev Durum Makinesi, Anahtar Kilidi ve Otomatik Şarj (`<%20`) Akışı
![Durum Makinesi ve Güvenlik Kilitleri](./docs/diyagramlar/durum_makinesi_ve_guvenlik_kilitleri.png)

#### E) 20 Hz Hibrit Kontrol Döngüsü, Görüntü İşleme Boru Hattı ve Tolerans Başarımı
![Hibrit Kontrol ve Görüntü İşleme](./docs/diyagramlar/hibrit_kontrol_ve_goruntu_isleme.png)

#### F) Simülasyon ve Mantık Denetimi — Tespit Edilen 7 Kritik Hata ve Mühendislik Çözümleri
![Simülasyon ve Mantık Denetimi](./docs/diyagramlar/simulasyon_ve_mantik_denetim_matrisi.png)

#### G) Fiziksel Donanım Güç Dağıtım, Sensör/Port Bağlantı ve Yerleşim Şemaları
| Güç Dağıtım ve Acil Stop Şeması | Sensör, Port ve Haberleşme Şeması | Fiziksel Yerleşim, CoG ve FOV Şeması |
| :---: | :---: | :---: |
| ![Güç Dağıtım](./docs/diyagramlar/donanim_guc_dagitim_ve_acil_stop.png) | ![Sensör ve Port](./docs/diyagramlar/donanim_sensor_port_ve_haberlesme.png) | ![Fiziksel Yerleşim](./docs/diyagramlar/donanim_fiziksel_yerlesim_cog_ve_fov.png) |

---

## 📂 GitHub Depo Klasör Yapısı

```text
teknofest-2026-otonom-forklift/
├── .gitignore                                # ROS 2 build/, install/, log/, __pycache__/ dışlama kuralları
├── LICENSE                                   # Apache-2.0 Lisansı
├── README.md                                 # Proje teknik dokümantasyonu ve doğrudan erişim tabloları
├── docs/                                     # Ayrı klasörlenmiş sunumlar, donanım raporları ve diyagramlar
│   ├── sunumlar/
│   │   └── sistem_ve_gorev_sunumu.pdf        # 10 slaytlık sistem mimarisi ve görev anlatımı sunumu
│   ├── donanim/
│   │   └── donanim_kontrol_listesi.pdf       # 8 sayfalık donanım eşleştirme ve uyumluluk kontrol listesi
│   └── diyagramlar/
│       ├── ros2_sistem_mimarisi.png
│       ├── tf2_agaci_ve_arac_geometrisi.png
│       ├── durum_makinesi_ve_guvenlik_kilitleri.png
│       ├── fabrika_parkuru_ve_hibrit_navigasyon.png
│       ├── hibrit_kontrol_ve_goruntu_isleme.png
│       ├── simulasyon_ve_mantik_denetim_matrisi.png
│       ├── donanim_guc_dagitim_ve_acil_stop.png
│       ├── donanim_sensor_port_ve_haberlesme.png
│       └── donanim_fiziksel_yerlesim_cog_ve_fov.png
├── scripts/                                  # Tek komutla kurulum, derleme, klasörleme ve çalıştırma scriptleri
│   ├── install_dependencies.sh               # Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress paket kurulumu
│   ├── build_workspace.sh                    # colcon build --symlink-install ve paket doğrulaması
│   ├── organize_docs.sh                      # PDF ve görselleri alt klasörlere (sunumlar/donanim/diyagramlar) taşıma
│   ├── run_all_tmux.sh                       # 3 terminali tmux içinde 6sn ve 3sn gecikmeyle otomatik başlatma
│   └── verify_system.sh                      # Canlı node, topic, servis ve /robot/status doğrulama scripti
└── src/                                      # ROS 2 Humble Paketleri (6 Modüler Paket)
    ├── forklift_interfaces/                  # Özel .msg ve .srv tanımları (RobotStatus, QrDetection, PlcCommand, SetRoute)
    ├── forklift_description/                 # Şekil-2 & 3 uyumlu URDF/Xacro, ign_ros2_control ve RViz2 profili
    ├── forklift_gazebo/                      # Gazebo Fortress fabrika dünyası (teknofest_factory.sdf) ve ros_gz_bridge
    ├── forklift_perception/                  # OpenCV solvePnP 3B QR konum, 1.5m HSV şerit takibi ve LiDAR engel duruşu
    ├── forklift_control/                     # 8-durumlu görev makinesi, Dijkstra rota, PLC sunucu ve Tkinter GUI
    └── forklift_bringup/                     # sim_bringup, mapping_slam, mission_autonomy launch ve params.yaml
```

---

## ⚙️ Kurulum ve Derleme Adımları (`git clone` → `rosdep` → `colcon build`)

```bash
# 1) Depoyu klonlayın
git clone https://github.com/<KULLANICI_ADINIZ>/teknofest-2026-otonom-forklift.git ~/ros2_ws
cd ~/ros2_ws

# 2) Tüm APT ve rosdep bağımlılıklarını tek komutla kurun
chmod +x scripts/*.sh
./scripts/install_dependencies.sh

# 3) Çalışma alanını derleyin ve doğrulayın
./scripts/build_workspace.sh
source ~/ros2_ws/install/setup.bash
```

---

## 🚀 Çalıştırma Komutları — Terminallere Göre Ayrılmış

### Terminal 1 — Gazebo Fortress Simülasyonu, `ros_gz_bridge` ve `ros2_control` *(İlk Başlatılır)*
```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch forklift_bringup sim_bringup.launch.py
```

### Terminal 2 — 2D LiDAR Haritalama (`slam_toolbox`) ve `RViz2` *(Terminal 1'den 6 saniye sonra)*
```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch forklift_bringup mapping_slam.launch.py
```

### Terminal 3 — Algılama, Endüstriyel PLC, Hibrit Görev Makinesi ve Operatör GUI *(Terminal 2'den 3 saniye sonra)*
```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch forklift_bringup mission_autonomy.launch.py
```

### Terminal 4 — Canlı Sistem Doğrulama ve Şartname Senaryo Testleri
```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
./scripts/verify_system.sh
```
