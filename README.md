# TEKNOFEST 2026 — Sanayide Robotik Uygulamalar Yarışması | Otonom Forklift ROS 2 Humble & Gazebo Fortress Altyapısı

![Ubuntu 22.04.5 LTS](https://img.shields.io/badge/OS-Ubuntu_22.04.5_LTS-E95420?logo=ubuntu&logoColor=white)
![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble_Hawksbill-22314E?logo=ros&logoColor=white)
![Gazebo Fortress](https://img.shields.io/badge/Gazebo-Fortress_(Ignition)-F58220)
![License Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)

Bu depo, **TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması** kapsamındaki otonom forklift sisteminin modüler **ROS 2 Humble + Gazebo Fortress** yazılım, simülasyon, algılama, görev yönetimi ve canlı izleme altyapısını içerir.

---

## Sistemin Temel Yetenekleri

- **75 kg Yük ve 48V Güç Mimarisi:** 180 kg karşı ağırlıklı şasi üzerinde **75 kg** (50 kg yük + 25 kg platform) kaldırma kapasitesi, **48V LiFePO4** batarya telemetrisi ve Şekil-2 / Şekil-3 ölçü uyumu.
- **Merkezi Kamera Direği (Üst-Ön + Arka Geniş Kadraj):** Gövde orta yatay ekseninde (`x=0.14 m, y=0.00 m`) şasi tavanından `+0.45 m` yukarıda konumlanan merkezi çubuk üzerinde **86° yatay FOV üst-ön kamera** ve **93° yatay FOV arka çatal/yük kamerası** yer alır. Yanaşma, yük alma ve yük bırakma aşamalarında saat + `(X, Y)` konum damgalı **`[ÖN+ARKA]` bölünmüş ekran H.264** video kaydı alır; boş sürüş ve bekleme anlarında kameraları otomatik kapatır.
- **Gizli A-F Boş RF Keşfi ve Çalışma Anında Dinamik Eşleştirme:** Her başlatmada `L1–L3` alım ve `R1–R3` teslim slotlarına `A–F` harfleri ve eşleşme kodları (`match_code`) rastgele atanır; canlı panelde okunana kadar `?` olarak gizlenir. Araç yüksüzken önce sol slotları (`SCAN_L1 → L2 → L3`), ardından PLC kontrollü kapıdan geçip sağ slotları (`SCAN_R1 → R2 → R3`) tarar ve okunan RF etiketlerinden 3'lü dağıtım rotasını çalışma anında dinamik olarak oluşturur.
- **İki Kademeli Sönümlü / Düşük Salınımlı Bırakma:** Teslimat yanaşmasında mesafe bazlı kademeli yavaşlama, duruş sonrası kısa şasi sönümleme beklemesi (`0.18 sn`), iki aşamalı yük boşaltmalı (`payload_blend` + `carriage_blend`) yumuşak çatal inişi ve salınımsız düz geri çekilme uygulanır.
- **Değişmez Güvenlik Kilitleri:**
  - **Yüklü Acil Stop Çatal Kilidi:** 75 kg yük yüksekteyken Acil Stop aktif edildiğinde tahrik anında durur ve çatal **0.00 cm düşüş** ile konumunda kilitlenir.
  - **0.18 m Ön LiDAR Emniyet Duruşu ve 15 sn Engel Bypass:** `0.18 m` minimum geçerli menzil, `0.28 m` sert duruş, `0.55 m` koridor duruşu ve `2.60 m` erken yavaşlama; engel durumunda periyodik ikaz sesi + ön kamera bildirimi ve 15 sn sonra geniş yan koridordan güvenli dolaşma.
  - **Donanım Mod Anahtarı (`OTOMATİK / MANUEL`):** Otomatik modda tüm manuel sürüş ve çatal komutları kilitlidir.
- **10 sn İşsizlik & `<%20` Otomatik Şarj:** Tüm teslimatlar tamamlanıp `START` noktasında 10 saniye yeni görev gelmediğinde (veya batarya `%20` altına indiğinde) araç otomatik olarak `CHARGER (-6.15, -2.15)` istasyonuna gider ve canlı panelde **`Şarj oluyor`** durumu ile dolumu `%100`'e kadar gösterir.
- **Canlı Web İzleme Paneli (`http://localhost:8085`) ve Masaüstü Tek Tık Başlatıcı:** Masaüstündeki `tıkla.desktop` kısayolu (veya `./scripts/launch_sim_and_dashboard.sh`) simülasyonu, görev düğümlerini ve tarayıcıda canlı paneli otomatik başlatır.

---

## Sunumlar, Raporlar ve Teknik Diyagramlar

### 1. Sunum ve Donanım Kontrol Raporu PDF Dosyaları (`docs/sunumlar/` & `docs/donanim/`)

| Kategori | Doküman Adı | Sayfa / Format | İçerik Özeti | Bağlantı |
| :--- | :--- | :---: | :--- | :---: |
| **Mimari & Görev Sunumu** | `sistem_ve_gorev_sunumu.pdf` | 10 Slayt (16:9) | ROS 2 & Gazebo Fortress mimarisi, gizli A-F boş RF keşfi, merkezi kamera direği, iki kademeli sönümlü bırakma, güvenlik kilitleri, 10 sn otomatik şarj, tek tık başlatıcı ve doğrulama matrisi | [Sunumu Aç](./docs/sunumlar/sistem_ve_gorev_sunumu.pdf) |
| **Donanım & Uyumluluk Raporu** | `donanim_kontrol_listesi.pdf` | 8 Sayfa (16:9) | Şartname madde bazlı donanım eşleştirmesi, 48V güç/enerji bütçesi, 75 kg tork/kaldırma hesabı, merkezi direk kamera & RFID port haritası, BOM ve saha onay formu | [Raporu Aç](./docs/donanim/donanim_kontrol_listesi.pdf) |

---

### 2. Teknik Mimari, Görev ve Donanım Diyagramları (`docs/diyagramlar/`)

| No | Diyagram Başlığı | Dosya Yolu | Kapsadığı Teknik Detaylar | Bağlantı |
| :---: | :--- | :--- | :--- | :---: |
| **1** | **ROS 2 Humble & Gazebo Fortress Sistem Mimarisi** | `docs/diyagramlar/ros2_sistem_mimarisi.png` | 8 paketli yapı, `ros_gz_bridge`, `gz_ros2_control`, RF/LiDAR/QR algılama, PLC, Web Panel (`:8085`) ve masaüstü başlatıcı | [Diyagramı Aç](./docs/diyagramlar/ros2_sistem_mimarisi.png) |
| **2** | **`tf2` Koordinat Ağacı ve Merkezi Kamera Direği** | `docs/diyagramlar/tf2_agaci_ve_arac_geometrisi.png` | `map->odom->base_footprint->base_link` ağacı, merkezi kamera çubuğu (86° ön / 93° arka), alt kamera ve 75 kg yük geometrisi | [Diyagramı Aç](./docs/diyagramlar/tf2_agaci_ve_arac_geometrisi.png) |
| **3** | **Fabrika Parkuru (`14m x 9m`) ve Gizli A-F RF Haritası** | `docs/diyagramlar/fabrika_parkuru_ve_hibrit_navigasyon.png` | `START`, `CHARGER`, `D1..D6`, `q1..q9`, `L1..L3` / `R1..R3` gizli slotlar, PLC kapı ve 5 aşamalı görev akışı | [Diyagramı Aç](./docs/diyagramlar/fabrika_parkuru_ve_hibrit_navigasyon.png) |
| **4** | **8-Durumlu (`a..h`) Durum Makinesi ve Güvenlik Kilitleri** | `docs/diyagramlar/durum_makinesi_ve_guvenlik_kilitleri.png` | 8 zorunlu durum, yüklü E-Stop `0.00 cm` kilidi, `0.18 m` ön LiDAR + 15 sn bypass, mod anahtarı ve 10 sn / `<%20` otomatik şarj | [Diyagramı Aç](./docs/diyagramlar/durum_makinesi_ve_guvenlik_kilitleri.png) |
| **5** | **20 Hz Hibrit Kontrol, Çift Kamera ve Sönümlü Bırakma** | `docs/diyagramlar/hibrit_kontrol_ve_goruntu_isleme.png` | Koridor CTE PID, `1.5 m` HSV şerit + `solvePnP` QR, `[ÖN+ARKA]` H.264 split kayıt ve iki kademeli sönümlü bırakma grafiği | [Diyagramı Aç](./docs/diyagramlar/hibrit_kontrol_ve_goruntu_isleme.png) |
| **6** | **Gizli A-F Boş RF Keşfi, Dinamik Eşleştirme ve Panel Akışı** | `docs/diyagramlar/rf_kesif_ve_guvenlik_mimarisi.png` | Rastgele gizli başlangıç (`?`), yüksüz tarama, çalışma anında `match_code` eşleştirme, canlı panel bileşenleri ve masaüstü başlatıcı | [Diyagramı Aç](./docs/diyagramlar/rf_kesif_ve_guvenlik_mimarisi.png) |
| **7** | **48V Donanım Güç Dağıtım ve Acil Stop Blok Şeması** | `docs/diyagramlar/donanim_guc_dagitim_ve_acil_stop.png` | `48V 20Ah LiFePO4`, Smart BMS, `80A` çift kanallı Acil Stop kontaktörü, çatal fren kilidi ve `100A` ideal şarj diyotu | [Diyagramı Aç](./docs/diyagramlar/donanim_guc_dagitim_ve_acil_stop.png) |
| **8** | **Sensör, RFID, Çift Kamera ve Haberleşme Port Mimarisi** | `docs/diyagramlar/donanim_sensor_port_ve_haberlesme.png` | Mini-PC port haritası, merkezi direk kameralar, RFID okuyucu, STM32 izole kontrol PCB, PLC TCP:5020 ve Web Panel `:8085` | [Diyagramı Aç](./docs/diyagramlar/donanim_sensor_port_ve_haberlesme.png) |
| **9** | **Fiziksel Yerleşim, 75 kg Kütle Merkezi (CoG) ve FOV** | `docs/diyagramlar/donanim_fiziksel_yerlesim_cog_ve_fov.png` | Üstten donanım yerleşimi, 180 kg şasi + 75 kg yük CoG dengesi, `0.18 m` LiDAR zonu ve 3-kamera görüş alanları | [Diyagramı Aç](./docs/diyagramlar/donanim_fiziksel_yerlesim_cog_ve_fov.png) |

---

### 3. Teknik Diyagram Önizlemeleri

#### A) ROS 2 Humble & Gazebo Fortress Sistem Mimarisi
![ROS 2 Sistem Mimarisi](./docs/diyagramlar/ros2_sistem_mimarisi.png)

#### B) `tf2` Koordinat Çerçeveleri Ağacı ve Merkezi Kamera Direği
![tf2 Ağacı ve Araç Geometrisi](./docs/diyagramlar/tf2_agaci_ve_arac_geometrisi.png)

#### C) Fabrika Parkuru (`14m x 9m`), Fiziksel Slotlar ve Gizli A-F RF Keşif Akışı
![Fabrika Parkuru ve Hibrit Navigasyon](./docs/diyagramlar/fabrika_parkuru_ve_hibrit_navigasyon.png)

#### D) 8-Durumlu (`a..h`) Görev Durum Makinesi, Güvenlik Kilitleri ve Otomatik Şarj
![Durum Makinesi ve Güvenlik Kilitleri](./docs/diyagramlar/durum_makinesi_ve_guvenlik_kilitleri.png)

#### E) 20 Hz Hibrit Kontrol, Merkezi Direk Çift Kamera ve İki Kademeli Sönümlü Bırakma
![Hibrit Kontrol ve Görüntü İşleme](./docs/diyagramlar/hibrit_kontrol_ve_goruntu_isleme.png)

#### F) Gizli A-F Boş RF Keşfi, Dinamik Eşleştirme ve Canlı Panel Akışı
![RF Keşif ve Canlı Panel Mimarisi](./docs/diyagramlar/rf_kesif_ve_guvenlik_mimarisi.png)

#### G) Fiziksel Donanım Güç Dağıtım, Sensör/Port ve Yerleşim Şemaları
| 48V Güç Dağıtım ve Acil Stop | Sensör, RFID ve Port Mimarisi | Fiziksel Yerleşim, CoG ve FOV |
| :---: | :---: | :---: |
| ![Güç Dağıtım](./docs/diyagramlar/donanim_guc_dagitim_ve_acil_stop.png) | ![Sensör ve Port](./docs/diyagramlar/donanim_sensor_port_ve_haberlesme.png) | ![Fiziksel Yerleşim](./docs/diyagramlar/donanim_fiziksel_yerlesim_cog_ve_fov.png) |

---

## Depo Klasör Yapısı

```text
teknofest-2026-otonom-forklift/
├── LICENSE                                   # Apache-2.0 Lisansı
├── README.md                                 # Sistem teknik dokümantasyonu ve çalıştırma kılavuzu
├── docs/
│   ├── sunumlar/
│   │   └── sistem_ve_gorev_sunumu.pdf        # 10 slaytlık sistem mimarisi ve görev sunumu
│   ├── donanim/
│   │   └── donanim_kontrol_listesi.pdf       # 8 sayfalık donanım eşleştirme ve onay raporu
│   └── diyagramlar/
│       ├── ros2_sistem_mimarisi.png
│       ├── tf2_agaci_ve_arac_geometrisi.png
│       ├── fabrika_parkuru_ve_hibrit_navigasyon.png
│       ├── durum_makinesi_ve_guvenlik_kilitleri.png
│       ├── hibrit_kontrol_ve_goruntu_isleme.png
│       ├── rf_kesif_ve_guvenlik_mimarisi.png
│       ├── donanim_guc_dagitim_ve_acil_stop.png
│       ├── donanim_sensor_port_ve_haberlesme.png
│       └── donanim_fiziksel_yerlesim_cog_ve_fov.png
├── scripts/
│   ├── launch_sim_and_dashboard.sh           # Tek tıkla simülasyon + görev + canlı panel başlatıcı
│   ├── build_workspace.sh                    # colcon build --symlink-install ve paket doğrulaması
│   ├── install_dependencies.sh               # Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress kurulumu
│   ├── run_all_tmux.sh                       # Tmux ile sıralı başlatma
│   ├── verify_system.sh                      # Canlı düğüm, topic, servis ve /robot/status doğrulaması
│   └── organize_docs.sh                      # Doküman ve diyagram klasörleme yardımcısı
└── src/                                      # ROS 2 Humble Paketleri (8 Paket)
    ├── forklift_interfaces/                  # Özel .msg ve .srv tanımları (RobotStatus, QrDetection, RfidDetection, PlcCommand, SetRoute)
    ├── forklift_description/                 # URDF/Xacro, merkezi kamera direği, 75 kg çatal, gz_ros2_control ve RViz2 profili
    ├── forklift_gazebo/                      # Gazebo Fortress fabrika parkuru (teknofest_factory.sdf) ve ros_gz_bridge
    ├── forklift_perception/                  # QR/şerit algılama, 0.18 m LiDAR engel monitörü, RFID haritalayıcı, canlı harita ve güvenlik denetçisi
    ├── forklift_control/                     # Hibrit görev makinesi, topoloji, navigasyon geometrisi, A-F randomizer, PLC sunucu ve Web Panel (:8085)
    ├── forklift_bringup/                     # sim_bringup, mapping_slam, mission_autonomy launch ve YAML yapılandırmaları
    ├── ika_kontrol/                          # Yardımcı motor test düğümü ve test dünyası
    └── sanayi_load_sim/                      # 75 kg (50 kg yük + 25 kg platform) yük/platform URDF modeli
```

---

## Kurulum ve Derleme

```bash
# 1) Bağımlılıkları kurun (ilk kurulumda)
chmod +x scripts/*.sh
./scripts/install_dependencies.sh

# 2) Kaynak paketleri ~/ros2_ws/src ile senkronize edip derleyin
rsync -a --delete src/ ~/ros2_ws/src/
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source ~/ros2_ws/install/setup.bash
```

---

## Çalıştırma Yöntemleri

### 1. Tek Tıkla Başlatma (Önerilen)
Masaüstündeki **`tıkla.desktop`** kısayoluna çift tıklayarak veya terminalden aşağıdaki komutu çalıştırarak Gazebo simülasyonu, görev/RF/güvenlik düğümleri ve tarayıcıda **`http://localhost:8085`** canlı izleme paneli otomatik başlatılır:

```bash
./scripts/launch_sim_and_dashboard.sh
```

### 2. Ayrı Terminallerle Başlatma

#### Terminal 1 — Gazebo Fortress, `ros_gz_bridge` ve `ros2_control`
```bash
cd ~/ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch forklift_bringup sim_bringup.launch.py
```

#### Terminal 2 — Algılama, RF Keşif, PLC, Görev Makinesi ve Web Panel (`:8085`)
```bash
cd ~/ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch forklift_bringup mission_autonomy.launch.py
```

#### Terminal 3 — Canlı İzleme Paneli ve Sistem Doğrulama
```bash
xdg-open http://localhost:8085 || true
./scripts/verify_system.sh
```
