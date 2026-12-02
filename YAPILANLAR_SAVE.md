# TEKNOFEST 2026 Otonom Forklift - Save Ozeti (2026-12-02)

## Tamamlanan Adimlar
- 8 ROS 2 paketi ~/ros2_ws/src ile senkronize edildi ve derlendi.
- 75 kg (50 kg yuk + 25 kg platform) yuk kapasitesi, on RGB kamera ve 48V elektriksel telemetri eklendi.
- A-B-C-D istasyon akisi, RFID istasyon dogrulamasi ve ceza denetcisi (/safety/penalties) entegre edildi.
- 15 sn engel bekleme, ikaz sesi, kamera engel bildirimi ve etrafindan dolasma (bypass) dogrulandi.
- Yuklu E-Stop catal kilidi (0.00 cm dusus) ve 0.18 m on LiDAR koruma korundu.
- "Engeli Kaldir" sonrasi sahne/panel temizligi, bypass iptali, ileri dugum projeksiyonu ve yumusak hiz rampasi eklendi (commit d9eb40e).
- Web kontrol paneli: http://localhost:8085 (veya http://192.168.0.47:8085).

## Bekleyen / Siradaki Isler
- Engeli daha erken/uzaktan algilama ve arkasına gecmeden genis yan koridordan dolasma.
- Birden fazla engelin ayni anda kalmasi ve 3. kutu (pallet_A3) akisinin eksiksiz isletilmesi.
- Kutu yanasma/alma/birakmada saat + konum yazan video kaydi, bosta kamera kapatma ve panelde ayri "video paketi" olarak gosterilmemesi.
