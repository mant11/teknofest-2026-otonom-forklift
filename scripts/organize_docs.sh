#!/usr/bin/env bash
# =============================================================================
# TEKNOFEST 2026 Sanayide Robotik Uygulamalar Yarışması
# Sunum PDF'leri, Donanım Kontrol Raporu ve Diyagram Görsellerini Klasörleme Scripti
# =============================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")"
cd "$WS_DIR"

mkdir -p docs/sunumlar docs/donanim docs/diyagramlar

# Eski isimlerle indirilmiş dosyalar varsa otomatik olarak ASCII küçük harf yapısına taşı
[ -f "docs/TEKNOFEST_2026_Otonom_Forklift_Mimari_ve_Gorev_Sunumu.pdf" ] && \
  mv -f "docs/TEKNOFEST_2026_Otonom_Forklift_Mimari_ve_Gorev_Sunumu.pdf" "docs/sunumlar/sistem_ve_gorev_sunumu.pdf"

[ -f "TEKNOFEST_2026_Otonom_Forklift_Mimari_ve_Gorev_Sunumu.pdf" ] && \
  mv -f "TEKNOFEST_2026_Otonom_Forklift_Mimari_ve_Gorev_Sunumu.pdf" "docs/sunumlar/sistem_ve_gorev_sunumu.pdf"

[ -f "docs/TEKNOFEST_2026_Donanim_Eslestirme_ve_Uyumluluk_Kontrol_Listesi.pdf" ] && \
  mv -f "docs/TEKNOFEST_2026_Donanim_Eslestirme_ve_Uyumluluk_Kontrol_Listesi.pdf" "docs/donanim/donanim_kontrol_listesi.pdf"

[ -f "TEKNOFEST_2026_Donanim_Eslestirme_ve_Uyumluluk_Kontrol_Listesi.pdf" ] && \
  mv -f "TEKNOFEST_2026_Donanim_Eslestirme_ve_Uyumluluk_Kontrol_Listesi.pdf" "docs/donanim/donanim_kontrol_listesi.pdf"

[ -f "docs/fig1_ros2_architecture.png" ] && mv -f "docs/fig1_ros2_architecture.png" "docs/diyagramlar/ros2_sistem_mimarisi.png"
[ -f "docs/fig2_tf2_and_vehicle_geometry.png" ] && mv -f "docs/fig2_tf2_and_vehicle_geometry.png" "docs/diyagramlar/tf2_agaci_ve_arac_geometrisi.png"
[ -f "docs/fig3_state_machine_and_interlocks.png" ] && mv -f "docs/fig3_state_machine_and_interlocks.png" "docs/diyagramlar/durum_makinesi_ve_guvenlik_kilitleri.png"
[ -f "docs/fig4_factory_arena_and_hybrid_nav.png" ] && mv -f "docs/fig4_factory_arena_and_hybrid_nav.png" "docs/diyagramlar/fabrika_parkuru_ve_hibrit_navigasyon.png"
[ -f "docs/fig5_control_loop_and_perception.png" ] && mv -f "docs/fig5_control_loop_and_perception.png" "docs/diyagramlar/hibrit_kontrol_ve_goruntu_isleme.png"
[ -f "docs/fig6_rf_safety_architecture.png" ] && mv -f "docs/fig6_rf_safety_architecture.png" "docs/diyagramlar/rf_kesif_ve_guvenlik_mimarisi.png"
[ -f "docs/hw_fig1_power_distribution.png" ] && mv -f "docs/hw_fig1_power_distribution.png" "docs/diyagramlar/donanim_guc_dagitim_ve_acil_stop.png"
[ -f "docs/hw_fig2_sensor_control_wiring.png" ] && mv -f "docs/hw_fig2_sensor_control_wiring.png" "docs/diyagramlar/donanim_sensor_port_ve_haberlesme.png"
[ -f "docs/hw_fig3_physical_layout_compatibility.png" ] && mv -f "docs/hw_fig3_physical_layout_compatibility.png" "docs/diyagramlar/donanim_fiziksel_yerlesim_cog_ve_fov.png"

echo "=== [DOĞRULAMA] docs/ Alt Klasörleri ve Dosya Boyutları ==="
ls -lh docs/sunumlar/ docs/donanim/ docs/diyagramlar/
