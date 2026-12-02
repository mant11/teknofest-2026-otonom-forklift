#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TEKNOFEST 2026 Otonom Forklift - A, B, C, D, E, F Rastgele İstasyon & RF Görev Atayıcı

Her simülasyon açılışında:
- Yük alma istasyonları (A, B, C) sol bölgedeki 3 platform slotuna (L1, L2, L3) rastgele atanır.
  (Eski şartname dışı START_PICK / "YÜK-0" tamamen kaldırılmıştır.)
- Yük bırakma istasyonları (D, E, F) sağ bölgedeki 3 teslimat slotuna (R1, R2, R3) rastgele atanır.
- Her alım istasyonunun (A, B, C) RF etiketindeki hedef bırakma istasyonu (D, E, F) 1-1 rastgele eşlenir.
- İlk alım her zaman A istasyonundan başlar; forklift okuduğu RF verisine göre hedef bırakma
  istasyonunu dinamik olarak anlar ve doğrudan hedefe ilerler.
- Üretilen düzen SDF, RFID YAML ve çalışma zamanı layout dosyasına tutarlı biçimde yazılır.
"""

import os
import random
import re
import time
import yaml

RUNTIME_DIR = os.path.expanduser('~/.forklift_runtime')
ACTIVE_LAYOUT_PATH = os.path.join(RUNTIME_DIR, 'active_station_layout.yaml')
ACTIVE_RFID_PATH = os.path.join(RUNTIME_DIR, 'active_rfid_tags.yaml')
ACTIVE_WORLD_SDF_PATH = os.path.join(RUNTIME_DIR, 'teknofest_factory_active.sdf')

# Sol bölge 3 yük alma slotu (1.50 m renkli şeritli yanaşma cepleri)
PICKUP_SLOTS = {
    'L1': {
        'slot': 'L1',
        'qr': 'q2',
        'dock_x': -5.20,
        'dock_y': 2.50,
        'dock_yaw': -1.570796,
        'pallet_x': -5.20,
        'pallet_y': 3.28,
        'pallet_yaw': -1.570796,
    },
    'L2': {
        'slot': 'L2',
        'qr': 'q3',
        'dock_x': -3.60,
        'dock_y': 2.50,
        'dock_yaw': -1.570796,
        'pallet_x': -3.60,
        'pallet_y': 3.28,
        'pallet_yaw': -1.570796,
    },
    'L3': {
        'slot': 'L3',
        'qr': 'q4',
        'dock_x': -2.00,
        'dock_y': 2.50,
        'dock_yaw': -1.570796,
        'pallet_x': -2.00,
        'pallet_y': 3.28,
        'pallet_yaw': -1.570796,
    },
}

# Sağ bölge 3 yük bırakma slotu (1.50 m renkli şeritli teslimat cepleri)
DROPOFF_SLOTS = {
    'R1': {
        'slot': 'R1',
        'qr': 'q9',
        'dock_x': 5.20,
        'dock_y': 2.20,
        'dock_yaw': 3.141593,
        'pad_x': 5.95,
        'pad_y': 2.20,
    },
    'R2': {
        'slot': 'R2',
        'qr': 'q8',
        'dock_x': 5.20,
        'dock_y': -1.00,
        'dock_yaw': 3.141593,
        'pad_x': 5.95,
        'pad_y': -1.00,
    },
    'R3': {
        'slot': 'R3',
        'qr': 'q7',
        'dock_x': 5.20,
        'dock_y': -3.20,
        'dock_yaw': 3.141593,
        'pad_x': 5.95,
        'pad_y': -3.20,
    },
}


def build_random_layout(seed=None) -> dict:
    """Her çağrıda A, B, C, D, E, F istasyon konumları ve RF teslimat hedeflerini rastgele üretir."""
    if seed is None:
        seed = int.from_bytes(os.urandom(4), 'little')
    rng = random.Random(seed)

    pickup_names = ['A', 'B', 'C']
    dropoff_names = ['D', 'E', 'F']

    pickup_slot_keys = list(PICKUP_SLOTS.keys())
    dropoff_slot_keys = list(DROPOFF_SLOTS.keys())
    rng.shuffle(pickup_slot_keys)
    rng.shuffle(dropoff_slot_keys)

    target_order = list(dropoff_names)
    rng.shuffle(target_order)

    # Her simülasyon açılışında benzersiz yük/eşleşme kodları üret (sabit ezber yerine RF eşleştirme)
    match_pool = [f'KOD-{rng.randint(100, 999)}' for _ in range(3)]
    while len(set(match_pool)) < 3:
        match_pool = [f'KOD-{rng.randint(100, 999)}' for _ in range(3)]

    stations = {}
    assignments = {}
    for idx, st_name in enumerate(pickup_names):
        s_key = pickup_slot_keys[idx]
        slot = dict(PICKUP_SLOTS[s_key])
        target_st = target_order[idx]
        next_pickup = pickup_names[idx + 1] if (idx + 1) < len(pickup_names) else 'START'
        match_code = match_pool[idx]
        cargo_code = f'YUK-{st_name}-{rng.randint(10, 99)}'
        stations[st_name] = {
            'name': st_name,
            'role': 'pickup',
            'slot': s_key,
            'qr': slot['qr'],
            'dock_x': slot['dock_x'],
            'dock_y': slot['dock_y'],
            'dock_yaw': slot['dock_yaw'],
            'pad_x': slot['pallet_x'],
            'pad_y': slot['pallet_y'],
            'pallet_x': slot['pallet_x'],
            'pallet_y': slot['pallet_y'],
            'pallet_yaw': slot['pallet_yaw'],
            'pallet': f'pallet_{st_name}',
            'rfid_tag': f'RFID-ST-{st_name}',
            'cargo_code': cargo_code,
            'match_code': match_code,
            'priority': idx + 1,
            'target_station': target_st,
            'next_pickup': next_pickup,
        }
        assignments[st_name] = target_st

    for idx, st_name in enumerate(dropoff_names):
        s_key = dropoff_slot_keys[idx]
        slot = dict(DROPOFF_SLOTS[s_key])
        source_st = [p for p, d in assignments.items() if d == st_name][0]
        src_st_obj = stations[source_st]
        src_idx = pickup_names.index(source_st)
        next_pickup = pickup_names[src_idx + 1] if (src_idx + 1) < len(pickup_names) else 'START'
        stations[st_name] = {
            'name': st_name,
            'role': 'dropoff',
            'slot': s_key,
            'qr': slot['qr'],
            'dock_x': slot['dock_x'],
            'dock_y': slot['dock_y'],
            'dock_yaw': slot['dock_yaw'],
            'pad_x': slot['pad_x'],
            'pad_y': slot['pad_y'],
            'rfid_tag': f'RFID-ST-{st_name}',
            'cargo_code': src_st_obj['cargo_code'],
            'match_code': src_st_obj['match_code'],
            'priority': src_st_obj['priority'],
            'expected_from': source_st,
            'next_pickup': next_pickup,
        }

    return {
        'seed': int(seed),
        'generated_at': time.strftime('%Y-%m-%d %H:%M:%S'),
        'pickup_order': list(pickup_names),  # İlk alım her zaman A -> B -> C
        'assignments': assignments,          # {'A': 'E', 'B': 'D', 'C': 'F'} gibi
        'stations': stations,
    }


def build_rfid_tags_payload(layout: dict) -> dict:
    """Layout'a birebir uyumlu RFID etiket kataloğunu oluşturur."""
    stations = layout['stations']
    tags = [
        {
            'tag_id': 'RFID-START-DISPATCH',
            'station': 'START',
            'slot': 'START',
            'role': 'dispatch',
            'target_station': 'SCAN_L1',
            'next_pickup': 'SCAN_L1',
            'cargo_code': '',
            'match_code': 'DISPATCH',
            'priority': 0,
            'load_kg': 0.0,
            'cargo_desc': 'Başlangıç RF: Boş keşif taraması başlat (L1-L3 -> Kapı -> R1-R3)',
            'x': -5.20,
            'y': -2.15,
        }
    ]
    for st_name in ('A', 'B', 'C'):
        st = stations[st_name]
        tags.append({
            'tag_id': st['rfid_tag'],
            'station': st_name,
            'slot': st['slot'],
            'role': 'pickup',
            'pallet': st['pallet'],
            'cargo_code': st.get('cargo_code', f'YUK-{st_name}'),
            'match_code': st.get('match_code', f'KOD-{st_name}'),
            'priority': int(st.get('priority', 1)),
            'target_station': '',
            'next_pickup': '',
            'load_kg': 75.0,
            'cargo_desc': (
                f'75 kg ({st.get("cargo_code", st["pallet"])}) | Slot: {st["slot"]} | '
                f'Eşleşme: {st.get("match_code", "-")} | Öncelik: P{st.get("priority", 1)}'
            ),
            # y=2.20 hem boş ileri tarama (y=1.95) hem geri yanaşma (y=2.50) menzilindedir
            'x': st['dock_x'],
            'y': 2.20,
        })
    for st_name in ('D', 'E', 'F'):
        st = stations[st_name]
        tags.append({
            'tag_id': st['rfid_tag'],
            'station': st_name,
            'slot': st['slot'],
            'role': 'dropoff',
            'cargo_code': st.get('cargo_code', ''),
            'match_code': st.get('match_code', ''),
            'priority': int(st.get('priority', 1)),
            'target_station': st_name,
            'next_pickup': '',
            'load_kg': 0.0,
            'cargo_desc': (
                f'Teslim Alanı {st_name} ({st["slot"]}) | Eşleşme: {st.get("match_code", "-")} | '
                f'Yük Kodu: {st.get("cargo_code", "-")}'
            ),
            # x=4.90 hem boş ileri tarama (x=4.65) hem geri yanaşma (x=5.20) menzilindedir
            'x': 4.90,
            'y': st['dock_y'],
        })
    return {
        'seed': layout['seed'],
        'generated_at': layout['generated_at'],
        'tags': tags,
    }


def patch_world_sdf_with_layout(template_sdf_path: str, output_sdf_path: str, layout: dict) -> str:
    """Şablon SDF içindeki pallet_A, pallet_B, pallet_C konumlarını rastgele A, B, C slotlarına yerleştirir."""
    with open(template_sdf_path, 'r', encoding='utf-8') as f:
        sdf_text = f.read()

    for st_name in ('A', 'B', 'C'):
        st = layout['stations'][st_name]
        model_name = f'pallet_{st_name}'
        new_pose = f'<pose>{st["pallet_x"]:.3f} {st["pallet_y"]:.3f} 0.0 0 0 {st["pallet_yaw"]:.6f}</pose>'
        pattern = rf'(<model\s+name="{model_name}">\s*)<pose>[^<]*</pose>'
        sdf_text, count = re.subn(pattern, rf'\1{new_pose}', sdf_text, count=1)
        if count == 0:
            raise RuntimeError(f'SDF içinde {model_name} modeli bulunamadı ({template_sdf_path})')

    os.makedirs(os.path.dirname(output_sdf_path), exist_ok=True)
    with open(output_sdf_path, 'w', encoding='utf-8') as f:
        f.write(sdf_text)
    return output_sdf_path


def generate_and_write_random_layout(template_sdf_path: str = '', seed=None) -> dict:
    """Rastgele A-F düzeni üretir; layout YAML, RFID YAML ve istenirse aktif SDF dosyasını yazar."""
    os.makedirs(RUNTIME_DIR, exist_ok=True)
    layout = build_random_layout(seed=seed)

    with open(ACTIVE_LAYOUT_PATH, 'w', encoding='utf-8') as f:
        yaml.safe_dump(layout, f, allow_unicode=True, sort_keys=False)

    rfid_payload = build_rfid_tags_payload(layout)
    with open(ACTIVE_RFID_PATH, 'w', encoding='utf-8') as f:
        yaml.safe_dump(rfid_payload, f, allow_unicode=True, sort_keys=False)

    if template_sdf_path and os.path.isfile(template_sdf_path):
        patch_world_sdf_with_layout(template_sdf_path, ACTIVE_WORLD_SDF_PATH, layout)

    return layout


def load_active_layout() -> dict:
    """Aktif çalışma zamanı layout dosyasını okur; yoksa yeni bir rastgele düzen oluşturur."""
    if os.path.isfile(ACTIVE_LAYOUT_PATH):
        try:
            with open(ACTIVE_LAYOUT_PATH, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
            if isinstance(data, dict) and 'stations' in data and all(k in data['stations'] for k in ('A', 'B', 'C', 'D', 'E', 'F')):
                return data
        except Exception:
            pass
    return generate_and_write_random_layout()


def format_layout_summary(layout: dict) -> str:
    st = layout.get('stations', {})
    pick_parts = [f'{k}@{st[k]["slot"]}({st[k]["dock_x"]:.1f},{st[k]["dock_y"]:.1f})->{st[k]["target_station"]}' for k in ('A', 'B', 'C') if k in st]
    drop_parts = [f'{k}@{st[k]["slot"]}({st[k]["dock_x"]:.1f},{st[k]["dock_y"]:.1f})' for k in ('D', 'E', 'F') if k in st]
    return f'Seed={layout.get("seed")} | Alım(A-C): {", ".join(pick_parts)} | Bırakma(D-F): {", ".join(drop_parts)}'
