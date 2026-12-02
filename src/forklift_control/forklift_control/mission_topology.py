#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Parkur düğüm grafiği, fiziksel slot geometrisi (L1-L3 / R1-R3) ve
Dijkstra en kısa yol hesaplayıcı.

A-F harfleri başlangıçta topolojiye sabit yazılmaz; yalnızca fiziksel slotlar ve
RF tarama noktaları tanımlanır. Harfler araç boşken RF taradıkça bağlanır.
"""

import heapq
import math


RIGHT_ZONE_NODES = {
    'q6', 'D4', 'D5', 'q9', 'q8', 'D6', 'q7',
    'SCAN_R1', 'SCAN_R2', 'SCAN_R3', 'R1', 'R2', 'R3',
    'D', 'E', 'F', 'B1', 'B2', 'B3',
}

# Fiziksel alım (L1-L3) ve teslim (R1-R3) bölmelerinin koordinatları.
# Tarama noktaları (scan_y=1.75 / scan_x=4.45) 180 derece dönüşte çatal açıklığını korur.
SLOT_GEOMETRY = {
    'L1': {'role': 'pickup',  'qr': 'q2', 'scan_node': 'SCAN_L1', 'scan_x': -5.20, 'scan_y':  1.75, 'scan_yaw':  1.570796, 'dock_x': -5.20, 'dock_y':  2.50, 'dock_yaw': -1.570796, 'pad_x': -5.20, 'pad_y':  3.28},
    'L2': {'role': 'pickup',  'qr': 'q3', 'scan_node': 'SCAN_L2', 'scan_x': -3.60, 'scan_y':  1.75, 'scan_yaw':  1.570796, 'dock_x': -3.60, 'dock_y':  2.50, 'dock_yaw': -1.570796, 'pad_x': -3.60, 'pad_y':  3.28},
    'L3': {'role': 'pickup',  'qr': 'q4', 'scan_node': 'SCAN_L3', 'scan_x': -2.00, 'scan_y':  1.75, 'scan_yaw':  1.570796, 'dock_x': -2.00, 'dock_y':  2.50, 'dock_yaw': -1.570796, 'pad_x': -2.00, 'pad_y':  3.28},
    'R1': {'role': 'dropoff', 'qr': 'q9', 'scan_node': 'SCAN_R1', 'scan_x':  4.45, 'scan_y':  2.20, 'scan_yaw':  0.000000, 'dock_x':  5.20, 'dock_y':  2.20, 'dock_yaw':  3.141593, 'pad_x':  5.95, 'pad_y':  2.20},
    'R2': {'role': 'dropoff', 'qr': 'q8', 'scan_node': 'SCAN_R2', 'scan_x':  4.45, 'scan_y': -1.00, 'scan_yaw':  0.000000, 'dock_x':  5.20, 'dock_y': -1.00, 'dock_yaw':  3.141593, 'pad_x':  5.95, 'pad_y': -1.00},
    'R3': {'role': 'dropoff', 'qr': 'q7', 'scan_node': 'SCAN_R3', 'scan_x':  4.45, 'scan_y': -3.20, 'scan_yaw':  0.000000, 'dock_x':  5.20, 'dock_y': -3.20, 'dock_yaw':  3.141593, 'pad_x':  5.95, 'pad_y': -3.20},
}


def build_base_topology():
    """Başlangıç parkur grafiğini (düğümler, kenarlar, geri yanaşma segmentleri) oluşturur."""
    nodes = {
        'START':   (-5.20, -2.15,  1.570796),
        'CHARGER': (-6.15, -2.15,  1.570796),
        'q1':      (-5.20, -1.55,  1.570796),
        'D1':      (-5.20, -1.00,  0.000000),
        'D2':      (-3.60, -1.00,  0.000000),
        'D3':      (-2.00, -1.00,  0.000000),
        'q2':      (-5.20,  1.00, -1.570796),
        'q3':      (-3.60,  1.00, -1.570796),
        'q4':      (-2.00,  1.00, -1.570796),
        'q5':      (-1.30, -1.00,  0.000000),
        'q6':      ( 1.30, -1.00,  0.000000),
        'D4':      ( 2.20, -1.00,  0.000000),
        'D5':      ( 2.20,  2.20,  0.000000),
        'q9':      ( 3.70,  2.20,  3.141593),
        'q8':      ( 3.70, -1.00,  3.141593),
        'D6':      ( 2.20, -3.20,  0.000000),
        'q7':      ( 3.70, -3.20,  3.141593),
        # Klasik legacy_plc uyumluluk takma adları
        'A1':      (-5.20,  2.50, -1.570796),
        'A2':      (-3.60,  2.50, -1.570796),
        'A3':      (-2.00,  2.50, -1.570796),
        'B1':      ( 5.20,  2.20,  3.141593),
        'B2':      ( 5.20, -1.00,  3.141593),
        'B3':      ( 5.20, -3.20,  3.141593),
    }

    edges = {
        'START':   ['q1', 'CHARGER'],
        'CHARGER': ['START'],
        'q1':      ['START', 'D1'],
        'D1':      ['q1', 'q2', 'D2'],
        'q2':      ['D1', 'A1'],
        'A1':      ['q2'],
        'D2':      ['D1', 'q3', 'D3'],
        'q3':      ['D2', 'A2'],
        'A2':      ['q3'],
        'D3':      ['D2', 'q4', 'q5'],
        'q4':      ['D3', 'A3'],
        'A3':      ['q4'],
        'q5':      ['D3', 'q6'],
        'q6':      ['q5', 'D4'],
        'D4':      ['q6', 'D5', 'q8', 'D6'],
        'D5':      ['D4', 'q9'],
        'q9':      ['D5', 'B1'],
        'B1':      ['q9'],
        'q8':      ['D4', 'B2'],
        'B2':      ['q8'],
        'D6':      ['D4', 'q7'],
        'q7':      ['D6', 'B3'],
        'B3':      ['q7'],
    }

    reverse_dock_segments = {
        ('q2', 'A1'), ('q3', 'A2'), ('q4', 'A3'),
        ('q9', 'B1'), ('q8', 'B2'), ('q7', 'B3'),
    }

    for slot_key, geo in SLOT_GEOMETRY.items():
        qr = geo['qr']
        scan_node = geo['scan_node']
        nodes[scan_node] = (geo['scan_x'], geo['scan_y'], geo['scan_yaw'])
        edges.setdefault(qr, []).append(scan_node)
        edges[scan_node] = [qr]

        nodes[slot_key] = (geo['dock_x'], geo['dock_y'], geo['dock_yaw'])
        edges.setdefault(qr, []).append(slot_key)
        edges[slot_key] = [qr]
        reverse_dock_segments.add((qr, slot_key))

    return nodes, edges, reverse_dock_segments


def compute_shortest_route(nodes: dict, edges: dict, start_node: str, goal_node: str):
    """Dijkstra algoritmasıyla iki düğüm arasındaki en kısa parkur rotasını döndürür."""
    if start_node not in nodes or goal_node not in nodes:
        return []
    if start_node == goal_node:
        return [start_node]

    queue = [(0.0, start_node, [start_node])]
    best_cost = {}

    while queue:
        cost, current, path = heapq.heappop(queue)
        if current == goal_node:
            return path
        if current in best_cost and best_cost[current] <= cost:
            continue
        best_cost[current] = cost
        x1, y1, _ = nodes[current]
        for neighbor in edges.get(current, []):
            x2, y2, _ = nodes[neighbor]
            heapq.heappush(queue, (cost + math.hypot(x2 - x1, y2 - y1), neighbor, path + [neighbor]))
    return []
