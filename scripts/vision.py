#!/usr/bin/env python3
"""Deteksi visual: blob warna → pasangan gerbang → koordinat dunia."""
import cv2
import math
import numpy as np
import config as C


def _camera_to_robot_matrix():
    """Rotasi dari frame kamera (x=kanan, y=bawah, z=maju) ke frame robot (x=maju, y=kiri, z=atas)."""
    t = math.radians(C.CAMERA_TILT_DEG)
    ct, st = math.cos(t), math.sin(t)
    # Kolom = arah sumbu kamera diekspresikan di frame robot
    return np.array([
        [ 0.0, -st,  ct ],   # kamera-x (kanan) → robot-x, kamera-y (bawah) → robot-x, kamera-z (maju) → robot-x
        [-1.0,  0.0, 0.0],   # kanan → -y_robot (karena y_robot = kiri)
        [ 0.0, -ct, -st ],   # bawah → -z (dengan tilt)
    ])


def pixel_to_world(u, v, robot_pose, target_z):
    """Proyeksi piksel kamera ke bidang z = target_z (dunia)."""
    bx, by, yaw = robot_pose
    # 1) sinar di frame kamera
    xc = (u - C.CAMERA_CX) / C.CAMERA_FX
    yc = (v - C.CAMERA_CY) / C.CAMERA_FY
    zc = 1.0
    # 2) kamera → robot lokal
    R_cr = _camera_to_robot_matrix()
    d_robot = R_cr @ np.array([xc, yc, zc])
    cam_origin = np.array([C.CAMERA_OFFSET_X, C.CAMERA_OFFSET_Y, C.CAMERA_OFFSET_Z])
    # 3) robot lokal → dunia (rotasi yaw + translasi)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    d_world = Rz @ d_robot
    o_world = np.array([bx, by, 0.0]) + Rz @ cam_origin
    # 4) intersep dengan z = target_z
    if abs(d_world[2]) < 1e-6:
        return None
    t = (target_z - o_world[2]) / d_world[2]
    if t <= 0:
        return None
    hit = o_world + t * d_world
    return (float(hit[0]), float(hit[1]))


def _split_circles(m):
    """Cari bulatan pada mask gabungan lewat distance transform (paling besar dulu)."""
    m = cv2.copyMakeBorder(m, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
    out = []
    for _ in range(4):
        dt = cv2.distanceTransform(m, cv2.DIST_L2, 3)
        r = float(dt.max())
        if r < 4.0:
            break
        cy, cx = np.unravel_index(int(dt.argmax()), dt.shape)
        out.append((cx - 1, cy - 1, r))
        cv2.circle(m, (int(cx), int(cy)), int(r * 1.2) + 1, 0, -1)
    return out


def detect_blobs(img):
    """Return list of dict: {color, bbox, center_px, area}."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    results = []
    masks = {}
    for name, (lo, hi) in C.COLOR_RANGES.items():
        if name not in ('red', 'red2', 'green'):
            continue
        m = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        key = name.replace('2', '')      # 'red' + 'red2' digabung jadi satu mask
        masks[key] = m if key not in masks else cv2.bitwise_or(masks[key], m)
    for name, mask in masks.items():
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, labels, stats, cents = cv2.connectedComponentsWithStats(mask)
        for i in range(1, n):
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area < C.MIN_BLOB_AREA:
                continue
            bx, by, bw, bh = (int(stats[i, cv2.CC_STAT_LEFT + k]) for k in range(4))
            touch = bx <= 1 or by <= 1 or bx + bw >= img.shape[1] - 1 or by + bh >= img.shape[0] - 1
            if (name in ('red', 'green') and area >= 80 and not touch and bw < 0.5 * img.shape[1]
                    and not (0.6 < bw / float(bh) < 1.7 and area / float(bw * bh) > 0.6)):
                # blob gabungan (balok saling menutupi): pecah jadi bulatan terpisah
                part = (labels[by:by + bh, bx:bx + bw] == i).astype(np.uint8) * 255
                for cx, cy, r in _split_circles(part):
                    results.append({
                        'color': name,
                        'bbox': (int(bx + cx - r), int(by + cy - r), int(2 * r), int(2 * r)),
                        'center_px': (float(bx + cx), float(by + cy)),
                        'area': int(math.pi * r * r), 'split': True,
                    })
                continue
            results.append({
                'color': name,
                'bbox': tuple(int(stats[i, cv2.CC_STAT_LEFT + k]) for k in range(4)),
                'center_px': (float(cents[i][0]), float(cents[i][1])),
                'area': area,
            })
    return results


def perceive(blobs, shape):
    """Blob balok BULAT untuk navigasi gerbang. Bidang lebar (lantai, dinding, busur merah)
    dan bentuk tidak bulat dibuang. Blob yang menyentuh tepi gambar (terpotong) lolos
    tanpa uji bentuk supaya balok yang sangat dekat tetap terlihat."""
    H, W = shape[:2]
    out = []
    for b in blobs:
        if b['color'] not in ('red', 'green'):
            continue
        x, y, w, h = b['bbox']
        if w > C.BG_WIDTH_FRAC * W or b['area'] > C.BG_AREA_FRAC * W * H:
            if not (x <= 1 or x + w >= W - 1):   # lebar tapi bukan karena terpotong: latar
                continue
            if w > 0.8 * W:
                continue
        touch = x <= 1 or y <= 1 or x + w >= W - 1 or y + h >= H - 1
        if not touch:
            fill = b['area'] / float(w * h)
            if not (0.6 < w / float(h) < 1.7 and fill > 0.6):
                continue
        elif b['area'] / float(w * h) < 0.45:      # busur/pita tipis yang terpotong
            continue
        out.append(b)
    return out


def detect_shapes(img):
    """Benda biru & hijau UTUH (tanpa dipecah jadi bulatan) untuk balok foto dan bola finish."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    out = []
    for name in ('blue', 'green'):
        lo, hi = C.COLOR_RANGES[name]
        mask = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        for i in range(1, n):
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area >= (15 if name == 'blue' else 40):    # bola finish kecil
                out.append({'color': name, 'area': area,
                            'bbox': tuple(int(stats[i, cv2.CC_STAT_LEFT + k]) for k in range(4))})
    # piringan finish: tipis bila jauh, jadi tanpa morfologi
    lo, hi = C.COLOR_RANGES['disc']
    mask = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
    for i in range(1, n):
        x, y, w, h, area = (int(a) for a in stats[i])
        if area >= 15 and w >= 2.5 * h:
            out.append({'color': 'disc', 'area': area, 'bbox': (x, y, w, h)})
    # dinding (abu-abu) tepat di depan: baris abu-abu terbawah di tengah gambar
    top = int(C.HORIZON_ROW) + 2
    mid = hsv[top:, hsv.shape[1] // 2 - 100:hsv.shape[1] // 2 + 100]
    grey = ((mid[:, :, 1] < 40) & (mid[:, :, 2] > 40)).mean(axis=1) > 0.6
    if grey.any():
        v = top + int(np.nonzero(grey)[0].max())
        out.append({'color': 'wall', 'area': 0, 'bbox': (0, top, hsv.shape[1], v - top + 1)})
    return out


def detect(img):
    """Deteksi: blob buoy merah/hijau (gate_nav) dan bentuk biru/hijau/piringan/dinding (cube_mission)."""
    blobs = detect_blobs(img)
    return {'blobs': perceive(blobs, img.shape), 'shapes': detect_shapes(img)}
