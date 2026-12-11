#!/usr/bin/env python3
"""Misi setelah gerbang: foto balok BIRU -> lewat BELAKANG balok biru -> foto balok HIJAU
-> parkir di 3 bola BIRU. Semua posisi diperoleh dari kamera (tidak ada koordinat tetap);
odometri hanya dipakai untuk gerak pendek, karena melenceng bila jaraknya panjang.
Log: misi_log.txt"""
import math
import config as C
from vision import pixel_to_world


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _clip(a, lim):
    return max(-lim, min(lim, a))


def locate(s, pose):
    """Titik dasar terdekat sebuah blob: (jarak_depan, sudut, (x, y) dunia) atau None."""
    x, y, w, h = s['bbox']
    vb = y + h
    if vb >= C.CAMERA_HEIGHT - 1 or vb - C.HORIZON_ROW < 3:
        return None
    rel = pixel_to_world(x + w / 2.0, vb, (0.0, 0.0, 0.0), 0.0)
    if rel is None:
        return None
    rx, ry = rel
    c, sn = math.cos(pose[2]), math.sin(pose[2])
    return rx, math.atan2(ry, rx), (pose[0] + c * rx - sn * ry, pose[1] + sn * rx + c * ry)


def classify(s, pose):
    """'cube' (balok), 'ball' (bola finish biru), atau None. Return (jenis, lokasi)."""
    if s['color'] in ('disc', 'wall'):
        return None, None
    x, y, w, h = s['bbox']
    loc = locate(s, pose)
    if loc is None:
        return None, None
    depth = loc[0] - C.CAMERA_OFFSET_X
    width = w * depth / C.CAMERA_FX                 # lebar nyata (m)
    fill = s['area'] / float(w * h)
    side = x <= 1 or x + w >= C.CAMERA_WIDTH - 1    # terpotong tepi kiri/kanan
    asp = w / float(h)
    if width >= C.CUBE_MIN_WIDTH and fill >= (0.8 if side else 0.72) and (side or asp >= 1.3):
        return ('cube', loc) if loc[0] <= C.CUBE_MAX_RANGE else (None, None)
    if (s['color'] == 'blue' and not side and 0.7 <= asp <= 1.4 and fill >= 0.62
            and width < C.CUBE_MIN_WIDTH and loc[0] <= 6.0):
        return 'ball', loc
    return None, None


class CubeMission:
    def __init__(self):
        self.state = 'cari_biru'
        self.cube = {'blue': None, 'green': None}   # {'p': titik tengah, 'n', 't'}
        self.balls = []                             # {'p', 'n'}
        self.tick = 0
        self.route = []
        self.photo_done = False
        self.look = 0
        self.disc = None
        self.far_ball = None
        self.hint = None                            # perkiraan lokasi finish
        self.spots = []
        self.back = 0
        self.green_side = None                      # +1 kiri, -1 kanan (relatif saat foto biru)
        self.turn = 1.0                             # arah putar saat mencari (+ = kiri)
        self.turned, self.last_yaw = 0.0, None
        self.hold = 0
        self.explore = None
        self.park = None
        self.sides = {}
        self.state_t = 0
        self.avoid_side, self.avoid_t = 1.0, -999
        self.backing = 0                            # sisa tick mundur (terkunci, tidak bolak-balik)
        self.back_cool = 0                          # jeda sebelum boleh mundur lagi
        self.wall_n = 0
        self.flips = []                             # tick saat arah gerak berbalik
        self.sgn = 0
        self.leg_t = 0
        self.near_tick = -999                       # terakhir balok target menempel di tepi bawah gambar
        self.gate_pts = []                          # balok gerbang yang dikenal (bukan kubus hijau)
        self.log = open('misi_log.txt', 'w')

    def _go(self, state):
        self.log.write(f"=== {self.state} -> {state} (tick {self.tick})\n")
        self.state, self.state_t = state, 0
        self.turned, self.hold, self.explore = 0.0, 0, None

    # ---------- persepsi ----------
    def _observe(self, shapes, pose):
        seen = {}
        for s in shapes:
            kind, loc = classify(s, pose)
            if kind == 'cube':
                color = s['color']
                if color not in seen or s['area'] > seen[color][0]:
                    seen[color] = (s['area'], loc, s)
            elif kind == 'ball':
                _, b, p = loc
                if loc[0] > C.FINISH_MAX_RANGE:       # jauh: posisinya kasar, pakai arahnya saja
                    self.far_ball = (_wrap(pose[2] + b), self.tick, loc[0])
                    continue
                d = max(math.dist(p, pose[:2]), 1e-3)
                p = (p[0] + C.FINISH_BUOY_RADIUS * (p[0] - pose[0]) / d,
                     p[1] + C.FINISH_BUOY_RADIUS * (p[1] - pose[1]) / d)
                if any(c is not None and math.dist(c['p'], p) < 0.55 for c in self.cube.values()):
                    continue                              # sebagian balok yang terpotong, bukan bola finish
                near = min(self.balls, key=lambda m: math.dist(m['p'], p), default=None)
                if near is None or math.dist(near['p'], p) > 0.18:     # jarak antar bola 0.30 m
                    self.balls.append({'p': p, 'n': 1, 't': self.tick})
                else:
                    near['p'] = tuple(a + 0.25 * (q - a) for a, q in zip(near['p'], p))
                    near['n'] += 1
                    near['t'] = self.tick
        # ingatan bola cepat basi (odometri melenceng): buang yang > 3 detik tak terlihat
        self.balls = [m for m in self.balls if self.tick - m['t'] <= 90]
        discs = [s for s in shapes if s['color'] == 'disc']
        if discs:
            x, y, w, h = max(discs, key=lambda s: s['area'])['bbox']
            base = y + h - C.HORIZON_ROW
            if base > 1:
                bearing = math.atan2(-(x + w / 2.0 - C.CAMERA_CX), C.CAMERA_FX)
                self.disc = (_wrap(pose[2] + bearing), self.tick, C.CAMERA_FY * C.CAMERA_OFFSET_Z / base)
        # fallback: saat mengejar balok, bentuk yang agak 'jelek' (sisi gelap tak terdeteksi) tetap dipakai
        want = {'dekati_biru': 'blue', 'dekati_hijau': 'green', 'cari_hijau': 'green'}.get(self.state)
        if want:
            for s in shapes:
                if s['color'] != want:
                    continue
                x, y, w, h = s['bbox']
                if y + h >= C.CAMERA_HEIGHT - 1 and s['area'] > 0.04 * C.CAMERA_WIDTH * C.CAMERA_HEIGHT:
                    self.near_tick = self.tick            # terlalu dekat, dasar balok keluar dari gambar
            if want not in seen:
                cand = None
                for s in shapes:
                    if s['color'] != want or s['area'] < 150:
                        continue
                    x, y, w, h = s['bbox']
                    loc = locate(s, pose)
                    if loc is None or loc[0] > 2.5 or w < 1.1 * h:
                        continue
                    if w * (loc[0] - C.CAMERA_OFFSET_X) / C.CAMERA_FX < 0.12:
                        continue
                    if cand is None or s['area'] > cand[0]:
                        cand = (s['area'], loc, s)
                if cand:
                    seen[want] = cand
        # balok hijau HARUS dekat balok biru (terukur 1.29 m): dua buoy hijau gerbang yang berdempetan
        # dari jauh mirip balok, dan dulu robot sempat mengejarnya sampai ke dinding.
        if 'green' in seen and self.cube['blue'] is not None:
            if math.dist(seen['green'][1][2], self.cube['blue']['p']) > C.GREEN_NEAR_BLUE:
                del seen['green']
        for color, (_, loc, s) in seen.items():
            depth, bearing, p = loc
            half = (C.BLUE_CUBE_SIZE if color == 'blue' else C.GREEN_CUBE_SIZE)[1] / 2.0
            d = max(math.dist(p, pose[:2]), 1e-3)
            c = (p[0] + half * (p[0] - pose[0]) / d, p[1] + half * (p[1] - pose[1]) / d)
            old = self.cube[color]
            if old is not None and color == 'blue' and self.photo_done and math.dist(old['p'], c) > 0.6:
                continue                              # benda biru lain, bukan balok yang tadi
            if old is None or math.dist(old['p'], c) > 0.6:
                self.cube[color] = {'p': c, 'n': 1, 't': self.tick}
            else:
                old['p'] = tuple(a + 0.3 * (q - a) for a, q in zip(old['p'], c))
                old['n'] += 1
                old['t'] = self.tick
            self.cube[color].update(depth=depth, bearing=bearing)
        return seen

    # ---------- gerak ----------
    def _goto(self, pose, target, v_max=0.16):
        x, y, yaw = pose
        d = math.dist((x, y), target)
        alpha = _wrap(math.atan2(target[1] - y, target[0] - x) - yaw)
        if abs(alpha) > 0.6:          # belok lengkung kecil, bukan pivot (roda tidak nyangkut)
            return C.PIVOT_CREEP, _clip(1.8 * alpha, 0.8)
        v = min(v_max, 0.05 + 0.5 * d) * max(0.4, math.cos(alpha))
        return v, _clip(2.0 * alpha, 1.0)

    def _via(self, pose, target):
        """Titik antara bila garis lurus ke target menabrak balok/bola yang sudah diketahui."""
        x, y = pose[:2]
        obs = [(k, m['p'], 0.45 if k == 'blue' else 0.38) for k, m in self.cube.items() if m is not None]
        if self.state != 'parkir':
            obs += [(i, m['p'], 0.24) for i, m in enumerate(self.balls) if m['n'] >= 5]
        dx, dy = target[0] - x, target[1] - y
        L = math.hypot(dx, dy)
        if L < 0.05:
            return target
        ux, uy = dx / L, dy / L
        block = None
        for key, (ox, oy), r in obs:
            along = (ox - x) * ux + (oy - y) * uy
            lat = -(ox - x) * uy + (oy - y) * ux            # + = rintangan di kiri garis
            if 0.0 < along < L and abs(lat) < r and math.dist((ox, oy), target) > r - 0.05:
                if block is None or along < block[0]:
                    block = (along, key, ox, oy, r, lat)
        if block is None:
            return target
        _, key, ox, oy, r, lat = block
        side = self.sides.setdefault((self.state, key), -1.0 if lat >= 0 else 1.0)   # tetap satu sisi
        return (ox - side * uy * (r + 0.12), oy + side * ux * (r + 0.12))

    def _avoid(self, pose, v, w, shapes, blobs, target_color=None):
        """Jauhi bola gerbang / balok lain yang tepat di depan dan dekat."""
        worst = None
        items = [b for b in blobs if b['color'] in ('red', 'green')]
        items += [s for s in shapes if classify(s, pose)[0] and s['color'] != target_color]
        for b in items:
            x, y, bw, bh = b['bbox']
            if b['color'] == target_color and bw > 1.3 * bh:
                continue
            base = y + bh - C.HORIZON_ROW
            if base <= 3:
                continue
            d = C.CAMERA_FY * C.CAMERA_OFFSET_Z / base + C.CAMERA_OFFSET_X
            if d > 0.42:
                continue
            left = (x - C.CAMERA_CX) * (d - C.CAMERA_OFFSET_X) / C.CAMERA_FX
            right = (x + bw - C.CAMERA_CX) * (d - C.CAMERA_OFFSET_X) / C.CAMERA_FX
            if right < -0.15 or left > 0.15:
                continue
            if worst is None or d < worst[0]:
                worst = (d, (left + right) / 2.0)
        if worst:
            side = 1.0 if worst[1] >= 0 else -1.0
            if self.tick - self.avoid_t <= 20:        # tetap satu arah belok (tidak kiri-kanan bergantian)
                side = self.avoid_side
            self.avoid_side, self.avoid_t = side, self.tick
            w = _clip(0.4 * w + 0.8 * side, C.W_MAX)
            v = min(v, 0.05)
        return v, w

    def _search(self, pose, shapes, blobs):
        """Putar mencari; satu putaran penuh gagal -> maju 0.8 m ke arah tengah arena."""
        x, y, yaw = pose
        if self.explore is not None:
            if math.dist((x, y), self.explore) < 0.15:
                self.explore, self.turned = None, 0.0
            else:
                return self._avoid(pose, *self._goto(pose, self._via(pose, self.explore)), shapes, blobs)
        if self.last_yaw is not None:
            self.turned += abs(_wrap(yaw - self.last_yaw))
        if self.turned > 2 * math.pi + 0.3 and self.state == 'cari_finish' and self.spots:
            self.explore = self.spots.pop(0)
            self.spots.append(self.explore)
            self.turned = 0.0
        elif self.turned > 2 * math.pi + 0.3:
            d = math.hypot(x, y)
            ux, uy = (-x / d, -y / d) if d > 0.5 else (math.cos(yaw), math.sin(yaw))
            self.explore = (x + 0.8 * ux, y + 0.8 * uy)
        return C.PIVOT_CREEP, 0.5 * self.turn

    # ---------- foto ----------
    def _approach_cube(self, pose, color, shapes, blobs):
        m = self.cube[color]
        age = self.tick - m['t']
        if age > 300:                                  # hilang 10 detik: cari lagi
            self.cube[color] = None
            return 0.0, 0.0, None
        if self.tick - self.near_tick <= 3 and self.back_cool == 0:   # terlalu dekat (dasar balok keluar gambar)
            self.backing, self.back_cool = 25, 120                    # mundur lurus 25 tick SEKALI, lalu jeda
        if self.backing > 0:
            self.backing -= 1
            return -0.07, 0.0, None
        if age > 5:                                    # sesaat tak terlihat
            self.hold = 0
            dist = math.dist(m['p'], pose[:2])
            if dist > 0.8:                             # masih jauh: jalan ke arah ingatan (tidak berputar di tempat)
                v, w = self._head_to(pose, m['p'], shapes, blobs)
                return v, w, None
            alpha = _wrap(math.atan2(m['p'][1] - pose[1], m['p'][0] - pose[0]) - pose[2])
            return C.PIVOT_CREEP, _clip(1.5 * alpha, 0.6), None      # hanya menoleh, tidak maju-mundur
        err, b = m['depth'] - C.PHOTO_DISTANCE, m['bearing']
        if color == 'green' and err > 0.25 and self.cube['blue'] is not None:
            via = self._via(pose, m['p'])                  # garis lurus ke hijau menembus balok biru: memutar dulu
            if via != m['p']:
                v, w = self._avoid(pose, *self._goto(pose, via), shapes, blobs, color)
                return v, w, None
        centered = abs(err) < C.PHOTO_TOL_DIST and abs(b) < C.PHOTO_TOL_BEARING
        if self.state_t > 900 and abs(b) < 0.25 and abs(err) < 0.3:
            centered = True                            # sudah lama mencoba: foto saja selama balok terlihat di depan
            self.hold = max(self.hold, C.PHOTO_HOLD_TICKS - 1)
        if centered:
            self.hold += 1                             # diam sebentar supaya foto tajam
            if self.hold >= C.PHOTO_HOLD_TICKS:
                return 0.0, 0.0, 'photo_' + color
            return 0.0, 0.0, None
        self.hold = 0
        w = _clip(1.8 * b, 0.8)
        if abs(b) >= C.PHOTO_TOL_BEARING and abs(w) < 0.3:
            w = math.copysign(0.3, b)
        if abs(b) > 0.35:
            v = C.PIVOT_CREEP if err > 0 else 0.0
        elif abs(err) < C.PHOTO_TOL_DIST:
            v = 0.0
        else:
            v = max(-0.08, min(0.16, 0.6 * err))
            v = math.copysign(max(abs(v), 0.05), v)
        if err > 0.15:
            v, w = self._avoid(pose, v, w, shapes, blobs, color)
        return v, w, None

    def _plan_behind(self, pose):
        """Memutari balok biru dengan 3 langkah 60 derajat sampai berada di sisi seberang."""
        cx, cy = self.cube['blue']['p']
        d = math.dist((cx, cy), pose[:2])
        lx, ly = -(cy - pose[1]) / d, (cx - pose[0]) / d    # kiri dari arah pandang saat foto
        g = self.cube['green']
        if g is not None:
            self.green_side = 1.0 if (g['p'][0] - cx) * lx + (g['p'][1] - cy) * ly > 0 else -1.0
        if C.BLUE_BYPASS == 'kanan':
            s = -1.0
        elif C.BLUE_BYPASS == 'kiri':
            s = 1.0
        else:                                               # auto: ujung yang jauh dari balok hijau
            s = -(self.green_side or 1.0)
        self.turn = -s                                      # balok hijau ada di sisi seberang
        th0 = math.atan2(pose[1] - cy, pose[0] - cx)
        self.route = [th0 - s * math.radians(k) for k in (50, 100, 150)]    # sudut orbit
        self.photo_done = True
        self.look, self.leg_t = 0, 0

    def _orbit(self, pose, shapes, blobs, seen):
        """Jalan melewati titik orbit di belakang balok biru. Di tiap titik, bila balok biru sedang tidak
        terlihat, menoleh sebentar sampai terlihat (mengoreksi galat odometri), lalu lanjut."""
        cx, cy = self.cube['blue']['p']
        if self.look:
            self.leg_t += 1
            m = self.cube['blue']
            alpha = _wrap(math.atan2(cy - pose[1], cx - pose[0]) - pose[2])
            if 'blue' in seen:
                alpha = seen['blue'][1][1]
            if ('blue' in seen and abs(alpha) < 0.5) or self.leg_t > 100:
                self.route.pop(0)
                self.look, self.leg_t = 0, 0
                return 0.0, 0.0
            return C.PIVOT_CREEP, math.copysign(max(0.4, min(0.7, abs(1.5 * alpha))), alpha)
        th = self.route[0]
        tgt = (cx + C.ORBIT_R * math.cos(th), cy + C.ORBIT_R * math.sin(th))
        self.leg_t += 1
        if math.dist(pose[:2], tgt) < 0.18 or self.leg_t > 300:
            self.look, self.leg_t = 1, 0
            return 0.0, 0.0
        return self._avoid(pose, *self._goto(pose, tgt), [], blobs)

    # ---------- finish ----------
    def _plan_finish(self, pose):
        b, g = self.cube['blue'], self.cube['green']
        if C.FINISH_HINT_DIST <= 0 or g is None:
            return
        gx, gy = g['p']
        if b is not None:
            base = math.atan2(gy - b['p'][1], gx - b['p'][0]) + math.radians(C.FINISH_HINT_ANGLE)
        else:
            base = pose[2] + math.radians(60)
        self.hint = (gx + C.FINISH_HINT_DIST * math.cos(base), gy + C.FINISH_HINT_DIST * math.sin(base))

        def pt(back, side):                    # titik pandang di sekitar perkiraan (menjauhi dinding)
            return (self.hint[0] - back * math.cos(base) - side * math.sin(base),
                    self.hint[1] - back * math.sin(base) + side * math.cos(base))
        self.spots = [pt(0.9, 0.0), pt(1.2, 0.9), pt(1.2, -0.9), pt(2.0, 0.0)]
        self.log.write(f"perkiraan finish={tuple(round(a, 2) for a in self.hint)}\n")

    def _landmark(self):
        """Arah finish yang TERLIHAT sekarang: (sudut dunia, jarak kira-kira) atau None."""
        for m in (self.disc, self.far_ball):
            if m and self.tick - m[1] < 20:
                return m[0], m[2]
        return None

    def _head_to(self, pose, tgt, shapes, blobs):
        return self._avoid(pose, *self._goto(pose, self._via(pose, tgt)), shapes, blobs)

    def _fresh(self):
        return [m for m in self.balls if m['n'] >= 5 and self.tick - m['t'] <= 10]

    def _plan_park(self, pose):
        pts = [m['p'] for m in sorted(self._fresh(), key=lambda m: -m['n'])[:3]]
        gx, gy = sum(p[0] for p in pts) / 3.0, sum(p[1] for p in pts) / 3.0
        pairs = [(0, 1, 2), (0, 2, 1), (1, 2, 0)]
        i, j, k = max(pairs, key=lambda t: math.dist(pts[t[0]], pts[t[1]]))
        a, b, m = pts[i], pts[j], pts[k]
        L = math.dist(a, b)
        nx, ny = -(b[1] - a[1]) / L, (b[0] - a[0]) / L
        off = (m[0] - a[0]) * nx + (m[1] - a[1]) * ny
        if abs(off) < 0.15:                      # 3 bola segaris: berhenti di depan bola tengah
            if (gx - pose[0]) * nx + (gy - pose[1]) * ny < 0:
                nx, ny = -nx, -ny
            mid = sorted(pts, key=lambda p: (p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1]))[1]
            goal = (mid[0] - C.PARK_GAP * nx, mid[1] - C.PARK_GAP * ny)
            pre = (mid[0] - 0.9 * nx, mid[1] - 0.9 * ny)
        else:                                    # formasi U/segitiga: masuk ke tengah lewat sisi terlebar
            if off > 0:
                nx, ny = -nx, -ny                # (nx, ny) menunjuk ke luar sisi terlebar
            goal = (gx, gy)
            pre = ((a[0] + b[0]) / 2 + 0.4 * nx, (a[1] + b[1]) / 2 + 0.4 * ny)
            nx, ny = -nx, -ny
        self.park = {'pre': pre, 'goal': goal, 'yaw': math.atan2(ny, nx), 'balls': pts}
        self.log.write(f"bola={[(round(p[0], 2), round(p[1], 2)) for p in pts]} parkir={self.park['goal']}\n")

    # ---------- pengaman & roda ----------
    def _protect(self, pose, v, w, shapes, st):
        if not st.startswith('dekati'):
            # balok memenuhi bagian bawah gambar = hampir menempel: mundur dulu
            if self.back_cool == 0 and any(s['color'] in ('blue', 'green') and s['bbox'][1] + s['bbox'][3] >= C.CAMERA_HEIGHT - 1
                   and s['area'] > 0.12 * C.CAMERA_WIDTH * C.CAMERA_HEIGHT for s in shapes):
                self.back, self.back_cool = 30, 120
        if v > 0:                                    # jangan menyenggol balok lain (balok target boleh didekati)
            target = {'dekati_biru': 'blue', 'dekati_hijau': 'green'}.get(st)
            for key, m in self.cube.items():
                if m is None or key == target:
                    continue
                d = math.dist(m['p'], pose[:2])
                b = _wrap(math.atan2(m['p'][1] - pose[1], m['p'][0] - pose[0]) - pose[2])
                if d < (0.30 if key == 'blue' else 0.27) and abs(b) < 0.7 and self.back_cool == 0:
                    self.back, self.back_cool = 20, 120
        near_wall = False
        if st in ('belakang_biru', 'cari_hijau', 'ke_finish', 'cari_finish', 'menuju_parkir') and v > 0:
            for s in shapes:                         # dinding < 0.25 m di depan
                if s['color'] == 'wall':
                    base = s['bbox'][1] + s['bbox'][3] - C.HORIZON_ROW
                    if base > 0 and C.CAMERA_FY * C.CAMERA_OFFSET_Z / base < 0.25:
                        near_wall = True
        self.wall_n = self.wall_n + 1 if near_wall else 0
        if self.wall_n >= 6 and self.back_cool == 0:   # harus terlihat 6 tick berturut-turut
            self.back, self.back_cool = 25, 120
        if self.back > 0:
            self.back -= 1
            return -0.09, 0.0
        # roda dalam tidak boleh diminta mundur pelan (nyangkut oleh gesekan statis)
        if abs(w) > 0.15 and -0.02 < v < abs(w) * C.TRACK / 2.0 + 0.01:
            w = _clip(w, 0.7)
            v = abs(w) * C.TRACK / 2.0 + 0.02
        elif 0.005 < abs(v) < 0.07 and abs(w) <= 0.15:
            v, w = math.copysign(0.07, v), 0.0
        return v, w

    # ---------- utama ----------
    def step(self, pose, shapes, blobs):
        """Return (v, w, event). event: None | 'photo_blue' | 'photo_green' | 'done'."""
        self.tick += 1
        self.state_t += 1
        seen = self._observe(shapes, pose)
        v, w, event = 0.0, 0.0, None
        st = self.state

        if st in ('cari_biru', 'cari_hijau'):
            color = 'blue' if st == 'cari_biru' else 'green'
            m = self.cube[color]
            if color in seen and m['n'] >= 3:
                self._go('dekati_biru' if color == 'blue' else 'dekati_hijau')
            else:
                v, w = self._search(pose, shapes, blobs)
        elif st in ('dekati_biru', 'dekati_hijau'):
            color = 'blue' if st == 'dekati_biru' else 'green'
            v, w, event = self._approach_cube(pose, color, shapes, blobs)
            if self.cube[color] is None:
                self._go('cari_biru' if color == 'blue' else 'cari_hijau')
            elif event == 'photo_blue':
                self._plan_behind(pose)
                self._go('belakang_biru')
            elif event == 'photo_green':
                self.turn = 1.0
                self._plan_finish(pose)
                self._go('cari_finish' if self.hint is None else 'ke_finish')
        elif st == 'belakang_biru':
            v, w = self._orbit(pose, shapes, blobs, seen)
            g = self.cube['green']
            if g is not None and g['n'] >= 2 and len(self.route) <= 1 and not self.look:
                self._go('dekati_hijau')              # sudah lewat sisi belakang (>=120 derajat) dan hijau dikenal: langsung ke hijau
            elif not self.route:
                self._go('cari_hijau' if g is None else 'dekati_hijau')
        elif st == 'ke_finish':
            seen_balls = [m for m in self.balls if m['n'] >= 3]
            mark = self._landmark()
            if len(self._fresh()) >= 3:
                self._go('cari_finish')
            elif seen_balls:
                c = (sum(m['p'][0] for m in seen_balls) / len(seen_balls),
                     sum(m['p'][1] for m in seen_balls) / len(seen_balls))
                if math.dist(c, pose[:2]) > 0.9:
                    v, w = self._head_to(pose, c, shapes, blobs)
                else:
                    self._go('cari_finish')
            elif mark and mark[1] > 1.0:                 # piringan terlihat: ikuti
                r = min(mark[1], 2.5)
                tgt = (pose[0] + r * math.cos(mark[0]), pose[1] + r * math.sin(mark[0]))
                v, w = self._head_to(pose, tgt, shapes, blobs)
            elif math.dist(pose[:2], self.hint) < 0.9:
                self._go('cari_finish')
            else:
                v, w = self._head_to(pose, self.hint, shapes, blobs)
        elif st == 'cari_finish':
            if len(self._fresh()) >= 3:
                self.hold += 1
                if self.hold >= 20:                 # diam sebentar, rata-ratakan posisi
                    self._plan_park(pose)
                    self._go('menuju_parkir')
            else:
                self.hold = 0
                near = [m for m in self.balls if m['n'] >= 3]
                disc = self.disc if self.disc and self.tick - self.disc[1] < 45 else None
                cx = sum(m['p'][0] for m in near) / len(near) if near else 0.0
                cy = sum(m['p'][1] for m in near) / len(near) if near else 0.0
                if disc and (not near or disc[2] > 1.0):       # piringan finish terlihat: datangi
                    r = min(max(disc[2], 0.5), 2.5)
                    tgt = (pose[0] + r * math.cos(disc[0]), pose[1] + r * math.sin(disc[0]))
                    v, w = self._avoid(pose, *self._goto(pose, self._via(pose, tgt)), shapes, blobs)
                    self.last_yaw, self.turned = None, 0.0
                elif near and self.turned > 2 * math.pi and math.dist((cx, cy), pose[:2]) > 0.9:
                    v, w = self._avoid(pose, *self._goto(pose, self._via(pose, (cx, cy))), shapes, blobs)   # dekati sebagian bola
                    self.last_yaw = None
                else:
                    v, w = self._search(pose, shapes, blobs)
        elif st == 'menuju_parkir':
            if self.tick % 15 == 0 and len(self._fresh()) >= 3:
                self._plan_park(pose)              # perbarui terus dari pandangan terbaru
            if math.dist(pose[:2], self.park['pre']) < 0.12 or self.state_t > 600:
                self.old_balls, self.balls = self.balls, []   # ukur ulang dari dekat (odometri melenceng)
                self._go('lihat_ulang')
            else:
                v, w = self._avoid(pose, *self._goto(pose, self._via(pose, self.park['pre'])), shapes, [])
        elif st == 'lihat_ulang':
            seen_now = [m['p'] for m in self.balls if m['n'] >= 3] or self.park['balls']
            gx = sum(p[0] for p in seen_now) / len(seen_now)
            gy = sum(p[1] for p in seen_now) / len(seen_now)
            alpha = _wrap(math.atan2(gy - pose[1], gx - pose[0]) - pose[2])
            if len([m for m in self._fresh() if m['n'] >= 10]) >= 3:
                self._plan_park(pose)
                self._go('parkir')
            elif self.state_t > 300:             # tetap tidak lengkap: pakai pengukuran lama
                self.balls = self.old_balls
                self._go('parkir')
            else:
                if abs(alpha) > 0.12:
                    w = math.copysign(max(0.3, min(0.6, abs(1.5 * alpha))), alpha)
                if self.state_t > 45:            # mundur pelan supaya ketiga bola masuk kamera
                    v = -0.05
        elif st == 'parkir':
            if self.tick % 10 == 0 and len(self._fresh()) >= 3:
                self._plan_park(pose)
            g = self.park['goal']
            ahead = (g[0] - pose[0]) * math.cos(self.park['yaw']) + (g[1] - pose[1]) * math.sin(self.park['yaw'])
            if math.dist(pose[:2], g) < 0.08 or ahead < 0.03 or self.state_t > 450:
                self._go('luruskan')
            else:
                v, w = self._goto(pose, g, 0.09)
        elif st == 'luruskan':
            err = _wrap(self.park['yaw'] - pose[2])
            if abs(err) < 0.1 or self.state_t > 150:
                self._go('selesai')
            else:
                w = _clip(1.5 * err, 0.7)
                w = math.copysign(max(abs(w), 0.3), w)
        elif st == 'selesai':
            event = 'done'

        if self.back_cool > 0 and self.back == 0 and self.backing == 0:
            self.back_cool -= 1
        v, w = self._protect(pose, v, w, shapes, st)
        # pembatas: >= 2 pembalikan arah dalam 4 detik -> dilarang mundur 3 detik (maju/diam saja)
        sg = 1 if v > 0.02 else (-1 if v < -0.02 else 0)
        if sg and self.sgn and sg != self.sgn:
            self.flips.append(self.tick)
        if sg:
            self.sgn = sg
        self.flips = [t for t in self.flips if self.tick - t < 120]
        if len(self.flips) >= 2:
            self.no_rev = self.tick + 90
            self.flips = []
            self.log.write(f"PEMBATAS: maju-mundur terdeteksi di {self.state}, mundur dilarang 3 detik\n")
        if getattr(self, 'no_rev', 0) > self.tick and v < 0:
            v = 0.0

        self.last_yaw = pose[2]
        if self.tick % 10 == 0:
            c = {k: None if m is None else tuple(round(a, 2) for a in m['p']) for k, m in self.cube.items()}
            self.log.write(f"pose=({pose[0]:.2f},{pose[1]:.2f},{pose[2]:.2f}) {self.state} v={v:.2f} w={w:.2f} "
                           f"balok={c} bola={[(round(m['p'][0], 2), round(m['p'][1], 2), m['n']) for m in self.balls if m['n'] >= 3]}\n")
            self.log.flush()
        return v, w, event