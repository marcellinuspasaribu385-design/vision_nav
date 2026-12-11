#!/usr/bin/env python3
"""Loop PERCEIVE -> LOCALIZE -> PLAN -> NAVIGATE untuk melewati gerbang merah-hijau.
Tanpa waypoint: tujuan = titik tengah merah-hijau yang dilihat kamera.
  perceive : blob kamera -> titik sentuh tanah (butuh tinggi & tilt kamera benar)
  localize : pose dari odometry
  plan     : A* atau Theta* pada grid berisi balok + dinding (C.PLANNER)
  navigate : pure pursuit (+ APF untuk theta_apf), re-plan berkala
Log: nav_log.txt"""
import math
import numpy as np
import config as C
import planner
from vision import _camera_to_robot_matrix, pixel_to_world

V_NAV = 0.18
SAFE_D = 0.55       # m: mulai waspada pada balok sedekat ini (robot 0.22 m lebar, gerbang ~0.37 m)
ROBOT_HALF = 0.112  # setengah lebar robot termasuk roda (xacro: 0.1107)
MARGIN = 0.0        # celah gerbang hanya ~0.025 m per sisi; margin ditangani lewat pemusatan
LOOKAHEAD = 0.15
REPLAN_TICKS = 10
PAIR_LO, PAIR_HI = 0.7, 1.4   # lebar pasangan terhadap lebar gerbang (nominal / hasil ukur)
APPROACH = 0.45     # titik masuk di depan gerbang (m): ruang untuk meluruskan arah sebelum celah ~0.43 m
SEARCH_ADVANCE = 0.4   # m maju pelan mencari sebelum menyapu di tempat
SWEEP_LIMIT = 1.1      # rad, batas sapuan dari arah perkiraan


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class _World:
    """Bentuk yang dibaca planner.Grid.build_from_perception."""
    def __init__(self, buoys):
        self.buoys, self.cubes, self.finish = buoys, {}, None


class GateNavigator:
    def __init__(self):
        self.blobs = []
        self.map = {'red': [], 'green': []}   # {'p', 'n', 'seen'}
        self.grid = planner.Grid()
        self.passed = []
        self.width = C.GATE_WIDTH_NOMINAL   # diperbarui dari pasangan yang terlihat
        self.red_side = None                # +1 merah di kiri, -1 di kanan
        self.heading = None
        self.gate = None          # (cx, cy, arah, lebar)
        self.path = []
        self.lock = False
        self.tick = 0
        self.explored = 0.0
        self.turn_pred = 0.0      # belokan antar dua gerbang terakhir (rad)
        self.sweep_dir, self.flips = 1.0, 0
        self.sweep_lim = SWEEP_LIMIT
        self.hist, self.back = [], 0
        self.avoid_hold, self.avoid_dir = 0, 1.0
        self.sweeping, self.recenter, self.cycles, self.to_center = False, False, 0, False
        self.last = None
        self.cands = []
        self.log = open('nav_log.txt', 'w')

    # ---------- PERCEIVE ----------
    def observe(self, blobs, pose):
        self.blobs = blobs
        x0, y0, yaw = pose
        for b in blobs:
            color = b['color']
            if color not in self.map:
                continue
            x, y, w, h = b['bbox']
            if x <= 1 or x + w >= C.CAMERA_WIDTH - 1 or y + h >= C.CAMERA_HEIGHT - 1:
                continue                      # terpotong: posisinya tidak akurat
            p = pixel_to_world(x + w / 2.0, y + h, pose, 0.0)    # titik sentuh tanah
            if p is None:
                continue
            d = math.dist(p, (x0, y0))
            if d > C.MAX_RANGE:
                continue
            p = (p[0] + C.BUOY_RADIUS * (p[0] - x0) / d, p[1] + C.BUOY_RADIUS * (p[1] - y0) / d)
            near = min(self.map[color], key=lambda m: math.dist(m['p'], p), default=None)
            # radius asosiasi 0.22 (< jarak minimal antar balok sewarna ~0.5): drift odometri
            # menggeser balok yang sama beberapa belas cm; radius kecil membuat entri ganda/usang
            if near is None or math.dist(near['p'], p) > 0.22:
                self.map[color].append({'p': p, 'n': 1, 'seen': self.tick, 'miss': 0})
            else:
                k = 0.6 if d < 0.6 else 0.3
                near['p'] = tuple(a + k * (b_ - a) for a, b_ in zip(near['p'], p))
                near['n'] += 1
                near['seen'] = self.tick
        self._drop_ghosts(blobs, pose)
        for color in self.map:    # buang deteksi sesaat
            self.map[color] = [m for m in self.map[color]
                               if m['n'] >= 3 or self.tick - m['seen'] < 15]

    def _to_pixel(self, p, pose):
        """Proyeksi titik dasar balok (dunia) ke piksel; return (u, v, kedalaman) atau None."""
        bx, by, yaw = pose
        cy, sy = math.cos(yaw), math.sin(yaw)
        dx, dy, dz = p[0] - bx, p[1] - by, C.BUOY_RADIUS
        rx, ry = cy * dx + sy * dy, -sy * dx + cy * dy      # frame robot (x maju, y kiri)
        r = np.array([rx - C.CAMERA_OFFSET_X, ry - C.CAMERA_OFFSET_Y, dz - C.CAMERA_OFFSET_Z])
        c = _camera_to_robot_matrix().T @ r
        if c[2] < 0.15:
            return None
        return (C.CAMERA_FX * c[0] / c[2] + C.CAMERA_CX, C.CAMERA_FY * c[1] / c[2] + C.CAMERA_CY, c[2])

    def _drop_ghosts(self, blobs, pose):
        """Entri peta yang SEHARUSNYA terlihat (dalam FOV, jarak < 1.5 m) tetapi tak ada blob
        sewarna di dekat proyeksinya selama ~0.7 s adalah hantu (sisa drift odometri): dibuang."""
        for color, entries in self.map.items():
            blobs_c = [b for b in blobs if b['color'] == color]
            keep = []
            for m in entries:
                pr = self._to_pixel(m['p'], pose)
                if pr is None or m['n'] < 3 or not (40 < pr[0] < C.CAMERA_WIDTH - 40) or pr[2] > 1.5 \
                        or not (0 < pr[1] < C.CAMERA_HEIGHT - 5):
                    m['miss'] = 0
                    keep.append(m)
                    continue
                tol = 35 if pr[2] < 1.0 else 55
                seen = any(abs(b['center_px'][0] - pr[0]) < tol and abs(b['center_px'][1] - pr[1]) < tol
                           for b in blobs_c)
                m['miss'] = 0 if seen else m.get('miss', 0) + 1
                if m['miss'] <= 20:
                    keep.append(m)
            self.map[color] = keep

    def _pts(self, color):
        """Titik balok terkonfirmasi, entri ganda (galat jarak/odometri) digabung dalam radius 0.15 m.
        Tanpa ini balok yang sama tercatat 2-3 kali dan syarat 'pasangan saling terdekat' menolak gerbang asli."""
        ms = sorted((m for m in self.map[color] if m['n'] >= 3), key=lambda m: -m['n'])
        out = []   # [x, y, bobot]
        for m in ms:
            for o in out:
                if math.dist(o[:2], m['p']) < 0.15:
                    t = o[2] + m['n']
                    o[0] = (o[0] * o[2] + m['p'][0] * m['n']) / t
                    o[1] = (o[1] * o[2] + m['p'][1] * m['n']) / t
                    o[2] = t
                    break
            else:
                out.append([m['p'][0], m['p'][1], m['n']])
        return [(o[0], o[1]) for o in out]

    def _landmarks(self):
        return [p for c in self.map for p in self._pts(c)]

    # ---------- tujuan: TITIK TENGAH antara balok merah dan hijau ----------
    def _find_gate(self, pose):
        """Return (cx, cy, arah_lintas, lebar, pasangan_asli). Urutan warna tidak
        perlu disetel: arah lintas = tegak lurus garis merah-hijau, ke depan."""
        x, y, yaw = pose
        ref = self.heading
        red, green = self._pts('red'), self._pts('green')
        best, score = None, 1e9
        self.cands = []
        if self.red_side is None:                # belum pernah melewati gerbang: lebar belum dipelajari
            lo, hi = 0.32, 1.0                   # batas fisik: robot 0.22 + balok 0.097 .. gerbang lebar
        else:
            lo, hi = PAIR_LO * self.width, PAIR_HI * self.width
        for r in red:
            for g in green:
                width = math.dist(r, g)
                if not lo <= width <= hi:
                    continue
                # pasangan harus saling terdekat: mencegah merah gerbang k dipasangkan
                # dengan hijau gerbang k+1 pada lintasan berbelok
                if any(math.dist(r, g2) < width - 1e-6 for g2 in green) or \
                        any(math.dist(r2, g) < width - 1e-6 for r2 in red):
                    continue
                cx, cy = (r[0] + g[0]) / 2, (r[1] + g[1]) / 2
                h = math.atan2(r[0] - g[0], g[1] - r[1])      # normal garis r-g
                # Arah lintas = sisi yang menjauhi robot (robot harus di belakang bidang gerbang).
                # Tidak bergantung pada heading gerbang sebelumnya, jadi belokan 90 derajat pun
                # diterima, dan urutan warna kiri/kanan boleh berubah di tengah lintasan.
                along_r = (x - cx) * math.cos(h) + (y - cy) * math.sin(h)
                if along_r > 0.08 or (abs(along_r) <= 0.08 and math.cos(h - ref) < 0):
                    h = _wrap(h + math.pi)
                skew = abs(_wrap(h - ref))
                if skew > math.radians(150) or not self._ahead(pose, cx, cy, h):
                    continue
                sc = math.dist((cx, cy), (x, y)) + 0.8 * width + 0.4 * skew
                self.cands.append((round(cx, 2), round(cy, 2), round(width, 2), round(sc, 2)))
                if sc < score:
                    side = 1.0 if _wrap(math.atan2(r[1] - cy, r[0] - cx) - h) > 0 else -1.0
                    best, score = (cx, cy, h, width, True, side), sc
        if best is not None:
            return best
        # hanya satu warna terlihat: tengah gerbang ada di sisi dalam balok itu
        half = self.width / 2
        for pts, color in ((red, 'red'), (green, 'green')):
            for p in pts:
                if self.red_side is not None:      # dipelajari dari pasangan sebelumnya
                    side = self.red_side if color == 'red' else -self.red_side
                else:                              # balok di kiri robot -> tengah di kanannya
                    side = 1.0 if _wrap(math.atan2(p[1] - y, p[0] - x) - ref) > 0 else -1.0
                cx = p[0] + side * half * math.sin(ref)
                cy = p[1] - side * half * math.cos(ref)
                if not self._ahead(pose, cx, cy, ref):
                    continue
                d = math.dist((cx, cy), (x, y))
                if d < score:
                    best, score = (cx, cy, ref, self.width, False, side), d
        return best

    def _ahead(self, pose, cx, cy, h):
        x, y, _ = pose
        if any(math.dist((cx, cy), q) < 0.25 for q in self.passed):
            return False
        if (cx - x) * math.cos(h) + (cy - y) * math.sin(h) < -0.05:
            return False
        off = abs(_wrap(math.atan2(cy - y, cx - x) - self.heading))
        return off < math.radians(165) or math.dist((cx, cy), (x, y)) < 0.6   # dekat: gerbang di samping/belakang tetap sah (robot di 'saku')

    # ---------- PLAN ----------
    def _curve(self, pose, mouth, h, gate):
        """Kurva Hermite dari pose robot (arah = yaw) ke mulut gerbang (arah = h): sudah lurus
        dan di tengah saat tiba di mulut. None bila memotong bidang gerbang / menyenggol balok lain."""
        x, y, yaw = pose
        d = math.dist((x, y), mouth)
        if d < 0.05:
            return None
        m0 = m1 = 1.0 * d
        t0, t1 = (math.cos(yaw) * m0, math.sin(yaw) * m0), (math.cos(h) * m1, math.sin(h) * m1)
        cx, cy, c, s = gate[0], gate[1], math.cos(h), math.sin(h)
        gb = [(cx - s * gate[3] / 2, cy + c * gate[3] / 2), (cx + s * gate[3] / 2, cy - c * gate[3] / 2)]
        others = [p for p in self._landmarks() if min(math.dist(p, q) for q in gb) > 0.12]
        pts = []
        for k in range(0, 21):
            u = k / 20.0
            h00, h10, h01, h11 = 2*u**3 - 3*u**2 + 1, u**3 - 2*u**2 + u, -2*u**3 + 3*u**2, u**3 - u**2
            px = h00 * x + h10 * t0[0] + h01 * mouth[0] + h11 * t1[0]
            py = h00 * y + h10 * t0[1] + h01 * mouth[1] + h11 * t1[1]
            if (px - cx) * c + (py - cy) * s > -APPROACH + 0.1:      # jangan melewati bidang gerbang
                return None
            if any(math.dist((px, py), p) < 0.2 for p in others + gb):
                return None
            pts.append((px, py))
        return pts

    def _plan(self, pose, gate):
        """Jalur: posisi robot -> mulut gerbang (A*/Theta*) -> TENGAH -> keluar."""
        x, y, _ = pose
        cx, cy, h = gate[:3]
        c, s = math.cos(h), math.sin(h)
        along = (x - cx) * c + (y - cy) * s
        lat = -(x - cx) * s + (y - cy) * c
        leave = (cx + 0.15 * c, cy + 0.15 * s)
        path = [(x, y)]
        beside = along > -APPROACH - 0.05 and abs(lat) > gate[3] / 2.0 - 0.03   # di samping balok, bukan di celah
        if along < -APPROACH - 0.05 or beside:     # rencanakan sampai mulut gerbang
            mouth = (cx - APPROACH * c, cy - APPROACH * s)
            curve = self._curve(pose, mouth, h, gate)
            if curve is not None:
                return [tuple(q) for q in planner.resample(curve + [(cx, cy), leave], 0.05)]
            self.grid.build_from_perception(_World([]))
            for p in self._landmarks():
                self.grid.add_disk(*p, min(C.OBSTACLE_R, 0.4 * gate[3]))
            find = planner.thetastar if C.PLANNER == 'theta_apf' else planner.astar
            try:
                raw = find(self.grid, (x, y), mouth)
                if C.PLANNER != 'theta_apf':
                    raw = planner.shortcut(self.grid, raw)
                length = sum(math.dist(a, b) for a, b in zip(raw[:-1], raw[1:]))
                if length > 1.4 * math.dist((x, y), mouth) + 0.1:
                    raw = [(x, y), mouth]          # jangan memutar jauh dari gerbang
            except (ValueError, RuntimeError):
                raw = [(x, y), mouth]
            path += [tuple(q) for q in raw[1:]] + [(cx, cy), leave]
        else:                                      # sudah dekat: kejar garis tengah
            t = min(along + LOOKAHEAD, 0.1)
            path += [(cx + t * c, cy + t * s), leave]
        return [tuple(q) for q in planner.resample(path, 0.05)]

    # ---------- NAVIGATE ----------
    def _clear_ahead(self, dmax=0.6):
        """True bila tidak ada blob balok dalam jarak dmax di depan (aman untuk merayap maju sambil berbelok)."""
        for b in self.blobs:
            x, y, bw, bh = b['bbox']
            base = (y + bh) - C.HORIZON_ROW
            d = 0.15 if y + bh >= C.CAMERA_HEIGHT - 1 else (C.CAMERA_FY * C.CAMERA_OFFSET_Z / base if base > 3 else 9.0)
            if d < dmax:
                return False
        return True

    def _creep(self, v, w):
        """Pivot murni (v=0) diganti belokan lengkung dengan maju pelan bila depan bebas: roda tidak perlu
        berputar mundur melawan gesekan, robot lebih mudah 'lepas' saat berbelok."""
        if C.PIVOT_CREEP > 0 and abs(v) < 0.02 and abs(w) > 0.1 and self._clear_ahead():
            # roda dalam tidak boleh berputar mundur: v >= |w|*TRACK/2 (+ sedikit), dibatasi 0.14 m/s
            return min(0.14, abs(w) * C.TRACK / 2.0 + C.PIVOT_CREEP), w
        return v, w

    def _follow(self, pose):
        x, y, yaw = pose
        i = min(range(len(self.path)), key=lambda k: math.dist(self.path[k], (x, y)))
        tgt = next((p for p in self.path[i:] if math.dist(p, (x, y)) >= LOOKAHEAD), self.path[-1])
        alpha = _wrap(math.atan2(tgt[1] - y, tgt[0] - x) - yaw)
        v = V_NAV * max(0.3, math.cos(alpha))
        w = 2.0 * V_NAV * math.sin(alpha) / max(math.dist(tgt, (x, y)), 0.10)
        if abs(alpha) > 1.2:
            v, w = self._creep(0.0, 1.5 * alpha)
        gx, gy, gw = self.gate[0], self.gate[1], self.gate[3]
        if C.PLANNER == 'theta_apf' and math.dist((gx, gy), (x, y)) > 0.25:   # APF: dorongan menjauh dari balok di depan
            for p in self._landmarks():
                if math.dist(p, (gx, gy)) < 0.7 * gw:   # balok gerbang ini jangan ditolak
                    continue
                d = math.dist(p, (x, y))
                b = _wrap(math.atan2(p[1] - y, p[0] - x) - yaw)
                if d < 0.2 and abs(b) < math.radians(60):
                    w -= math.copysign(0.25 * (1.0 / d - 1.0 / 0.2) * abs(math.cos(b)), b)
        return v, max(-C.W_MAX, min(C.W_MAX, w))

    # ---------- PENGAMAN: jangan menabrak balok yang terlihat ----------
    def _gate_buoys(self):
        if self.gate is None:
            return []
        cx, cy, h, gw = self.gate[:4]
        return [(cx - math.sin(h) * gw / 2, cy + math.cos(h) * gw / 2),
                (cx + math.sin(h) * gw / 2, cy - math.cos(h) * gw / 2)]

    def _safety(self, v, w, why, pose=None):
        """Berlaku di atas rencana apa pun. Jarak dihitung langsung dari baris piksel dasar balok
        (horizon + tinggi kamera), tanpa bergantung pada peta atau pemasangan gerbang."""
        worst = None
        gb = self._gate_buoys()
        for b in self.blobs:
            x, y, bw, bh = b['bbox']
            vb = y + bh
            base = vb - C.HORIZON_ROW
            d = 0.15 if vb >= C.CAMERA_HEIGHT - 1 else (C.CAMERA_FY * C.CAMERA_OFFSET_Z / base if base > 3 else 9.0)
            if d > SAFE_D:
                continue
            lat = ((x + bw / 2.0) - C.CAMERA_CX) * d / C.CAMERA_FX     # + = kanan robot
            rad = bw * d / C.CAMERA_FX / 2.0
            need = ROBOT_HALF + min(rad, 0.06) + MARGIN
            if abs(lat) < need and (worst is None or d < worst[0]):
                p = pixel_to_world(x + bw / 2.0, vb, pose, 0.0) if (pose is not None and gb) else None
                is_g = p is not None and any(math.dist(p, q) < 0.15 for q in gb)
                if not is_g and pose is not None and gb:
                    # pengenalan lewat piksel: lebih tahan terhadap blob terpotong & drift odometri
                    # (posisi dunia dari blob terpotong bisa meleset > 15 cm)
                    for q in gb:
                        pr = self._to_pixel(q, pose)
                        if pr is not None and abs(b['center_px'][0] - pr[0]) < (90 if (x <= 1 or x + bw >= C.CAMERA_WIDTH - 1) else 50) \
                                and abs(vb - pr[1]) < 50:
                            is_g = True
                            break
                worst = (d, lat, is_g)
        if worst is None:
            if self.avoid_hold > 0:        # tahan dorongan beberapa tick supaya tidak kedip HINDARI<->ikuti
                self.avoid_hold -= 1
                w = max(-C.W_MAX, min(C.W_MAX, 0.5 * w + self.avoid_dir * 0.6))
                v = min(v, 0.10)
                return v, w, 'HINDARI_' + why
            return v, w, why
        d, lat, is_gate = worst
        if is_gate:     # balok gerbang yang dituju: JANGAN berhenti total (itu deadlock di mulut gerbang);
            # pelankan dan geser pelan ke arah tengah celah (menjauhi balok yang menyempit)
            v = max(0.05, min(v, 0.06 + 0.3 * (d - 0.2)))
            w = max(-C.W_MAX, min(C.W_MAX, w + (1.0 if lat >= 0 else -1.0) * 0.5 * (need - abs(lat)) / need))
            return v, w, 'PELAN_' + why
        away = 1.0 if lat >= 0 else -1.0            # balok di kanan -> belok kiri (w positif)
        self.avoid_hold, self.avoid_dir = 8, away
        push = min(1.0, 0.35 + (SAFE_D - d))
        w = max(-C.W_MAX, min(C.W_MAX, 0.5 * w + away * 1.2 * push))
        v = 0.0 if d < 0.2 else min(v, 0.04 + 0.3 * (d - 0.2))
        return v, w, 'HINDARI_' + why

    def step(self, pose):
        """Return (v, w, baru_lewat_gerbang)."""
        x, y, yaw = pose                      # LOCALIZE
        if self.heading is None:
            self.heading = yaw
        moved = 0.0 if self.last is None else math.dist(self.last, (x, y))
        self.last = (x, y)
        self.tick += 1
        passed = False

        if self.gate is not None:             # sudah melewati gerbang?
            cx, cy, h, width = self.gate[:4]
            along = (x - cx) * math.cos(h) + (y - cy) * math.sin(h)
            lat = -(x - cx) * math.sin(h) + (y - cy) * math.cos(h)
            if along > 0.05:
                if abs(lat) < width / 2:
                    passed = True
                    self.passed.append((cx, cy))
                    self.turn_pred = max(-0.9, min(0.9, _wrap(h - self.heading)))
                    self.heading = h
                    if self.gate[4]:
                        self.width, self.red_side = width, self.gate[5]
                self.gate, self.path = None, []

        if self.tick % REPLAN_TICKS == 1 or not self.path or passed:
            new = self._find_gate(pose)
            if new is not None:
                if self.gate is None:
                    self.gate = new
                else:
                    old, near = self.gate, math.dist(self.gate[:2], (x, y))
                    same = math.dist(new[:2], old[:2]) < (0.35 if new[4] and old[4] else 0.15)      # pembaruan gerbang yang sama
                    better = near > 0.3 and math.dist(new[:2], (x, y)) < near - 0.1
                    if new[4] and not old[4]:
                        self.gate = new            # pasangan nyata SELALU menggantikan tebakan 1 balok
                    elif (new[4] or not old[4]) and (same or better):
                        self.gate = new
            self.path = [] if self.gate is None else self._plan(pose, self.gate)
        self.lock = self.gate is not None

        if self.gate is not None:
            self.explored, self.sweep_lim, self.flips = 0.0, SWEEP_LIMIT, 0
            self.sweeping = self.recenter = self.to_center = False
            v, w = self._follow(pose)
            why = 'ikuti_jalur'
        else:
            # Gerbang belum terlihat. Arahkan ke perkiraan arah gerbang berikutnya
            # (arah terakhir + belokan antar dua gerbang terakhir), sambil maju pelan.
            aim = _wrap(self.heading + 0.8 * self.turn_pred)
            wall = C.WALL_INNER - 0.35
            ahead_wall = abs(x + 0.35 * math.cos(yaw)) > wall or abs(y + 0.35 * math.sin(yaw)) > wall
            if self.recenter or self.to_center:   # menjauh dari dinding / bergeser ke tengah arena
                aim = math.atan2(-y, -x)
                if self.recenter and max(abs(x), abs(y)) < wall - 0.3:
                    self.recenter = False
            # histeresis: sekali mode sapu, tetap menyapu sampai selesai (tanpa ini robot
            # bolak-balik antara 'cari' dan 'sapu' tepat di ambang dinding dan diam selamanya)
            if not self.sweeping and (self.explored >= SEARCH_ADVANCE or (ahead_wall and not self.recenter)):
                self.sweeping, self.to_center = True, False
            err = _wrap(aim - yaw)
            if not self.sweeping:
                self.explored += moved
                v = V_NAV * 0.6 if abs(err) < 0.5 else 0.0
                w = max(-0.9, min(0.9, 1.5 * err))
                why = 'cari_arah_prediksi'
            else:                              # sapu di tempat; bila sempit gagal -> putaran penuh
                if self.sweep_dir * _wrap(yaw - aim) > self.sweep_lim:
                    self.sweep_dir = -self.sweep_dir
                    self.flips += 1
                v, w, why = 0.0, 0.5 * self.sweep_dir, 'sapu'
                v, w = self._creep(v, w)
                if self.flips >= 2:
                    self.flips = 0
                    if self.sweep_lim < 3.0:
                        self.sweep_lim = 3.0
                    else:                          # putar penuh pun gagal: pindah posisi lalu ulangi
                        self.sweep_lim, self.explored, self.sweeping = SWEEP_LIMIT, SEARCH_ADVANCE - 0.3, False
                        self.recenter = ahead_wall or max(abs(x), abs(y)) > wall
                        self.cycles += 1
                        self.to_center = self.cycles % 2 == 1      # bergantian: maju searah prediksi / ke tengah arena

        v, w, why = self._safety(v, w, why, pose)

        # PENGAMAN DIAM: tidak bergerak & tidak berputar 2 detik padahal ada tujuan -> mundur sebentar lalu rencana ulang
        self.hist.append((x, y, yaw))
        self.hist = self.hist[-60:]
        if self.back > 0:
            self.back -= 1
            v, w, why = -0.08, 0.0, 'mundur'
            if self.back == 0:
                self.path, self.hist = [], []
        elif len(self.hist) == 60 and self.gate is not None:
            moved60 = math.dist(self.hist[0][:2], self.hist[-1][:2])
            turned60 = max(abs(_wrap(h[2] - self.hist[0][2])) for h in self.hist)
            if moved60 < 0.03 and turned60 < 0.12:
                # kamera tidak melihat ke belakang: mundur hanya bila peta menunjukkan belakang robot kosong
                rear = [(x - d * math.cos(yaw), y - d * math.sin(yaw)) for d in (0.2, 0.3, 0.4)]
                clear = all(math.dist(r, p) > 0.28 for r in rear for p in self._landmarks())
                if clear:
                    self.back = 35
                else:
                    self.hist = []

        if self.tick % 5 == 0:
            g = None if self.gate is None else tuple(round(float(a), 2) for a in self.gate[:4])
            boxes = ' '.join(f"{b['color']}={b['bbox']}" for b in self.blobs[:6])
            peta = ' '.join(f"{c[0]}({m['p'][0]:.2f},{m['p'][1]:.2f},n{m['n']})"
                            for c in self.map for m in self.map[c] if m['n'] >= 3)
            self.log.write(f"pose=({x:.2f},{y:.2f},{yaw:.2f}) {why} v={v:.2f} w={w:.2f} gate={g} "
                           f"kandidat={self.cands} PETA[{peta}] {boxes}\n")
            self.log.flush()
        return v, w, passed