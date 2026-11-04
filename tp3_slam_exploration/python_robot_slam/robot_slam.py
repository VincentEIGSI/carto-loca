#!/usr/bin/env python3
"""
robot_slam.py - Exploration autonome + localisation + cartographie simultanées (SLAM 2D)
Robot mécanum ESP32 + LiDAR LD06, protocole HTTP de RobotControl.pde.

Boucle (un "pas") :
  1. scan            GET /scan  (8 octets de pose + 5 octets par point)
  2. localisation    le scan est comparé à la carte déjà construite (champ de vraisemblance,
                     recherche multi-résolution autour de la pose prévue par l'odométrie)
  3. cartographie    grille d'occupation 5 cm (log-odds), lancer de rayons
  4. décision        frontière = case libre voisine d'une case jamais vue ; plus court chemin
                     (rayon du robot + marge) vers la frontière la moins chère
  5. commande        /forward /backward /left /right pendant une durée = distance / vitesse apprise,
                     raccourcie par la distance libre mesurée par le LiDAR
Fin : plus aucune frontière accessible. Sorties : carte vectorielle .txt (x1,y1,x2,y2 en m),
.json, grille .csv, trajectoire .csv, image .png.

Usage :
  pip install -r requirements.txt
  python robot_slam.py --sim                       # essai sans robot, dans la salle reconstruite des scans 03-09
  python robot_slam.py --sim salle_scans.txt       # ... ou dans n'importe quelle carte vectorielle
  python robot_slam.py --robot http://192.168.4.1  # vrai robot (connecté à son Wi-Fi)
  Arrêt d'urgence : espace dans la fenêtre, Ctrl+C dans le terminal (envoie /stop).
"""
import argparse, heapq, json, math, os, struct, sys, time, urllib.request
import numpy as np
from scipy import ndimage

# ------------------------------------------------------------------ paramètres
RES = 0.05            # taille d'une case (m)
NG = 400              # grille 20 m x 20 m
OCC, FREE = 1.0, -0.25  # seuils log-odds : occupé / libre
DCAP = 0.6            # distance max du champ de vraisemblance (m)
SIG_C, SIG_F = 0.16, 0.05  # écarts-types grossier / fin (m)
CU = 0.12             # valeur d'une case jamais vue dans le champ de vraisemblance
D2R = math.pi / 180


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def compose(p, d):
    c, s = math.cos(p[2]), math.sin(p[2])
    return (p[0] + c * d[0] - s * d[1], p[1] + s * d[0] + c * d[1], wrap(p[2] + d[2]))


def inverse(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return (-(c * p[0] + s * p[1]), -(-s * p[0] + c * p[1]), wrap(-p[2]))


# ------------------------------------------------------------------ carte (grille d'occupation)
class Grid:
    def __init__(self, x0, y0):
        self.ox, self.oy = x0 - NG * RES / 2, y0 - NG * RES / 2
        self.L = np.zeros((NG, NG), np.float32)        # tableaux indexés [j, i] (j = y, i = x)
        self.seen = np.zeros((NG, NG), bool)
        self.dt = np.full((NG, NG), DCAP, np.float32)
        self.Fc = np.full((NG, NG), CU, np.float32)
        self.Ff = np.full((NG, NG), CU, np.float32)
        self.box = None                                # i0, j0, i1, j1 de la zone vue

    def cell(self, x, y):
        return (np.floor((np.asarray(x) - self.ox) / RES).astype(int),
                np.floor((np.asarray(y) - self.oy) / RES).astype(int))

    def center(self, i, j):
        return self.ox + (i + 0.5) * RES, self.oy + (j + 0.5) * RES

    def integrate(self, pose, px, py, hit):
        """px, py : points dans le repère du robot ; hit : 1 = obstacle touché, 0 = rayon sans écho (libre seulement)."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        wx, wy = pose[0] + c * px - s * py, pose[1] + s * px + c * py
        i0, j0 = (int(v) for v in self.cell(pose[0], pose[1]))
        if not (1 <= i0 < NG - 1 and 1 <= j0 < NG - 1):
            print("! le robot sort de la zone de 20 m x 20 m prévue pour la carte")
            return
        n = len(px)
        r = np.hypot(wx - pose[0], wy - pose[1])
        cnt = np.maximum(2, np.ceil(r / (RES * 0.5)).astype(int) + 1)
        ray = np.repeat(np.arange(n), cnt)
        start = np.cumsum(cnt) - cnt
        u = (np.arange(cnt.sum()) - np.repeat(start, cnt)) / np.repeat(cnt - 1, cnt)
        sx, sy = pose[0] + u * (wx - pose[0])[ray], pose[1] + u * (wy - pose[1])[ray]
        si, sj = self.cell(sx, sy)
        ok = (si >= 0) & (sj >= 0) & (si < NG) & (sj < NG)
        free = np.unique(sj[ok] * NG + si[ok])
        ei, ej = self.cell(wx[hit == 1], wy[hit == 1])
        okh = (ei >= 0) & (ej >= 0) & (ei < NG) & (ej < NG)
        hits = np.unique(ej[okh] * NG + ei[okh])
        free = np.setdiff1d(free, hits, assume_unique=True)
        L, sn = self.L.ravel(), self.seen.ravel()
        L[free] = np.maximum(-3, L[free] - 0.35)
        L[hits] = np.minimum(5, L[hits] + 1.1)
        sn[free] = True
        sn[hits] = True
        jj, ii = np.nonzero(self.seen)
        self.box = (ii.min(), jj.min(), ii.max(), jj.max())
        self._fill_gaps()
        self._refresh()

    def _fill_gaps(self):
        """Petits trous entre deux rayons voisins : considérés comme vus."""
        i0, j0, i1, j1 = self.box
        a, b, c, d = max(1, i0 - 2), max(1, j0 - 2), min(NG - 1, i1 + 3), min(NG - 1, j1 + 3)
        k = np.ones((3, 3)); k[1, 1] = 0
        for _ in range(2):
            sub = self.seen[b:d, a:c]
            n = ndimage.convolve(sub.astype(np.uint8), k.astype(np.uint8), mode="constant")
            self.seen[b:d, a:c] = sub | (n >= 5)

    def _refresh(self):
        i0, j0, i1, j1 = self.box
        pad = int(DCAP / RES) + 2
        a, b, c, d = max(0, i0 - pad), max(0, j0 - pad), min(NG, i1 + pad + 1), min(NG, j1 + pad + 1)
        occ = self.L[b:d, a:c] > OCC
        dist = ndimage.distance_transform_edt(~occ) * RES if occ.any() else np.full(occ.shape, DCAP)
        dist = np.minimum(dist, DCAP).astype(np.float32)
        self.dt[b:d, a:c] = dist
        sn = self.seen[b:d, a:c]
        self.Fc[b:d, a:c] = np.where(sn, np.exp(-dist ** 2 / (2 * SIG_C ** 2)), CU)
        self.Ff[b:d, a:c] = np.where(sn, np.exp(-dist ** 2 / (2 * SIG_F ** 2)), CU)

    # --- comparaison scan / carte
    def score(self, F, px, py, poses):
        """Score moyen (0..1) de chaque pose candidate (M x 3) : champ de vraisemblance interpolé."""
        c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
        fx = (poses[:, 0:1] + c * px - s * py - self.ox) / RES - 0.5
        fy = (poses[:, 1:2] + s * px + c * py - self.oy) / RES - 0.5
        i, j = np.floor(fx).astype(int), np.floor(fy).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < NG - 1) & (j < NG - 1)
        i, j = np.clip(i, 0, NG - 2), np.clip(j, 0, NG - 2)
        tx, ty = fx - i, fy - j
        v = (F[j, i] * (1 - tx) + F[j, i + 1] * tx) * (1 - ty) + (F[j + 1, i] * (1 - tx) + F[j + 1, i + 1] * tx) * ty
        return (v * ok).sum(1) / px.size

    def match(self, px, py, guess, wt, wr, levels=4):
        """Recherche exhaustive multi-résolution autour de la pose prévue (translation +-wt, rotation +-wr)."""
        cx, cy, ct = guess
        rt, rr, lam = wt, wr, 0.04
        g = np.arange(-4, 5)
        A, B, T = np.meshgrid(g, g, g, indexing="ij")
        A, B, T = A.ravel(), B.ravel(), T.ravel()
        for lev in range(levels):
            st, sr = rt / 4, rr / 4
            poses = np.stack([cx + A * st, cy + B * st, ct + T * sr], 1)
            s = self.score(self.Fc if lev < 2 else self.Ff, px, py, poses)
            dth = (poses[:, 2] - guess[2] + math.pi) % (2 * math.pi) - math.pi
            s = s - lam * (((poses[:, 0] - guess[0]) ** 2 + (poses[:, 1] - guess[1]) ** 2) / wt ** 2 + dth ** 2 / wr ** 2)
            k = int(np.argmax(s))
            cx, cy, ct = poses[k]
            rt, rr = st * 1.5, sr * 1.5
        return (float(cx), float(cy), float(ct))

    def quality(self, px, py, pose):
        """Part des points tombant à moins de 10 cm d'un obstacle connu, parmi ceux qui tombent en zone connue."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        i, j = self.cell(pose[0] + c * px - s * py, pose[1] + s * px + c * py)
        ok = (i >= 0) & (j >= 0) & (i < NG) & (j < NG)
        i, j = i[ok], j[ok]
        known = self.seen[j, i]
        n = int(known.sum())
        return (float((self.dt[j, i][known] <= 0.10).sum()) / n if n else 0.0), n


# ------------------------------------------------------------------ robots : simulation et ESP32
def read_segments(path):
    out = []
    for ln in open(path, encoding="utf-8"):
        ln = ln.strip()
        if not ln or ln.startswith("#"):
            continue
        v = [float(x) for x in ln.replace(";", ",").split(",")[:4]]
        if len(v) == 4:
            out.append(v)
    return np.array(out)


class SimRobot:
    """Robot simulé : vitesses réelles différentes des vitesses supposées, glissement, bruit LiDAR, collisions."""
    name = "simulation"

    def __init__(self, segs, start=(0, 0, 0), speed=25.0, slip=0.10, seed=1, half_rot=True, settle=0.45):
        self.segs, self.pose, self.speed, self.slip = np.asarray(segs, float), tuple(start), speed, slip
        self.rng = np.random.default_rng(seed)
        self.v = dict(fwd=0.17, side=0.135, rot=68 * D2R)
        self.half_rot, self.settle = half_rot, settle

    def scan(self, n=450):
        a = np.arange(n) * 2 * math.pi / n + self.rng.uniform(-1e-3, 1e-3, n)
        ang = self.pose[2] + a
        dx, dy = np.cos(ang)[:, None], np.sin(ang)[:, None]
        s = self.segs
        ex, ey = (s[:, 2] - s[:, 0])[None], (s[:, 3] - s[:, 1])[None]
        den = dx * ey - dy * ex
        qx, qy = s[:, 0][None] - self.pose[0], s[:, 1][None] - self.pose[1]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (qx * ey - qy * ex) / den
            u = (qx * dy - qy * dx) / den
        t = np.where((np.abs(den) > 1e-12) & (t > 1e-4) & (u >= 0) & (u <= 1), t, np.inf).min(1)
        ok = np.isfinite(t) & (t < 11) & (self.rng.random(n) > 0.004)
        time.sleep(0.1 / self.speed)
        return dict(a=a[ok], r=t[ok] + 0.012 * self.rng.standard_normal(ok.sum()), i=np.full(ok.sum(), 200),
                    pose=None, truth=self.pose)

    def _collides(self, x, y):
        s = self.segs
        ex, ey = s[:, 2] - s[:, 0], s[:, 3] - s[:, 1]
        t = np.clip(((x - s[:, 0]) * ex + (y - s[:, 1]) * ey) / (ex ** 2 + ey ** 2), 0, 1)
        return (np.hypot(x - s[:, 0] - t * ex, y - s[:, 1] - t * ey) < 0.12).any()

    def move(self, cmd, ms):
        t = ms / 1000
        rt = t / 2 if self.half_rot else t
        f = 1 + self.slip * self.rng.standard_normal()
        bx = by = dth = 0.0
        if cmd in ("forward", "backward"):
            bx = (1 if cmd == "forward" else -1) * self.v["fwd"] * t * f
        elif cmd in ("left", "right"):
            by = (1 if cmd == "left" else -1) * self.v["side"] * t * f
        else:
            dth = (1 if cmd == "rotateleft" else -1) * self.v["rot"] * rt * f
        if not cmd.startswith("rot"):
            by += self.slip * 0.1 * t * self.rng.standard_normal()
            dth = self.slip * 1.2 * D2R * self.rng.standard_normal()
        steps = max(1, int(math.ceil(math.hypot(bx, by) / 0.01)))
        q = self.pose
        for k in range(1, steps + 1):
            u = k / steps
            nq = compose(self.pose, (bx * u, by * u, dth * u))
            if self._collides(nq[0], nq[1]):
                break
            q = nq
        self.pose = q
        time.sleep((ms / 1000 + self.settle) / self.speed)

    def stop(self):
        pass

    def set_pose(self, p):
        pass


class HttpRobot:
    """Robot réel : mêmes requêtes que RobotControl.pde."""
    name = "ESP32"

    def __init__(self, base, settle=0.45, half_rot=True):
        self.base, self.settle, self.half_rot = base.rstrip("/"), settle, half_rot

    def _get(self, path, timeout=2.5):
        with urllib.request.urlopen(self.base + path, timeout=timeout) as r:
            return r.read()

    def scan(self):
        err = None
        for _ in range(2):
            try:
                b = self._get("/scan")
                if len(b) < 8:
                    raise ValueError("en-tête incomplet")
                x, y, ang, n = struct.unpack_from("<hhHH", b, 0)
                if not (1 <= n <= 460) or len(b) != 8 + 5 * n or ang >= 36000:
                    raise ValueError("scan invalide (%d octets, n=%d)" % (len(b), n))
                d = np.frombuffer(b, np.dtype([("a", "<u2"), ("d", "<u2"), ("i", "u1")]), count=n, offset=8)
                if (d["a"] > 36000).any():
                    raise ValueError("angle invalide")
                return dict(a=d["a"] / 100.0 * D2R, r=d["d"] / 1000.0, i=d["i"].astype(int),
                            pose=(x / 1000, y / 1000, ang / 100 * D2R), truth=None)
            except Exception as e:  # noqa
                err = e
                time.sleep(0.15)
        raise RuntimeError("scan impossible : %s" % err)

    def move(self, cmd, ms):
        ms = int(max(0, min(2000, round(ms))))
        self._get("/%s?time=%d" % (cmd, ms))
        time.sleep(ms / 1000 * (0.5 if cmd.startswith("rotate") and self.half_rot else 1) + self.settle)

    def stop(self):
        try:
            self._get("/stop", 1.5)
        except Exception:  # noqa
            pass

    def set_pose(self, p):
        try:
            a = int(round(math.degrees(p[2]) * 100)) % 36000
            self._get("/pose?x=%d&y=%d&z=%d" % (round(p[0] * 1000), round(p[1] * 1000), a), 1.5)
        except Exception:  # noqa
            pass


# ------------------------------------------------------------------ SLAM + exploration
AXES = {"forward": (1, 0), "backward": (-1, 0), "left": (0, 1), "right": (0, -1)}
SWAP = {"forward": "backward", "backward": "forward", "left": "right", "right": "left"}


class Explorer:
    def __init__(self, robot, a, view=None):
        self.robot, self.a, self.view = robot, a, view
        self.grid = None
        self.est = self.odo = tuple(a.start)
        self.traj, self.odo_traj, self.truth_traj, self.errs, self.odo_errs, self.log_rows = [], [], [], [], [], []
        self.v = dict(fwd=None, side=None, rot=None)       # vitesses apprises
        self.sgn = dict(fwd=1, side=1, rot=1)              # sens réel des commandes (détecté automatiquement)
        self.T = None                                      # repère simulé -> repère SLAM
        self.black, self.fronts, self.target, self.path = [], [], None, None
        self.steps = self.rejects = self.lost = self.block_run = 0
        self.dist = 0.0
        self.started = self.done = self.stop_req = False
        self.last = None
        self.vec = None

    # --- utilitaires
    def say(self, m):
        print(time.strftime("%H:%M:%S"), m, flush=True)

    def velo(self):
        a = self.a
        return dict(fwd=self.v["fwd"] or a.vf, side=self.v["side"] or a.vs, rot=(self.v["rot"] or a.vr) * D2R)

    def predict(self, cmd, ms):
        v, t = self.velo(), ms / 1000
        rt = t / 2 if self.a.half_rot else t
        f, l, r = self.sgn["fwd"] * v["fwd"] * t, self.sgn["side"] * v["side"] * t, self.sgn["rot"] * v["rot"] * rt
        return {"forward": (f, 0, 0), "backward": (-f, 0, 0), "left": (0, l, 0), "right": (0, -l, 0),
                "rotateleft": (0, 0, r), "rotateright": (0, 0, -r)}[cmd]

    def points(self, sc):
        a = (-1 if self.a.flip else 1) * sc["a"] + math.radians(self.a.ang_off)
        r, ok = sc["r"], (sc["r"] >= 0.06) & (sc["i"] >= self.a.min_int)
        near = ok & (r <= self.a.max_range)
        far = ok & (r > self.a.max_range)
        order = np.argsort(a[near])
        an, rn = a[near][order], r[near][order]
        hx, hy = rn * np.cos(an), rn * np.sin(an)
        fa = a[far]
        fx, fy = self.a.max_range * np.cos(fa), self.a.max_range * np.sin(fa)
        sub = max(1, int(round(len(hx) / 150)))
        return dict(a=an, r=rn, x=hx, y=hy, sx=hx[::sub], sy=hy[::sub],
                    fx=np.concatenate([hx, fx]), fy=np.concatenate([hy, fy]),
                    fh=np.concatenate([np.ones(len(hx), int), np.zeros(len(fx), int)]))

    # --- un scan : localisation puis mise à jour de la carte
    def sense(self, guess, cmd, ms):
        sc = self.robot.scan()
        P = self.points(sc)
        if len(P["sx"]) < 30:
            raise RuntimeError("scan trop pauvre (%d points)" % len(P["sx"]))
        acc, pose, q, t0 = True, guess, None, time.perf_counter()
        if not self.started:
            pose = tuple(guess)
            if sc["truth"] is not None:
                self.T = compose(guess, inverse(sc["truth"]))
        elif self.a.slam:
            d = math.hypot(guess[0] - self.est[0], guess[1] - self.est[1])
            w = max(0.12, min(0.4, 0.5 * d + 0.1))
            wr = max(6 * D2R, min(14 * D2R, 8 * D2R + abs(guess[2] - self.est[2]) * 1.5))
            m = self.grid.match(P["sx"], P["sy"], guess, w, wr)
            q = self.grid.quality(P["sx"], P["sy"], m)
            thr, mink = self.a.q_thr, max(30, 0.2 * len(P["sx"]))
            if not (q[0] >= thr and q[1] >= mink):          # recalage douteux : nouvelle recherche, fenêtre large
                m2 = self.grid.match(P["sx"], P["sy"], guess, 0.5, 20 * D2R)
                q2 = self.grid.quality(P["sx"], P["sy"], m2)
                if q2[0] > q[0]:
                    m, q = m2, q2
            acc = q[0] >= thr and q[1] >= mink
            if acc:
                pose = m
            else:
                self.rejects += 1
                self.lost += 1
                self.say("! recalage refusé (qualité %d %%, %d pts connus)" % (round(100 * q[0]), q[1]))
        self.last = dict(q=q, ms=(time.perf_counter() - t0) * 1000)
        if acc:
            self.lost = 0
            if self.started and cmd and self.a.learn and self.a.slam:
                self.learn(cmd, ms, compose(inverse(self.est), pose))
            self.dist += math.hypot(pose[0] - self.est[0], pose[1] - self.est[1])
            self.est = pose
            self.grid.integrate(self.est, P["fx"], P["fy"], P["fh"])
            self.traj.append(self.est)
            self.started = True
        else:
            self.est = guess
        if sc["truth"] is not None and self.T is not None:
            tp = compose(self.T, sc["truth"])
            self.truth_traj.append(tp)
            self.errs.append(math.hypot(tp[0] - self.est[0], tp[1] - self.est[1]))
            self.odo_errs.append(math.hypot(tp[0] - self.odo[0], tp[1] - self.odo[1]))
        self.P = P
        return acc

    def learn(self, cmd, ms, rel):
        """Corrige vitesses et sens des commandes d'après le déplacement réellement mesuré par le scan."""
        if cmd in AXES:
            key = "fwd" if cmd in ("forward", "backward") else "side"
            ax = AXES[cmd]
            m = (rel[0] * ax[0] + rel[1] * ax[1]) * self.sgn[key]
            nom = self.velo()[key]
            if self.v[key] is None and m < -0.03:
                self.sgn[key] = -1
                m = -m
                self.say("! le robot va dans le sens opposé à « %s » : sens corrigé automatiquement" % cmd)
            if abs(nom * ms / 1000) > 0.04 and m > 0:
                first = self.v[key] is None
                v = max(nom * (0.15 if first else 0.4), min(nom * (5 if first else 2.5), m / (ms / 1000)))
                self.v[key] = v if first else 0.7 * nom + 0.3 * v
                if first:
                    self.say("vitesse %s mesurée : %.3f m/s" % ("d'avance" if key == "fwd" else "latérale", self.v[key]))
        else:
            sg = 1 if cmd == "rotateleft" else -1
            rt = ms / 1000 * (0.5 if self.a.half_rot else 1)
            nom = self.velo()["rot"]
            m = sg * rel[2] * self.sgn["rot"]
            if self.v["rot"] is None and m < -3 * D2R and abs(nom * rt) > 6 * D2R:
                self.sgn["rot"] = -1
                m = -m
            if abs(nom * rt) > 6 * D2R and m > 0:
                first = self.v["rot"] is None
                v = max(nom * (0.15 if first else 0.4), min(nom * (5 if first else 2.5), m / rt))
                self.v["rot"] = (v if first else 0.7 * nom + 0.3 * v) / D2R

    def first_scan(self):
        g = tuple(self.a.start)
        self.grid = Grid(g[0], g[1])
        self.est = self.odo = g
        self.sense(g, None, 0)
        self.odo_traj.append(self.odo[:2])
        self.say("Premier scan : %d points. Pose de départ = (%.2f, %.2f, %.0f°)." % (len(self.P["x"]), g[0], g[1], math.degrees(g[2])))

    def exec_move(self, cmd, ms):
        d = self.predict(cmd, ms)
        guess = compose(self.est, d)
        self.odo = compose(self.odo, d)
        self.odo_traj.append(self.odo[:2])
        if self.a.send_pose:
            self.robot.set_pose(self.est)
        self.robot.move(cmd, ms)
        if self.stop_req:
            return False
        self.sense(guess, cmd, ms)
        self.steps += 1
        self.log_rows.append((self.steps, cmd, ms))
        return True

    # --- décision : frontières et plus court chemin
    def plan(self):
        g = self.grid
        i0, j0, i1, j1 = g.box
        i0, j0, i1, j1 = max(1, i0), max(1, j0), min(NG - 2, i1), min(NG - 2, j1)
        sI, sJ = (int(v) for v in g.cell(self.est[0], self.est[1]))
        if not (i0 <= sI <= i1 and j0 <= sJ <= j1):
            return None
        rI = self.a.radius + self.a.margin
        near = int(math.ceil(0.28 / RES))
        sub = (slice(j0, j1 + 1), slice(i0, i1 + 1))
        free = g.seen[sub] & (g.L[sub] < FREE)
        trav = free & (g.dt[sub] >= rI)
        yy, xx = np.mgrid[j0:j1 + 1, i0:i1 + 1]
        trav |= free & (g.L[sub] < 0.3) & (np.abs(xx - sI) <= near) & (np.abs(yy - sJ) <= near)
        H, W = trav.shape
        cost = np.full((H, W), np.inf)
        par = np.full((H, W, 2), -1, np.int32)
        dtl = g.dt[sub]
        cost[sJ - j0, sI - i0] = 0
        hp = [(0.0, sJ - j0, sI - i0)]
        N8 = ((1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414))
        tr = trav.tolist()
        while hp:
            c, j, i = heapq.heappop(hp)
            if c > cost[j, i] + 1e-9:
                continue
            for di, dj, w in N8:
                a_, b_ = i + di, j + dj
                if not (0 <= a_ < W and 0 <= b_ < H) or not tr[b_][a_]:
                    continue
                if di and dj and not (tr[j][i + di] and tr[j + dj][i]):
                    continue
                d = dtl[b_, a_]
                nc = c + w * RES + ((rI + 0.15 - d) * 3 * RES if d < rI + 0.15 else 0)
                if nc < cost[b_, a_]:
                    cost[b_, a_] = nc
                    par[b_, a_] = (j, i)
                    heapq.heappush(hp, (nc, b_, a_))
        unseen = ~g.seen[sub]
        edge = np.zeros_like(unseen)
        edge[:, 1:] |= unseen[:, :-1]; edge[:, :-1] |= unseen[:, 1:]; edge[1:, :] |= unseen[:-1, :]; edge[:-1, :] |= unseen[1:, :]
        fr = edge & np.isfinite(cost)
        lab, n = ndimage.label(fr, structure=np.ones((3, 3)))
        clusters = []
        for k in range(1, n + 1):
            jj, ii = np.nonzero(lab == k)
            cs = cost[jj, ii]
            b = int(np.argmin(cs))
            cx, cy = g.center(ii.mean() + i0, jj.mean() + j0)
            clusters.append(dict(n=len(jj), cell=(jj[b], ii[b]), cost=float(cs[b]), c=(float(cx), float(cy))))
        self.fronts = [c["c"] for c in clusters if c["n"] >= self.a.min_front]
        ok = [c for c in clusters if c["n"] >= self.a.min_front and
              not any(math.hypot(b[0] - c["c"][0], b[1] - c["c"][1]) < 0.45 for b in self.black)]
        if not ok:
            return None
        tg = min(ok, key=lambda c: c["cost"] - 0.02 * min(c["n"], 25))
        path, (j, i) = [], tg["cell"]
        while j >= 0:
            x, y = g.center(i + i0, j + j0)
            path.append((x, y))
            j, i = par[j, i]
        path.reverse()
        return dict(target=tg["c"], cost=tg["cost"], path=path, trav=lambda x, y: self._trav(trav, i0, j0, x, y))

    def _trav(self, trav, i0, j0, x, y):
        i, j = (int(v) for v in self.grid.cell(x, y))
        i, j = i - i0, j - j0
        return 0 <= j < trav.shape[0] and 0 <= i < trav.shape[1] and bool(trav[j, i])

    def pick_move(self, pl):
        e, sm = self.est, self.a.step
        wp = pl["path"][-1]
        for k in range(1, len(pl["path"])):
            p = pl["path"][k]
            d = math.hypot(p[0] - e[0], p[1] - e[1])
            if d > sm and k > 1:
                break
            n = max(1, int(math.ceil(d / RES)))
            if all(pl["trav"](e[0] + (p[0] - e[0]) * u / n, e[1] + (p[1] - e[1]) * u / n) for u in range(1, n)):
                wp = p
            else:
                break
        dx, dy = wp[0] - e[0], wp[1] - e[1]
        c, s = math.cos(e[2]), math.sin(e[2])
        bx, by = c * dx + s * dy, -s * dx + c * dy
        cf, cs = ("forward" if bx >= 0 else "backward"), ("left" if by >= 0 else "right")
        opts = [(cf, abs(bx)), (cs, abs(by))] if abs(bx) >= abs(by) else [(cs, abs(by)), (cf, abs(bx))]
        rr, v, first = self.a.radius, self.velo(), None
        for cmd, c0 in opts:
            if c0 < 0.04 and first:
                continue
            ph = math.atan2(AXES[cmd][1], AXES[cmd][0])
            da = (self.P["a"] - ph + math.pi) % (2 * math.pi) - math.pi
            fw, lat = self.P["r"] * np.cos(da), np.abs(self.P["r"] * np.sin(da))
            m = (np.abs(da) <= 1.2) & (fw > 0) & (lat < rr + 0.05)
            free = float(fw[m].min()) if m.any() else math.inf
            self.free_ahead = free
            comp = min(c0, sm, free - (rr + 0.06))
            first = first or cmd
            if comp < 0.05:
                continue
            key = "fwd" if cmd in ("forward", "backward") else "side"
            ms = max(150, min(2000, comp / v[key] * 1000))
            if self.v[key] is None and self.a.learn:
                ms = min(ms, 400)                         # vitesse pas encore mesurée : mouvement court par prudence
            real = SWAP[cmd] if self.sgn[key] < 0 else cmd
            return dict(cmd=real, ms=ms, comp=min(comp, v[key] * ms / 1000))
        return dict(blocked=True, cmd=first)

    # --- boucle principale
    def run(self):
        a = self.a
        try:
            self.first_scan()
            self.refresh_view()
            while not self.stop_req:
                if self.steps >= a.max_steps:
                    self.say("Limite de pas atteinte"); break
                if self.lost >= 3:
                    self.say("Localisation perdue : robot arrêté"); break
                pl = self.plan()
                if pl is None:
                    self.say("Exploration terminée : plus aucune zone inconnue accessible"); self.done = True; break
                self.target, self.path = pl["target"], pl["path"]
                if pl["cost"] < 0.3:
                    self.black.append(pl["target"]); continue
                mv = self.pick_move(pl)
                if mv.get("blocked"):
                    self.block_run += 1
                    self.black.append(pl["target"])
                    self.say("obstacle trop proche (%s) : cible abandonnée" % mv["cmd"])
                    if self.block_run >= 10:
                        self.say("Dix cibles de suite bloquées : arrêt, vérifiez le robot"); break
                    continue
                self.block_run = 0
                before = self.est
                if not self.exec_move(mv["cmd"], mv["ms"]):
                    break
                moved = math.hypot(self.est[0] - before[0], self.est[1] - before[1])
                if mv["comp"] > 0.08 and moved < 0.3 * mv["comp"]:
                    self.say("le robot n'avance presque pas (%d cm au lieu de %d)" % (moved * 100, mv["comp"] * 100))
                    self.black.append(self.target)
                self.say("pas %3d  %-8s %4d ms  pose (%.2f, %.2f, %.0f°)  qualité %s  %.0f ms" % (
                    self.steps, mv["cmd"], mv["ms"], self.est[0], self.est[1], math.degrees(self.est[2]),
                    "-" if not self.last["q"] else "%d %%" % round(100 * self.last["q"][0]), self.last["ms"]))
                self.refresh_view()
        except KeyboardInterrupt:
            self.say("Ctrl+C : arrêt")
        finally:
            self.robot.stop()
        return self.done

    def refresh_view(self):
        if self.view:
            self.view.update(self)
            self.stop_req = self.stop_req or self.view.stop

    # --- extraction de la carte vectorielle (murs rectilignes)
    def vector_map(self, rectify=True):
        g = self.grid
        jj, ii = np.nonzero(g.L > OCC)
        P = np.stack(g.center(ii, jj), 1)
        self.vec = lines_from_points(P, rectify)
        return self.vec

    def evaluate(self, segs):
        """Simulation : compare la carte à la vérité (placée dans le repère SLAM)."""
        g, T = self.grid, self.T
        res = dict(err_mean=float(np.mean(self.errs)), err_max=float(np.max(self.errs)),
                   odo_mean=float(np.mean(self.odo_errs)), odo_max=float(np.max(self.odo_errs)))
        truth = np.zeros((NG, NG), bool)
        for s in segs:
            p, q = compose(T, (s[0], s[1], 0)), compose(T, (s[2], s[3], 0))
            n = max(2, int(math.hypot(q[0] - p[0], q[1] - p[1]) / 0.02))
            i, j = g.cell(np.linspace(p[0], q[0], n), np.linspace(p[1], q[1], n))
            ok = (i >= 0) & (j >= 0) & (i < NG) & (j < NG)
            truth[j[ok], i[ok]] = True
        occ = g.L > OCC
        d_occ = ndimage.distance_transform_edt(~occ) * RES if occ.any() else np.full(occ.shape, 9)
        d_tru = ndimage.distance_transform_edt(~truth) * RES
        res["murs_retrouves"] = float((d_occ[truth] <= 0.10).mean())
        res["cases_justes"] = float((d_tru[occ] <= 0.10).mean())
        return res


def lines_from_points(P, rectify=True, dmax=0.06, nmin=5, lmin=0.35, gap=0.6, max_lines=60, seed=3):
    """Murs = droites ajustées sur les cases occupées (RANSAC), puis rectifiées : angle dominant, axes, fusion."""
    from scipy.spatial import cKDTree
    rng = np.random.default_rng(seed)
    if len(P) > 2500:
        P = P[::2]
    pts, segs = P.copy(), []
    for _ in range(max_lines):
        if len(pts) < nmin:
            break
        tree = cKDTree(pts)
        _, nb = tree.query(pts, k=min(10, len(pts)), distance_upper_bound=1.2)
        best = None
        for _ in range(min(1000, 3 * len(pts))):
            i = int(rng.integers(len(pts)))
            cand = [x for x in nb[i][1:] if x < len(pts)]
            if not cand:
                continue
            a, b = pts[i], pts[int(rng.choice(cand))]
            L = np.hypot(*(b - a))
            if L < 0.05:
                continue
            u = (b - a) / L
            rel = pts - a
            inl = np.nonzero(np.abs(rel[:, 0] * u[1] - rel[:, 1] * u[0]) <= dmax)[0]
            if len(inl) < nmin or (best and len(inl) <= best[0]):
                continue
            t = rel[inl] @ u
            o = np.argsort(t)
            inl, t = inl[o], t[o]
            cut = np.nonzero(np.diff(t) > gap)[0] + 1
            runs = np.split(np.arange(len(inl)), cut)
            run = max(runs, key=len)
            if len(run) >= nmin and t[run[-1]] - t[run[0]] >= lmin and (not best or len(run) > best[0]):
                best = (len(run), inl[run], u, a)
        if not best:
            break
        _, idx, u, a = best
        Q = pts[idx]
        m = Q.mean(0)
        w, v = np.linalg.eigh(np.cov((Q - m).T))
        d = v[:, 1]
        tt = (Q - m) @ d
        if tt.max() - tt.min() >= lmin:
            segs.append(dict(a=m + tt.min() * d, b=m + tt.max() * d, w=len(Q)))
        pts = np.delete(pts, idx, 0)
    if not rectify or not segs:
        return [[*s["a"], *s["b"]] for s in segs]
    # angle dominant des murs, modulo 90°
    hist = np.zeros(90)
    ang = []
    for s in segs:
        d = s["b"] - s["a"]
        t = math.degrees(math.atan2(d[1], d[0])) % 90
        ang.append(t)
        L = np.hypot(*d)
        for k in range(-3, 4):
            hist[(int(round(t)) + k) % 90] += L * (1 - abs(k) / 4)
    b0 = int(np.argmax(hist))
    sw = sd = 0.0
    for s, t in zip(segs, ang):
        dd = (t - b0 + 45) % 90 - 45
        if abs(dd) <= 6:
            L = np.hypot(*(s["b"] - s["a"])); sw += L; sd += L * dd
    th = math.radians(b0 + (sd / sw if sw else 0))
    c, s_ = math.cos(th), math.sin(th)
    to_uv = lambda p: np.array([c * p[0] + s_ * p[1], -s_ * p[0] + c * p[1]])
    from_uv = lambda u, v: (c * u - s_ * v, s_ * u + c * v)
    H, V, keep = [], [], []
    for s in segs:
        a, b = to_uv(s["a"]), to_uv(s["b"])
        du, dv = b - a
        ang_ = math.degrees(math.atan2(abs(dv), abs(du)))
        L = math.hypot(du, dv)
        if ang_ <= 12:
            H.append(dict(v=(a[1] + b[1]) / 2, u0=min(a[0], b[0]), u1=max(a[0], b[0]), w=s["w"]))
        elif ang_ >= 78:
            V.append(dict(v=(a[0] + b[0]) / 2, u0=min(a[1], b[1]), u1=max(a[1], b[1]), w=s["w"]))
        elif L >= 2.0:
            keep.append([*s["a"], *s["b"]])

    def merge(Ls, off=0.12, gp=1.0):
        ch = True
        while ch:
            ch = False
            Ls.sort(key=lambda z: z["v"])
            for i in range(len(Ls)):
                for j in range(i + 1, len(Ls)):
                    A, B = Ls[i], Ls[j]
                    if B["v"] - A["v"] > off:
                        break
                    if max(A["u0"], B["u0"]) - min(A["u1"], B["u1"]) <= gp:
                        w = A["w"] + B["w"]
                        Ls[i] = dict(v=(A["v"] * A["w"] + B["v"] * B["w"]) / w, u0=min(A["u0"], B["u0"]), u1=max(A["u1"], B["u1"]), w=w)
                        del Ls[j]
                        ch = True
                        break
                if ch:
                    break
        return Ls

    UV = np.array([to_uv(p) for p in P])
    out = keep
    for Ls, horiz in ((merge(H), True), (merge(V), False)):
        for sg in Ls:
            ln = sg["u1"] - sg["u0"]
            uu, vv = (UV[:, 0], UV[:, 1]) if horiz else (UV[:, 1], UV[:, 0])
            near = (np.abs(vv - sg["v"]) <= 0.08) & (uu >= sg["u0"]) & (uu <= sg["u1"])
            nb_ = max(1, int(math.ceil(ln / 0.2)))
            cov = len(np.unique(np.minimum(nb_ - 1, ((uu[near] - sg["u0"]) / 0.2).astype(int)))) / nb_
            if ln < 0.8 or cov < 0.5:
                continue
            p = from_uv(sg["u0"], sg["v"]) if horiz else from_uv(sg["v"], sg["u0"])
            q = from_uv(sg["u1"], sg["v"]) if horiz else from_uv(sg["v"], sg["u1"])
            out.append([*p, *q])
    return out


# ------------------------------------------------------------------ affichage (matplotlib) et exports
class View:
    def __init__(self):
        import matplotlib.pyplot as plt
        self.plt = plt
        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(9, 7))
        self.stop = False
        self.fig.canvas.mpl_connect("key_press_event", lambda e: setattr(self, "stop", self.stop or e.key == " "))
        self.fig.canvas.mpl_connect("close_event", lambda e: setattr(self, "stop", True))
        self.fig.suptitle("Exploration SLAM - espace = STOP")

    def draw(self, ex, final=False):
        ax, g = self.ax, ex.grid
        ax.clear()
        i0, j0, i1, j1 = g.box
        img = np.zeros((j1 - j0 + 1, i1 - i0 + 1, 3))
        sn, L = g.seen[j0:j1 + 1, i0:i1 + 1], g.L[j0:j1 + 1, i0:i1 + 1]
        img[:] = (0.04, 0.07, 0.12)
        img[sn] = (0.24, 0.30, 0.38)
        img[sn & (L < FREE)] = (0.12, 0.22, 0.35)
        img[L > OCC] = (0.95, 0.97, 1.0)
        ext = (g.ox + i0 * RES, g.ox + (i1 + 1) * RES, g.oy + j0 * RES, g.oy + (j1 + 1) * RES)
        ax.imshow(img, origin="lower", extent=ext, interpolation="nearest")
        if len(ex.odo_traj) > 1:
            o = np.array(ex.odo_traj); ax.plot(o[:, 0], o[:, 1], "r-", lw=1, alpha=.6, label="odométrie seule")
        if len(ex.traj) > 1:
            t = np.array(ex.traj); ax.plot(t[:, 0], t[:, 1], "c-", lw=1.5, label="trajectoire estimée")
        e = ex.est
        c, s = math.cos(e[2]), math.sin(e[2])
        ax.plot(e[0] + c * ex.P["x"] - s * ex.P["y"], e[1] + s * ex.P["x"] + c * ex.P["y"], ".", color="m", ms=2)
        ax.arrow(e[0], e[1], 0.3 * c, 0.3 * s, head_width=0.15, color="c")
        if ex.path:
            p = np.array(ex.path); ax.plot(p[:, 0], p[:, 1], "g--", lw=1)
        for f in ex.fronts:
            ax.plot(*f, "o", color="orange", ms=4)
        for sg in ex.vec or []:
            ax.plot([sg[0], sg[2]], [sg[1], sg[3]], "-", color="#ffd23f", lw=3)
        ax.set_aspect("equal"); ax.grid(alpha=.2)
        ax.set_title("pas %d  |  %.1f m parcourus  |  rejets %d" % (ex.steps, ex.dist, ex.rejects))
        ax.legend(loc="upper right", fontsize=7)

    def update(self, ex):
        self.draw(ex)
        self.plt.pause(0.001)

    def save(self, ex, path):
        self.draw(ex, True)
        self.fig.savefig(path, dpi=130)


def export(ex, out, view):
    os.makedirs(out, exist_ok=True)
    segs = ex.vector_map(not ex.a.raw)
    with open(os.path.join(out, "carte_vectorielle.txt"), "w") as f:
        f.write("# Vector map segments: x1,y1,x2,y2 (meters)\n")
        for s in segs:
            f.write(",".join("%.4f" % v for v in s) + "\n")
    json.dump(dict(unite="m", segments=[dict(x1=s[0], y1=s[1], x2=s[2], y2=s[3]) for s in segs]),
              open(os.path.join(out, "carte_vectorielle.json"), "w"), indent=1)
    g = ex.grid
    i0, j0, i1, j1 = g.box
    with open(os.path.join(out, "grille.csv"), "w") as f:
        f.write("# Grid map %dx%d, cell=%.2f m ; 1=occupied,0=free\n" % (i1 - i0 + 1, j1 - j0 + 1, RES))
        f.write("# origin x=%.3f y=%.3f (bas gauche, m)\n" % (g.ox + i0 * RES, g.oy + j0 * RES))
        for j in range(j1, j0 - 1, -1):
            f.write(",".join("1" if g.L[j, i] > OCC else "0" for i in range(i0, i1 + 1)) + "\n")
    with open(os.path.join(out, "trajectoire.csv"), "w") as f:
        f.write("step,x_m,y_m,theta_deg\n")
        for k, p in enumerate(ex.traj):
            f.write("%d,%.4f,%.4f,%.2f\n" % (k, p[0], p[1], math.degrees(p[2])))
    if view:
        ex.vec = segs
        view.save(ex, os.path.join(out, "carte.png"))
    else:
        try:
            import matplotlib; matplotlib.use("Agg")
            v = View(); ex.vec = segs; v.save(ex, os.path.join(out, "carte.png"))
        except Exception as e:  # noqa
            print("image non enregistrée :", e)
    print("Sorties dans", os.path.abspath(out), "(%d segments)" % len(segs))
    return segs


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--robot", help="adresse du robot, ex. http://192.168.4.1")
    p.add_argument("--sim", nargs="?", const="scans", help="simulation : 'scans' (défaut) ou un fichier de carte vectorielle")
    p.add_argument("--speed", type=float, default=25, help="accélération de la simulation")
    p.add_argument("--slip", type=float, default=0.10, help="glissement des roues simulé")
    p.add_argument("--start", type=float, nargs=3, default=(0, 0, 0), metavar=("X", "Y", "TH_DEG"))
    p.add_argument("--step", type=float, default=0.30, help="pas max (m)")
    p.add_argument("--radius", type=float, default=0.14, help="rayon du robot (m)")
    p.add_argument("--margin", type=float, default=0.08, help="marge de sécurité (m)")
    p.add_argument("--settle", type=float, default=0.45, help="attente après mouvement (s)")
    p.add_argument("--max-steps", type=int, default=250)
    p.add_argument("--min-front", type=int, default=4)
    p.add_argument("--max-range", type=float, default=8.0)
    p.add_argument("--q-thr", type=float, default=0.60, help="qualité minimale du recalage (0..1)")
    p.add_argument("--vf", type=float, default=0.20, help="vitesse d'avance de départ (m/s)")
    p.add_argument("--vs", type=float, default=0.16, help="vitesse latérale de départ (m/s)")
    p.add_argument("--vr", type=float, default=60, help="vitesse de rotation de départ (°/s)")
    p.add_argument("--min-int", type=int, default=0)
    p.add_argument("--ang-off", type=float, default=0, help="décalage d'angle du LiDAR (°)")
    p.add_argument("--flip", action="store_true", help="inverser le sens des angles du LiDAR")
    p.add_argument("--no-slam", dest="slam", action="store_false", help="odométrie seule (pour comparer)")
    p.add_argument("--no-learn", dest="learn", action="store_false")
    p.add_argument("--no-half-rot", dest="half_rot", action="store_false")
    p.add_argument("--send-pose", action="store_true", help="envoyer la pose estimée au robot (/pose)")
    p.add_argument("--raw", action="store_true", help="carte vectorielle sans rectification sur les axes")
    p.add_argument("--no-display", action="store_true")
    p.add_argument("--yes", action="store_true", help="ne pas demander la confirmation de sécurité")
    p.add_argument("--out", default="sortie_slam")
    a = p.parse_args()
    a.start = (a.start[0], a.start[1], math.radians(a.start[2]))
    if bool(a.robot) == bool(a.sim):
        p.error("choisir --robot URL ou --sim")
    segs = None
    if a.sim:
        here = os.path.dirname(os.path.abspath(__file__))
        f = os.path.join(here, "salle_scans.txt") if a.sim == "scans" else a.sim
        segs = read_segments(f)
        robot = SimRobot(segs, (0, 0, 0), a.speed, a.slip, half_rot=a.half_rot, settle=a.settle)
    else:
        if not a.yes and input("Robot au sol, zone dégagée, main sur STOP (espace / Ctrl+C) ? [o/N] ").lower() not in ("o", "y", "oui"):
            return
        robot = HttpRobot(a.robot, a.settle, a.half_rot)
    view = None if a.no_display else View()
    ex = Explorer(robot, a, view)
    ex.run()
    if not ex.started:
        return
    segs_out = export(ex, a.out, view)
    if a.sim and ex.errs:
        r = ex.evaluate(segs)
        print("\nContrôle (simulation) : erreur de position %.1f cm en moyenne, %.1f cm au pire (odométrie seule : %.1f / %.1f cm)"
              % (r["err_mean"] * 100, r["err_max"] * 100, r["odo_mean"] * 100, r["odo_max"] * 100))
        print("murs réels retrouvés : %.0f %%   cases occupées justes : %.0f %%" % (100 * r["murs_retrouves"], 100 * r["cases_justes"]))
    if view:
        print("Fermez la fenêtre pour terminer.")
        view.plt.ioff(); view.plt.show()


if __name__ == "__main__":
    main()
