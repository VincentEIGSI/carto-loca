// ============================================================================
//  slam_core.h - Localisation + cartographie simultanées (SLAM 2D) et exploration autonome
//  C++ portable : aucune dépendance à Arduino (testé sur PC avant d'aller sur l'ESP32).
//
//  Principe d'un pas :  scan -> localisation (scan comparé à la carte) -> mise à jour de la carte
//                       -> choix de la prochaine zone inconnue (frontière) -> commande moteur
//
//  Mémoire (ESP32 sans PSRAM) : carte 2 octets/case (log-odds + distance à l'obstacle).
//  Avec les réglages par défaut : 230 x 180 cases de 6 cm = 13,8 x 10,8 m  ->  ~83 Ko, plus ~55 Ko de planification.
// ============================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

// ---------------------------------------------------------------- dimensions de la carte (modifiables)
#ifndef SLAM_RES
#define SLAM_RES 0.06f          // taille d'une case (m)
#endif
#ifndef MAP_W
#define MAP_W 230               // nombre de cases en x
#endif
#ifndef MAP_H
#define MAP_H 180               // nombre de cases en y
#endif
#ifndef MAP_X0
#define MAP_X0 (-3.5f)          // coin bas-gauche de la carte (m), dans le repère de départ du robot
#endif
#ifndef MAP_Y0
#define MAP_Y0 (-5.0f)
#endif

namespace slam {

static const float PI_F = 3.14159265358979f;
static const float D2R = PI_F / 180.0f;
static const int8_t L_OCC = 10, L_FREE = -3, L_HIT = 11, L_MISS = -4, L_MIN = -30, L_MAX = 50;  // dixièmes de log-odds
static const int DCAP = 60;                     // distance max du champ de vraisemblance (cm)
static const float SIG_C = 0.16f, SIG_F = 0.05f, CU = 0.12f;
static const int SCAN_MAX = 480, SUB_MAX = 160;
static const int CW = MAP_W / 2, CH = MAP_H / 2;  // grille de planification (cases de 2x2 cases)

struct Pose { float x, y, th; };
static inline float wrapA(float a) { while (a > PI_F) a -= 2 * PI_F; while (a <= -PI_F) a += 2 * PI_F; return a; }
static inline Pose composeP(Pose p, float dx, float dy, float dth) {
  float c = cosf(p.th), s = sinf(p.th);
  return Pose{p.x + c * dx - s * dy, p.y + s * dx + c * dy, wrapA(p.th + dth)};
}
static inline Pose invP(Pose p) { float c = cosf(p.th), s = sinf(p.th); return Pose{-(c * p.x + s * p.y), -(-s * p.x + c * p.y), wrapA(-p.th)}; }

struct Scan { int n; float a[SCAN_MAX]; float r[SCAN_MAX]; uint8_t in[SCAN_MAX]; };   // angle (rad, anti-horaire), distance (m)
struct Seg { float x1, y1, x2, y2; };

enum Cmd { C_FWD = 0, C_BACK, C_LEFT, C_RIGHT, C_ROTL, C_ROTR };
static const char* CMD_NAME[] = {"forward", "backward", "left", "right", "rotateleft", "rotateright"};

// Interface matérielle : à implémenter pour le robot (voir RobotSLAM.ino) ou pour un simulateur (voir test_hote.cpp)
struct RobotIface {
  virtual bool getScan(Scan& s) = 0;        // robot immobile : un scan complet récent ; false en cas d'échec
  virtual bool move(Cmd c, int ms) = 0;     // bloquant ; false si interrompu (arrêt demandé, obstacle détecté)
  virtual void stop() = 0;
  virtual bool stopRequested() = 0;
  virtual void say(const char* msg) = 0;
  virtual void* alloc(size_t n) = 0;
  virtual void release(void* p) = 0;        // libère un bloc obtenu par alloc() (nullptr accepté)
  virtual ~RobotIface() {}
};

struct Params {
  float stepMax = 0.30f, radius = 0.14f, margin = 0.08f, qThr = 0.60f, maxRange = 8.0f;
  float vF = 0.20f, vS = 0.16f, vR = 60.0f;       // vitesses de départ (m/s, m/s, °/s)
  int maxSteps = 250, minFront = 2;                // minFront : taille mini d'une frontière (cases de planification)
  bool slam = true, learn = true, halfRot = true, flip = false;
  float angOffDeg = 0; int minInt = 0;
};

// Distance libre devant le robot dans la direction 'dir' (rad, repère du robot), pour un robot de rayon 'rr'
static inline float freeDistance(const Scan& s, float dir, float rr, float maxRange) {
  float best = 1e9f;
  for (int i = 0; i < s.n; i++) {
    float r = s.r[i]; if (r < 0.06f || r > maxRange) continue;
    float da = wrapA(s.a[i] - dir); if (fabsf(da) > 1.2f) continue;
    float fw = r * cosf(da), lat = fabsf(r * sinf(da));
    if (fw > 0 && lat < rr + 0.05f && fw < best) best = fw;
  }
  return best;
}

// ============================================================================
class Explorer {
 public:
  // --- état public (à sauvegarder / afficher)
  Pose est{0, 0, 0}, odo{0, 0, 0};
  float v[3] = {0, 0, 0}; bool vKnown[3] = {false, false, false};   // vitesses apprises : avance, côté, rotation (°/s)
  int sgn[3] = {1, 1, 1};                                            // sens réel des commandes (détecté tout seul)
  int steps = 0, rejects = 0, lost = 0;
  float dist = 0, lastQ = 0; uint32_t lastMs = 0;
  bool started = false, done = false;
  Params P;

  bool begin(RobotIface* r, const Params& p, Pose start) {
    hw = r; P = p; est = odo = start0 = start;
    size_t n = (size_t)MAP_W * MAP_H;
    L = (int8_t*)hw->alloc(n); dt = (uint8_t*)hw->alloc(n);
    cost = (uint16_t*)hw->alloc(sizeof(uint16_t) * CW * CH); par = (uint8_t*)hw->alloc(CW * CH);
    que = (uint16_t*)hw->alloc(sizeof(uint16_t) * (CW * CH + 1)); fl = (uint8_t*)hw->alloc(CW * CH);
    if (!L || !dt || !cost || !par || !que || !fl) return false;
    memset(L, 0, n); memset(dt, DCAP, n);
    bb_i0 = MAP_W; bb_j0 = MAP_H; bb_i1 = bb_j1 = -1;
    for (int d = 0; d <= DCAP; d++) {
      float m = d / 100.0f;
      lutC[d] = expf(-m * m / (2 * SIG_C * SIG_C)); lutF[d] = expf(-m * m / (2 * SIG_F * SIG_F));
    }
    return true;
  }
  void setVelocities() {  // valeurs de départ
    if (!vKnown[0]) v[0] = P.vF;
    if (!vKnown[1]) v[1] = P.vS;
    if (!vKnown[2]) v[2] = P.vR;
  }

  bool firstScan() {
    setVelocities();
    est = odo = start0;
    return sense(est, C_FWD, 0, true);
  }

  // Un pas d'exploration. Retour : 0 = continuer, 1 = terminé (salle explorée), 2 = limite de pas, 3 = localisation perdue,
  //                                 4 = arrêt demandé, 5 = trop d'obstacles bloquants, 6 = erreur de scan
  int step() {
    if (hw->stopRequested()) return 4;
    if (steps >= P.maxSteps) return 2;
    if (lost >= 3) return 3;
    for (int guard = 0; guard < 40; guard++) {
      if (!plan()) { done = true; return 1; }
      target = tgt;
      if (tgtCost < 30) { blackAdd(tgt); continue; }                 // zone à portée déjà observée : mise de côté
      MoveCmd m = pickMove();
      if (m.blocked) {
        blackAdd(tgt); blockRun++;
        char b[80]; snprintf(b, sizeof b, "obstacle trop proche (%s) : cible abandonnee", CMD_NAME[m.cmd]); hw->say(b);
        if (blockRun >= 10) return 5;
        continue;
      }
      blockRun = 0;
      Pose before = est;
      bool ok = execMove(m.cmd, m.ms);
      if (hw->stopRequested()) return 4;
      float moved = hypotf(est.x - before.x, est.y - before.y);
      if (!ok && !hw->stopRequested()) hw->say("deplacement interrompu (obstacle)");
      if (m.comp > 0.08f && moved < 0.3f * m.comp) { blackAdd(tgt); }
      return lost >= 3 ? 3 : 0;
    }
    return 5;
  }

  // Carte vectorielle : murs rectilignes ajustés sur les cases occupées (angle dominant, fusion, filtre de couverture).
  // Retourne le nombre de segments écrits dans out[] (repère de départ du robot, en mètres).
  int extractVectors(Seg* out, int maxOut, float* thetaDeg = nullptr) {
    const int MAXP = 2000, NBIN = 1200;
    int np = 0, tot = 0;
    for (int j = bb_j0; j <= bb_j1; j++) for (int i = bb_i0; i <= bb_i1; i++) if (L[j * MAP_W + i] > L_OCC) tot++;
    if (tot < 15) return 0;
    int sub = tot > MAXP ? (tot + MAXP - 1) / MAXP : 1, c = 0;
    float* px = (float*)hw->alloc(sizeof(float) * MAXP * 4);        // x, y, le long du mur, en travers du mur
    uint8_t* used = (uint8_t*)hw->alloc(MAXP);
    uint16_t* hist = (uint16_t*)hw->alloc(sizeof(uint16_t) * NBIN);
    if (!px || !used || !hist) { hw->release(px); hw->release(used); hw->release(hist); return 0; }
    float *py = px + MAXP, *al = px + 2 * MAXP, *ac = px + 3 * MAXP;
    for (int j = bb_j0; j <= bb_j1 && np < MAXP; j++) for (int i = bb_i0; i <= bb_i1 && np < MAXP; i++)
      if (L[j * MAP_W + i] > L_OCC && (c++ % sub) == 0) { px[np] = MAP_X0 + (i + 0.5f) * SLAM_RES; py[np] = MAP_Y0 + (j + 0.5f) * SLAM_RES; np++; }
    // angle dominant des murs (modulo 90°) : orientation locale de chaque case par tenseur de structure 7x7
    float ang[90]; memset(ang, 0, sizeof ang);
    for (int j = bb_j0; j <= bb_j1; j++) for (int i = bb_i0; i <= bb_i1; i++) {
      if (L[j * MAP_W + i] <= L_OCC) continue;
      float sxx = 0, syy = 0, sxy = 0, n = 0;
      for (int dj = -3; dj <= 3; dj++) for (int di = -3; di <= 3; di++) {
        int a = i + di, b = j + dj; if (a < 0 || b < 0 || a >= MAP_W || b >= MAP_H || L[b * MAP_W + a] <= L_OCC) continue;
        sxx += di * di; syy += dj * dj; sxy += di * dj; n++;
      }
      if (n < 5) continue;
      float th = 0.5f * atan2f(2 * sxy, sxx - syy) / D2R;
      float tr = sxx + syy, e1 = 0.5f * tr + sqrtf(0.25f * (sxx - syy) * (sxx - syy) + sxy * sxy), e2 = tr - e1;
      if (e1 < 1e-3f || e2 / e1 > 0.15f) continue;                  // voisinage pas assez rectiligne (coin, bruit)
      th = fmodf(fmodf(th, 90) + 90, 90);
      for (int k = -3; k <= 3; k++) ang[((int)lroundf(th) + k + 90) % 90] += 1.0f - fabsf((float)k) / 4;
    }
    int b0 = 0; for (int k = 1; k < 90; k++) if (ang[k] > ang[b0]) b0 = k;
    float th0 = (float)b0, sw = 0, sd = 0;
    for (int k = -6; k <= 6; k++) { float w = ang[(b0 + k + 90) % 90]; sw += w; sd += w * k; }
    if (sw > 0) th0 += sd / sw;
    if (th0 > 45) th0 -= 90;
    if (thetaDeg) *thetaDeg = th0;
    float th = th0 * D2R, cs = cosf(th), sn = sinf(th);
    int nOut = 0;
    static int16_t idx[600];
    for (int pass = 0; pass < 2 && nOut < maxOut; pass++) {          // pass 0 : murs le long de u ; pass 1 : le long de v
      float amin = 1e9f;
      for (int k = 0; k < np; k++) {
        float u = cs * px[k] + sn * py[k], vv = -sn * px[k] + cs * py[k];
        if (pass == 0) { al[k] = u; ac[k] = vv; } else { al[k] = vv; ac[k] = u; }
        if (ac[k] < amin) amin = ac[k];
      }
      memset(used, 0, (size_t)(np > 0 ? np : 0)); memset(hist, 0, sizeof(uint16_t) * NBIN);
      for (int k = 0; k < np; k++) { int bn = (int)((ac[k] - amin) / 0.03f); if (bn >= NBIN) bn = NBIN - 1; hist[bn]++; }
      for (int iter = 0; iter < 200 && nOut < maxOut; iter++) {
        int best = 0, bb = -1;                                       // fenêtre transversale de 15 cm la plus fournie
        for (int b = 2; b < NBIN - 2; b++) { int w = hist[b - 2] + hist[b - 1] + hist[b] + hist[b + 1] + hist[b + 2]; if (w > best) { best = w; bb = b; } }
        if (best < 12) break;
        float ctr = amin + (bb + 0.5f) * 0.03f; int ni = 0;
        for (int m = 0; m < np && ni < 600; m++) if (!used[m] && fabsf(ac[m] - ctr) <= 0.075f) idx[ni++] = (int16_t)m;
        for (int a = 1; a < ni; a++) { int16_t t = idx[a]; int b = a - 1; while (b >= 0 && al[idx[b]] > al[t]) { idx[b + 1] = idx[b]; b--; } idx[b + 1] = t; }
        int s0 = 0;
        for (int a = 1; a <= ni; a++) {
          if (a < ni && al[idx[a]] - al[idx[a - 1]] <= 0.5f) continue;
          float u0 = al[idx[s0]], u1 = al[idx[a - 1]], len = u1 - u0;
          if (len >= 0.8f && nOut < maxOut) {
            int nb = (int)ceilf(len / 0.2f); if (nb < 1) nb = 1; if (nb > 96) nb = 96;
            uint8_t covb[96]; memset(covb, 0, nb); float mv = 0;
            for (int q = s0; q < a; q++) { int bnum = (int)((al[idx[q]] - u0) / 0.2f); if (bnum >= nb) bnum = nb - 1; covb[bnum] = 1; mv += ac[idx[q]]; }
            mv /= (a - s0); int cov = 0; for (int q = 0; q < nb; q++) cov += covb[q];
            if ((float)cov / nb >= 0.5f) {
              float xa, ya, xb, yb;
              if (pass == 0) { xa = cs * u0 - sn * mv; ya = sn * u0 + cs * mv; xb = cs * u1 - sn * mv; yb = sn * u1 + cs * mv; }
              else           { xa = cs * mv - sn * u0; ya = sn * mv + cs * u0; xb = cs * mv - sn * u1; yb = sn * mv + cs * u1; }
              out[nOut++] = Seg{xa, ya, xb, yb};
            }
          }
          s0 = a;
        }
        for (int a = 0; a < ni; a++) { int m = idx[a]; used[m] = 1; int bn = (int)((ac[m] - amin) / 0.03f); if (bn >= NBIN) bn = NBIN - 1; if (hist[bn]) hist[bn]--; }
      }
    }
    hw->release(px); hw->release(used); hw->release(hist);
    return nOut;
  }

  // --- accès à la carte (pour affichage / export)
  int8_t cellL(int i, int j) const { return L[j * MAP_W + i]; }
  bool cellSeen(int i, int j) const { return L[j * MAP_W + i] != 0; }
  bool cellOcc(int i, int j) const { return L[j * MAP_W + i] > L_OCC; }
  static float X0() { return MAP_X0; }
  static float Y0() { return MAP_Y0; }
  float lastTargetX() const { return tgt.x; }
  float lastTargetY() const { return tgt.y; }
  int bbox(int& i0, int& j0, int& i1, int& j1) const { i0 = bb_i0; j0 = bb_j0; i1 = bb_i1; j1 = bb_j1; return bb_i1 >= 0; }
  float areaM2() const { int n = 0; for (int j = bb_j0; j <= bb_j1; j++) for (int i = bb_i0; i <= bb_i1; i++) if (L[j * MAP_W + i]) n++; return n * SLAM_RES * SLAM_RES; }
  const Scan* lastScan() const { return &sc; }
  int sub_n() const { return ns; }

  // exécuter une commande manuelle (hors exploration) avec mise à jour de la pose et de la carte
  bool manual(Cmd c, int ms) { if (!started && !firstScan()) return false; return execMove(c, ms); }

 private:
  struct MoveCmd { Cmd cmd; int ms; float comp; bool blocked; };
  RobotIface* hw = nullptr;
  Pose start0{0, 0, 0};
  int8_t* L = nullptr; uint8_t* dt = nullptr;
  uint16_t *cost = nullptr, *que = nullptr; uint8_t *par = nullptr, *fl = nullptr;
  float lutC[DCAP + 1], lutF[DCAP + 1];
  int bb_i0 = 0, bb_j0 = 0, bb_i1 = -1, bb_j1 = -1;
  Scan sc;
  // points du scan courant
  float hx[SCAN_MAX], hy[SCAN_MAX], ha[SCAN_MAX], hr[SCAN_MAX]; int nh = 0;
  float fx[SCAN_MAX], fy[SCAN_MAX]; uint8_t fh[SCAN_MAX]; int nf = 0;
  float sx[SUB_MAX], sy[SUB_MAX]; int ns = 0;
  struct P2 { float x, y; } tgt{0, 0}, target{0, 0}; float tgtCost = 0;
  P2 black[48]; int nBlack = 0; int blockRun = 0;
  int pathN = 0;                                // chemin : indices de cases de planification dans que[] (du robot vers la cible)
  int sI = 0, sJ = 0; int rICm = 22;

  void blackAdd(P2 p) { if (nBlack < 48) black[nBlack++] = p; }

  // ------------------------------------------------------------ prédiction du mouvement
  void predict(Cmd c, int ms, float& dx, float& dy, float& dth) const {
    float t = ms / 1000.0f, rt = P.halfRot ? t / 2 : t;
    float f = sgn[0] * v[0] * t, l = sgn[1] * v[1] * t, r = sgn[2] * v[2] * D2R * rt;
    dx = dy = dth = 0;
    switch (c) { case C_FWD: dx = f; break; case C_BACK: dx = -f; break; case C_LEFT: dy = l; break; case C_RIGHT: dy = -l; break; case C_ROTL: dth = r; break; default: dth = -r; }
  }

  bool execMove(Cmd c, int ms) {
    float dx, dy, dth; predict(c, ms, dx, dy, dth);
    Pose guess = composeP(est, dx, dy, dth);
    odo = composeP(odo, dx, dy, dth);
    bool ok = hw->move(c, ms);
    if (hw->stopRequested()) return false;
    if (!sense(guess, c, ms, false)) { lost++; hw->say("scan impossible"); }
    steps++;
    return ok;
  }

  // ------------------------------------------------------------ scan -> points
  void buildPoints() {
    nh = nf = 0;
    float off = P.angOffDeg * D2R;
    for (int i = 0; i < sc.n; i++) {
      float r = sc.r[i]; if (r < 0.06f || sc.in[i] < P.minInt) continue;
      float a = (P.flip ? -sc.a[i] : sc.a[i]) + off;
      if (r > P.maxRange) { if (nf < SCAN_MAX) { fx[nf] = P.maxRange * cosf(a); fy[nf] = P.maxRange * sinf(a); fh[nf] = 0; nf++; } }
      else if (nh < SCAN_MAX) { hx[nh] = r * cosf(a); hy[nh] = r * sinf(a); ha[nh] = a; hr[nh] = r; nh++; }
    }
    int step = nh / 150; if (step < 1) step = 1; ns = 0;
    for (int i = 0; i < nh && ns < SUB_MAX; i += step) { sx[ns] = hx[i]; sy[ns] = hy[i]; ns++; }
  }

  // ------------------------------------------------------------ localisation + carte
  bool sense(Pose guess, Cmd cmd, int ms, bool first) {
    if (!hw->getScan(sc)) return false;
    buildPoints();
    if (ns < 30) { hw->say("scan trop pauvre"); return false; }
    Pose pose = guess; bool acc = true; float q = 0; int known = 0;
    if (!first && P.slam) {
      float d = hypotf(guess.x - est.x, guess.y - est.y);
      float w = fmaxf(0.12f, fminf(0.4f, 0.5f * d + 0.1f));
      float wr = fmaxf(6 * D2R, fminf(14 * D2R, 8 * D2R + fabsf(guess.th - est.th) * 1.5f));
      Pose m = match(guess, w, wr, 4); q = quality(m, known);
      float minK = fmaxf(30.0f, 0.2f * ns);
      if (!(q >= P.qThr && known >= minK)) {               // recalage douteux : nouvelle recherche, fenêtre large
        int k2; Pose m2 = match(guess, 0.5f, 20 * D2R, 4); float q2 = quality(m2, k2);
        if (q2 > q) { m = m2; q = q2; known = k2; }
      }
      acc = (q >= P.qThr && known >= minK);
      if (acc) pose = m; else { rejects++; lost++; char b[70]; snprintf(b, sizeof b, "recalage refuse (qualite %d %%)", (int)(100 * q)); hw->say(b); }
    }
    lastQ = q;
    if (acc) {
      lost = 0;
      if (started && !first && P.learn && P.slam) learn(cmd, ms, composeRel(est, pose));
      dist += hypotf(pose.x - est.x, pose.y - est.y);
      est = pose; integrate(est);
      started = true;
    } else est = guess;
    return true;
  }
  static Pose composeRel(Pose a, Pose b) { Pose ia = invP(a); return composeP(ia, b.x, b.y, b.th); }

  void learn(Cmd c, int ms, Pose rel) {
    char b[100];
    if (c <= C_RIGHT) {
      int key = (c == C_FWD || c == C_BACK) ? 0 : 1;
      float ax = (c == C_FWD) ? 1 : (c == C_BACK) ? -1 : 0, ay = (c == C_LEFT) ? 1 : (c == C_RIGHT) ? -1 : 0;
      float m = (rel.x * ax + rel.y * ay) * sgn[key], nom = v[key];
      if (!vKnown[key] && m < -0.03f) { sgn[key] = -1; m = -m; snprintf(b, sizeof b, "le robot va dans le sens oppose a '%s' : sens corrige", CMD_NAME[c]); hw->say(b); }
      if (fabsf(nom * ms / 1000.0f) > 0.04f && m > 0) {
        bool first = !vKnown[key];
        float vv = m / (ms / 1000.0f), lo = nom * (first ? 0.15f : 0.4f), hi = nom * (first ? 5.0f : 2.5f);
        vv = fmaxf(lo, fminf(hi, vv));
        v[key] = first ? vv : 0.7f * nom + 0.3f * vv; vKnown[key] = true;
        if (first) { snprintf(b, sizeof b, "vitesse %s mesuree : %.3f m/s", key == 0 ? "avance" : "laterale", v[key]); hw->say(b); }
      }
    } else {
      float sg = (c == C_ROTL) ? 1 : -1, rt = ms / 1000.0f * (P.halfRot ? 0.5f : 1), nom = v[2] * D2R, m = sg * rel.th * sgn[2];
      if (!vKnown[2] && m < -3 * D2R && fabsf(nom * rt) > 6 * D2R) { sgn[2] = -1; m = -m; }
      if (fabsf(nom * rt) > 6 * D2R && m > 0) {
        bool first = !vKnown[2];
        float vv = fmaxf(nom * (first ? 0.15f : 0.4f), fminf(nom * (first ? 5.0f : 2.5f), m / rt));
        v[2] = (first ? vv : 0.7f * nom + 0.3f * vv) / D2R; vKnown[2] = true;
      }
    }
  }

  // ------------------------------------------------------------ grille d'occupation
  inline int ci(float x) const { return (int)floorf((x - MAP_X0) / SLAM_RES); }
  inline int cj(float y) const { return (int)floorf((y - MAP_Y0) / SLAM_RES); }
  inline void upd(int i, int j, int d) {
    int8_t* p = &L[j * MAP_W + i]; int nv = *p + d; if (nv > L_MAX) nv = L_MAX; if (nv < L_MIN) nv = L_MIN;
    if (nv == 0) nv = d > 0 ? 1 : -1;            // 0 est réservé à "case jamais vue"
    *p = (int8_t)nv;
    if (i < bb_i0) bb_i0 = i;
    if (i > bb_i1) bb_i1 = i;
    if (j < bb_j0) bb_j0 = j;
    if (j > bb_j1) bb_j1 = j;
  }
  void integrate(Pose p) {
    float c = cosf(p.th), s = sinf(p.th); int i0 = ci(p.x), j0 = cj(p.y);
    if (i0 < 1 || j0 < 1 || i0 >= MAP_W - 1 || j0 >= MAP_H - 1) { hw->say("le robot sort de la carte : agrandir MAP_W / MAP_H / MAP_X0 / MAP_Y0"); return; }
    for (int pass = 0; pass < 2; pass++) {
      int n = pass == 0 ? nh : nf;
      for (int k = 0; k < n; k++) {
        float lx = pass == 0 ? hx[k] : fx[k], ly = pass == 0 ? hy[k] : fy[k];
        bool hit = pass == 0;
        int i1 = ci(p.x + c * lx - s * ly), j1 = cj(p.y + s * lx + c * ly);
        int i = i0, j = j0, dx = abs(i1 - i0), dy = -abs(j1 - j0), sx_ = i0 < i1 ? 1 : -1, sy_ = j0 < j1 ? 1 : -1, e = dx + dy;
        for (int guard = 0; guard < 600; guard++) {
          if (i < 0 || j < 0 || i >= MAP_W || j >= MAP_H) break;
          if (i == i1 && j == j1) { upd(i, j, hit ? L_HIT : L_MISS); break; }
          upd(i, j, L_MISS);
          int e2 = 2 * e; if (e2 >= dy) { e += dy; i += sx_; } if (e2 <= dx) { e += dx; j += sy_; }
        }
      }
    }
    fillGaps(); refreshField();
  }
  void fillGaps() {      // petits trous entre deux rayons voisins : considérés comme vus (valeur 1 = ni libre ni occupé)
    int i0 = bb_i0 > 1 ? bb_i0 - 1 : 1, j0 = bb_j0 > 1 ? bb_j0 - 1 : 1, i1 = bb_i1 < MAP_W - 2 ? bb_i1 + 1 : MAP_W - 2, j1 = bb_j1 < MAP_H - 2 ? bb_j1 + 1 : MAP_H - 2;
    static uint8_t rows[3][MAP_W + 2];                  // lignes d'origine (vue / non vue), pour ne pas propager le remplissage
    for (int pass = 0; pass < 2; pass++) {
      for (int r = 0; r < 3; r++) for (int i = 0; i < MAP_W; i++) { int j = j0 - 1 + r; rows[r][i] = (j >= 0 && j < MAP_H) ? (L[j * MAP_W + i] != 0) : 0; }
      for (int j = j0; j <= j1; j++) {
        for (int i = i0; i <= i1; i++) {
          if (!rows[1][i]) {
            int n = rows[0][i - 1] + rows[0][i] + rows[0][i + 1] + rows[1][i - 1] + rows[1][i + 1] + rows[2][i - 1] + rows[2][i] + rows[2][i + 1];
            if (n >= 5) { L[j * MAP_W + i] = 1; if (i < bb_i0) bb_i0 = i; if (i > bb_i1) bb_i1 = i; if (j < bb_j0) bb_j0 = j; if (j > bb_j1) bb_j1 = j; }
          }
        }
        memcpy(rows[0], rows[1], MAP_W); memcpy(rows[1], rows[2], MAP_W);
        int jn = j + 2; for (int i = 0; i < MAP_W; i++) rows[2][i] = (jn < MAP_H) ? (L[jn * MAP_W + i] != 0) : 0;
      }
    }
  }
  void refreshField() {  // distance à l'obstacle le plus proche (cm, plafonnée), transformée en distance par deux balayages
    const int CS = (int)(SLAM_RES * 100 + 0.5f), CD = (int)(SLAM_RES * 141.4f + 0.5f), pad = DCAP / (int)(SLAM_RES * 100) + 2;
    int i0 = bb_i0 - pad > 0 ? bb_i0 - pad : 0, j0 = bb_j0 - pad > 0 ? bb_j0 - pad : 0, i1 = bb_i1 + pad < MAP_W - 1 ? bb_i1 + pad : MAP_W - 1, j1 = bb_j1 + pad < MAP_H - 1 ? bb_j1 + pad : MAP_H - 1;
    for (int j = j0; j <= j1; j++) for (int i = i0; i <= i1; i++) dt[j * MAP_W + i] = L[j * MAP_W + i] > L_OCC ? 0 : DCAP;
    for (int j = j0; j <= j1; j++) for (int i = i0; i <= i1; i++) {
      int vv = dt[j * MAP_W + i];
      if (i > i0) { int a = dt[j * MAP_W + i - 1] + CS; if (a < vv) vv = a; }
      if (j > j0) { int a = dt[(j - 1) * MAP_W + i] + CS; if (a < vv) vv = a;
        if (i > i0) { a = dt[(j - 1) * MAP_W + i - 1] + CD; if (a < vv) vv = a; }
        if (i < i1) { a = dt[(j - 1) * MAP_W + i + 1] + CD; if (a < vv) vv = a; } }
      dt[j * MAP_W + i] = vv < DCAP ? vv : DCAP;
    }
    for (int j = j1; j >= j0; j--) for (int i = i1; i >= i0; i--) {
      int vv = dt[j * MAP_W + i];
      if (i < i1) { int a = dt[j * MAP_W + i + 1] + CS; if (a < vv) vv = a; }
      if (j < j1) { int a = dt[(j + 1) * MAP_W + i] + CS; if (a < vv) vv = a;
        if (i < i1) { a = dt[(j + 1) * MAP_W + i + 1] + CD; if (a < vv) vv = a; }
        if (i > i0) { a = dt[(j + 1) * MAP_W + i - 1] + CD; if (a < vv) vv = a; } }
      dt[j * MAP_W + i] = vv < DCAP ? vv : DCAP;
    }
  }

  // ------------------------------------------------------------ comparaison scan / carte
  inline float val(int i, int j, const float* lut) const { int k = j * MAP_W + i; return L[k] ? lut[dt[k]] : CU; }
  float scoreXY(const float* rx, const float* ry, float x, float y, const float* lut) const {
    float sum = 0; const float iv = 1.0f / SLAM_RES;
    for (int k = 0; k < ns; k++) {
      float fxx = (x + rx[k] - MAP_X0) * iv - 0.5f, fyy = (y + ry[k] - MAP_Y0) * iv - 0.5f;
      int i = (int)floorf(fxx), j = (int)floorf(fyy);
      if (i < 0 || j < 0 || i >= MAP_W - 1 || j >= MAP_H - 1) continue;
      float tx = fxx - i, ty = fyy - j;
      sum += (val(i, j, lut) * (1 - tx) + val(i + 1, j, lut) * tx) * (1 - ty) + (val(i, j + 1, lut) * (1 - tx) + val(i + 1, j + 1, lut) * tx) * ty;
    }
    return sum / ns;
  }
  Pose match(Pose g, float wt, float wr, int levels) const {   // recherche exhaustive multi-résolution autour de la pose prévue
    float cx = g.x, cy = g.y, ct = g.th, rt = wt, rr = wr; const float lam = 0.04f;
    float rx[SUB_MAX], ry[SUB_MAX];
    for (int lev = 0; lev < levels; lev++) {
      float st = rt / 4, sr = rr / 4, bs = -1e9f, bx = cx, by = cy, bt = ct; const float* lut = lev < 2 ? lutC : lutF;
      for (int t = -4; t <= 4; t++) {
        float th = ct + t * sr, c = cosf(th), s = sinf(th), dth = wrapA(th - g.th);
        for (int k = 0; k < ns; k++) { rx[k] = c * sx[k] - s * sy[k]; ry[k] = s * sx[k] + c * sy[k]; }
        for (int a = -4; a <= 4; a++) for (int b = -4; b <= 4; b++) {
          float x = cx + a * st, y = cy + b * st, dx = x - g.x, dy = y - g.y;
          float sc_ = scoreXY(rx, ry, x, y, lut) - lam * ((dx * dx + dy * dy) / (wt * wt) + dth * dth / (wr * wr));
          if (sc_ > bs) { bs = sc_; bx = x; by = y; bt = th; }
        }
      }
      cx = bx; cy = by; ct = bt; rt = st * 1.5f; rr = sr * 1.5f;
    }
    return Pose{cx, cy, wrapA(ct)};
  }
  float quality(Pose p, int& known) const {   // part des points à moins de 10 cm d'un obstacle connu, parmi ceux en zone connue
    float c = cosf(p.th), s = sinf(p.th); int ok = 0; known = 0;
    for (int k = 0; k < ns; k++) {
      int i = ci(p.x + c * sx[k] - s * sy[k]), j = cj(p.y + s * sx[k] + c * sy[k]);
      if (i < 0 || j < 0 || i >= MAP_W || j >= MAP_H) continue;
      int q = j * MAP_W + i; if (!L[q]) continue; known++; if (dt[q] <= 10) ok++;
    }
    return known ? (float)ok / known : 0.0f;
  }

  // ------------------------------------------------------------ planification : frontières + plus court chemin (cases de 2x2)
  inline bool cInRange(int I, int J) const { return I >= 0 && J >= 0 && I < CW && J < CH; }
  inline void fine(int I, int J, int& k0) const { k0 = (2 * J) * MAP_W + 2 * I; }
  bool cUnknown(int I, int J) const { if (!cInRange(I, J)) return false; int k; fine(I, J, k); return !L[k] && !L[k + 1] && !L[k + MAP_W] && !L[k + MAP_W + 1]; }
  // traversable : toutes les cases vues, aucune occupée, au moins 2 libres, et assez loin des obstacles
  bool cTrav(int I, int J) const {
    if (!cInRange(I, J)) return false;
    int k; fine(I, J, k); const int ks[4] = {k, k + 1, k + MAP_W, k + MAP_W + 1};
    int nfree = 0, mind = 255, maxl = -128;
    for (int q = 0; q < 4; q++) { int8_t l = L[ks[q]]; if (!l) return false; if (l > L_OCC) return false; if (l < L_FREE) nfree++; if (l > maxl) maxl = l; if (dt[ks[q]] < mind) mind = dt[ks[q]]; }
    if (nfree < 2) return false;
    if (mind >= rICm) return true;
    int near = (int)ceilf(0.28f / (2 * SLAM_RES));        // tolérance autour du robot (il peut démarrer près d'un mur)
    return abs(I - sI) <= near && abs(J - sJ) <= near && maxl < 3;
  }
  int cMinDt(int I, int J) const { int k; fine(I, J, k); int m = dt[k]; if (dt[k + 1] < m) m = dt[k + 1]; if (dt[k + MAP_W] < m) m = dt[k + MAP_W]; if (dt[k + MAP_W + 1] < m) m = dt[k + MAP_W + 1]; return m; }
  inline float cx(int I) const { return MAP_X0 + (2 * I + 1) * SLAM_RES; }
  inline float cy(int J) const { return MAP_Y0 + (2 * J + 1) * SLAM_RES; }

  bool plan() {
    rICm = (int)lroundf((P.radius + P.margin) * 100);
    sI = ci(est.x) / 2; sJ = cj(est.y) / 2;
    if (!cInRange(sI, sJ)) return false;
    const int N = CW * CH; static const int8_t DI[8] = {1, -1, 0, 0, 1, 1, -1, -1}, DJ[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    memset(cost, 0xFF, sizeof(uint16_t) * N); memset(par, 255, N); memset(fl, 0, N);
    // plus court chemin par file d'attente (étiquettes corrigées), coût en cm
    int head = 0, tail = 0, cnt = 0; const int QS = N + 1;
    int s0 = sJ * CW + sI; cost[s0] = 0; que[tail++] = s0; cnt = 1; fl[s0] = 1;       // fl bit0 = dans la file
    const int stepS = (int)lroundf(2 * SLAM_RES * 100), stepD = (int)lroundf(2 * SLAM_RES * 141.4f);
    while (cnt > 0) {
      int cur = que[head]; head = (head + 1) % QS; cnt--; fl[cur] &= ~1;
      int I = cur % CW, J = cur / CW; uint16_t cc = cost[cur];
      for (int d = 0; d < 8; d++) {
        int a = I + DI[d], b = J + DJ[d]; if (!cTrav(a, b)) continue;
        if (d >= 4 && !(cTrav(I + DI[d], J) && cTrav(I, J + DJ[d]))) continue;
        int dd = cMinDt(a, b), pen = dd < rICm + 15 ? (rICm + 15 - dd) * 36 / 100 : 0;
        int nc = cc + (d < 4 ? stepS : stepD) + pen; int nidx = b * CW + a;
        if (nc < cost[nidx]) { cost[nidx] = (uint16_t)nc; par[nidx] = (uint8_t)d; if (!(fl[nidx] & 1)) { fl[nidx] |= 1; que[tail] = nidx; tail = (tail + 1) % QS; cnt++; } }
      }
    }
    // cases frontières : accessibles et voisines (4-connexité) d'une case jamais vue ; bit1 = frontière
    for (int J = 0; J < CH; J++) for (int I = 0; I < CW; I++) {
      int idx = J * CW + I; if (cost[idx] == 0xFFFF) continue;
      if (cUnknown(I + 1, J) || cUnknown(I - 1, J) || cUnknown(I, J + 1) || cUnknown(I, J - 1)) fl[idx] |= 2;
    }
    // regroupement en zones (8-connexité), choix de la moins chère
    float bestScore = 1e9f; int bestCell = -1; float bx = 0, by = 0; int bestN = 0;
    for (int idx0 = 0; idx0 < N; idx0++) {
      if (!(fl[idx0] & 2) || (fl[idx0] & 4)) continue;
      int sp = 0, n = 0, bc = idx0; float sxs = 0, sys = 0; fl[idx0] |= 4; que[sp++] = idx0;
      while (sp > 0) {
        int cur = que[--sp]; n++; int I = cur % CW, J = cur / CW; sxs += cx(I); sys += cy(J);
        if (cost[cur] < cost[bc]) bc = cur;
        for (int d = 0; d < 8; d++) { int a = I + DI[d], b = J + DJ[d]; if (!cInRange(a, b)) continue; int nidx = b * CW + a; if ((fl[nidx] & 2) && !(fl[nidx] & 4)) { fl[nidx] |= 4; if (sp < N) que[sp++] = nidx; } }
      }
      if (n < P.minFront) continue;
      float gx = sxs / n, gy = sys / n; bool bad = false;
      for (int k = 0; k < nBlack; k++) if (hypotf(black[k].x - gx, black[k].y - gy) < 0.45f) { bad = true; break; }
      if (bad) continue;
      float sc_ = cost[bc] - 2.0f * (n < 25 ? n : 25);
      if (sc_ < bestScore) { bestScore = sc_; bestCell = bc; bx = gx; by = gy; bestN = n; }
    }
    (void)bestN;
    if (bestCell < 0) return false;
    tgt = P2{bx, by}; tgtCost = cost[bestCell];
    // chemin : on remonte les parents, puis on le range du robot vers la cible dans que[]
    int len = 0, cur = bestCell; static const int8_t RDI[8] = {1, -1, 0, 0, 1, 1, -1, -1}, RDJ[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    while (cur != s0 && len < N - 1) { que[len++] = cur; int d = par[cur]; if (d > 7) break; int I = cur % CW - RDI[d], J = cur / CW - RDJ[d]; cur = J * CW + I; }
    que[len++] = s0;
    for (int a = 0, b = len - 1; a < b; a++, b--) { uint16_t t = que[a]; que[a] = que[b]; que[b] = t; }
    pathN = len;
    return true;
  }

  MoveCmd pickMove() {
    float sm = P.stepMax; int wpK = pathN - 1;
    for (int k = 1; k < pathN; k++) {
      float px = cx(que[k] % CW), py = cy(que[k] / CW), d = hypotf(px - est.x, py - est.y);
      if (d > sm && k > 1) break;
      int n = (int)ceilf(d / (2 * SLAM_RES)) + 1; bool ok = true;
      for (int u = 1; u < n && ok; u++) { float x = est.x + (px - est.x) * u / n, y = est.y + (py - est.y) * u / n; if (!cTrav(ci(x) / 2, cj(y) / 2)) ok = false; }
      if (ok) wpK = k; else break;
    }
    float wx = cx(que[wpK] % CW), wy = cy(que[wpK] / CW), dx = wx - est.x, dy = wy - est.y;
    float c = cosf(est.th), s = sinf(est.th), bx = c * dx + s * dy, by = -s * dx + c * dy;
    Cmd cf = bx >= 0 ? C_FWD : C_BACK, cs = by >= 0 ? C_LEFT : C_RIGHT;
    Cmd oc[2]; float ov[2];
    if (fabsf(bx) >= fabsf(by)) { oc[0] = cf; ov[0] = fabsf(bx); oc[1] = cs; ov[1] = fabsf(by); } else { oc[0] = cs; ov[0] = fabsf(by); oc[1] = cf; ov[1] = fabsf(bx); }
    MoveCmd out{C_FWD, 0, 0, true}; bool first = true;
    for (int o = 0; o < 2; o++) {
      Cmd cmd = oc[o]; float c0 = ov[o]; if (c0 < 0.04f && !first) continue;
      float ph = (cmd == C_FWD) ? 0 : (cmd == C_BACK) ? PI_F : (cmd == C_LEFT) ? PI_F / 2 : -PI_F / 2;
      float freeD = freeDistance(sc, ph, P.radius, P.maxRange);
      float comp = fminf(c0, fminf(sm, freeD - (P.radius + 0.06f)));
      if (first) { out.cmd = cmd; first = false; }
      if (comp < 0.05f) continue;
      int key = (cmd == C_FWD || cmd == C_BACK) ? 0 : 1; float vv = v[key];
      float ms = fmaxf(150.0f, fminf(2000.0f, comp / vv * 1000));
      if (!vKnown[key] && P.learn) ms = fminf(ms, 400);          // vitesse pas encore mesurée : mouvement court par prudence
      Cmd real = cmd;
      if (sgn[key] < 0) real = cmd == C_FWD ? C_BACK : cmd == C_BACK ? C_FWD : cmd == C_LEFT ? C_RIGHT : C_LEFT;
      return MoveCmd{real, (int)ms, fminf(comp, vv * ms / 1000), false};
    }
    return out;
  }
};

}  // namespace slam
