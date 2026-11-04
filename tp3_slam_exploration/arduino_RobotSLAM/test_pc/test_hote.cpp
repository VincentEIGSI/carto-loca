// Test sur PC du coeur SLAM (slam_core.h) avec un robot simulé dans la salle reconstruite à partir des scans 03-09.
//   g++ -O2 -std=c++11 test_hote.cpp -o test_hote && ./test_hote [salle_scans.txt] [glissement 0..0.4] [graine]
#include "../RobotSLAM/slam_core.h"
#include <vector>
#include <random>
#include <chrono>
#include <algorithm>
using namespace slam;

struct SimRobot : RobotIface {
  std::vector<Seg> segs; Pose p{0, 0, 0}; std::mt19937 rng; float slip; bool stopReq = false;
  float vFwd = 0.17f, vSide = 0.135f, vRot = 68 * D2R; long moves = 0;
  SimRobot(const char* f, float slip_, int seed) : rng(seed), slip(slip_) {
    FILE* fp = fopen(f, "r"); char ln[200]; if (!fp) { printf("salle introuvable\n"); exit(1); }
    while (fgets(ln, sizeof ln, fp)) { if (ln[0] == '#') continue; Seg s; if (sscanf(ln, "%f,%f,%f,%f", &s.x1, &s.y1, &s.x2, &s.y2) == 4) segs.push_back(s); }
    fclose(fp);
  }
  float gauss() { std::normal_distribution<float> d(0, 1); return d(rng); }
  float ray(float ox, float oy, float dx, float dy) {
    float best = 1e9f;
    for (auto& s : segs) {
      float ex = s.x2 - s.x1, ey = s.y2 - s.y1, den = dx * ey - dy * ex; if (fabsf(den) < 1e-12f) continue;
      float qx = s.x1 - ox, qy = s.y1 - oy, t = (qx * ey - qy * ex) / den, u = (qx * dy - qy * dx) / den;
      if (t > 1e-4f && u >= 0 && u <= 1 && t < best) best = t;
    }
    return best;
  }
  bool collide(float x, float y) {
    for (auto& s : segs) {
      float ex = s.x2 - s.x1, ey = s.y2 - s.y1, t = ((x - s.x1) * ex + (y - s.y1) * ey) / (ex * ex + ey * ey); t = fmaxf(0, fminf(1, t));
      if (hypotf(x - s.x1 - t * ex, y - s.y1 - t * ey) < 0.12f) return true;
    }
    return false;
  }
  bool getScan(Scan& s) override {
    s.n = 0; const int N = 450; std::uniform_real_distribution<float> u(0, 1);
    for (int k = 0; k < N; k++) {
      float a = k * 2 * PI_F / N, r = ray(p.x, p.y, cosf(p.th + a), sinf(p.th + a));
      if (r > 11 || u(rng) < 0.004f) continue;
      s.a[s.n] = a; s.r[s.n] = r + 0.012f * gauss(); s.in[s.n] = 200; s.n++;
    }
    return true;
  }
  bool move(Cmd c, int ms) override {
    float t = ms / 1000.0f, f = 1 + slip * gauss(), bx = 0, by = 0, dth = 0;
    if (c == C_FWD) bx = vFwd * t * f; else if (c == C_BACK) bx = -vFwd * t * f; else if (c == C_LEFT) by = vSide * t * f; else if (c == C_RIGHT) by = -vSide * t * f;
    else dth = (c == C_ROTL ? 1 : -1) * vRot * t * 0.5f * f;
    if (c <= C_RIGHT) { by += slip * 0.1f * t * gauss(); dth = slip * 1.2f * D2R * gauss(); }
    int n = std::max(1, (int)ceilf(hypotf(bx, by) / 0.01f)); Pose q = p;
    for (int k = 1; k <= n; k++) { Pose np = composeP(p, bx * k / n, by * k / n, dth * k / n); if (collide(np.x, np.y)) break; q = np; }
    p = q; moves++; return true;
  }
  void stop() override {}
  bool stopRequested() override { return stopReq; }
  void say(const char* m) override { printf("   > %s\n", m); }
  void* alloc(size_t n) override { return calloc(1, n); }
  void release(void* q) override { free(q); }
};

int main(int argc, char** argv) {
  const char* f = argc > 1 ? argv[1] : "salle_scans.txt"; float slip = argc > 2 ? atof(argv[2]) : 0.10f; int seed = argc > 3 ? atoi(argv[3]) : 1;
  SimRobot r(f, slip, seed); Params P; Explorer ex;
  if (!ex.begin(&r, P, Pose{0, 0, 0})) { printf("memoire insuffisante\n"); return 1; }
  ex.firstScan();
  std::vector<float> errs, oerrs; int code = 0; double tStep = 0, tMax = 0;
  while ((code = ex.step()) == 0) {
    float e = hypotf(r.p.x - ex.est.x, r.p.y - ex.est.y), o = hypotf(r.p.x - ex.odo.x, r.p.y - ex.odo.y); errs.push_back(e); oerrs.push_back(o);
    if (ex.steps % 20 == 0) printf("pas %3d  pose (%.2f, %.2f)  erreur %.1f cm\n", ex.steps, ex.est.x, ex.est.y, e * 100);
  }
  const char* msg[] = {"", "Exploration terminee : plus aucune zone inconnue accessible", "Limite de pas", "Localisation perdue", "Arret demande", "Trop d'obstacles bloquants", "Erreur de scan"};
  printf("\n%s (%d pas, %.1f m parcourus, %.1f m2 explores, %d recalages refuses)\n", msg[code], ex.steps, ex.dist, ex.areaM2(), ex.rejects);
  float m = 0, mx = 0, om = 0, omx = 0; for (size_t i = 0; i < errs.size(); i++) { m += errs[i]; mx = fmaxf(mx, errs[i]); om += oerrs[i]; omx = fmaxf(omx, oerrs[i]); }
  printf("erreur de position : %.1f cm en moyenne, %.1f cm au pire  (odometrie seule : %.1f / %.1f cm)\n", 100 * m / errs.size(), 100 * mx, 100 * om / errs.size(), 100 * omx);
  printf("vitesses apprises : avance %.3f (vraie %.3f)  cote %.3f (vraie %.3f) m/s\n", ex.v[0], r.vFwd, ex.v[1], r.vSide);
  // carte vs vérité
  int tot = 0, found = 0, occN = 0, good = 0;
  auto dseg = [&](float x, float y) { float b = 1e9f; for (auto& s : r.segs) { float ex_ = s.x2 - s.x1, ey = s.y2 - s.y1, t = ((x - s.x1) * ex_ + (y - s.y1) * ey) / (ex_ * ex_ + ey * ey); t = fmaxf(0, fminf(1, t)); b = fminf(b, hypotf(x - s.x1 - t * ex_, y - s.y1 - t * ey)); } return b; };
  for (int j = 0; j < MAP_H; j++) for (int i = 0; i < MAP_W; i++) if (ex.cellOcc(i, j)) { occN++; if (dseg(MAP_X0 + (i + .5f) * SLAM_RES, MAP_Y0 + (j + .5f) * SLAM_RES) <= 0.10f) good++; }
  for (auto& s : r.segs) { float L = hypotf(s.x2 - s.x1, s.y2 - s.y1); int n = (int)(L / 0.03f);
    for (int k = 0; k <= n; k++) { float x = s.x1 + (s.x2 - s.x1) * k / n, y = s.y1 + (s.y2 - s.y1) * k / n; int ci = (int)floorf((x - MAP_X0) / SLAM_RES), cj = (int)floorf((y - MAP_Y0) / SLAM_RES); tot++;
      bool ok = false; for (int dj = -2; dj <= 2 && !ok; dj++) for (int di = -2; di <= 2 && !ok; di++) { int a = ci + di, b = cj + dj; if (a >= 0 && b >= 0 && a < MAP_W && b < MAP_H && ex.cellOcc(a, b) && hypotf(di, dj) * SLAM_RES <= 0.11f) ok = true; } if (ok) found++; } }
  printf("murs reels retrouves : %.0f %%   cases occupees justes : %.0f %%\n", 100.0 * found / tot, 100.0 * good / occN);
  Seg out[64]; float th; auto t0 = std::chrono::steady_clock::now(); int n = ex.extractVectors(out, 64, &th); double dtv = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  printf("carte vectorielle : %d segments, angle des murs %.1f deg, %.0f ms\n", n, th, dtv);
  FILE* fo = fopen("carte_vectorielle_test.txt", "w"); fprintf(fo, "# Vector map segments: x1,y1,x2,y2 (meters)\n"); for (int i = 0; i < n; i++) fprintf(fo, "%.4f,%.4f,%.4f,%.4f\n", out[i].x1, out[i].y1, out[i].x2, out[i].y2); fclose(fo);
  FILE* fg = fopen("grille_test.pgm", "w"); fprintf(fg, "P2\n%d %d\n255\n", MAP_W, MAP_H);
  for (int j = MAP_H - 1; j >= 0; j--) { for (int i = 0; i < MAP_W; i++) fprintf(fg, "%d ", ex.cellOcc(i, j) ? 255 : ex.cellL(i, j) < L_FREE ? 90 : ex.cellSeen(i, j) ? 60 : 0); fprintf(fg, "\n"); } fclose(fg);
  printf("memoire de la carte : %d Ko + planification %d Ko\n", (int)(2 * (size_t)MAP_W * MAP_H / 1024), (int)((sizeof(uint16_t) * 2 + 2) * CW * CH / 1024));
  return 0;
}
