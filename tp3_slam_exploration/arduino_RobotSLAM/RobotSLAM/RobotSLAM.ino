// ============================================================================
//  RobotSLAM.ino  -  Robot mecanum + LiDAR LD06 + ESP32
//  Exploration autonome avec localisation et cartographie simultanees (SLAM 2D)
//
//  A chaque pas le robot :  1) scanne avec le LD06   2) se localise en comparant le scan a la carte deja construite
//                           3) met la carte a jour   4) choisit la zone inconnue la plus proche (frontiere)
//                           5) avance / se deplace de cote / tourne  ->  recommence
//  Quand plus aucune zone inconnue n'est accessible, il s'arrete et fournit la carte vectorielle (x1,y1,x2,y2 en m).
//
//  Tout tourne sur l'ESP32 (aucun ordinateur necessaire). Pilotage :
//    - page Wi-Fi (bouton Demarrer / STOP) : c'est la facon normale de demarrer (compte a rebours de 5 s) et d'arreter
//    - bouton BOOT (GPIO0)      : ARRET d'urgence seulement (il ne demarre jamais le robot)
//    - moniteur serie 115200    : g = demarrer (5 s), s ou espace = ARRET, v = carte vectorielle, m = carte en texte,
//                                 i/k/j/l/u/o = deplacement manuel (avant/arriere/gauche/droite/rotation G/D),
//                                 c = oublier la calibration, x = redemarrer
//    - Wi-Fi "RobotSLAM" (mdp "robotslam"), page http://192.168.4.1 : Demarrer / STOP / carte en direct / export
//
//  Fichiers du dossier : RobotSLAM.ino + slam_core.h (coeur SLAM, teste sur PC).
//  Bibliotheque : ld06 (Robot-Maker). Moteurs en PWM direct : pas besoin de MecanumCar_v2. Voir README.
// ============================================================================

#include <math.h>
#include "slam_core.h"
#include "ld06.h"
#include <Preferences.h>
#include <esp_system.h>

// ------------------------------------------------------------ REGLAGES (a adapter a votre robot)
#define USE_WIFI          1        // 0 = sans Wi-Fi (economise ~50 Ko de memoire : serie + bouton seulement)
#define WIFI_SSID         "RobotSLAM"
#define WIFI_PASS         "robotslam"          // 8 caracteres minimum

#define RX_LIDAR          33       // broche RX de l'ESP32 reliee au TX du LD06 (comme ESP32_LD06_Test.ino)
#define TX_LIDAR          -1
#define LD06_PWM_PIN      32
// ---- Moteurs : PWM direct, 2 broches par roue (releve sur le robot, code de l'enseignant) ----
// Une ligne par roue : {broche pour avancer, broche pour reculer}. Roue qui tourne a l'envers -> inverser ses deux broches.
enum { AVG, ARG, AVD, ARD };   // avant gauche, arriere gauche, avant droite, arriere droite
const int ROUE[4][2] = { {19, 21}, {2, 4}, {18, 5}, {17, 16} };
#define PWM_SPEED   150        // 0..255 (150 comme le code de l'enseignant ; en dessous de 120 les moteurs bipent sans tourner)
#define PWM_MIN     120
#define RAMP_MS     300        // demarrage en douceur de PWM_MIN a PWM_SPEED
#define PWM_FREQ_HZ 1000       // (cartes ESP32 version 2.x seulement ; en version 3.x : analogWrite)
#define BUTTON_PIN        0        // bouton BOOT

// Pose de depart dans le repere de votre carte (x m, y m, angle degres, anti-horaire). 0,0,0 = repere du robot au depart.
// Pour retrouver le repere de vos releves : mettre la pose du scan 03 (0, 0, 0). La carte couvre x de -3,5 a 10,3 m et y de -5 a 5,8 m.
#define START_X           0.0f
#define START_Y           0.0f
#define START_TH_DEG      0.0f

#define LIDAR_FLIP        false    // true si le LiDAR tourne dans l'autre sens (carte en miroir)
#define LIDAR_ANGLE_DEG   0.0f     // decalage d'angle : 0 deg du LiDAR = avant du robot ? sinon corriger ici (ex. 90, 180)
#define LIDAR_MIN_INT     10       // ignorer les points d'intensite inferieure (comme le code de l'enseignant)
#define BODY_M            0.12f    // points plus proches que cela = le robot lui-meme, ignores

#define ROBOT_RADIUS_M    0.14f    // rayon du robot, LiDAR au centre
#define SAFETY_MARGIN_M   0.08f
#define STEP_MAX_M        0.30f    // longueur maximale d'un deplacement
#define MAX_STEPS         250
#define SPEED_FWD         0.35f    // vitesses de depart (m/s, m/s, deg/s) : corrigees automatiquement pendant l'exploration
#define SPEED_SIDE        0.25f
#define SPEED_ROT         150.0f
#define SETTLE_MS         400      // attente apres chaque mouvement, robot immobile, avant de scanner
#define EMERGENCY_M       0.20f    // arret d'urgence si le LiDAR voit 2 points plus pres que cela (hors robot) pendant une translation
#define START_DELAY_S     5

#ifdef SET_LOOP_TASK_STACK_SIZE
SET_LOOP_TASK_STACK_SIZE(16 * 1024);   // le calcul SLAM a besoin de plus de pile que les 8 Ko par defaut
#endif

#if USE_WIFI
#include <WiFi.h>
#include <WebServer.h>
WebServer server(80);
#endif

// ------------------------------------------------------------ materiel
LD06 ld06(Serial2, LD06_PWM_PIN);

// ------------------------------------------------------------ pilotage des moteurs (PWM direct)
struct Drive {
  int8_t sens[4] = {0, 0, 0, 0};
  int pwmEcrit[4][2] = {{-1, -1}, {-1, -1}, {-1, -1}, {-1, -1}};
  uint32_t debut = 0;
  bool ready() { return true; }
  void forget() { for (int r = 0; r < 4; r++) pwmEcrit[r][0] = pwmEcrit[r][1] = -1; }
  void attach() {
    for (int r = 0; r < 4; r++) for (int k = 0; k < 2; k++) {
      pinMode(ROUE[r][k], OUTPUT); digitalWrite(ROUE[r][k], LOW);
#if !(defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3)
      ledcSetup(2 * r + k, PWM_FREQ_HZ, 8); ledcAttachPin(ROUE[r][k], 2 * r + k);
#endif
    }
  }
  void ecrire(int r, int k, int v) {
    if (pwmEcrit[r][k] == v) return;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    analogWrite(ROUE[r][k], v);
#else
    ledcWrite(2 * r + k, v);
#endif
    pwmEcrit[r][k] = v;
  }
  void update() {            // applique les sens avec la rampe de demarrage ; a appeler souvent pendant un mouvement
    uint32_t dt = millis() - debut;
    int v = dt >= RAMP_MS ? PWM_SPEED : PWM_MIN + (PWM_SPEED - PWM_MIN) * (int)dt / RAMP_MS;
    for (int r = 0; r < 4; r++) { ecrire(r, 0, sens[r] > 0 ? v : 0); ecrire(r, 1, sens[r] < 0 ? v : 0); }
  }
  void go(int a, int b, int c, int d) { sens[AVG] = a; sens[ARG] = b; sens[AVD] = c; sens[ARD] = d; debut = millis(); update(); }
  void Init() { attach(); Stop(); }
  void Stop() { for (int r = 0; r < 4; r++) sens[r] = 0; update(); }
  void Advance() { go(1, 1, 1, 1); }          void Back() { go(-1, -1, -1, -1); }
  void L_Move() { go(1, -1, -1, 1); }         void R_Move() { go(-1, 1, 1, -1); }      // teste sur le robot (inverse de la librairie du kit)
  void Turn_Left() { go(-1, -1, 1, 1); }      void Turn_Right() { go(1, 1, -1, -1); }
};
Drive car;
Preferences prefs;

enum State { IDLE, COUNTDOWN, RUNNING, FINISHED };
volatile State state = IDLE;
volatile bool stopFlag = false;
volatile bool startFlag = false;
char lastMsg[96] = "pret";
uint32_t countdownEnd = 0;
int lastCode = 0;

volatile bool moving = false;
// Le bus I2C du driver moteur est emule par logiciel et sans verification : un message perdu peut laisser une roue tourner.
// On envoie donc l'ordre d'arret plusieurs fois, et on le repete regulierement quand le robot ne doit pas bouger.
void safeStop() { for (int i = 0; i < 3; i++) { car.Stop(); delay(3); } }

void pump();   // lit serie / bouton / Wi-Fi (defini plus bas)

static const char* CODE_MSG[] = {"", "Exploration terminee : plus aucune zone inconnue accessible", "Limite de pas atteinte",
                                 "Localisation perdue", "Arret demande", "Trop d'obstacles bloquants", "Erreur de scan (LiDAR muet ?)"};

// ------------------------------------------------------------ interface robot pour le coeur SLAM
struct Hw : slam::RobotIface {
  bool getScan(slam::Scan& s) override {
    // 1) on laisse tourner le LiDAR quelques tours robot immobile (vibrations terminees), 2) on prend un scan complet
    uint32_t t0 = millis();
    while (millis() - t0 < SETTLE_MS) { ld06.readScan(); pump(); if (stopFlag) return false; delay(1); }
    int got = 0; t0 = millis();
    while (got < 2 && millis() - t0 < 3000) {
      if (ld06.readScan()) got++;
      pump(); if (stopFlag) return false;
      delay(1);
    }
    if (got < 2) return false;
    uint16_t n = ld06.getNbPointsInScan();
    int stride = n > (uint16_t)slam::SCAN_MAX ? (n + slam::SCAN_MAX - 1) / slam::SCAN_MAX : 1;
    s.n = 0;
    for (uint16_t i = 0; i < n && s.n < slam::SCAN_MAX; i += stride) {
      const DataPoint* p = ld06.getPoints(i);
      if (p->distance < (uint16_t)(BODY_M * 1000) || p->intensity < LIDAR_MIN_INT) continue;   // points du robot lui-meme ignores
      s.a[s.n] = p->angle * slam::D2R;              // la bibliotheque donne deja des degres anti-horaires
      s.r[s.n] = p->distance * 0.001f;
      s.in[s.n] = p->intensity;
      s.n++;
    }
    return s.n > 60;
  }

  static void sendCmd(slam::Cmd c) {
    switch (c) {
      case slam::C_FWD:   car.Advance();   break;
      case slam::C_BACK:  car.Back();      break;
      case slam::C_LEFT:  car.L_Move();    break;
      case slam::C_RIGHT: car.R_Move();    break;
      case slam::C_ROTL:  car.Turn_Left(); break;
      default:            car.Turn_Right(); break;
    }
  }

  bool move(slam::Cmd c, int ms) override {
    moving = true;
    sendCmd(c);
    bool ok = true; uint32_t t0 = millis(), lastScanMs = t0;
    while ((int)(millis() - t0) < ms) {
      car.update();                                // rampe de demarrage
      if (ld06.readScan()) {
        lastScanMs = millis();
        if (c <= slam::C_RIGHT) {                  // translation : arret d'urgence si un obstacle est trop proche
          uint16_t n = ld06.getNbPointsInScan(); int close = 0;
          for (uint16_t i = 0; i < n; i++) {
            const DataPoint* q = ld06.getPoints(i);
            if (q->distance > (uint16_t)(BODY_M * 1000) && q->distance < (uint16_t)(EMERGENCY_M * 1000) && q->intensity >= LIDAR_MIN_INT) close++;
          }
          if (close >= 2) ok = false;
        }
      }
      if (millis() - lastScanMs > 1500) { ok = false; say("LiDAR muet pendant le mouvement : arret"); }
      pump();
      if (stopFlag || !ok) break;
      delay(1);
    }
    safeStop();
    moving = false;
    return ok;
  }

  void stop() override { safeStop(); }
  bool stopRequested() override { pump(); return stopFlag; }
  void say(const char* m) override { strncpy(lastMsg, m, sizeof lastMsg - 1); lastMsg[sizeof lastMsg - 1] = 0; Serial.print("> "); Serial.println(m); }
  void* alloc(size_t n) override {
    void* p = malloc(n);
#ifdef BOARD_HAS_PSRAM
    if (!p && psramFound()) p = ps_malloc(n);
#endif
    if (p) memset(p, 0, n);
    return p;
  }
  void release(void* p) override { free(p); }
};

Hw hw;
slam::Explorer ex;

// ------------------------------------------------------------ calibration memorisee (vitesses et sens des commandes)
void saveCalib() {
  prefs.begin("robotslam", false);
  prefs.putFloat("vF", ex.v[0]); prefs.putFloat("vS", ex.v[1]); prefs.putFloat("vR", ex.v[2]);
  prefs.putChar("sF", ex.sgn[0]); prefs.putChar("sS", ex.sgn[1]); prefs.putChar("sR", ex.sgn[2]);
  prefs.putUChar("known", (ex.vKnown[0] ? 1 : 0) | (ex.vKnown[1] ? 2 : 0) | (ex.vKnown[2] ? 4 : 0));
  prefs.end();
}
void loadCalib() {
  prefs.begin("robotslam", true);
  uint8_t k = prefs.getUChar("known", 0);
  if (k) {
    for (int i = 0; i < 3; i++) {
      const char* nm[3] = {"vF", "vS", "vR"}; const char* sn[3] = {"sF", "sS", "sR"};
      if (k & (1 << i)) { ex.v[i] = prefs.getFloat(nm[i], 0); ex.sgn[i] = prefs.getChar(sn[i], 1) < 0 ? -1 : 1; ex.vKnown[i] = ex.v[i] > 0.01f; }
    }
    Serial.printf("Calibration retrouvee : avance %.3f m/s, cote %.3f m/s, rotation %.1f deg/s\n", ex.v[0], ex.v[1], ex.v[2]);
  }
  prefs.end();
}
void clearCalib() { prefs.begin("robotslam", false); prefs.clear(); prefs.end(); Serial.println("Calibration effacee (effective au prochain demarrage)."); }

// ------------------------------------------------------------ exports
void printVectors(Stream& out) {
  static slam::Seg segs[80];
  float th = 0; int n = ex.extractVectors(segs, 80, &th);
  out.println(F("# Vector map segments: x1,y1,x2,y2 (meters)"));
  for (int i = 0; i < n; i++) out.printf("%.4f,%.4f,%.4f,%.4f\n", segs[i].x1, segs[i].y1, segs[i].x2, segs[i].y2);
  out.printf("# %d segments, angle des murs %.1f deg\n", n, th);
}

void printAsciiMap(Stream& out, int step = 2) {   // une ligne par 'step' cases (x et y), nord en haut
  int i0, j0, i1, j1; if (!ex.bbox(i0, j0, i1, j1)) { out.println("(carte vide)"); return; }
  for (int j = j1; j >= j0; j -= step) {
    for (int i = i0; i <= i1; i += step) {
      char ch = ' '; bool occ = false, seen = false;
      for (int dj = 0; dj < step && j - dj >= j0; dj++) for (int di = 0; di < step && i + di <= i1; di++) {
        int8_t v = ex.cellL(i + di, j - dj); if (v > slam::L_OCC) occ = true; else if (v != 0) seen = true;
      }
      ch = occ ? '#' : (seen ? '.' : ' ');
      out.write(ch);
    }
    out.write('\n');
  }
}

#if USE_WIFI
static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html lang="fr"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot SLAM</title><style>body{font:15px system-ui;margin:12px;background:#111;color:#eee}button{font:inherit;padding:10px 16px;margin:4px 6px 4px 0;border-radius:8px;border:0}
#go{background:#2a7}#stop{background:#c22;color:#fff}.g{background:#444;color:#eee}canvas{width:100%;max-width:760px;background:#000;border:1px solid #444;display:block;margin-top:8px}#st{margin:8px 0;font-family:monospace;white-space:pre-wrap}</style>
<h2>Robot SLAM</h2><button id=go onclick="c('start')">Demarrer</button><button id=stop onclick="c('stop')">STOP</button>
<a href="/vector.txt"><button class=g>Carte vectorielle</button></a><a href="/map.txt"><button class=g>Grille (texte)</button></a>
<div id=st>...</div><canvas id=cv width=760 height=560></canvas>
<script>
const cv=document.getElementById('cv'),g=cv.getContext('2d');
function c(a){fetch('/'+a).then(update)}
function update(){fetch('/status').then(r=>r.json()).then(s=>{document.getElementById('st').textContent=
 s.state+'   pas '+s.steps+'   '+s.dist.toFixed(1)+' m   '+s.area.toFixed(0)+' m2\npose '+s.x.toFixed(2)+', '+s.y.toFixed(2)+', '+s.th.toFixed(0)+' deg   qualite '+(100*s.q).toFixed(0)+' %\n'+s.msg;
 if(s.state!='IDLE')map(s)}).catch(()=>{})}
function map(s){fetch('/map.txt').then(r=>r.text()).then(t=>{const L=t.split('\n'),h=L[0].split(' ').map(Number),i0=h[0],w=h[2],H=h[3],res=h[4],x0=h[5],y0=h[6];
 const k=Math.min(cv.width/w,cv.height/H);g.clearRect(0,0,cv.width,cv.height);
 for(let r=0;r<H;r++){const row=L[1+r]||'';for(let i=0;i<w;i++){const ch=row[i];if(ch=='#')g.fillStyle='#fff';else if(ch=='.')g.fillStyle='#444';else continue;g.fillRect(i*k,r*k,k+.5,k+.5)}}
 const px=(s.x-(x0+h[0]*res))/res*k,py=(H-(s.y-(y0+h[1]*res))/res)*k;g.fillStyle='#f33';g.beginPath();g.arc(px,py,6,0,7);g.fill();
 g.strokeStyle='#f33';g.beginPath();g.moveTo(px,py);g.lineTo(px+16*Math.cos(s.th*Math.PI/180),py-16*Math.sin(s.th*Math.PI/180));g.stroke()}).catch(()=>{})}
setInterval(update,2000);update();
</script></html>)HTML";

void cors() { server.sendHeader("Access-Control-Allow-Origin", "*"); }
const char* stateName() { return state == IDLE ? "IDLE" : state == COUNTDOWN ? "COUNTDOWN" : state == RUNNING ? "RUNNING" : "FINISHED"; }

void setupWeb() {
  WiFi.mode(WIFI_AP); WiFi.softAP(WIFI_SSID, WIFI_PASS);
  WiFi.setTxPower(WIFI_POWER_11dBm);          // emission reduite : moins de pics de courant (evite les redemarrages)
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/start", []() { cors(); startFlag = true; server.send(200, "text/plain", "start"); });
  server.on("/stop", []() { cors(); stopFlag = true; server.send(200, "text/plain", "stop"); });
  server.on("/status", []() {
    cors(); char b[320];
    snprintf(b, sizeof b, "{\"state\":\"%s\",\"steps\":%d,\"dist\":%.2f,\"area\":%.1f,\"x\":%.3f,\"y\":%.3f,\"th\":%.1f,\"q\":%.2f,\"rejects\":%d,\"vF\":%.3f,\"vS\":%.3f,\"vR\":%.1f,\"msg\":\"%s\"}",
             stateName(), ex.steps, ex.dist, state == IDLE || state == COUNTDOWN ? 0.0f : ex.areaM2(), ex.est.x, ex.est.y, ex.est.th / slam::D2R, ex.lastQ, ex.rejects, ex.v[0], ex.v[1], ex.v[2], lastMsg);
    server.send(200, "application/json", b);
  });
  server.on("/vector.txt", []() {
    cors(); static slam::Seg segs[80]; float th = 0;
    String o = "# Vector map segments: x1,y1,x2,y2 (meters)\n"; int n = ex.started ? ex.extractVectors(segs, 80, &th) : 0; char b[96];
    for (int i = 0; i < n; i++) { snprintf(b, sizeof b, "%.4f,%.4f,%.4f,%.4f\n", segs[i].x1, segs[i].y1, segs[i].x2, segs[i].y2); o += b; }
    server.send(200, "text/plain", o);
  });
  server.on("/map.txt", []() {            // ligne 1 : i0 j0 largeur hauteur resolution x0 y0 ; puis les lignes de la carte, nord en haut
    cors(); int i0, j0, i1, j1;
    if (!ex.started || !ex.bbox(i0, j0, i1, j1)) { server.send(200, "text/plain", "0 0 1 1 0.06 0 0\n \n"); return; }
    server.setContentLength(CONTENT_LENGTH_UNKNOWN); server.send(200, "text/plain", "");
    char h[96]; snprintf(h, sizeof h, "%d %d %d %d %.3f %.3f %.3f\n", i0, j0, i1 - i0 + 1, j1 - j0 + 1, SLAM_RES, (float)MAP_X0, (float)MAP_Y0);
    server.sendContent(h);
    char row[MAP_W + 2];
    for (int j = j1; j >= j0; j--) {
      int n = 0; for (int i = i0; i <= i1; i++) { int8_t v = ex.cellL(i, j); row[n++] = v > slam::L_OCC ? '#' : (v != 0 ? '.' : ' '); }
      row[n++] = '\n'; row[n] = 0; server.sendContent(row);
    }
    server.sendContent("");
  });
  server.begin();
  Serial.print("Wi-Fi : "); Serial.print(WIFI_SSID); Serial.print("  ->  http://"); Serial.println(WiFi.softAPIP());
}
#endif

// ------------------------------------------------------------ commandes : serie, bouton, Wi-Fi
void handleChar(char ch) {
  if (ch == 's' || ch == ' ') { stopFlag = true; return; }
  if (state == RUNNING || state == COUNTDOWN) return;     // pendant l'exploration, seul l'arret est accepte
  switch (ch) {
    case 'g': startFlag = true; break;
    case 'v': if (ex.started) printVectors(Serial); else Serial.println("pas de carte"); break;
    case 'm': if (ex.started) printAsciiMap(Serial); else Serial.println("pas de carte"); break;
    case 'c': clearCalib(); break;
    case 'x': Serial.println("redemarrage..."); delay(100); ESP.restart(); break;
    case 'i': case 'k': case 'j': case 'l': case 'u': case 'o': {
      if (!car.ready()) { Serial.println("Moteurs non configures (broches PWM)"); return; }
      static bool busy = false; if (busy) return; busy = true;
      slam::Cmd c = ch == 'i' ? slam::C_FWD : ch == 'k' ? slam::C_BACK : ch == 'j' ? slam::C_LEFT : ch == 'l' ? slam::C_RIGHT : ch == 'u' ? slam::C_ROTL : slam::C_ROTR;
      if (!ex.started) {
        slam::Params P; P.halfRot = false; if (!ex.begin(&hw, P, slam::Pose{START_X, START_Y, START_TH_DEG * slam::D2R})) { Serial.println("memoire insuffisante"); busy = false; return; }
        loadCalib();
      }
      stopFlag = false; ex.manual(c, 300); Serial.printf("pose %.2f %.2f %.0f deg\n", ex.est.x, ex.est.y, ex.est.th / slam::D2R);
      busy = false; break;
    }
  }
}

void pump() {
  while (Serial.available()) handleChar((char)Serial.read());
#if USE_WIFI
  server.handleClient();
#endif
  static uint32_t lastIdleStop = 0;
  if (!moving && millis() - lastIdleStop > 300) { car.Stop(); lastIdleStop = millis(); }   // robot cense etre immobile : on repete l'arret
  static uint32_t down = 0; static bool prev = false;     // bouton BOOT : arret d'urgence uniquement
  bool pressed = digitalRead(BUTTON_PIN) == LOW;
  if (pressed && !prev) down = millis();
  if (!pressed && prev && millis() - down > 40) { if (state == RUNNING || state == COUNTDOWN) stopFlag = true; }   // le bouton ne sert qu'a ARRETER ; le depart se fait depuis la page / le moniteur serie
  prev = pressed;
}

// ------------------------------------------------------------ programme
void finishRun(int code) {
  safeStop();
  lastCode = code; state = FINISHED;
  hw.say(CODE_MSG[code]);
  Serial.printf("%d pas, %.1f m parcourus, %.1f m2 explores, %d recalages refuses\n", ex.steps, ex.dist, ex.areaM2(), ex.rejects);
  Serial.printf("Vitesses apprises : avance %.3f m/s, cote %.3f m/s, rotation %.1f deg/s\n", ex.v[0], ex.v[1], ex.v[2]);
  saveCalib();
  printVectors(Serial);
  printAsciiMap(Serial, 3);
  Serial.println("Taper 'v' pour reafficher la carte vectorielle, 'x' pour recommencer.");
}

void startRun() {
  startFlag = false; stopFlag = false;
  if (ex.started) { Serial.println("Une exploration est deja faite : taper 'x' (redemarrage) pour recommencer."); return; }
  Serial.printf("Memoire libre : %u octets (plus grand bloc %u)\n", (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
  if (!car.ready()) { hw.say("Moteurs non configures : renseigner les broches PWM en tete du .ino"); state = IDLE; return; }
  slam::Params P;
  P.stepMax = STEP_MAX_M; P.radius = ROBOT_RADIUS_M; P.margin = SAFETY_MARGIN_M; P.maxSteps = MAX_STEPS;
  P.vF = SPEED_FWD; P.vS = SPEED_SIDE; P.vR = SPEED_ROT;
  P.halfRot = false;                         // on pilote les moteurs directement : pas de division par deux de la rotation
  P.flip = LIDAR_FLIP; P.angOffDeg = LIDAR_ANGLE_DEG; P.minInt = LIDAR_MIN_INT;
  if (!ex.begin(&hw, P, slam::Pose{START_X, START_Y, START_TH_DEG * slam::D2R})) {
    hw.say("Memoire insuffisante pour la carte : reduire MAP_W / MAP_H (voir README) ou passer USE_WIFI a 0");
    state = FINISHED; return;
  }
  loadCalib();
  Serial.printf("Demarrage dans %d s : robot au sol, zone degagee, STOP sur la page, bouton BOOT ou 's' pour arreter.\n", START_DELAY_S);
  countdownEnd = millis() + START_DELAY_S * 1000UL; state = COUNTDOWN;
}

void setup() {
  // moteurs d'abord : roues arretees des la mise sous tension
  car.Init();
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  // LiDAR. On n'appelle PAS ld06.init() : il refait Serial2.begin(230400) SANS broches, et l'ESP32 prend alors
  // les broches par defaut de Serial2 (TX = 17, RX = 16), qui sont ici des MOTEURS (roue arriere droite) -> roue qui tourne en continu.
  // On fait a la main ce que fait init() : Serial2 en reception seule sur la 33, et entree PWM du LiDAR a l'etat haut.
  Serial2.setRxBufferSize(8192);
  Serial2.begin(230400, SERIAL_8N1, RX_LIDAR, TX_LIDAR);
  Serial2.setTimeout(10);
  pinMode(LD06_PWM_PIN, OUTPUT); digitalWrite(LD06_PWM_PIN, HIGH);
  car.forget(); safeStop();                  // on reecrit les moteurs apres Serial2, au cas ou
#if USE_WIFI
  setupWeb();
#endif
  delay(200);
  if (esp_reset_reason() == ESP_RST_BROWNOUT) Serial.println("ATTENTION : la carte vient de redemarrer a cause d'une chute de tension (batterie faible ?)");
  Serial.println();
  Serial.println(F("=== RobotSLAM : exploration autonome avec SLAM ==="));
  Serial.println(F("Le robot ne bouge pas tant qu'on ne lui dit pas : bouton Demarrer de la page Wi-Fi, ou 'g' au moniteur serie. STOP : page, 's', espace ou bouton BOOT."));
}

void loop() {
  pump();
  if (startFlag && (state == IDLE || state == FINISHED)) startRun();

  if (state == COUNTDOWN) {
    if (stopFlag) { stopFlag = false; state = IDLE; hw.say("annule"); return; }
    if ((int32_t)(millis() - countdownEnd) >= 0) {
      if (!ex.firstScan()) { hw.say(stopFlag ? "annule" : "Pas de scan LiDAR : verifier l'alimentation, le cablage et la broche RX"); stopFlag = false; state = FINISHED; return; }
      state = RUNNING; hw.say("exploration en cours");
    }
    return;
  }

  if (state == RUNNING) {
    int code = ex.step();
    if (code != 0) finishRun(code);
  }
  delay(1);
}
