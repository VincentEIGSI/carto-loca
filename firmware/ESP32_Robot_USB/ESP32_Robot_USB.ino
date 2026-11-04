// ============================================================================
//  ESP32 Robot : lidar LD06 + moteurs du Mecanum Car V2
//  Pilotage par le câble USB OU par le Wi-Fi (les deux marchent en même temps)
//
//  Wi-Fi : le robot crée le réseau RobotESP32 (mot de passe 12345678), adresse 192.168.4.1
//    /scan                       dernier tour complet du lidar (format binaire, voir plus bas)
//    /forward?time=300           avance pendant 300 ms (max 2000)
//    /backward  /left  /right    recule, glisse à gauche, glisse à droite (roues mecanum)
//    /rotateleft  /rotateright   tourne sur place
//    /stop                       arrêt
//  Mêmes adresses que RobotControl : LidarScanner marche sans changement,
//  mais ici il n'y a PAS de limite à 460 points par tour.
//
//  Câble (moniteur série à 460800 bauds, ou LidarScanner en liaison USB)
//    z avance      s recule
//    q glisse à gauche     d glisse à droite
//    a tourne à gauche     e tourne à droite
//    espace ou x : stop    + / - : vitesse        h : aide
//    S (majuscule) : envoie le prochain tour complet du lidar
//    t : test des roues, une par une en marche avant (robot sur un support !)
//
//  Sécurité : le lidar surveille l'avant à chaque tour (10 fois par seconde), et le capteur à
//  ultrasons (trig 23, echo 22) en plus pour les obstacles bas. Si un obstacle est trop près devant,
//  le robot s'arrête et refuse d'avancer (reculer et tourner restent possibles).
//  /etat renvoie l'état du robot (en mouvement ou non, durée et raison du dernier arrêt, distances) :
//  sert à l'exploration automatique de LidarScanner.
//  Le capteur est sur un servomoteur (broche 26). Quand le robot avance, il balaie de 0 à 180°
//  en 5 s, aller-retour. Sinon il regarde devant. Quand le robot est bloqué, il fait "non".
//  k / m : tourner le servo de 10° pour trouver l'angle où le capteur regarde droit devant (SERVO_FACE).
//
//  Chaque commande dure 0,3 s (ou le temps demandé en Wi-Fi) puis le robot
//  s'arrête tout seul : si la liaison coupe, il ne part pas tout droit.
//  Pour un mouvement continu, LidarScanner renvoie la commande toutes les 0,15 s
//  tant que la touche est appuyée, puis envoie stop quand on la lâche.
//
//  Format d'un scan par le câble
//    SCAN <nombre de points>
//    <angle en centièmes de degré>,<distance en mm>,<intensité>   (une ligne par point)
//    END
//  Format d'un scan en Wi-Fi (/scan), binaire little-endian, 8 + 5*N octets
//    uint32 temps (ms) | uint16 numéro du tour | uint16 N | N fois (uint16 angle×100, uint16 distance mm, uint8 intensité)
//
//  Câblage : lidar TX sur GPIO33, PWM sur GPIO32.
//  Moteurs en PWM direct, 2 broches par roue (une pour avancer, une pour reculer),
//  sur les broches 21, 19, 18, 5, 17, 16, 4, 2. Le tableau ROUE plus bas dit quelle
//  broche va à quelle roue (relevé roue par roue avec robot/Test_Moteurs).
//  À côté de ce fichier : ld06.h, ld06.cpp, ld06crc.h. Pas besoin de la librairie MecanumCar_v2.
// ============================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <esp_system.h>
#include "ld06.h"

#define RX_LIDAR     33
#define TX_LIDAR     -1      // rien n'est envoyé au lidar : pas de broche TX (surtout pas 17, c'est un moteur)
#define LD06_PWM_PIN 32
#define LIDAR_BAUD   230400
#define USB_BAUD     460800
#define US_TRIG      23      // capteur à ultrasons HC-SR04
#define US_ECHO      22
#define SERVO_PIN    26      // servomoteur qui fait tourner le capteur à ultrasons
#define SERVO_CANAL  0       // canal PWM du servo (cartes ESP32 version 2.x seulement)

const char* WIFI_NOM = "RobotESP32";
const char* WIFI_MDP = "12345678";

const uint16_t MOVE_MS = 300;      // durée d'un pas de mouvement
const uint16_t RAMPE_MS = 300;     // démarrage en douceur : de PWM_MIN à la vitesse en 0,3 s
const int PWM_MIN = 120;           // en dessous les moteurs bipent sans tourner (testé : 100 ne suffit pas)
uint8_t vitesse = 150;             // PWM des moteurs, 0 à 255 (200 = 0,85 m/s, trop brusque)
const int OBSTACLE_CM = 25;        // le robot refuse d'avancer si un obstacle est plus près
const int DEMI_LARGEUR_CM = 15;    // un obstacle sur le côté ne gêne que s'il est dans le couloir du robot
const float LIDAR_AVANT_DEG = 0;   // angle du lidar qui regarde l'avant du robot
const float CORPS_M = 0.12;        // points du lidar plus proches que ça = le robot lui-même, ignorés
const float STOP_LIDAR_M = 0.25;   // obstacle si 2 points du couloir sont plus près que ça (depuis le centre du lidar)
                                   // (l'exploration de LidarScanner garde 30 cm entre le robot et les obstacles : plus que ça)
const int SERVO_FACE = 30;         // angle du servo où le capteur regarde droit devant (trouvé avec k et m sur le robot)
const uint32_t BALAYAGE_MS = 5000; // 0 -> 180° en 5 s pendant que le robot avance

// ---------------------------------------------------------------- moteurs
// Une ligne par roue : {broche pour avancer, broche pour reculer}
//   si une roue tourne à l'envers  -> inverser ses deux broches
//   si ce n'est pas la bonne roue  -> échanger les lignes
enum { AVG, ARG, AVD, ARD };                    // avant gauche, arrière gauche, avant droite, arrière droite
const char* NOM_ROUE[4] = {"AVANT GAUCHE", "ARRIERE GAUCHE", "AVANT DROITE", "ARRIERE DROITE"};
const int ROUE[4][2] = {
  {19, 21},   // avant gauche    (testé : 19 avance, 21 recule)
  {2, 4},     // arrière gauche  (testé : 2 avance, 4 recule)
  {18, 5},    // avant droite    (testé : 18 avance, 5 recule)
  {17, 16},   // arrière droite  (testé : 17 avance, 16 recule)
};

// sens de chaque roue : +1 avance, -1 recule, 0 arrêt
int8_t sens[4] = {0, 0, 0, 0};
uint32_t debutMouvement = 0;
int pwmEcrit[4][2] = {{-1, -1}, {-1, -1}, {-1, -1}, {-1, -1}};
void ecrire(int r, int k, int v) { if (pwmEcrit[r][k] != v) { analogWrite(ROUE[r][k], v); pwmEcrit[r][k] = v; } }
// applique les sens avec la rampe de démarrage (appelée en boucle, n'écrit que ce qui change)
void appliquerMoteurs() {
  uint32_t dt = millis() - debutMouvement;
  int v0 = min((int)vitesse, PWM_MIN), v = dt >= RAMPE_MS ? vitesse : v0 + (vitesse - v0) * (int)dt / RAMPE_MS;
  for (int r = 0; r < 4; r++) { ecrire(r, 0, sens[r] > 0 ? v : 0); ecrire(r, 1, sens[r] < 0 ? v : 0); }
}
void roues(int avg, int arg, int avd, int ard) { sens[AVG] = avg; sens[ARG] = arg; sens[AVD] = avd; sens[ARD] = ard; appliquerMoteurs(); }

LD06 lidar(Serial2, LD06_PWM_PIN);
WebServer server(80);

// dernier tour complet du lidar
static uint16_t tourAngle[LD06_MAX_PTS_SCAN];
static uint16_t tourDist[LD06_MAX_PTS_SCAN];
static uint8_t  tourInt[LD06_MAX_PTS_SCAN];
static uint8_t  paquet[8 + 5 * LD06_MAX_PTS_SCAN];
uint16_t tourN = 0, tourNum = 0, dernierEnvoye = 0;

bool scanDemande = false;          // demande par le câble
bool enMouvement = false;
char cmdEnCours = 0;
uint32_t finMouvement = 0;
// dernier mouvement terminé (pour /etat)
char derniereCmd = '-';
uint32_t dureeDernier = 0;
const char* derniereRaison = "";
// surveillance de l'avant par le lidar
int lidarAvantCm = 999;
bool obstacleLidar = false;
bool obstacleArriere = false;      // pareil derrière, pour reculer sans taper

// ---------------------------------------------------------------- capteur à ultrasons
int distanceCm = -1;               // dernière mesure, -1 = rien à moins de 1 m
uint8_t procheCompte = 0;
bool obstacle = false;             // vrai après 2 mesures de suite sous OBSTACLE_CM (évite les fausses alertes)
uint32_t prochaineMesure = 0, dernierMessage = 0;

// ---------------------------------------------------------------- servomoteur du capteur
int servoFace = SERVO_FACE;        // modifiable avec k et m
float servoAngle = SERVO_FACE;
int servoEcrit = -1;
int8_t servoSens = 1;
uint32_t servoT = 0;
const int NON[5] = {-30, 30, -30, 30, 0};             // geste "non" autour de l'avant : avec SERVO_FACE = 30, il va de 0 à 60°
int nonEtape = -1;
uint32_t nonT = 0, dernierNon = 0;

void servoEcrire(int a) {
  a = constrain(a, 0, 180); if (a == servoEcrit) return; servoEcrit = a;
  uint32_t us = 500 + (uint32_t)a * 1900 / 180;        // impulsion de 0,5 ms (0°) à 2,4 ms (180°), toutes les 20 ms
  uint32_t duty = us * 16383UL / 20000UL;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(SERVO_CANAL, duty);
#endif
}
void servoInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SERVO_PIN, 50, 14);
#else
  ledcSetup(SERVO_CANAL, 50, 14); ledcAttachPin(SERVO_PIN, SERVO_CANAL);
#endif
  servoEcrire(SERVO_FACE);
}
void faireNon() {
  if (millis() - dernierNon < 2500) return;            // pas plus d'un "non" toutes les 2,5 s
  dernierNon = millis(); nonEtape = 0; nonT = millis();
}
// appelée en boucle : geste "non", balayage pendant que le robot avance, sinon regard devant
void gererServo() {
  uint32_t now = millis(), dt = now - servoT; servoT = now;
  if (nonEtape >= 0) {
    servoAngle = servoFace + NON[nonEtape]; servoEcrire((int)servoAngle);
    if (now - nonT >= 200) { nonT = now; if (++nonEtape >= 5) nonEtape = -1; }
    return;
  }
  if (enMouvement && cmdEnCours == 'z') {               // balayage de l'avant -90° à l'avant +90° (dans la limite 0 à 180°)
    float lo = max(0, servoFace - 90), hi = min(180, servoFace + 90);
    servoAngle += servoSens * 180.0f * dt / BALAYAGE_MS;
    if (servoAngle >= hi) { servoAngle = hi; servoSens = -1; }
    if (servoAngle <= lo) { servoAngle = lo; servoSens = 1; }
  } else servoAngle = servoFace;
  servoEcrire((int)servoAngle);
}

int mesurerCm() {
  digitalWrite(US_TRIG, LOW); delayMicroseconds(2);
  digitalWrite(US_TRIG, HIGH); delayMicroseconds(10); digitalWrite(US_TRIG, LOW);
  unsigned long us = pulseIn(US_ECHO, HIGH, 6000UL);   // 6 ms d'attente max, soit environ 1 m
  return us ? (int)(us / 58) : -1;
}
void direObstacle(int cm) {
  if (millis() - dernierMessage < 1000) return;         // un message par seconde au plus
  dernierMessage = millis();
  Serial.print("Obstacle a "); Serial.print(cm); Serial.println(" cm : arret");
}
bool bloque() { return obstacle || obstacleLidar; }
int distanceBloque() { return obstacleLidar ? lidarAvantCm : distanceCm; }

void etatLidar() {
  if (tourNum) { Serial.print("Lidar OK, "); Serial.print(tourNum); Serial.print(" tours recus, "); Serial.print(tourN); Serial.println(" points dans le dernier"); }
  else Serial.println("Lidar : aucun tour recu. Verifier que le lidar tourne, son fil TX sur la broche 33, la batterie.");
}

void aide() {
  Serial.println("READY ROBOT");
  Serial.println("z avance | s recule | q gauche | d droite | a tourne gauche | e tourne droite | espace stop | +/- vitesse | S scan | t test roues | k/m servo -10/+10 | h aide");
  Serial.print("Wi-Fi "); Serial.print(WIFI_NOM); Serial.print(" -> http://"); Serial.println(WiFi.softAPIP());
  etatLidar();
  Serial.print("Ultrasons : "); if (distanceCm > 0) { Serial.print(distanceCm); Serial.println(" cm"); } else Serial.println("rien a moins de 1 m");
  Serial.print("Lidar, place libre devant : "); Serial.print(lidarAvantCm); Serial.println(" cm (depuis le centre du lidar)");
}

void arreter(const char* raison) {
  if (enMouvement) { dureeDernier = millis() - debutMouvement; derniereCmd = cmdEnCours; derniereRaison = raison; }
  roues(0, 0, 0, 0);
  enMouvement = false; cmdEnCours = 0;
}
void stopRobot() { arreter("stop"); }

// Mesure toutes les 50 ms. Le capteur peut regarder de côté (balayage) : on ne garde que les mesures
// prises à moins de 60° de l'avant, et l'objet compte seulement s'il est dans le couloir du robot
// (moins de 25 cm devant, moins de 15 cm sur le côté). Si le robot avance vers un obstacle, on l'arrête.
void surveillerObstacle() {
  if ((int32_t)(millis() - prochaineMesure) < 0) return;
  prochaineMesure = millis() + 50;
  distanceCm = mesurerCm();
  float phi = (servoAngle - servoFace) * DEG_TO_RAD;
  if (fabsf(phi) > 60 * DEG_TO_RAD) return;            // capteur tourné sur le côté : mesure ignorée
  bool proche = distanceCm > 0 && distanceCm * cosf(phi) < OBSTACLE_CM && fabsf(distanceCm * sinf(phi)) < DEMI_LARGEUR_CM;
  procheCompte = proche ? min(procheCompte + 1, 3) : 0;
  obstacle = procheCompte >= 2;
  if (obstacle && enMouvement && cmdEnCours == 'z') { arreter("obstacle"); direObstacle(distanceCm); faireNon(); }
}

bool bouger(char c, uint16_t duree) {
  if (c == 'z' && bloque()) { arreter("obstacle"); direObstacle(distanceBloque()); faireNon(); return false; }   // obstacle devant : on n'avance pas
  if (c == 's' && obstacleArriere) { arreter("obstacle"); return false; }                                      // obstacle derrière : on ne recule pas
  if (enMouvement && c == cmdEnCours) {             // même commande renvoyée (touche gardée appuyée) : on prolonge, sans refaire la rampe
    finMouvement = millis() + duree;
    return true;
  }
  debutMouvement = millis();
  switch (c) {
    //                      AVG ARG AVD ARD      (roues mecanum)
    case 'z': roues( 1,  1,  1,  1); break;   // avance
    case 's': roues(-1, -1, -1, -1); break;   // recule
    case 'q': roues( 1, -1, -1,  1); break;   // glisse à gauche (testé sur le robot : l'inverse de la librairie du kit)
    case 'd': roues(-1,  1,  1, -1); break;   // glisse à droite
    case 'a': roues(-1, -1,  1,  1); break;   // tourne à gauche
    case 'e': roues( 1,  1, -1, -1); break;   // tourne à droite
    default: return false;
  }
  enMouvement = true; cmdEnCours = c;
  finMouvement = millis() + duree;
  Serial.print("> "); Serial.println(c);
  return true;
}

// Test : chaque roue tourne seule 1 s en marche avant. Si ce n'est pas la bonne roue
// ou si elle tourne à l'envers, corriger le tableau ROUE.
void testRoues() {
  stopRobot();
  for (int r = 0; r < 4; r++) {
    Serial.print("Test roue "); Serial.print(NOM_ROUE[r]); Serial.print(" en marche avant (broche ");
    Serial.print(ROUE[r][0]); Serial.println(")");
    debutMouvement = millis() - RAMPE_MS;           // pleine vitesse directement
    sens[r] = 1; appliquerMoteurs(); delay(1000); sens[r] = 0; appliquerMoteurs(); delay(700);
  }
  Serial.println("Fin du test");
}

void verifierArret() {
  if (enMouvement && (int32_t)(millis() - finMouvement) >= 0) arreter("fin");
}

// lit le lidar ; à chaque tour complet on le copie (renvoie true)
bool lireLidar() {
  if (!lidar.readScan()) return false;
  uint16_t n = lidar.getNbPointsInScan();
  if (n > LD06_MAX_PTS_SCAN) n = LD06_MAX_PTS_SCAN;
  for (uint16_t i = 0; i < n; i++) {
    const auto* pt = lidar.getPoints(i);
    tourAngle[i] = (uint16_t)(pt->angle * 100.0f + 0.5f);
    tourDist[i]  = pt->distance;
    tourInt[i]   = pt->intensity;
  }
  tourN = n; tourNum++;
  // l'avant vu par le lidar : points dans le couloir du robot (largeur du robot + 2 cm de chaque côté)
  float avant = 9.99f; int proches = 0, derriere = 0;
  for (uint16_t i = 0; i < n; i++) {
    float r = tourDist[i] / 1000.0f; if (r < CORPS_M || tourInt[i] < 10) continue;
    float a = (tourAngle[i] / 100.0f - LIDAR_AVANT_DEG) * DEG_TO_RAD, x = r * cosf(a), y = r * sinf(a);
    if (fabsf(y) >= DEMI_LARGEUR_CM / 100.0f + 0.02f) continue;
    if (x > CORPS_M) { if (x < avant) avant = x; if (x < STOP_LIDAR_M) proches++; }
    if (x < -CORPS_M && x > -STOP_LIDAR_M) derriere++;
  }
  lidarAvantCm = (int)(avant * 100); obstacleLidar = proches >= 2; obstacleArriere = derriere >= 2;
  if (obstacleLidar && enMouvement && cmdEnCours == 'z') { arreter("obstacle"); direObstacle(lidarAvantCm); faireNon(); }
  if (obstacleArriere && enMouvement && cmdEnCours == 's') { arreter("obstacle"); Serial.println("Obstacle derriere : arret"); }
  return true;
}

void envoyerScanCable() {
  Serial.print("SCAN "); Serial.println(tourN);
  char line[24];
  for (uint16_t i = 0; i < tourN; i++) {
    snprintf(line, sizeof(line), "%u,%u,%u\n", tourAngle[i], tourDist[i], tourInt[i]);
    Serial.print(line);
  }
  Serial.println("END");
}

// ---------------------------------------------------------------- Wi-Fi
void entetes() { server.sendHeader("Access-Control-Allow-Origin", "*"); server.sendHeader("Cache-Control", "no-store"); }

void pageScan() {
  // on attend un tour neuf (0,4 s max) pour ne pas renvoyer deux fois le même
  uint32_t t0 = millis();
  while (tourNum == dernierEnvoye && millis() - t0 < 400) { lireLidar(); verifierArret(); delay(1); }
  entetes();
  if (tourN == 0) { server.send(503, "text/plain", "pas encore de tour complet"); return; }
  dernierEnvoye = tourNum;
  uint32_t t = millis(); uint16_t n = tourN;
  memcpy(paquet, &t, 4); memcpy(paquet + 4, &tourNum, 2); memcpy(paquet + 6, &n, 2);
  uint8_t* p = paquet + 8;
  for (uint16_t i = 0; i < n; i++) {
    memcpy(p, &tourAngle[i], 2); memcpy(p + 2, &tourDist[i], 2); p[4] = tourInt[i]; p += 5;
  }
  size_t taille = 8 + 5 * (size_t)n;
  server.setContentLength(taille);
  server.send(200, "application/octet-stream", "");
  server.sendContent((const char*)paquet, taille);
}

void pageMouvement(char c) {
  uint16_t duree = MOVE_MS;
  if (server.hasArg("time")) duree = constrain(server.arg("time").toInt(), 0, 2000);
  entetes();
  if (c == 'z' && bloque()) { arreter("obstacle"); faireNon(); server.send(200, "text/plain", String("OBSTACLE ") + distanceBloque()); return; }   // LidarScanner l'affiche et s'arrête
  if (c == 's' && obstacleArriere) { arreter("obstacle"); server.send(200, "text/plain", "OBSTACLE derriere"); return; }
  if (duree > 0) bouger(c, duree);
  server.send(200, "text/plain", "OK");
}

// État du robot, en JSON : {"mouv":1,"cmd":"z","duree":850,"raison":"fin","us":45,"lidar":120,"tours":1234}
//   mouv   1 si le robot bouge
//   duree  ms depuis le début du mouvement en cours, ou durée réelle du dernier mouvement
//   raison fin (durée écoulée), obstacle, ou stop
void pageEtat() {
  char b[200];
  uint32_t d = enMouvement ? millis() - debutMouvement : dureeDernier;
  char c = enMouvement ? cmdEnCours : derniereCmd;
  snprintf(b, sizeof(b), "{\"mouv\":%d,\"cmd\":\"%c\",\"duree\":%lu,\"raison\":\"%s\",\"us\":%d,\"lidar\":%d,\"tours\":%u}",
           enMouvement ? 1 : 0, c ? c : '-', (unsigned long)d, enMouvement ? "" : derniereRaison, distanceCm, lidarAvantCm, tourNum);
  entetes(); server.send(200, "application/json", b);
}

void setup() {
  // moteurs d'abord : roues arrêtées dès le démarrage
  for (int r = 0; r < 4; r++) { pinMode(ROUE[r][0], OUTPUT); pinMode(ROUE[r][1], OUTPUT); }
  stopRobot();
  Serial.begin(USB_BAUD);

  // Lidar. On n'appelle PAS lidar.init() : il refait Serial2.begin(230400) sans broches, et l'ESP32
  // prend alors les broches par défaut de Serial2 (TX = 17, parfois RX = 16), qui sont ici des moteurs.
  // On fait donc à la main ce que fait init() : Serial2 en réception seule sur la 33, et entrée PWM du lidar à l'état haut.
  Serial2.setRxBufferSize(8192);
  Serial2.begin(LIDAR_BAUD, SERIAL_8N1, RX_LIDAR, TX_LIDAR);
  Serial2.setTimeout(10);
  pinMode(LD06_PWM_PIN, OUTPUT); digitalWrite(LD06_PWM_PIN, HIGH);
  pinMode(US_TRIG, OUTPUT); digitalWrite(US_TRIG, LOW); pinMode(US_ECHO, INPUT);
  servoInit();
  for (int r = 0; r < 4; r++) for (int k = 0; k < 2; k++) pwmEcrit[r][k] = -1;   // on réécrit les moteurs après Serial2, au cas où
  stopRobot();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_NOM, WIFI_MDP);
  WiFi.setTxPower(WIFI_POWER_11dBm);   // émission un peu réduite : moins de pics de courant, assez pour une salle
  server.on("/scan",        pageScan);
  server.on("/forward",     [] { pageMouvement('z'); });
  server.on("/backward",    [] { pageMouvement('s'); });
  server.on("/left",        [] { pageMouvement('q'); });
  server.on("/right",       [] { pageMouvement('d'); });
  server.on("/rotateleft",  [] { pageMouvement('a'); });
  server.on("/rotateright", [] { pageMouvement('e'); });
  server.on("/stop",        [] { stopRobot(); entetes(); server.send(200, "text/plain", "OK"); });
  server.on("/etat",        pageEtat);
  server.onNotFound([] { entetes(); server.send(404, "text/plain", "inconnu"); });
  server.begin();

  delay(200);
  if (esp_reset_reason() == ESP_RST_BROWNOUT) Serial.println("ATTENTION : la carte vient de redemarrer a cause d'une chute de tension (batterie faible ?)");
  aide();
}

void loop() {
  // 1) commandes par le câble
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'S') scanDemande = true;
    else if (c == ' ' || c == 'x') { stopRobot(); Serial.println("> stop"); }
    else if (c == '+') { vitesse = min(255, vitesse + 20); Serial.print("> vitesse "); Serial.println(vitesse); }
    else if (c == '-') { vitesse = max(40, vitesse - 20);  Serial.print("> vitesse "); Serial.println(vitesse); }
    else if (c == 'h' || c == 'P') aide();
    else if (c == 't') testRoues();
    else if (c == 'k' || c == 'm') {                  // réglage de l'avant du capteur
      servoFace = constrain(servoFace + (c == 'm' ? 10 : -10), 0, 180);
      Serial.print("Servo a "); Serial.print(servoFace); Serial.println(" deg. Quand le capteur regarde droit devant, note cette valeur (SERVO_FACE).");
    }
    else bouger(c, MOVE_MS);                          // z s q d a e (le reste est ignoré, comme les retours à la ligne)
  }

  // 2) commandes par le Wi-Fi
  server.handleClient();

  // 3) obstacle devant, rampe de démarrage et arrêt automatique à la fin du pas
  gererServo();
  surveillerObstacle();
  if (enMouvement) appliquerMoteurs();
  verifierArret();

  // état du lidar 3 s après le démarrage (moniteur série)
  static bool etatDit = false;
  if (!etatDit && millis() > 3000) { etatDit = true; etatLidar(); }

  // 4) lidar : à chaque tour complet, on l'envoie par le câble si le PC l'a demandé
  if (lireLidar() && scanDemande) {
    scanDemande = false;
    envoyerScanCable();
  }
}
