# RobotSLAM — exploration autonome avec localisation et cartographie simultanées (Arduino IDE)

Le robot explore la salle tout seul : il scanne avec le LD06, **se localise en comparant le scan à la carte qu'il construit**, met la carte à jour, choisit la zone inconnue la plus proche, s'y rend, et recommence jusqu'à ce que plus rien d'inconnu ne soit accessible. À la fin il fournit la **carte vectorielle** (`x1,y1,x2,y2` en mètres, comme vos relevés). Tout tourne sur l'ESP32, sans ordinateur.

## Contenu
- `visualisation.html` : **interface en direct** — la salle se reconstruit à l'écran pendant que le robot bouge (carte, trajectoire, position, qualité du recalage, murs extraits en jaune, export PNG). Mode d'emploi : connecter l'ordinateur au Wi-Fi `RobotSLAM`, ouvrir ce fichier (double-clic, depuis le disque), laisser `http://192.168.4.1`, cliquer *Connecter*, puis *Démarrer*. La page `http://192.168.4.1` du robot propose une version plus simple.
- `simulation_pc.html` : la même exploration dans un robot simulé, sans matériel (choisir « Votre salle, reconstruite à partir des scans »).
- `RobotSLAM/RobotSLAM.ino` : le programme (LD06, moteurs, bouton, Wi-Fi, mémorisation de la calibration).
- `RobotSLAM/slam_core.h` : le cœur SLAM + exploration (C++ pur, identique à celui testé sur PC).
- `test_pc/` : simulateur PC dans la salle reconstruite à partir de vos scans 03 à 09 (`g++ -O2 -std=c++11 test_hote.cpp -o test_hote && ./test_hote salle_scans.txt 0.10 1`).

## Installation
1. Ouvrir `RobotSLAM/RobotSLAM.ino` dans l'Arduino IDE (le dossier doit s'appeler `RobotSLAM`, avec `slam_core.h` à côté du `.ino`).
2. Mettre `ld06.h`, `ld06.cpp`, `ld06crc.h` (bibliothèque Robot-Maker) **à côté du `.ino`**. La bibliothèque MecanumCar_v2 n'est **pas** nécessaire : les moteurs sont en PWM direct.
3. Carte : *ESP32 Dev Module*. Si le menu *Tools* propose PSRAM, ne rien changer sans PSRAM. Téléverser.
4. Moniteur série à 115200 bauds.

Câblage (relevé dans le code de l'enseignant) : LD06 TX → GPIO33, PWM → GPIO32 ; moteurs en PWM direct, `{avancer, reculer}` par roue : avant gauche {19, 21}, arrière gauche {2, 4}, avant droite {18, 5}, arrière droite {17, 16}. Modifiable en tête du `.ino` (tableau `ROUE`).

## Premier essai (important)
1. Robot **sur le sol**, zone dégagée (pas de marches, pas de câbles), vous restez à côté avec la main sur le bouton.
2. Poser le robot à la position de départ souhaitée (par défaut c'est l'origine `0, 0, 0°` ; pour retrouver le repère de vos relevés, c'est la pose du scan 03).
3. Cliquer sur **Démarrer** dans `visualisation.html` (ou taper `g` au moniteur série) : compte à rebours de 5 s, puis le robot bouge. Le robot ne démarre jamais seul à la mise sous tension. **STOP dans la page, bouton BOOT ou `s`/espace = arrêt immédiat.**
4. Les premiers pas sont courts (400 ms max) : le robot mesure sa vitesse réelle avec le LiDAR et corrige ses valeurs. Le **sens des commandes** (avant/arrière, gauche/droite, rotation) est détecté automatiquement. Vitesses et sens sont mémorisés (mémoire flash) pour les essais suivants (`c` = les effacer).
5. Un arrêt d'urgence coupe les moteurs si le LiDAR voit un obstacle à moins de 10 cm pendant une translation.

Si la carte apparaît en miroir ou tournée : régler `LIDAR_FLIP` et `LIDAR_ANGLE_DEG` (0° du LiDAR = avant du robot ?). Si le LiDAR ne donne rien : « Pas de scan LiDAR » s'affiche, vérifier alimentation et broche RX.

## Pilotage et sorties
| Où | Action |
|---|---|
| Page Wi-Fi / `visualisation.html` | **Démarrer** (compte à rebours 5 s) et **STOP** : c'est le mode normal |
| Bouton BOOT | arrêt d'urgence uniquement (ne démarre jamais) |
| Série | `g` démarrer, `s` ou espace arrêt, `v` carte vectorielle, `m` carte en texte, `i k j l u o` déplacement manuel (avant, arrière, gauche, droite, rotation G/D, qui met aussi la carte à jour), `c` effacer la calibration, `x` redémarrer |
| Wi-Fi `RobotSLAM` / mot de passe `robotslam` | page `http://192.168.4.1` : Démarrer, STOP, position et carte en direct ; `/vector.txt` (carte vectorielle, importable dans RobotControl touche V et dans l'outil de carte), `/map.txt`, `/status` |

À la fin de l'exploration, la carte vectorielle et la carte en texte sont aussi écrites dans le moniteur série.

## Réglages utiles (en tête du `.ino`)
`START_X/Y/TH_DEG`, `ROBOT_RADIUS_M`, `SAFETY_MARGIN_M`, `STEP_MAX_M`, `SPEED_*`, `SETTLE_MS`, `EMERGENCY_M`, `MAX_STEPS`.
Taille de la carte : `slam_core.h` (`MAP_W`, `MAP_H`, `SLAM_RES`, `MAP_X0`, `MAP_Y0`). Par défaut 230 × 180 cases de 6 cm, soit 13,8 × 10,8 m avec l'origine en (−3,5 ; −5,0) : cela couvre toute votre salle (x de −2,9 à 10,1 m, y de −4,4 à 5,5 m) si le robot démarre en (0, 0).

## Mémoire
Carte ≈ 83 Ko + planification ≈ 60 Ko + LD06 ≈ 29 Ko + Wi-Fi ≈ 50 Ko. Si l'ESP32 répond « Mémoire insuffisante » : mettre `USE_WIFI 0` (serie + bouton seulement), ou réduire la carte (par exemple `SLAM_RES 0.08f`, `MAP_W 173`, `MAP_H 135`), ou réduire `LD06_MAX_PTS_SCAN` dans `ld06.h` (480 suffit à 10 Hz). Une carte PSRAM est utilisée en dernier recours si la carte est compilée avec PSRAM.

## Limites connues
- **Pas encore essayé sur le vrai robot** : le programme a été validé sur PC (simulation dans votre salle : ≈ 1 cm d'erreur de position moyenne, avec 10 % de glissement des roues, contre ≈ 20 cm à l'estime seule) et la logique du `.ino` a été exécutée avec un LiDAR et des moteurs simulés. Le temps de calcul par pas sur ESP32 (estimé ≈ 0,2 à 0,5 s) et la bibliothèque MecanumCar_v2 réelle n'ont pas été testés.
- Environnement supposé **fixe** (personnes qui bougent = recalages refusés, le robot continue à l'estime et s'arrête si la localisation est perdue 3 fois d'affilée).
- Pas de relocalisation globale : le robot doit connaître sa position de départ.
- L'extraction vectorielle suppose une salle à murs rectilignes ; en cas de doute, la grille (`m` / `/map.txt`) reste la référence.
- Résolution 6 cm : les murs fins ou très courts peuvent être absents de la carte vectorielle (environ 80 % des murs réels retrouvés en simulation, 100 % des cases occupées correctes).

## Moteurs
PWM direct, 150/255 avec démarrage progressif de 120 à 150 en 0,3 s (en dessous de 120 les moteurs bipent sans tourner), comme dans le code de l'enseignant. Glissement latéral et rotations : mêmes combinaisons de roues que son code (testées sur le robot). Une roue qui tourne à l'envers : inverser ses deux broches dans `ROUE`.

Le sketch n'utilise ni le capteur à ultrasons (broches 22/23) ni le servomoteur (26) : l'arrêt d'urgence repose sur le LiDAR seul, donc il ne voit pas les obstacles plus bas ou plus hauts que son plan de scan.

## Pièges déjà rencontrés (corrigés dans ce sketch)
- `ld06.init()` n'est **pas** appelé : il relance `Serial2` sans broches, et l'ESP32 prend alors TX = 17 et RX = 16, qui sont des moteurs (roue arrière droite qui tourne en continu). On fait à la main ce qu'il faisait.
- Pas de clignotement de `LED_BUILTIN` : c'est la broche 2, un moteur.
- Les points du LiDAR à moins de 12 cm sont le robot lui-même : ignorés.
- Émission Wi-Fi réduite (11 dBm) pour éviter les chutes de tension ; un message avertit si la carte a redémarré à cause de la batterie.
