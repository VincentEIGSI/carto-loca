# Robotique mobile – cartographie, localisation, SLAM (LiDAR LD06 + robot mecanum ESP32)

Dépôt du module (3 TP). Tous les outils web sont des **pages HTML autonomes** : il suffit de les ouvrir
dans un navigateur (double-clic), aucun serveur ni installation. Le compte rendu est dans
[`compte_rendu.html`](compte_rendu.html) (à ouvrir dans un navigateur).

Dépôt : https://github.com/VincentEIGSI/carto-loca

> Historique : les commits sont regroupés par TP et ont été créés à la fin du module à partir des outils développés (ils ne reflètent pas le déroulé jour par jour).

## Organisation
| Dossier | Contenu |
|---|---|
| `data/` | 7 scans réels `scan_03.csv … scan_09.csv` (salle de classe) avec la pose mesurée à la main dans l'en-tête |
| `tp1_cartographie/` | `gridmap`, `occupancy_update`, `segments`, `vectormap` |
| `tp2_localisation/` | `localisation` (carte grille), `locvect` (carte vectorielle), `locscan` (scan-à-scan), `localisation_robot` |
| `tp3_slam_exploration/` | `slam.html`, `slam_robot.html` (simulation + robot réel), `visualisation_robot.html` (temps réel), `python_robot_slam/`, `arduino_RobotSLAM/` |
| `firmware/` | firmware du professeur (`ESP32_Robot_USB`) et `ESP32RobotControl` corrigé |
| `docs/img/` | captures utilisées dans le compte rendu |
| `PROBLEMES.md` | problèmes rencontrés, solutions, ce qu'on en retient (en langage simple) |

## Tester chaque outil
Format des scans : `# Robot position: x=…m, y=…m, theta=…deg` puis `angle_deg,distance_m,intensity`.

1. **TP1 – `tp1_cartographie/gridmap.html`** : importer un ou plusieurs `data/scan_*.csv` ; saisir la pose du robot (en-tête du fichier) ; choisir la résolution et le marquage.
2. **`occupancy_update.html`** : importer les scans dans l'ordre ; la carte en log-odds se met à jour scan après scan (libre / occupé / inconnu).
3. **`segments.html`** : importer un scan, extraire les segments, afficher le contour fermé de la salle.
4. **`vectormap.html`** : importer les 7 scans ; la carte vectorielle (fusion, durée de vie) se construit scan par scan.
5. **TP2 – `localisation.html`** : importer les scans, choisir celui à localiser (il est retiré de la carte), décaler la pose initiale, lancer les 4 méthodes (exhaustive, gradient, multi-résolution, probabiliste/MCL) et comparer le tableau.
6. **`locvect.html`** : idem sur carte vectorielle, 5 méthodes dont ICP, + onglet d'évaluation statistique (essais aléatoires).
7. **`locscan.html`** : localisation d'un scan par rapport à un autre (scan-à-scan).
8. **TP3 – `slam.html`** : SLAM hors-ligne sur les scans (odométrie + recalage + cartographie).
9. **`slam_robot.html`** : exploration autonome. Par défaut mode **simulation** (bouton Démarrer). Mode robot réel : se connecter au WiFi `RobotESP32` (mot de passe `12345678`), adresse `192.168.4.1`, avec le firmware `firmware/ESP32_Robot_USB`.
10. **`visualisation_robot.html`** : même page, vue temps réel de la salle reconstruite pendant les déplacements.
11. **Python** : `cd tp3_slam_exploration/python_robot_slam && pip install -r requirements.txt && python robot_slam.py --sim` (voir son README).
12. **Arduino/C++** : `tp3_slam_exploration/arduino_RobotSLAM/` (sketch ESP32 autonome ; `test_pc/` = test sur PC : `g++ -O2 -std=c++11 test_hote.cpp -o test_hote && ./test_hote salle_scans.txt 0.10 1`). Voir son README.

## Historique Git
Les commits suivent l'ordre du module (TP1 → TP2 → TP3 → compte rendu).
