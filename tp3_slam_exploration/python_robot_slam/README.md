# Robot autonome : localisation + cartographie (SLAM) de la salle de classe

## Contenu
- `robot_slam.py` : le programme (un seul fichier, commenté).
- `salle_scans.txt` : votre salle reconstruite à partir des scans 03 à 09 (sert aux essais sans robot).
- `requirements.txt` : numpy, scipy, matplotlib.
- `../slam_robot.html` : la même démarche avec interface dans le navigateur.

## Lancer
    pip install -r requirements.txt
    python robot_slam.py --sim                        # essai sans robot, dans la salle de vos scans
    python robot_slam.py --robot http://192.168.4.1   # vrai robot (connecté à son Wi-Fi)

Arrêt d'urgence : espace dans la fenêtre, ou Ctrl+C (envoie /stop). Résultats dans `sortie_slam/` :
`carte_vectorielle.txt` (x1,y1,x2,y2 en m, importable dans RobotControl, touche V), `.json`, `grille.csv`,
`trajectoire.csv`, `carte.png`.

## Premier essai avec le vrai robot
1. Poser le robot au sol, dégager la zone, garder la main sur STOP.
2. Si le robot part dans le mauvais sens ou si la carte est en miroir : `--flip` (angles du LiDAR inversés) ; le sens des commandes avant/côté est corrigé automatiquement après les premiers pas.
3. Les premiers mouvements sont courts (400 ms) : le temps de mesurer les vraies vitesses.
4. `--start X Y TH_DEG` fixe la pose de départ dans le repère de votre carte (par ex. la pose du scan 03).

## Réglages utiles
`--step` (pas max, m) · `--radius` et `--margin` (sécurité) · `--settle` (attente après mouvement, s) · `--q-thr` (qualité minimale du recalage) · `--max-range` · `--no-slam` (odométrie seule, pour comparer) · `--raw` (carte vectorielle sans rectification).
