# Problèmes rencontrés, solutions et ce qu'on en retient

Résumé en langage simple (la version illustrée est dans `compte_rendu.html`).

## 1. Les murs apparaissent en double
- **Ce qu'on a vu** : Quand on met tous les scans sur la même carte, chaque mur est dessiné deux fois, un peu décalé.
- **Pourquoi** : Les positions du robot ont été mesurées à la main, donc elles sont fausses de quelques centimètres et de quelques degrés. Chaque scan est donc légèrement mal placé.
- **Ce qu'on a fait** : On n'a pas « corrigé » la carte : on a utilisé ce défaut comme test. Le jour 2 recale chaque scan sur la carte. On a aussi appris à ne pas croire aveuglément la « vérité terrain » : nos méthodes trouvent souvent un meilleur score qu'elle.
- **Ce qu'on retient** : La précision des mesures de départ limite tout le reste.

## 2. La carte est en miroir
- **Ce qu'on a vu** : La salle apparaissait retournée.
- **Pourquoi** : Le LD06 compte ses angles dans le sens des aiguilles d'une montre, alors que les maths (et notre code) comptent dans l'autre sens.
- **Ce qu'on a fait** : On a ajouté un réglage « sens des angles » dans les outils et on a vérifié avec une salle dont on connaît la forme.
- **Ce qu'on retient** : Toujours vérifier la convention d'un capteur avant de coder.

## 3. Le scan à localiser se retrouve tout seul
- **Ce qu'on a vu** : Au début, la localisation était « trop belle » : l'erreur était presque nulle.
- **Pourquoi** : Le scan testé faisait partie de la carte : il se retrouvait donc sur ses propres points, c'est de la triche.
- **Ce qu'on a fait** : On retire le scan testé de la carte avant de le localiser (« leave-one-out »), et on affiche la part de ses points couverte par les autres scans.
- **Ce qu'on retient** : Un test doit se faire sur des données que l'algorithme n'a pas vues.

## 4. Les méthodes se perdent quand le départ est trop faux
- **Ce qu'on a vu** : Gradient et ICP donnent de mauvais résultats si on part à plus de 60 cm de la bonne pose.
- **Pourquoi** : Ces méthodes ne regardent que « autour d'elles » : elles montent vers le meilleur score le plus proche, qui n'est pas toujours le bon.
- **Ce qu'on a fait** : On les a comparées sur le même départ et on a mesuré le taux de réussite par tranche d'erreur. Le probabiliste (particules) reste à 100 % jusqu'à 1 m, la multi-résolution est un bon compromis en temps.
- **Ce qu'on retient** : Aucune méthode n'est la meilleure partout : rapide mais fragile, ou lente mais solide.

## 5. Les particules « s'effondrent »
- **Ce qu'on a vu** : Dans la méthode probabiliste, une seule particule gardait presque tout le poids.
- **Pourquoi** : Avec des centaines de points par scan, les scores des particules sont très différents : l'une écrase les autres.
- **Ce qu'on a fait** : On applique la vraisemblance progressivement, par étapes, avec une zone de recherche qui diminue (8 étapes).
- **Ce qu'on retient** : Un algorithme qui marche sur le papier peut échouer à cause d'un détail numérique.

## 6. Un test « échoue » alors que la méthode a raison
- **Ce qu'on a vu** : En scan-à-scan, la paire 04→05 est notée en échec par toutes les méthodes.
- **Pourquoi** : Toutes trouvent la même pose (à 2 cm près), mais elle s'écarte de 3,3° de la pose mesurée à la main, alors que notre seuil de réussite est 3°.
- **Ce qu'on a fait** : On n'a pas changé le seuil pour arranger les chiffres : on l'a expliqué dans le compte rendu et on a mis l'incertitude de la mesure à la main (± 2,8°) dans l'outil.
- **Ce qu'on retient** : Un « échec » peut venir de la référence et pas de la méthode.

## 7. Les scans se recouvrent peu
- **Ce qu'on a vu** : Pour le scan-à-scan, nos scans sont à 3–4 m les uns des autres et ne se recouvrent qu'à 30–40 %.
- **Pourquoi** : On a pris les scans à la main, plus espacés que ce que demande l'énoncé.
- **Ce qu'on a fait** : On a utilisé les trois paires où le recouvrement est acceptable, et on a aussi testé en simulation (1 m, 95 % de recouvrement).
- **Ce qu'on retient** : Prévoir la méthode d'évaluation avant de prendre les mesures.

## 8. Les murs deviennent épais et le contour n'est pas fermé
- **Ce qu'on a vu** : Si on cherche les segments sur tous les points mélangés, les murs sont épais ; et la salle n'est pas une boucle fermée à cause des trous (meubles, zones non vues).
- **Pourquoi** : Les scans sont décalés entre eux, et un scan ne voit pas tout.
- **Ce qu'on a fait** : On extrait les segments scan par scan puis on les fusionne. Pour fermer le contour : on bouche les trous de moins de 0,75 m, on garde la plus grande forme, on simplifie, puis on cale les côtés sur deux directions perpendiculaires.
- **Ce qu'on retient** : Mieux vaut traiter chaque scan à part avant de les combiner.

## 9. Comparer deux nombres avec des flottants
- **Ce qu'on a vu** : Savoir si une intersection est exactement au bout d'un segment est piégeux.
- **Pourquoi** : Les ordinateurs arrondissent les nombres décimaux.
- **Ce qu'on a fait** : On a défini une seule tolérance (ε = 10⁻⁹ m) et testé les cas limites demandés (au bout, longueurs égales, colinéaires, segment inversé).
- **Ce qu'on retient** : Tester les cas limites évite des bugs rares et très difficiles à retrouver.

## 10. Le programme du robot ne compile pas
- **Ce qu'on a vu** : Erreur « inconsistent user-defined literal suffixes 'mouv' and 'cmd' » dans `ESP32RobotControl.ino`.
- **Pourquoi** : Des morceaux de texte entre guillemets étaient collés à un nom de variable sans espace ni `+` : le compilateur les lit comme un suffixe de texte.
- **Ce qu'on a fait** : On a corrigé ces endroits (4 corrections au total) et recompilé le fichier complet.
- **Ce qu'on retient** : Les messages d'erreur sont bizarres mais disent presque toujours la ligne exacte.

## 11. Une seule roue tourne en continu
- **Ce qu'on a vu** : Au démarrage du robot autonome, une roue tournait sans arrêt.
- **Pourquoi** : (1) La bibliothèque du lidar utilisait la broche 17 qui commande aussi un moteur ; (2) la LED (broche 2) est aussi une broche moteur ; (3) on avait supposé un contrôle des moteurs en I²C alors que le prof a confirmé que ce sont de simples signaux PWM.
- **Ce qu'on a fait** : On ne démarre plus le lidar avec `init()`, on enlève le clignotement de la LED, et on commande les moteurs en PWM comme dans le code du prof (tableau ROUE).
- **Ce qu'on retient** : Sur un ESP32, une même broche peut servir à deux choses : lire le schéma avant de brancher ou d'initialiser.

## 12. Le robot refuse de démarrer / n'avance pas
- **Ce qu'on a vu** : La page de visualisation ne lançait pas l'exploration, ou le robot ne bougeait pas.
- **Pourquoi** : Une case de sécurité bloquait le lancement. Ensuite, le robot du prof refuse d'avancer s'il y a un obstacle à moins de 25 cm (il répond « OBSTACLE »).
- **Ce qu'on a fait** : On a supprimé la case, ajouté des boutons manuels et un affichage de la commande envoyée pour voir ce qui se passe. La cause exacte sur le robot réel n'est pas confirmée (batterie, obstacle proche ?).
- **Ce qu'on retient** : Afficher ce que l'on envoie et ce que l'on reçoit aide beaucoup pour déboguer.

## 13. L'arrêt d'urgence se déclenchait tout seul
- **Ce qu'on a vu** : Le robot s'arrêtait sans obstacle.
- **Pourquoi** : Le lidar voit le robot lui-même (ses propres points à moins de 12 cm).
- **Ce qu'on a fait** : On ignore les points à moins de 12 cm et on exige au moins 2 points à moins de 20 cm pour déclencher l'arrêt.
- **Ce qu'on retient** : Les capteurs voient aussi le robot : à filtrer.

## 14. Une modification a cassé la page
- **Ce qu'on a vu** : Après un remplacement de code, la page affichait « HttpRobot is not defined ».
- **Pourquoi** : Le remplacement avait aussi effacé des classes d'un autre mode (simulation).
- **Ce qu'on a fait** : On a restauré la sauvegarde, puis refait la modification au bon endroit, et retesté la simulation et le mode robot.
- **Ce qu'on retient** : Faire une sauvegarde avant de modifier, et retester après.

## 15. Le glissement des roues fait échouer l'exploration
- **Ce qu'on a vu** : À 15 % de glissement, le robot simulé n'a pas fini en 250 pas (à 10 %, 145 pas).
- **Pourquoi** : Les roues mecanum glissent : le robot croit avoir avancé plus qu'en réalité.
- **Ce qu'on a fait** : Le recalage scan-à-carte corrige une partie de l'erreur ; au-delà, il atteint ses limites. On l'a noté honnêtement dans les limites.
- **Ce qu'on retient** : Un SLAM dépend de la qualité de l'odométrie.

