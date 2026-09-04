# Architecture logicielle — Robot Delta

**Version :** 0.1 — **validée**, mise à jour le 2026-09-04
**Statut :** les 11 questions de [07](07-questions-ouvertes.md) sont **toutes tranchées** (dernière : Q2, accélération articulaire, 2026-08-10). **Les étapes 1 à 5 du [plan de migration](08-plan-de-migration.md) sont implémentées**, et **l'étape 7 (robot réel) l'est depuis le 2026-09-03** — `delta/config/`, `delta/kinematics/`, `delta/dynamics/`, `delta/motion/`, `delta/robot/`, `delta/server/` et `viewer/` : **263 tests**, tâches 1.7, 1.8, 8.1, 8.2, 8.3, **8.4** et **14.6** closes, CLI complète (`check`, `torque`, `plan`, `sim`, `home`, `jog`, `run`).

**Ce qui restait suspendu ne l'est plus qu'à moitié.** L'étape 7 (robot réel) attendait le firmware 3 axes : il existe depuis le 2026-09-03 (`Firmware/segment_3axes` 0.7), la trajectoire de référence tourne sur la machine assemblée (8.4) et se lance depuis le viewer (14.6). Reste suspendue l'étape 6 (CAO dans le viewer) : la machine est pourtant construite, mais aucun modèle n'a été **exporté** en GLTF depuis Onshape (tâche 4.7). Faisable à tout moment et indépendant de tout : le placement des points **à la souris**, moitié de l'étape 6 (tâche 14.4).

**Le point dur du streaming est levé (2026-08-09) :** l'occupation minimale du buffer mesurée sur ce PC est de **94 %** en usage normal (`tools/bench_stream.py`), et `transport.py` a été validé contre du matériel réel — 100 000 octets à 23 271 o/s, zéro erreur. Détail dans [06](06-limites-materielles.md#-réserve-du-buffer--160-ms-face-à-windows--mesuré).

**Géométrie figée (2026-08-10, Q8) :** L1 = **120 mm**, L2 = **300 mm**, espace de travail r 120 / Z −315→−250, **charge utile 50 g**. Ces valeurs ne sont pas choisies : elles sont **déduites du couple moteur mesuré au banc** (0,0326 N·m utilisable), conformément à la méthode actée en Q8. Les moteurs, de récupération, sont conservés par choix. Détail dans [07](07-questions-ouvertes.md#-q8--quand-les-paramètres-géométriques-seront-ils-figés-) et la note [3.10](../notes/3.10-couple-utilisable-banc-charge.md).

**Le facteur à ne jamais oublier : `couple utilisable / couple de maintien = 0,35`.** Mesuré au banc. Un pas-à-pas ne rend en mouvement qu'un tiers de son couple catalogue ; l'ignorer a fait croire pendant une demi-journée qu'une géométrie sans aucune charge utile possible était tenable.

**Cadence (2026-08-10) :** le pick-and-place de référence tient en **1,019 s**, bridé à 97 % par le plafond de confort `cartesian_speed_max` et non par les moteurs. **Confirmé, plus provisoire** : Q2 tranchée à **9 000 °/s²** mesurés au banc, et le planificateur n'en consomme que **17 %** (1 543 °/s²) — la marge qui semblait avoir fondu avec L1 = 120 (77 % d'une valeur d'attente non mesurée) était en fait confortable.

Ce dossier décrit l'organisation du code qui permettra de :

1. **Paramétrer** le robot (dimensions, axes, vitesses, accélérations) dans un seul endroit ;
2. **Simuler** : poser des points de passage, prévisualiser la trajectoire *avec les vraies vitesses*, afficher un modèle 3D esthétique (GLTF / STEP converti) ;
3. **Piloter** le robot réel en envoyant les commandes issues de cette même simulation.

---

## Comment lire ce dossier

| Fichier | Contenu | À lire si… |
|---|---|---|
| **README.md** (ici) | Vue d'ensemble, principes, schéma général | toujours, en premier |
| [01-arborescence.md](01-arborescence.md) | L'arborescence de fichiers, et le rôle de chacun | tu veux voir concrètement à quoi ressemble le dossier |
| [02-configuration.md](02-configuration.md) | Le fichier de paramètres du robot, champ par champ | tu veux comprendre « paramétrer le robot » |
| [03-cinematique-et-planification.md](03-cinematique-et-planification.md) | Le cœur : IK/FK, jacobien, profils de vitesse, génération de pas | tu veux comprendre le calcul |
| [04-simulation-et-viewer.md](04-simulation-et-viewer.md) | Le viewer 3D, les waypoints, l'import CAO | tu veux comprendre la partie visuelle |
| [05-communication-robot.md](05-communication-robot.md) | Le protocole série, le streaming, la machine d'état | tu veux comprendre le pilotage |
| [06-limites-materielles.md](06-limites-materielles.md) | Les chiffres durs : CPU, RAM, débit, broches | **important** — ce que le matériel actuel autorise ou interdit |
| [07-questions-ouvertes.md](07-questions-ouvertes.md) | Les questions matériel à trancher ensemble | **à remplir à deux** |
| [08-plan-de-migration.md](08-plan-de-migration.md) | Comment on passe de l'existant à cette architecture | tu veux savoir par où commencer |
| [09-tracabilite.md](09-tracabilite.md) | État des décisions + **checklist de propagation** | **à chaque fois qu'une décision est prise** |

> **Maintenance du dossier.** Ces documents partagent des chiffres : changer une valeur à un seul endroit rend le dossier incohérent. Dès qu'une question de [07](07-questions-ouvertes.md) est tranchée, [09-tracabilite.md](09-tracabilite.md) donne la liste exacte des fichiers à mettre à jour. La règle est aussi inscrite dans le `CLAUDE.md` du projet, pour qu'elle s'applique d'une session à l'autre sans avoir à y penser.

---

## L'idée directrice en une phrase

> **Tout le calcul se fait sur le PC, en Python, une seule fois. Le viewer 3D n'est qu'un écran. Le firmware n'est qu'un exécutant. La simulation et le robot consomment exactement les mêmes données.**

C'est la décision structurante. Elle a trois conséquences qui expliquent presque tout le reste :

**1. Une seule source de vérité pour la cinématique.**
La cinématique inverse existait en deux exemplaires : `simulation/delta_robot_simulation.py` et un port JavaScript dans `simulation/delta_robot_interactive.html`. Deux copies d'une même formule finissent *toujours* par diverger. **Depuis le 2026-08-09, l'autorité est `delta/kinematics/delta.py`** ; la version Python d'origine est figée dans `simulation/_archive/` et ne sert plus qu'à prouver, par un test, que le portage n'a rien changé. Le port JS reste à faire migrer (étape 5), et il n'aura le droit d'exister que comme aide visuelle, sous surveillance d'un test de parité (voir [03](03-cinematique-et-planification.md#parite-python--javascript)).

**2. « Ce que tu vois est ce que le robot fera. »**
La simulation ne rejoue pas une approximation : elle rejoue l'objet `Trajectory` — la liste horodatée de positions — qui sera littéralement convertie en pas moteur et envoyée sur le port série. Si l'animation dure 4,2 s à l'écran, le robot met 4,2 s. C'est ce qui donne un sens à « prévisualiser avec les bonnes vitesses ».

**3. Le firmware reste bête, donc débuggable.**
Il reçoit des paquets « avance de N pas sur chaque axe pendant T microsecondes », les exécute, et dit quand il a de la place pour la suite. Il ne connaît ni la géométrie du delta, ni les trigonométries, ni les waypoints. Sur un Arduino Uno à 16 MHz, c'est moins un choix esthétique qu'une nécessité (voir [06](06-limites-materielles.md)).

---

## Schéma général

```
                        configs/delta_v1.yaml
                    (dimensions, limites, transmission)
                                 │
                                 ▼
   ┌──────────────────────────────────────────────────────────┐
   │                     delta/  (Python)                     │
   │                                                          │
   │   config ──▶ kinematics ──▶ motion ──┬──▶ robot          │
   │   (charge   (IK / FK /    (chemin,   │   (protocole,     │
   │    valide,   jacobien,     profil    │    port série,    │
   │    dérive)   workspace)    V/A, pas) │    streaming)     │
   │                                      │                   │
   │                                      └──▶ server         │
   │                                          (WebSocket)     │
   └──────────────────────────────────────────┬───────────────┘
                                              │
                    ┌─────────────────────────┴──────────────┐
                    │                                        │
                    ▼                                        ▼
        ┌───────────────────────┐                 ┌────────────────────┐
        │   viewer/ (Three.js)  │                 │   Arduino Uno      │
        │   dans le navigateur  │                 │   + CNC Shield V3  │
        │                       │                 │                    │
        │  • pose les waypoints │                 │  • buffer segments │
        │  • affiche le modèle  │                 │  • Bresenham 3 axes│
        │    GLTF               │                 │  • fins de course  │
        │  • rejoue en temps    │                 │                    │
        │    réel               │                 │                    │
        └───────────────────────┘                 └────────────────────┘
             WebSocket (JSON)                        Série (binaire)
```

**Le sens de lecture des flèches compte.** Une couche ne connaît jamais celle qui est à sa droite. `kinematics` ignore qu'un port série existe. `motion` ignore qu'un navigateur existe. C'est ce qui permet de tester chaque brique seule, et de remplacer le viewer ou le firmware sans toucher au calcul.

---

## Le trajet d'un point, du clic à l'axe moteur

C'est le meilleur moyen de comprendre le découpage. Tu poses 4 points dans le viewer pour un pick-and-place :

| # | Étape | Module | Ce qui entre → ce qui sort |
|---|---|---|---|
| 1 | Tu poses/déplaces les points | `viewer/` | clics souris → 4 points (x, y, z) en mm |
| 2 | Vérif « atteignable ? » live | `viewer/` (JS) puis `kinematics` | point → vert / rouge à l'écran |
| 3 | Construction du **chemin géométrique** | `motion/path.py` | 4 points → une courbe continue, avec arrondis dans les coins |
| 4 | Calcul des **limites le long du chemin** | `motion/limits.py` + `kinematics/jacobian.py` | courbe → « ici tu ne peux pas dépasser 320 mm/s, là 90 mm/s » |
| 5 | Calcul du **profil temporel** | `motion/timing.py` | courbe + limites → « à t = 1,37 s tu es à 41 % du chemin » |
| 6 | Échantillonnage | `motion/trajectory.py` | → liste de (temps, x, y, z, θ₁, θ₂, θ₃) tous les 5 ms |
| 7a | **Affichage** | `server` → `viewer` | la même liste, rejouée à l'horloge murale |
| 7b | **Conversion en pas** | `motion/stepgen.py` | → liste de (Δpas₁, Δpas₂, Δpas₃, durée) |
| 8 | Envoi | `robot/client.py` | → trames binaires sur le port série |
| 9 | Exécution | firmware | → impulsions STEP/DIR |

Les étapes 7a et 7b partent **du même objet** (l'étape 6). C'est là que se joue la promesse « ce que tu vois est ce que le robot fait ».

L'étape 4 est la plus subtile (écrite depuis le 2026-08-09, `delta/motion/timing.py`) : sur un robot delta, une vitesse constante de l'effecteur ne correspond pas du tout à une vitesse constante des moteurs, et le rapport entre les deux change énormément selon l'endroit de l'espace de travail. C'est expliqué en détail dans [03](03-cinematique-et-planification.md).

---

## Ce qui est réutilisé de l'existant

Rien n'est jeté. Les formules validées (tâches 1.1 à 1.6) sont conservées telles quelles, seulement redécoupées :

| Existant | Devient | Change ? |
|---|---|---|
| `inverse_kinematics()`, `_local_frame()`, `_elbow_position()` | `delta/kinematics/delta.py` | formules identiques, les constantes globales `Rb/Re/L1/L2` deviennent un paramètre `RobotConfig` |
| `forward_kinematics()` (fsolve) | `delta/kinematics/delta.py` | idem + une version analytique par trilatération (plus rapide, déjà amorcée dans `delta_simulation_interactive.py`) |
| `is_reachable()` | `delta/kinematics/workspace.py` | étendu avec les marges de sécurité |
| `trajectory_circle()`, `trajectory_waypoints()` | `delta/motion/path.py` | **change** : deviennent des chemins géométriques sans notion de temps, le temps est calculé après |
| `plot_robot_pose()`, `animate_trajectory()` | `tools/plot_*.py` | conservés pour les figures de documentation, plus au cœur de l'app |
| Le port JS de l'IK dans `delta_robot_interactive.html` | `viewer/src/kinematics-preview.js` | conservé, mais **cantonné à l'affichage** + test de parité automatique |
| Le rendu 3D maison (projection manuelle en canvas 2D) | remplacé par Three.js | c'est le seul vrai abandon — voir [04](04-simulation-et-viewer.md) pour pourquoi |

---

## Ce que cette architecture ne fait pas

Pour être clair sur les limites :

- **Pas de boucle fermée.** Conforme à la décision 2.6. La structure prévoit l'emplacement (un champ `feedback` dans le protocole), mais rien n'est asservi.
- **Pas d'évitement de collision.** Le robot ne sait pas qu'un obstacle existe. Le modèle GLTF est décoratif ; il ne sert pas au calcul.
- **Pas de temps réel côté PC.** Windows n'est pas un OS temps réel. Le PC prépare et alimente ; le timing exact est garanti par le timer matériel de l'Arduino, jamais par Python.
- **Pas de dynamique.** Le calcul est purement cinématique + limites de vitesse/accélération. Le bilan de couple (tâche 1.8) reste un calcul de dimensionnement séparé, pas une contrainte imposée au planificateur. C'est un choix assumé : imposer des limites de couple demanderait un modèle dynamique du delta, ce qui n'est pas justifié à ce stade.
- **Pas de firmware.** Périmètre PC uniquement, comme convenu. Mais le contrat que le firmware devra respecter est spécifié entièrement dans [05](05-communication-robot.md) — et, depuis le 2026-08-09, **exécutable** : `delta/robot/fake.py` le tient, et les tests qui l'éprouvent devront passer contre le vrai firmware le jour où il existera.

---

## État des décisions (au 2026-08-10)

Les onze questions de [07](07-questions-ouvertes.md) ont été traitées. **Les onze sont tranchées** — état détaillé et checklist de propagation dans [09-tracabilite.md](09-tracabilite.md).

**Les trois points durs de [06](06-limites-materielles.md) ont trouvé leur réponse :**

- 🟢 **Réserve du buffer face à Windows — mesurée le 2026-08-09.** 94 % d'occupation minimale en usage normal, 69 % avec une pause de 50 ms injectée délibérément, contre un seuil d'alerte à 50 %. Les 160 ms de réserve sont confortables sur cette machine.

- 🟢 **Broche pour la pince — résolu.** L'effecteur est un électro-aimant tout-ou-rien (Grove Electromagnet v1.1) sur D12. Aucune broche PWM n'est nécessaire, le conflit avec le Timer1 disparaît. Contrepartie assumée : les objets saisis doivent être ferromagnétiques.
- 🟠 **Arrêt d'urgence — solution actée, câblage à faire.** Champignon à accrochage coupant physiquement le 12 V, contact auxiliaire vers RST (tâche 6.3). Le dimensionnement du contact attend la mesure de courant réelle.

**Plus rien n'est ouvert.** Les trois dernières à être tombées :

**Q4 tranchée (2026-08-09) :** 250 000 baud confirmé par test d'écho sur le matériel réel — pont CH340, 100 000 octets, zéro erreur. Pas de repli à 115 200.

**Q8 tranchée (2026-08-10) :** géométrie figée à partir du couple mesuré au banc (tâche 1.8, note [3.10](../notes/3.10-couple-utilisable-banc-charge.md)) — L1 = 120 mm, L2 = 300 mm, charge utile 50 g (déduite, pas supposée). Détail dans [07](07-questions-ouvertes.md#-q8--quand-les-paramètres-géométriques-seront-ils-figés-).

**Q2 tranchée (2026-08-10) :** accélération articulaire max mesurée au banc 1 axe (balayage `B`, note [3.11](../notes/3.11-acceleration-max-sous-charge.md)) — **9 000 °/s²**, retenue sous le pire cas observé sur une dispersion de mesures (300 g/110 mm). Le planificateur n'en consomme que 17 %, la cadence de référence (1,019 s) est confirmée. Réserve : une seule charge testée, pas encore la remesure sur robot monté (tâche 9.x). Détail dans [07](07-questions-ouvertes.md#-q2--quelle-accélération-articulaire-maximale-).

Le chemin critique de [08](08-plan-de-migration.md) — étapes 1 à 5, config → cinématique → planification → protocole → viewer — ne demandait ni matériel, ni CAO, ni firmware, et clôt plusieurs tâches du suivi de projet.

**Ce que le viewer a appris, le 2026-08-12 :** relever `cartesian_speed_max` de 500 à 800 mm/s ne fait gagner que **4 %** de temps de cycle (1,019 s → 0,979 s). Le plafond cartésien bride bien 97 % du trajet, mais dès qu'on le relâche, la courbure des coins et les moteurs reprennent la main. Le levier par simple réglage existe ; il est **beaucoup plus petit** qu'on ne le lisait jusqu'ici.

Deux questions ont par ailleurs fait apparaître du travail qui n'était pas au programme : un **test de charge pignon/courroie** pour valider le couple transmissible (noté en Q2), et une **mesure du courant total des trois moteurs** — l'écart entre l'estimation initiale (4-6 A) et la mesure au banc (~0,2-0,3 A sur un moteur) doit être levé avant de dimensionner quoi que ce soit, d'autant que l'alimentation disponible plafonne à 5 A (noté en Q6).
