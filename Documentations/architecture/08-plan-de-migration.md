# 08 — Plan de migration

Retour au [README](README.md).

Comment passer de l'existant à l'architecture proposée, **sans jamais casser ce qui marche**.

Principe : chaque étape se termine par quelque chose qui tourne et qu'on peut vérifier. On ne réécrit jamais deux modules à la fois.

---

## Étape 0 — Avant tout : mettre le projet sous git

**Ce dossier n'est pas un dépôt git.** Ça n'a pas porté à conséquence jusqu'ici, mais on s'apprête à déplacer et réécrire du code validé (tâches 1.1 à 1.6, plusieurs semaines de mise au point). Sans historique, une erreur de manipulation pendant la migration est définitive.

```bash
git init
# .gitignore : __pycache__/, *.pyc, graphify-out/cache/, viewer/vendor/
git add -A
git commit -m "Etat avant migration architecture"
```

Trente secondes. À faire avant la première ligne déplacée.

*Ménage au passage :* le dossier `__pycache__/` à la racine contient les modules de `Simulation/` compilés — signe que les scripts ont été lancés depuis la racine plutôt que depuis leur dossier. Sans gravité, mais à ignorer dans git.

---

## Étape 1 — Le squelette et la configuration

**Objectif :** pouvoir écrire `delta check configs/delta_v1.yaml` et voir s'afficher les valeurs dérivées.

| À faire | Correspondance |
|---|---|
| `pyproject.toml`, `pip install -e .` | — |
| `delta/config/` complet (schéma, chargeur, dérivées) | [02](02-configuration.md) |
| `configs/delta_v1.yaml` avec les valeurs actuelles | tâche 2.2 (en attente) |
| `delta/cli.py` avec la seule sous-commande `check` | — |
| Tests de validation de la config | — |

**Vérification :** `delta check` affiche 46,465 pas/degré et 13 939 pas/s, et refuse une config où l'espace de travail dépasse l'atteignable.

> Commencer par la config, avant la cinématique, n'est pas un détail d'ordre. C'est ce qui empêche les constantes globales de réapparaître : quand `RobotConfig` existe déjà, on lui passe naturellement en paramètre. L'inverse — écrire la cinématique d'abord et « paramétrer plus tard » — ne se produit jamais.

---

## Étape 2 — La cinématique

**Objectif :** les formules validées, déplacées et testées, sans rien changer à leur comportement.

| À faire | Vient de |
|---|---|
| `kinematics/delta.py` : IK, FK | `Simulation/_archive/delta_robot_simulation.py` L48–L107 |
| FK analytique par trilatération | `Simulation/_archive/delta_simulation_interactive.py` L33 |
| `kinematics/workspace.py` : atteignabilité, marges, enveloppe | `is_reachable()` L109 |
| `kinematics/jacobian.py` : d'abord par différences finies | **nouveau** |
| `tests/test_kinematics.py` | le `__main__` existant, automatisé |

**La transformation à faire :** les constantes globales `Rb`, `Re`, `L1`, `L2`, `PHI`, `THETA_MIN/MAX` disparaissent au profit d'un paramètre `cfg`.

```python
# avant
def inverse_kinematics(x, y, z): ...        # lit les globales du module

# après
def inverse_kinematics(cfg: RobotConfig, p: np.ndarray) -> np.ndarray: ...
```

**Vérification qui compte :** le test IK → FK sur une grille de 1 000 points doit reboucler à moins de 10⁻⁶ mm. C'est le filet de sécurité de toute la migration — s'il passe, les formules n'ont pas été abîmées pendant le déplacement.

---

## Étape 3 — La planification *(c'est la tâche 1.7)*

**Objectif :** produire une `Trajectory` respectant les 50 RPM, et le prouver.

| À faire | Correspondance |
|---|---|
| `motion/path.py` : segments, arcs, chemin composite, arrondi des coins | reprend `trajectory_circle()` / `trajectory_waypoints()` |
| `motion/limits.py` : courbe σ_max(s) | **nouveau** — [03](03-cinematique-et-planification.md) |
| `motion/timing.py` : passe avant / passe arrière | **nouveau** |
| `motion/trajectory.py` : l'objet validé | **nouveau** |
| `delta plan` en ligne de commande | — |
| `tools/plot_timing.py` : figures matplotlib | reprend `visualize_trajectory()` |

**Vérification :** sur la trajectoire de pick-and-place déjà utilisée (`[(-60,-60,-420), (-60,-60,-480), (60,60,-480), (60,60,-420)]`), aucun échantillon ne dépasse 300 °/s, et on obtient un temps de cycle chiffré. Ce nombre est **le premier résultat vraiment nouveau** du projet côté logiciel : c'est la cadence que la machine pourra tenir.

> Rappel de [03](03-cinematique-et-planification.md) : ignorer le terme `g'(s)·σ²` dans la contrainte d'accélération pour cette première version. Le résultat est conservateur mais juste, et c'est cent lignes au lieu de plusieurs centaines avec des cas dégénérés pénibles. On raffinera si la cadence se révèle insuffisante — pas avant.

⚠️ Cette étape a besoin d'une valeur d'accélération plausible : **question Q2**. On peut avancer avec la valeur d'attente de 2 000 °/s², à condition de savoir qu'elle est provisoire.

---

## Étape 4 — Le protocole, sans matériel

**Objectif :** tout le pilotage écrit et testé, avant que le firmware 3 axes n'existe.

| À faire | Correspondance |
|---|---|
| `motion/stepgen.py` : angles → pas, sans dérive | tâche 8.2 |
| `robot/protocol.py` : trames, CRC | tâche 8.1 |
| `robot/fake.py` : robot simulé avec buffer | — |
| `robot/client.py` : machine d'état, contrôle de flux | tâche 8.3 |
| `robot/transport.py` : port série réel | — |
| `tools/bench_stream.py` | — |

**Vérification :** une trajectoire complète « exécutée » contre `fake.py`, avec injection d'erreurs de CRC, de trames perdues et d'un vidage de buffer — le client doit réagir correctement à chaque fois. Puis `bench_stream.py` sur ton PC, pour mesurer la réserve réelle du buffer (le point 🟠 de [06](06-limites-materielles.md)).

> C'est l'étape qui rapporte le plus par rapport à l'effort. Elle clôt trois tâches du suivi projet, elle ne demande aucun matériel, et surtout : quand le firmware 3 axes arrivera, le côté PC sera déjà éprouvé. Déboguer *simultanément* un firmware neuf et un client neuf est un exercice bien plus pénible que de déboguer un firmware neuf contre un client dont on sait qu'il est correct.

---

## Étape 5 — Le viewer, version utile

**Objectif :** ouvrir un navigateur, saisir des points, voir le robot se déplacer à la bonne vitesse.

| À faire |
|---|
| `server/app.py` : HTTP + WebSocket |
| `viewer/` : Three.js en local, scène, caméra, grille |
| `robot-model.js` en mode **procédural** (segments et cylindres — pas encore de CAO) |
| Saisie **numérique** des waypoints |
| Lecture à l'horloge murale + tube coloré par la vitesse |
| Graphes d'angles et de vitesses |
| `kinematics-preview.js` repris du HTML existant + `tools/check_js_parity.py` |

**Vérification :** l'animation d'un cycle dure exactement le temps annoncé par `delta plan`. C'est ce qui valide la promesse « ce que tu vois est ce que le robot fera ».

Volontairement **sans** modèle CAO ni drag 3D à cette étape : le viewer procédural est utilisable, il ne dépend d'aucune réponse à Q7, et il servira de secours permanent quand un modèle sera absent ou faux.

---

## Étape 6 — Confort : drag 3D et modèles CAO

**Objectif :** la deuxième moitié du besoin exprimé (« déplacer le robot pour placer les points manuellement », « intégrer un modèle STEP ou GLTF »).

| À faire |
|---|
| `TransformControls` : sélection, poignées, contrainte par plan |
| Retour de validité en direct pendant le glissement, aimantation à l'enveloppe |
| `GLTFLoader` + `anchors.yaml` |
| ~~`tools/convert_cad.py` : STEP → GLB via `cadquery`~~ — **inutile (Q7)** : Onshape exporte du GLTF directement |
| Bascule procédural ↔ CAO dans l'interface |

**Q7 tranchée (2026-08-08) :** modèle exporté par pièce mobile sous Onshape (GLTF direct, sans passage par STEP), mais **la phase 4 (CAO) reste entièrement en « todo »** — le modèle n'existe pas encore, un bras sera dessiné et exporté en premier pour valider le pipeline avant duplication ×3. Le drag 3D, lui, ne dépend de rien et peut se faire dès l'étape 5 s'il manque.

---

## Étape 7 — Le robot réel

**Objectif :** rejouer une trajectoire simulée sur la machine (tâche 8.4).

⚠️ **Bloqué par la phase 7** (firmware multi-axes), entièrement en « todo ». Le côté PC sera prêt depuis l'étape 4.

Ordre de mise en service, en reprenant les tâches 9.x :

1. `delta jog` sur le **banc 1 axe** — valide le protocole sur du matériel réel, avec un seul moteur et l'encodeur comme témoin.
2. `delta home` sur les 3 axes, un par un ([05](05-communication-robot.md#prise-dorigine-tâche-75)).
3. Un aller-retour simple à `--speed 0.1` (tâche 9.1, main sur l'arrêt d'urgence).
4. Montée progressive jusqu'à `--speed 1.0`.
5. Cycle complet, puis endurance (tâche 11.3) avec un encodeur en témoin sur un axe pour détecter une dérive.

> L'étape 1 de cette liste mérite d'être prise au sérieux : elle permet de valider le protocole, le contrôle de flux et le comportement en cas de vidage de buffer **sur un seul moteur, à faible enjeu**, avec l'encodeur AS5147U comme juge indépendant. Trouver un bug de protocole sur un banc 1 axe coûte une heure ; le trouver sur trois axes montés sur un robot, beaucoup plus.

---

## Sort de l'existant

| Fichier | Devient |
|---|---|
| `Simulation/delta_robot_simulation.py` | ✅ **archivé le 2026-08-09** dans `Simulation/_archive/`. Ne pas supprimer : `tests/test_kinematics.py` recopie son IK verbatim comme référence de non-régression. |
| `Simulation/delta_simulation_interactive.py` | ✅ idem — sa FK par trilatération est devenue l'implémentation principale. |
| `Simulation/README.md` | ✅ **créé le 2026-08-09** : dit lequel des trois fichiers fait encore autorité, et lequel est figé. |
| `Simulation/delta_robot_interactive.html` | **archivé** après l'étape 5. Le port JS de l'IK est repris dans `viewer/src/kinematics-preview.js`. |
| `Simulation/*.png`, `*.gif` | **supprimés le 2026-08-09** (4,8 Mo) avant la première mise sous git, et exclus par `.gitignore`. Les notes 1.4, 1.5 et 1.6 qui les référençaient ont été mises à jour. Régénérables en relançant `delta_robot_simulation.py` — qui exige `scipy`, retiré des dépendances. |
| `Firmware/` | **inchangé**. Le banc 1 axe reste utile (Q2, validation du protocole). |
| `Documentations/notes/` | **inchangé**. |

**Rien n'est supprimé.** Les fichiers archivés servent de référence pendant toute la migration, et de témoin en cas de doute sur un comportement.

---

## Récapitulatif

| Étape | Livre | Dépend de | Tâches closes |
|---|---|---|---|
| 0 | git | — | — |
| 1 | `delta check` | — | — |
| 2 | cinématique testée | 1 | — |
| 3 | trajectoires avec vitesses | 2, **Q2** | **1.7** |
| 4 | pilotage testé sans matériel | 3 | **8.1, 8.2, 8.3** |
| 5 | viewer utilisable | 3 | — |
| 6 | drag 3D + CAO | 5, **Q7** | — |
| 7 | robot réel | 4, **phase 7** | **8.4, 9.x** |

**Le chemin critique passe par 1 → 2 → 3 → 4.** Aucune de ces quatre étapes ne demande de matériel, de CAO, ni de firmware. Elles peuvent être menées dès maintenant, et elles closent quatre tâches du suivi projet.

La seule réponse réellement nécessaire pour démarrer est **Q2** (accélération) — et encore, on peut avancer avec la valeur d'attente en sachant qu'il faudra la remesurer.
