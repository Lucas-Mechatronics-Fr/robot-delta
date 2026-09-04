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

*Ménage au passage :* le dossier `__pycache__/` à la racine contient les modules de `simulation/` compilés — signe que les scripts ont été lancés depuis la racine plutôt que depuis leur dossier. Sans gravité, mais à ignorer dans git.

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
| `kinematics/delta.py` : IK, FK | `simulation/_archive/delta_robot_simulation.py` L48–L107 |
| FK analytique par trilatération | `simulation/_archive/delta_simulation_interactive.py` L33 |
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

## Étape 3 — La planification *(c'est la tâche 1.7)* — ✅ **faite le 2026-08-09**

**Objectif :** produire une `Trajectory` respectant les 50 RPM, et le prouver.

| À faire | Correspondance | État |
|---|---|---|
| `motion/path.py` : segments, arcs, chemin composite, arrondi des coins | reprend `trajectory_circle()` / `trajectory_waypoints()` | ✅ |
| `motion/limits.py` : courbe σ_max(s) | **nouveau** — [03](03-cinematique-et-planification.md) | ✅ |
| `motion/timing.py` : passe avant / passe arrière | **nouveau** | ✅ |
| `motion/trajectory.py` : l'objet validé | **nouveau** | ✅ |
| `delta plan` en ligne de commande | — | ✅ |
| `tools/plot_timing.py` : figures matplotlib | reprend `visualize_trajectory()` | ✅ |

**Vérification obtenue.** Chiffres **remis à jour le 2026-08-10** après le gel de la géométrie (Q8 : L1 = 120, L2 = 300, espace r 120 / Z −315→−250). La trajectoire de référence a dû être redéfinie, l'ancienne étant hors du nouveau volume :

`[(-60,-60,-260), (-60,-60,-305), (60,60,-305), (60,60,-260)]`

| Grandeur | Géométrie figée | *(pour mémoire : L1=200/L2=400)* |
|---|---|---|
| **Temps de cycle** | **1,019 s** | *1,100 s* |
| Longueur parcourue | 257,6 mm | *287,6 mm* |
| Vitesse de pointe | 450 mm/s = plafond cartésien × `safety_factor` | *450 mm/s* |
| Vitesse articulaire de pointe | 152,1 °/s — **51 %** de la limite de 300 | *98,1 °/s — 33 %* |
| Accélération articulaire de pointe | 1 543 °/s² — **17 %** de la limite mesurée (9 000) | *824 °/s² — 41 % de la valeur d'attente d'alors* |
| Échantillons produits | 205 à 5 ms | *222* |

**Ce que ce chiffre apprend :** ce ne sont pas les moteurs qui brident, mais le plafond de confort `cartesian_speed_max` — sur **97 % de la longueur du trajet**. Les 3 % restants sont les deux arrondis de coin. Relever `cartesian_speed_max` reste donc le levier immédiat sur la cadence, avant tout changement matériel.

**Ce que le gel de la géométrie a changé :** raccourcir L1 de 200 à 120 mm ne coûte pas de cadence (1,019 s contre 1,100 s, le trajet étant plus court), mais **rapproche fortement le planificateur des limites articulaires** — la vitesse passe de 33 % à 51 % du plafond, l'accélération de 41 % à 77 %. Mécaniquement : à L1 plus court, la même vitesse cartésienne demande plus de rotation. La marge confortable dont on disposait sur Q2 a donc largement fondu.

> ⚠️ **Le rappel de [03](03-cinematique-et-planification.md) était faux et a été corrigé.** Ignorer le terme `g'(s)·σ²` ne rend pas le résultat conservateur : ce terme *consomme* du budget d'accélération, donc l'omettre rend le plan **optimiste**. Le garde-fou est le contrôle a posteriori `validate()` sur les échantillons, pas l'algorithme. Détail et chiffres dans [03](03-cinematique-et-planification.md#simplification-retenue-pour-la-v1--et-son-vrai-coût).

**Q2 tranchée (2026-08-10) : ce temps de cycle est confirmé, plus provisoire.** La crainte ci-dessus était fondée sur la valeur d'attente de 2 000 °/s² : avec la géométrie figée, le planificateur en consommait 77 %, contre 41 % avant, et le seuil de refus (~830 °/s²) semblait s'être rapproché dangereusement. La mesure au banc (commande `B`, note [3.11](../notes/3.11-acceleration-max-sous-charge.md), 300 g/110 mm) donne **9 000 °/s²** — le planificateur n'en consomme donc que **17 %**. La marge qui semblait avoir fondu était en fait confortable, une fois la vraie limite connue au lieu de la valeur d'attente. Réserve : mesuré sur banc à une seule charge, pas encore sur le robot monté (voir [3.11](../notes/3.11-acceleration-max-sous-charge.md) pour le détail).

---

## Étape 4 — Le protocole, sans matériel

**Objectif :** tout le pilotage écrit et testé, avant que le firmware 3 axes n'existe.

| À faire | Correspondance | État |
|---|---|---|
| `robot/protocol.py` : trames, CRC | tâche 8.1 | ✅ 2026-08-09 |
| `robot/fake.py` : robot simulé avec buffer | — | ✅ 2026-08-09 |
| `motion/stepgen.py` : angles → pas, sans dérive | tâche 8.2 | ✅ 2026-08-09 |
| `robot/client.py` : machine d'état, contrôle de flux | tâche 8.3 | ✅ 2026-08-09 |
| `robot/transport.py` : port série réel | — | ✅ 2026-08-09, **validé sur matériel** |
| `tools/bench_stream.py` | — | ✅ 2026-08-09 |

**Vérification :** une trajectoire complète « exécutée » contre `fake.py`, avec injection d'erreurs de CRC, de trames perdues et d'un vidage de buffer — le client doit réagir correctement à chaque fois. Puis `bench_stream.py` sur ton PC, pour mesurer la réserve réelle du buffer (le point 🟠 de [06](06-limites-materielles.md)).

**Fait le 2026-08-09.** 94 tests pour cette étape (174 au total). La vérification demandée ci-dessus est passée : le pick-and-place de référence est planifié, converti en pas et « exécuté » contre `fake.py`, avec injection d'un fin de course, d'un segment perdu, d'un `ACK` abîmé et d'un assèchement de buffer — le client réagit correctement aux quatre.

**Ce que ça a coûté en spécification.** Les points laissés implicites par [05](05-communication-robot.md) — boutisme, largeurs de champ de `STATUS`, codes de `NAK`, plafond de `LEN`, distinction fin-de-trajectoire / assèchement — sont tous propagés là-bas, signalés par 🔧. Une erreur de chiffre corrigée au passage : une trame `ACK` fait 8 octets, pas 7.

**Trois défauts que seule l'exécution pouvait révéler**, et qui valent d'être retenus :

1. **Le pseudo-code du contrôle de flux de [05](05-communication-robot.md) a un trou.** En régime établi, buffer plein et tout acquitté, plus rien n'est en vol — donc plus aucun `ACK` n'arrive, et `free_slots` ne vient que des `ACK`. Le PC attendait indéfiniment une place libérée depuis longtemps. Il faut sonder.
2. **Le critère de fin de trajectoire, tel qu'écrit le matin même, déclenchait une fausse alerte à la fin de *chaque* mouvement.** Un segment ne peut pas porter moins d'un pas ; le dernier segment d'une trajectoire, robot à l'arrêt, lit donc toujours au moins 200 pas/s. Le seuil est passé à 5 % de la vitesse max, et `stepgen` fusionne le résidu d'échantillonnage final.
3. **L'indicateur d'occupation du buffer mesurait le mauvais moment** — deux fois. Il retenait le minimum d'emplacements libres au lieu du maximum, et comptait la vidange finale, normale. Une pause délibérée de 50 ms passait totalement inaperçue : le chiffre semblait excellent et ne mesurait rien. C'est le genre d'erreur qui aurait fait déclarer « mesuré 🟢 » un point qui ne l'était pas.

**Le point orange de [06](06-limites-materielles.md) est levé :** occupation minimale **94 %** en usage normal sur ce PC, 69 % avec une pause de 50 ms injectée. Et `transport.py` a été validé **contre du matériel réel** (Uno + CH340, sketch d'écho) : 100 000 octets à 23 271 o/s, zéro erreur.

**Complété le 2026-08-12 :** les sous-commandes `delta run`, `delta home` et `delta jog` existent (`delta/cli.py`), avec `--fake`/`--port` pour choisir entre `fake.py` et un port série réel — le firmware 3 axes n'existant pas encore (phase 7), seul `--fake` est éprouvé pour l'instant. `delta home --sequential` reprend la recommandation de la doc 05 (un axe à la fois à la première mise en service). `delta run --speed` expose directement le multiplicateur de `to_steps()`, pour la montée progressive de la tâche 9.1. 12 tests dans `tests/test_cli.py`, dont un bout-en-bout `home` → `jog` ×3 → `run` contre le même faux robot.

**Complété le 2026-08-12 :** **amener le robot au point de départ d'une trajectoire** est maintenant automatisé par `delta run --approach`. `motion/stepgen.py::approach_program()` construit un mouvement articulaire point-à-point : une droite dans l'espace des pas, parcourue par tous les axes EN MÊME TEMPS (chacun au prorata de la distance qu'il doit parcourir), plutôt que 3 `jog` indépendants qui déplaceraient les bras l'un après l'autre et pourraient solliciter le plateau hors de son débattement normal (même risque que le homing simultané, doc 05). Elle réutilise `plan_profile()` de `timing.py` (passe avant/arrière) sans passer par la cinématique — ce n'est pas un chemin cartésien.

**Un piège trouvé et corrigé au passage :** la première version utilisait `joint_accel_max` (9 000 °/s², la valeur mesurée juste sous le décrochage moteur, Q2) comme accélération du mouvement d'approche. Deux problèmes, liés : (1) c'est disproportionné pour un mouvement de confort — une trajectoire planifiée normalement n'en consomme jamais plus de ~20 % ; (2) à cette accélération, la décélération finale va plus vite qu'un `sample_period_ms` (5 ms), donc le dernier segment gardait une cadence moyenne trop élevée pour que `fake.py` (donc, présumément, le futur firmware) le distingue d'un assèchement de buffer — `client.run()` de l'approche elle-même échouait avec un faux ARRET. Corrigé en bridant l'accélération de l'approche à 25 % de `joint_accel_max` (`APPROACH_ACCEL_FRACTION`). Testé bout-en-bout (`tests/test_cli.py::test_run_avec_approche_bout_en_bout`) : `home` → `run --approach` → trajectoire complète, contre le même faux robot.

> C'est l'étape qui rapporte le plus par rapport à l'effort. Elle clôt trois tâches du suivi projet, elle ne demande aucun matériel, et surtout : quand le firmware 3 axes arrivera, le côté PC sera déjà éprouvé. Déboguer *simultanément* un firmware neuf et un client neuf est un exercice bien plus pénible que de déboguer un firmware neuf contre un client dont on sait qu'il est correct.

---

## Étape 5 — Le viewer, version utile — ✅ **faite le 2026-08-12**

**Objectif :** ouvrir un navigateur, saisir des points, voir le robot se déplacer à la bonne vitesse.

| À faire | État |
|---|---|
| `server/app.py` : HTTP + WebSocket | ✅ + `server/messages.py`, où vit toute la logique |
| `viewer/` : Three.js en local, scène, caméra, grille | ✅ déposé par `tools/fetch_three.py` (r0.169.0), jamais un CDN |
| `robot-model.js` en mode **procédural** (segments et cylindres — pas encore de CAO) | ✅ avec les avant-bras en vrais parallélogrammes |
| Saisie **numérique** des waypoints | ✅ + import/export JSON, validation à la frappe |
| Lecture à l'horloge murale + tube coloré par la vitesse | ✅ réglette 0,1×–2×, lecture en boucle |
| Graphes d'angles et de vitesses | ✅ cycle entier + tête de lecture (voir [04](04-simulation-et-viewer.md#ce-que-limplémentation-a-changé)) |
| `kinematics-preview.js` repris du HTML existant + `tools/check_js_parity.py` | ✅ 859 points, écart max **2,1·10⁻¹³ °** |

```bash
pip install -e .[viewer]        # fastapi, uvicorn, websockets
python tools/fetch_three.py     # une fois
delta sim configs/delta_v1.yaml
```

**Vérification obtenue.** L'animation d'un cycle dure exactement le temps annoncé par `delta plan` — c'est ce qui valide la promesse « ce que tu vois est ce que le robot fera », et c'est tenu par construction : le viewer rejoue le tableau `times` de la `Trajectory`, celui-là même que `stepgen` convertit en pas. Deux tests le figent, un de chaque côté de la WebSocket (`tests/test_server.py`, `viewer/test/playback.test.mjs`). **34 tests ajoutés, 226 au total.**

**Ce que l'étape a appris.**

1. **Le levier sur la cadence se voit maintenant en direct.** Relever `cartesian_speed_max` de 500 à 800 mm/s dans le panneau fait passer le cycle de référence de 1,019 s à **0,979 s** — soit 4 % pour 60 % de plafond en plus. Le chiffre annoncé jusqu'ici (« bridé à 97 % par le plafond cartésien ») restait vrai, mais l'intuition qu'on en tirait était fausse : dès qu'on relâche ce plafond, ce sont la courbure des coins et les moteurs qui reprennent la main presque aussitôt. **Le gain de cadence par simple réglage est réel mais petit** — bien plus petit que le « ~1,5× de performance disponible » qu'on lisait dans le `README`.
2. **Le viewer est une seconde porte d'entrée de la configuration.** `set_param` aurait pu écrire dans le modèle sans repasser par la validation pydantic. Il repasse par elle, via une liste blanche : une géométrie incohérente est refusée à la souris comme elle l'est dans le YAML.
3. **Il faut afficher l'enveloppe *atteignable*, pas seulement le cylindre déclaré.** Ce n'était pas prévu. C'est pourtant ce qui rend le placement d'un point compréhensible : on voit d'un coup ce que le cylindre conservateur nous interdit.

Volontairement **sans** modèle CAO ni drag 3D à cette étape : le viewer procédural est utilisable, il ne dépend d'aucune réponse à Q7, et il sert de secours permanent quand un modèle est absent ou faux. Le pilotage du robot depuis le viewer (`robot_cmd`) répondait alors un refus explicite qui disait pourquoi et par où passer en attendant (`delta run --fake`) — un bouton mort coûte plus cher qu'un refus argumenté. **Il est câblé depuis le 2026-09-04** (étape 7, tâche 14.6).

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

**Q7 tranchée (2026-08-08) :** modèle exporté par pièce mobile sous Onshape (GLTF direct, sans passage par STEP). Il était alors écrit ici que « la phase 4 reste entièrement en todo » — **ce n'est plus vrai depuis le 2026-09-04** : la CAO a été faite, les pièces fabriquées et la machine assemblée (tâches 4.2 à 4.5, 4.8). Ce qui manque n'est donc plus la conception mais **l'export** : le modèle vit sous Onshape et aucun `.glb` n'a été sorti, ce qui suffit à tenir cette étape et la tâche 14.5 bloquées. Le drag 3D, lui, ne dépend de rien et peut se faire à tout moment.

---

## Étape 7 — Le robot réel

**Objectif :** rejouer une trajectoire simulée sur la machine (tâche 8.4).

✅ **Fait le 2026-09-03.** Le verrou était le firmware multi-axes ; il est levé par `Firmware/segment_3axes` 0.7 (SEGMENT/START, buffer de 32, Bresenham 3D sur interruption Timer1). Le pick-and-place de référence tourne sur la machine assemblée, monté progressivement jusqu'à la **vitesse pleine**.

> **La procédure réelle ne passe pas par `delta run`.** Ouvrir un port série fait basculer DTR, donc redémarre l'Uno, donc relâche les moteurs — et `--zero-here` déclarerait alors l'origine sur des bras déjà affaissés. Le contournement habituel (`dtr = False` posé avant `open()`) **ne marche pas sur cette carte** : elle répond `BOOT` dans les deux cas, vérifié le 2026-09-03. La seule séquence sûre garde le port ouvert du début à la fin — `tools/jog_console.py` : se garer au jog, `z` pour poser l'origine, puis `traj [v]`. `delta run --zero-here` ne redeviendra utilisable que le jour où le relâchement des moteurs ne déplacera plus les bras, ou avec des fins de course (7.5).

✅ **Depuis le 2026-09-04, cette séquence se fait aussi à la souris** (tâche 14.6). `delta sim` ouvre le viewer, le panneau **Robot** tient toute la séance dans une seule ouverture de port : connecter → moteurs → jog → déclarer l'origine → envoyer. La contrainte n'a pas disparu, elle a été prise au sérieux dans la conception : le pilote (`delta/server/pilot.py`) vit sur le processus, pas sur l'onglet, et le jog est dans le navigateur précisément pour qu'on n'ait pas à en sortir. `jog_console` reste le chemin sans navigateur.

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
| `simulation/delta_robot_simulation.py` | ✅ **archivé le 2026-08-09** dans `simulation/_archive/`. Ne pas supprimer : `tests/test_kinematics.py` recopie son IK verbatim comme référence de non-régression. |
| `simulation/delta_simulation_interactive.py` | ✅ idem — sa FK par trilatération est devenue l'implémentation principale. |
| `simulation/README.md` | ✅ **créé le 2026-08-09** : dit lequel des trois fichiers fait encore autorité, et lequel est figé. |
| `simulation/delta_robot_interactive.html` | ✅ **archivé le 2026-08-12**, l'étape 5 étant faite. Le port JS de l'IK est repris dans `viewer/src/kinematics-preview.js`, sous surveillance de `tools/check_js_parity.py`. |
| `simulation/*.png`, `*.gif` | **supprimés le 2026-08-09** (4,8 Mo) avant la première mise sous git, et exclus par `.gitignore`. Les notes 1.4, 1.5 et 1.6 qui les référençaient ont été mises à jour. Régénérables en relançant `delta_robot_simulation.py` — qui exige `scipy`, retiré des dépendances. |
| `firmware/` | **inchangé**. Le banc 1 axe reste utile (Q2, validation du protocole). |
| `documentations/notes/` | **inchangé**. |

**Rien n'est supprimé.** Les fichiers archivés servent de référence pendant toute la migration, et de témoin en cas de doute sur un comportement.

---

## Récapitulatif

| Étape | Livre | Dépend de | Tâches closes |
|---|---|---|---|
| 0 | git | — | — |
| 1 | `delta check` ✅ | — | — |
| 2 | cinématique testée ✅ | 1 | — |
| 3 | trajectoires avec vitesses ✅ | 2, **Q2** | **1.7** ✅ |
| 4 | pilotage testé sans matériel ✅ | 3 | **8.1, 8.2, 8.3** ✅ |
| 5 | viewer utilisable ✅ | 3 | — |
| 6 | drag 3D + CAO | 5, **Q7**, **export GLTF (4.7)** | — |
| 7 | robot réel ✅ | 4, **phase 7** | **8.4** ✅, **14.6** ✅, 9.x |

**Les étapes 1 à 5 sont parcourues.** Aucune ne demandait de matériel, de CAO ni de firmware, et toutes sont faites : les tâches **1.7, 1.8, 8.1, 8.2 et 8.3** sont closes. **Tout ce qui pouvait être écrit sans le reste du projet l'est désormais** — la suite du logiciel dépend de quelque chose d'extérieur à lui :

- l'**étape 6** (drag 3D + CAO) attend un modèle GLTF. Depuis le 2026-09-04 ce n'est plus la CAO qui manque — la machine est assemblée — mais son **export** par pièce mobile (tâche 4.7). Sa moitié « drag 3D » ne dépend toujours de rien et peut être faite à tout moment ;
- l'**étape 7** (robot réel) attendait le firmware 3 axes : **le verrou a sauté le 2026-09-03** (`Firmware/segment_3axes` 0.7), 8.4 et 14.6 sont faites. Ce qui reste sous cette étape est de la mise en service (9.x), pas du logiciel.

**Q2 (accélération) est désormais tranchée** (9 000 °/s², note [3.11](../notes/3.11-acceleration-max-sous-charge.md)) — l'étape 3, menée avec la valeur d'attente, est confirmée sans recalcul (la mesure reste largement au-dessus du seuil de refus de ~830 °/s² identifié à l'implémentation).
