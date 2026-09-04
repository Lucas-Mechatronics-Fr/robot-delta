# 09 — Traçabilité des décisions

Retour au [README](README.md).

**À quoi sert ce fichier.** Les documents de ce dossier partagent des chiffres et des hypothèses. Modifier une valeur à un seul endroit produit un dossier où deux documents disent vrai et un troisième ment — pire que pas de documentation du tout.

Ce fichier est la **checklist de propagation** : pour chaque question ouverte, la liste exacte des endroits à toucher quand la réponse tombe.

> **Procédure, à chaque décision :**
> 1. Consigner la réponse dans [07-questions-ouvertes.md](07-questions-ouvertes.md), à l'emplacement prévu.
> 2. Faire passer la question de « ouverte » à « tranchée » dans le tableau ci-dessous, avec la date.
> 3. Parcourir sa ligne de propagation, **fichier par fichier**, sans en sauter un.
> 4. **Vérifier systématiquement le § « État des décisions » du [README](README.md)**, quelle que soit la question : c'est le résumé global, il est touché par presque tout, et c'est l'endroit qu'on oublie parce qu'il n'est pas dans la ligne de la question. (Oubli constaté le 2026-08-09 — les tableaux par question ne le mentionnaient pas.)
> 5. Mettre à jour le journal en bas de page.
> 6. `graphify update .`
>
> **Leçon des deux premiers passages :** les deux oublis (`01` pour Q7, `README` pour Q5) portaient tous deux sur un fichier *transversal*, pas sur un fichier au cœur de la question. Les documents thématiques sont bien mis à jour ; ce sont les résumés et les listes de dépendances qui décrochent.

---

## État des questions

| # | Question | État | Date | Réponse retenue |
|---|---|---|---|---|
| Q1 | Rapport de réduction 11→115 | ✅ tranchée | 2026-08-08 | 11→115, GT2, un seul étage, NEMA17 200 pas/tour |
| Q2 | Accélération articulaire max | ✅ tranchée | 2026-08-10 | **9 000 °/s²**, mesuré au banc 1 axe (300 g/110 mm, note 3.11). Décrochage reproductible mais dispersé (9 724–13 031 °/s² sur 5 essais) ; valeur retenue sous le pire cas, marge ~8 %. Planificateur n'en consomme que 17 % (1 543 °/s²) — cadence 1,019 s confirmée |
| Q3 | Streaming ou autonome | ✅ tranchée | 2026-08-08 | Streaming |
| Q4 | 250 000 baud accepté | ✅ tranchée | 2026-08-09 | Confirmé : pont CH340, zéro erreur sur 100 000 octets au test d'écho |
| Q5 | Pince tout-ou-rien ou proportionnelle | ✅ tranchée | 2026-08-08 | Tout-ou-rien, module Grove — Electromagnet v1.1, broche D12 |
| Q6 | E-stop coupe la puissance | 🟠 principe tranché, dimensionnement ouvert | 2026-08-08 | Champignon + coupure physique du 12 V ; interrupteur vs contacteur en attente de la mesure de courant réelle (tâche 2.5) |
| Q7 | CAO exportée par pièce mobile | ✅ tranchée | 2026-08-08 | Onshape, export GLTF direct (pas de STEP) ; modèle pas encore fait, un bras d'abord puis dupliqué ×3 ; visserie exclue |
| Q8 | Géométrie figée | ✅ tranchée | 2026-08-10 | L1=120, L2=300, Rb=150, Re=50 ; espace r=120 / Z −315→−250 ; charge utile **50 g**. Déduite du couple utilisable **mesuré** (0,0326 N·m moteur), moteurs de récupération conservés |
| Q9 | Type de fin de course | ✅ tranchée | 2026-08-09 | Contacteurs mécaniques, NF, anti-rebond logiciel |
| Q10 | Orientation de l'effecteur | ✅ tranchée | 2026-08-09 | Non pour la v1 ; candidat v2 avec changement de microcontrôleur |
| Q11 | PC cible, empaquetage | ✅ tranchée | 2026-08-09 | Windows uniquement, installation Python (pas de PyInstaller) |

---

## Bits du champ `drapeaux` de `STATUS`

Valeur partagée, définie le 2026-08-30 en éprouvant le firmware de mise
en service sur le matériel réel. Elle vit à **trois endroits** qui
doivent rester alignés :

| Fichier | Symbole |
|---|---|
| `05` | tableau « Bits de `drapeaux` » |
| `delta/robot/protocol.py` | `FLAG_JOG_ACTIVE` |
| `Firmware/jog_3axes/jog_3axes.ino` | `FLAG_JOG_ACTIVE` |
| `Firmware/segment_3axes/segment_3axes.ino` | `FLAG_JOG_ACTIVE` |

Ajouter tout bit nouveau dans les quatre, jamais dans un seul.

---

## Q1 — Rapport de réduction

**La plus contagieuse de toutes.** Ce nombre est le facteur de conversion degrés ↔ pas ; il traverse presque tous les chiffres du dossier.

| Fichier | Où | Quoi |
|---|---|---|
| `02` | L57–61 (bloc `transmission`) | `gear_ratio_in` / `gear_ratio_out`, retirer le ⚠ |
| `02` | L131–142 (tableau des valeurs dérivées) | **recalculer les 10 lignes** |
| `02` | L144–148 (remarque sur la résolution) | 0,0215 °/pas |
| `05` | L84–88 (dimensionnement `SEGMENT`) | 70 pas max/segment, 2 600 o/s |
| `05` | L90–94 (occupation de la liaison) | les % d'occupation |
| `06` | L22–46 (budget CPU) | **13 939 pas/s → tout le tableau de cycles** |
| `06` | L74–80 (débit série) | 2 600 / 1 600 o/s, occupation |
| `06` | L200–210 (ce qui n'est pas limitant) | résolution 46,5 pas/° |
| `06` | L214–222 (seuil de changement de carte) | le seuil des 25 000 pas/s |
| `08` | L40 (vérification étape 1) | 46,465 et 13 939 |

**Conséquence en cascade :** si le nouveau rapport fait dépasser ~25 000 pas/s, le verdict 🟢 du budget CPU en `06` **bascule** et il faut rouvrir la question de la carte. C'est le seul enchaînement du dossier qui peut invalider une conclusion entière.

---

## Q2 — Accélération articulaire

| Fichier | Où | Quoi |
|---|---|---|
| `02` | L79 (`joint_accel_max`) | la valeur, retirer le ⚠ |
| `02` | L139 (valeurs dérivées) | accélération en pas/s² |
| `03` | § « Simplification retenue pour la v1 — et son vrai coût » | rien à changer si la simplification tient ; si la valeur est basse, noter que le terme `g'(s)·σ²` pèse davantage |
| `07` | Q2 | la réponse + la méthode de mesure employée |
| `08` | ⚠ de l'étape 3 | lever le blocage, **et recalculer le temps de cycle** |
| `08` | tableau récapitulatif | étape 3 n'est plus bloquée |
| `README` | § « Premier chiffre de cadence » | le temps de cycle recalculé |
| `configs/delta_v1.yaml` | `limits.joint_accel_max` | la valeur mesurée, retirer le commentaire « NON MESURE » |
| `delta/cli.py` | `cmd_plan`, bloc « ATTENTION » | retirer l'avertissement Q2 |
| `tools/plot_timing.py` | titre de la figure | retirer « NON MESUREE » |

**Point à ne pas oublier :** si la mesure est faite **à vide sur le banc 1 axe**, la valeur est optimiste par rapport au robot monté (inertie des bras, du plateau, de la charge). Consigner la condition de mesure à côté du chiffre, et prévoir une remesure en 9.x.

**Seuil connu depuis l'implémentation de l'étape 3 (2026-08-09) :** le planificateur est **insensible** à `joint_accel_max` tant que la valeur reste au-dessus d'environ **830 °/s²** — c'est le plafond cartésien qui gouverne. **En dessous, la trajectoire de référence est refusée** par `validate()`. Deux conséquences pratiques au moment de la mesure :

- si la mesure rend ≥ 1 000 °/s², **rien ne change** dans les chiffres déjà publiés (temps de cycle compris) ;
- si elle rend < 830 °/s², il faudra baisser `cartesian_accel_max` — et **pas** augmenter `corner_tolerance`, qui n'a presque aucun effet ici (voir `03`).

> **Fait le 2026-08-10.** Mesuré à 9 000 °/s² (≥ 1 000, donc le premier cas ci-dessus s'applique : rien à recalculer). Propagé dans `02` (`joint_accel_max` + valeurs dérivées), `07` (réponse Q2), `08` (levée du ⚠ étape 3), `README` (cadence + état des décisions), `configs/delta_v1.yaml` et `configs/delta_bench_1axis.yaml` (`joint_accel_max`), `delta/cli.py` (retrait de l'avertissement `cmd_plan`), `tools/plot_timing.py` (titre de figure), `project-tracker/state.json` (tâche 3.12 → done). **`03` non modifié** : la simplification de la v1 tient toujours, la valeur mesurée n'est pas basse (propagation Q2 le prévoyait explicitement).

---

## Q3 — Streaming ou autonome

**Si la réponse est « streaming »** (recommandé), rien ne change : c'est l'hypothèse de tout le dossier. Se contenter de consigner la décision.

**Si la réponse est « autonome », l'impact est massif :**

| Fichier | Où | Quoi |
|---|---|---|
| `README` | § « L'idée directrice », points 2 et 3 | la promesse « ce que tu vois est ce qui se passe » tient toujours, mais le firmware n'est plus « bête » |
| `05` | § « Le choix structurant » en entier | option A → B, tout le tableau |
| `05` | § « Contrôle de flux » | sans objet en autonome |
| `05` | § « Chien de garde » | à repenser |
| `06` | L14 et L95–99 (réserve de buffer) | le point 🟠 disparaît |
| `06` | § « Seuil de changement de carte » | l'autonome pousse fortement vers un MCU 32 bits |
| `08` | étape 4 | à refonder |
| `01` | `delta/robot/` | rôle modifié |

À traiter comme une **révision majeure** du dossier, pas comme une mise à jour.

---

## Q4 — Débit série

| Fichier | Où | Quoi |
|---|---|---|
| `02` | L111 (`io.baudrate`) | la valeur, retirer le ⚠ |
| `05` | L90–94 | occupation de la liaison |
| `06` | L13 (tableau de synthèse) | ligne « débit série » |
| `06` | L74–91 (§ débit série) | tableau des erreurs d'horloge, conclusion |
| `07` | Q4 | résultat du test d'écho + modèle de pont USB |

Repli sans conséquence : à 115 200, l'occupation passe de 10 % à 23 %, tout le reste tient.

---

## Q5 — Type de pince

| Fichier | Où | Quoi |
|---|---|---|
| `06` | L13–16 (tableau de synthèse) | **si tout-ou-rien : la ligne 🔴 devient 🟢** |
| `06` | § « Point dur nº 1 » en entier | conclusion à réécrire |
| `06` | tableau du budget de broches | affecter la broche retenue |
| `05` | tableau des commandes | ajouter un type `GRIPPER` (~`0x32`) |
| `02` | — | ajouter un bloc `effector` si un paramètre est nécessaire |
| `README` | § « État des décisions » | le point dur nº 1 y est résumé — **oublié au premier passage (2026-08-08), corrigé le 2026-08-09** |
| `07` | Q5 | la réponse |

**Remonte hors du logiciel :** tâche 4.5 (interface de fixation d'effecteur) et tâche 2.5 (bilan de puissance).

---

## Q6 — Arrêt d'urgence

| Fichier | Où | Quoi |
|---|---|---|
| `06` | L13–16 (tableau de synthèse) | la ligne 🔴 |
| `06` | § « Point dur nº 2 » | schéma et conclusion |
| `05` | § machine d'état | confirmer que `ALARM` → `HOME` obligatoire couvre bien le reset |
| `README` | § « État des décisions » | le point dur nº 2 y est résumé |
| `07` | Q6 | la réponse + le courant total mesuré |

**Remonte hors du logiciel :** tâche 6.3.

---

## Q7 — Découpage du modèle CAO

| Fichier | Où | Quoi |
|---|---|---|
| `04` | § « La contrainte qui remonte jusqu'à la CAO » | tableau des pièces attendues |
| `04` | L205–215 (`anchors.yaml`) | ajuster à la réalité de l'export |
| `04` | § « STEP : la vraie limite » | trancher voie A ou B |
| `08` | étape 6 | lever ou confirmer le blocage |
| `01` | § dépendances Python (`cadquery`/`pythonocc-core`) | retirer si voie A écartée — **oublié lors du premier passage (2026-08-08), corrigé le 2026-08-09** |
| `07` | Q7 | logiciel de CAO, état du modèle |

**Remonte hors du logiciel :** tâche 4.7 (revue d'assemblage CAO).

---

## Q8 — Géométrie figée

| Fichier | Où | Quoi |
|---|---|---|
| `02` | L36–41 (bloc `geometry`) | Rb, Re, L1, L2 |
| `02` | L92–98 (bloc `workspace`) | à revalider — l'espace autorisé doit rester inclus dans l'atteignable |
| `02` | § valeurs dérivées | longueur bras tendu |
| `07` | Q8 | les valeurs + le cahier des charges 2.1 qui les justifie |
| `project-tracker/state.json` | tâches 1.8, 2.2, 3.11, 3.13 | passer en `done` — le bilan de couple (1.8) et la géométrie (2.2) sont l'objet même de Q8 ; 3.11 et 3.13 sont couvertes par la même campagne de mesure (note `3.10`) — **oublié dans la ligne de propagation d'origine, corrigé le 2026-08-10** |

**Peu contagieux** — c'est exactement le but du fichier de configuration. Aucun chiffre de `06` ne dépend de la géométrie (le budget CPU dépend du rapport de réduction, pas des longueurs).

En revanche, **tout résultat déjà calculé devient caduc** : temps de cycle, courbes σ_max, figures de `simulation/*.png`. À rejouer.

> **Fait le 2026-08-10** pour `02` (geometry, workspace, masses, bras tendu, section « le chiffre qui gouverne tout »), `07` (Q8 + Q2), `09` (état, valeurs partagées, journal), `README`, `08` (temps de cycle et trajectoire de référence).
>
> **Reste à rejouer** : les chiffres de σ_max de `03` (§ « le rapport vitesse cartésienne / vitesse moteur ») ont été mesurés sur L1 = 200 / L2 = 400 et l'ancien volume — **ils sont périmés**. Ainsi que l'exemple de waypoints de `04` (coordonnées Z hors du nouveau volume).

---

## Q9 — Fins de course

| Fichier | Où | Quoi |
|---|---|---|
| `05` | § « Prise d'origine » | la séquence en trois temps peut se simplifier avec un capteur sans contact |
| `06` | tableau du budget de broches | confirmer D9/D10/D11 |
| `07` | Q9 | type, NO/NF, anti-rebond |

---

## Q10 — Orientation de l'effecteur

**Si « non »** (hypothèse actuelle) : rien à faire, consigner.

**Si « oui »**, c'est une refonte, pas une mise à jour :

| Fichier | Quoi |
|---|---|
| `02` | un 4ᵉ axe dans `axes`, sa transmission propre |
| `03` | `Trajectory` gagne une composante ; la cinématique n'est plus un delta pur |
| `05` | `SEGMENT` passe de 8 à 10 octets ; tous les débits sont à refaire |
| `06` | **budget de broches épuisé** — il n'y a pas de 4ᵉ slot driver utilisable sans conflit |
| `README` | schémas |

---

## Q11 — PC cible et empaquetage

| Fichier | Où | Quoi |
|---|---|---|
| `01` | § dépendances Python | ajouter PyInstaller si empaquetage |
| `06` | L95–99 (réserve de buffer) | la mesure `bench_stream.py` est propre à ce PC |
| `07` | Q11 | la réponse |

---

## Valeurs partagées — où elles vivent

Table inverse, pour partir d'un chiffre plutôt que d'une question.

| Valeur | Source | Apparaît dans |
|---|---|---|
| **13 939 pas/s** (Vmax) | Q1 × 50 RPM (note 3.9) ; **confirmée sur la machine assemblée le 2026-09-03** — 13 900 pas/s tenus sur 3 axes de front, après correction de la gigue du firmware de jog (0.6) | `02` L136,146 · `05` L84 · `06` L24,28,31,45 · `08` L40 |
| **46,465 pas/°** | Q1 | `02` L134–140 · `08` L40 |
| **16 727 pas/tour sortie** | Q1 | `02` L133 |
| **2 000 °/s²** (provisoire) | Q2 | `02` L79 · `07` L29 · `08` § étape 3 · `configs/delta_v1.yaml` · `delta/cli.py` (avertissement) |
| **~830 °/s²** (seuil de refus) | mesuré à l'implémentation de l'étape 3 | `08` § étape 3 · `09` § Q2 |
| **1,019 s** (cycle de référence) | `delta plan` sur la géométrie figée, provisoire (Q2) | `README` · `08` § étape 3 |
| **97 %** (part du trajet bridée par le plafond cartésien) | `delta plan` | `README` L5 · `08` § étape 3 |
| **1 mm** (`corner_tolerance`) | choix de conception | `02` · `03` § limite de courbure · `configs/delta_v1.yaml` |
| **120 mm** (`upper_arm`, L1) | Q8, figée 2026-08-10 | `02` § geometry · `07` Q8 · `configs/delta_v1.yaml` |
| **300 mm** (`forearm`, L2) | Q8, figée 2026-08-10 | `02` § geometry · `07` Q8 · `configs/delta_v1.yaml` |
| **420 mm** (bras tendu) | `L1 + L2` | `02` § valeurs dérivées |
| **r 120 / Z −315→−250** (espace de travail) | balayage d'atteignabilité, marge 3° | `02` § workspace · `07` Q8 · `configs/delta_v1.yaml` |
| **60 / 22,5 / 80 g** (bras, paire d'avant-bras, plateau) | objectifs de conception ; avant-bras ∝ L2 | `02` § bloc masses · `configs/delta_v1.yaml` · note `3.10` |
| **0,0326 N·m** (couple moteur **utilisable**) | banc 1 axe, note `3.10` — 300 g à 110 mm tenus, 363 g décrochent | `02` § bloc masses · `07` Q8 · note `3.10` |
| **0,925 N·m sortie / 0,093 N·m moteur** (couple de **maintien**) | banc 1 axe, note `3.10`, 857 g à 110 mm | note `3.10` · `02` § bloc masses |
| **0,35** (rapport utilisable / maintien) | note `3.10` — **facteur de dimensionnement, ne jamais l'oublier** | `02` § bloc masses · `07` Q8 · note `3.10` |
| **50 g** (`payload`) | Q8, **déduite** du couple utilisable — 80 % du budget | `02` § bloc masses · `07` Q8 · `configs/delta_v1.yaml` |
| **250 000 baud** | Q4 | `02` L111 · `05` L90,164 · `06` L13,76–91 · `07` L64–68 |
| **Three.js r0.169.0** (version épinglée du viewer) | choix de conception, 2026-08-12 — relever la version est un acte volontaire | `tools/fetch_three.py` (`VERSION`) · `viewer/node_modules/three/package.json` · `04` |
| **port 8000, 127.0.0.1** (viewer) | choix de conception — écoute locale par défaut | `delta/cli.py` (`delta sim`) · `delta/server/app.py` · `04` |
| **0,2** (vitesse de départ du bouton « envoyer ») | choix de conception, 2026-09-04 — même valeur que le défaut de `traj` dans `jog_console` ; **non mémorisée d'une session à l'autre**, on remonte à la main | `viewer/src/robot-panel.js` (`DEFAULT_SPEED`) · `tools/jog_console.py` · `04` |
| **10 Hz** (`robot_state`) / **20 Hz** (relevage de la file du pilote) | choix de conception, 2026-09-04 — le second est le double du premier, pour que le panneau ne retarde jamais de plus d'une demi-période | `delta/server/pilot.py` (`STATUS_PERIOD_S`) · `delta/server/app.py` (`PUSH_PERIOD_S`) · `04` |
| **15 Hz** (tête de lecture pendant un mouvement) | choix de conception, 2026-09-04 — le viewer s'en sert pour **recaler** son horloge, pas pour afficher : à soixante images par seconde, poser la valeur reçue ferait avancer le robot par saccades de 66 ms | `delta/server/pilot.py` (`PLAYHEAD_PERIOD_S`) · `viewer/src/playback.js` (`follow`) · `04` |
| **~62 ms** (décalage écran / machine, FIXE) | mesuré tâche 8.4 le 2026-09-03 — constant de 0,2 à 3,2 s, **aucune dérive proportionnelle**. C'est ce qui rend une horloge suffisante et une mesure inutile. **Non compensé**, délibérément | `04` § l'écran suit la machine · `viewer/src/main.js` · note `14.6` |
| **1·10⁻⁹ °** (seuil de parité Python/JS) | choix de conception, 2026-08-12 — écart réel mesuré 2,1·10⁻¹³ ° | `tools/check_js_parity.py` (`TOL_DEG`) · `04` |
| **5 ms** (`sample_period_ms`) | choix de conception | `02` L103,163 · `04` L129 · `05` L84,181,190 · `06` L97 · `README` L98 |
| **32 emplacements** (`buffer_slots`) | RAM de l'Uno | `02` L112 · `05` L191,241 · `06` § RAM |
| **160 ms** (réserve) | 32 × 5 ms | `05` L181,183 · `06` L14,95,97 |
| **13 octets** (trame `SEGMENT`) | 4 + 8 + 1 | `05` § trame SEGMENT · `06` § débit série · `delta/robot/protocol.py` |
| **8 octets** (trame `ACK`) | 4 + 3 + 1 — *corrigé de 7 le 2026-08-09* | `05` § réponses · `06` § débit série · `tests/test_protocol.py` |
| **1 600 o/s** (flux montant) | 200 × 8 o | `05` § réponses · `06` § débit série |
| **250 ms** (chien de garde) | choix de conception | `05` § chien de garde · `delta/robot/fake.py` |
| **64 octets** (`LEN` max) | resynchronisation rapide du décodeur | `05` § format des trames · `delta/robot/protocol.py` (`MAX_PAYLOAD`) |
| **5 % de la vitesse max = 627 pas/s** (seuil fin propre / assèchement, **et coût d'un arrêt**) | choix de conception, 2026-08-09 — *remplace les 200 pas/s du matin, qui déclenchaient une fausse alerte à chaque fin de trajectoire*. Chiffre figé le 2026-09-03 : 300 °/s × 0,9 × 46,4646 pas/° = 12 545 pas/s, dont 5 %. **Depuis le 2026-09-04 il est aussi affiché à l'écran** : c'est lui qui décide si un `ABORT` rend la main en `READY` ou en `ALARM`, donc si l'origine est à reposer | `05` § buffer qui se vide, § arrêt · `delta/robot/fake.py` (`stop_rate_steps_per_s`) · `Firmware/segment_3axes` (`STOP_RATE_STEPS_S`) · `tools/sim_segment_firmware.py` · `viewer/index.html` (note du panneau robot) · `04` |
| **94 %** (occupation min. du buffer, ce PC) | `tools/bench_stream.py`, 2026-08-09 | `README` L5 · `06` § réserve du buffer · `05` § contrôle de flux · `08` § étape 4 |
| **69 %** (occupation min. avec pause de 50 ms) | idem, drapeau `--charge` | `06` § réserve du buffer |
| **23 271 o/s** (débit réel mesuré via `transport.py`) | `firmware/tools/test_transport_echo.py`, 2026-08-09 | `05` en-tête · `06` § débit série · `08` § étape 4 |
| **+38 ms** (coût fixe poignée de main + amorçage) | `bench_stream.py` | `06` § réserve du buffer |
| **home_offset = pas 0** (origine du comptage) | convention, 2026-08-09 | `02` § valeurs dérivées · `03` § stepgen · `delta/config/derived.py` · `delta/motion/stepgen.py` · `Firmware/segment_3axes` (posé par `SET_POS`, cf. `delta run --zero-here`) |
| **version de protocole 1** | — | `05` § poignée de main · `delta/robot/protocol.py` (`PROTOCOL_VERSION`) |
| **-20° / +90°** | note 1.6 | `02` L49–61 · `04` (graphes) |
| **50 RPM sortie** | note 3.9 | `01` L121 · `02` L78 · `06` L24 · `07` L29 · `08` L74 |

> Les numéros de ligne sont indicatifs — ils bougeront à la première édition. Ce qui compte, c'est **la liste des fichiers**. En cas de doute, une recherche du chiffre lui-même dans le dossier reste le moyen le plus sûr de n'en oublier aucun.

---

## Décisions déjà prises

Pour mémoire, ce qui a été tranché en amont de ce dossier :

| Date | Décision | Trace |
|---|---|---|
| 2026-08-08 | Boucle ouverte en v1, boucle fermée reportée en v2 | [note 2.6](../notes/2.6-strategie-boucle-ouverte.md), tâche 2.6 |
| — | Microstepping 1/8, Vref 0,8 V, Vmax 50 RPM sortie | [note 3.9](../notes/3.9-vitesse-max-encodeur.md) |
| — | Butées articulaires -20° / +90° | [note 1.6](../notes/1.6-marges-angles-moteurs.md) |
| 2026-08-08 | Cœur Python + viewer Three.js ; PC calcule tout ; livrable en markdown | [README](README.md) |

---

## Journal des modifications

| Date | Ce qui a changé | Documents touchés |
|---|---|---|
| 2026-08-08 | Création du dossier d'architecture (v0.1) | tous |
| 2026-08-08 | Q1 tranchée : 11→115 confirmé, courroie GT2, un seul étage, NEMA17 200 pas/tour. Aucune valeur dérivée ne change (le provisoire était déjà juste). | `07`, `02`, `09` |
| 2026-08-08 | Q3 tranchée : streaming retenu (recommandation suivie). Aucun document à modifier, c'était déjà l'hypothèse du dossier. | `07`, `09` |
| 2026-08-08 | Q5 tranchée : pince tout-ou-rien, module Grove — Electromagnet v1.1, broche D12 (SpnEn, filtrée RC). Point dur nº 1 de `06` résolu. Ajout de la commande `GRIPPER` (`0x32`) dans `05`. Pas de bloc `effector` ajouté en `02` : aucun paramètre logiciel nécessaire pour un tout-ou-rien (le brochage reste dans le firmware, par principe). | `07`, `06`, `05`, `09` |
| 2026-08-08 | Q6 : principe acté (champignon + coupure physique du 12 V). Dimensionnement du contact laissé ouvert — courant mesuré au banc (~0,2-0,3 A/moteur) en écart avec l'estimation initiale (4-6 A pour 3 moteurs), à vérifier avant de commander (tâche 2.5). Tâche 6.3 du suivi de projet marquée prioritaire avec cette note. | `07`, `06`, `09`, `project-tracker/state.json` |
| 2026-08-08 | Q7 tranchée : Onshape, export GLTF direct — le pipeline STEP→GLB (`tools/convert_cad.py`, voies A/B) devient inutile pour ce projet. Modèle pas encore réalisé : un bras d'abord (4.2), export pour valider le pipeline, puis duplication ×3. Visserie exclue de l'export. | `07`, `04`, `08`, `09`, `project-tracker/state.json` |
| 2026-08-09 | Q9 tranchée : fins de course mécaniques, contact NF, anti-rebond logiciel (D9/D10/D11 non filtrées matériellement par le shield). Séquence de homing en trois temps confirmée inchangée. | `07`, `05`, `06`, `09` |
| 2026-08-09 | Q10 tranchée : non pour la v1 (rien à changer, hypothèse déjà en place). Noté comme candidat v2, à l'occasion d'un changement de microcontrôleur — lié à la section « seuil de changement de carte » de `06`. | `07`, `06`, `09` |
| 2026-08-09 | Q11 tranchée : Windows uniquement, installation Python (pas de PyInstaller). Au passage, correction d'un oubli de la propagation Q7 : `01-arborescence.md` citait encore `cadquery`/`pythonocc-core` comme dépendance pour `tools/convert_cad.py`, alors que Q7 avait déjà rendu cet outil inutile pour ce projet — mis à jour. | `07`, `06`, `01`, `09` |
| 2026-08-09 | **Rangement du dépôt.** `__pycache__/` racine obsolète supprimé. `simulation/` archivé : les deux `.py` d'origine déplacés dans `_archive/` (l'étape 2 étant faite) + `simulation/README.md` créé — le dossier contenait une seconde implémentation non signalée de la cinématique, exactement le risque que l'architecture cherche à éviter. Le brochage du shield déplacé dans `documentations/refs/` (place pour les futures datasheets), renommé sans espaces. Incohérence corrigée : `assets.enabled` valait `true` dans `02` et `false` dans le YAML réel. Non fait volontairement : renommer les dossiers capitalisés en minuscules (churn pur), fusionner `firmware/tools/` avec le `tools/` racine (rôles différents, désormais documenté dans `01`). | `01`, `02`, `08`, `09`, notes 1.1/1.3/1.4/1.5/3.1/3.2, `simulation/README.md` |
| 2026-08-09 | **Préparation de la première mise sous git.** Version figée à `0.1.0`, `README.md` racine créé. Suppression des figures et captures (4,8 Mo) : notes 1.4, 1.5, 1.6 mises à jour, `08` corrigé (il annonçait « conservés »). `graphify-out/` exclu en entier du dépôt — régénérable par `graphify update .`, et versionné il ne produisait que du bruit dans les diffs. | `README`, `08`, `09`, notes 1.4/1.5/1.6, `.gitignore` |
| 2026-08-09 | **Étapes 1 et 2 implémentées** (`delta/config`, `delta/kinematics`) + bilan de couple (`delta/dynamics`, tâche 1.8), 49 tests. Ajout d'un bloc `masses` à la configuration (utilisé uniquement par le bilan de couple) et d'un champ `transmission.efficiency` — à reporter dans `02`. Ajout d'un module `delta/dynamics/` non prévu par `01`. scipy retiré des dépendances : la FK utilise une trilatération analytique. | `02`, `01`, `09` |
| 2026-08-09 | **Correction de fond dans `03` et `02` après mesure.** Le document `03` affirmait que le rapport vitesse cartésienne / vitesse moteur varie « d'un ordre de grandeur » et que le bord de l'espace de travail est toujours plus contraignant. **Les deux sont faux** sur cette géométrie : rapport mesuré 2,8 dans le volume déclaré, et σ_max n'est pas monotone avec le rayon (maximum vers r ≈ 80 mm). Corollaire plus important : σ_max ne descend jamais sous 745 mm/s alors que `cartesian_speed_max` vaut 500 — **c'est le plafond de confort qui bride partout, pas les moteurs**, l'inverse de ce qu'annonçait `02`. Chiffres mesurés insérés dans `03`, avertissement ajouté dans `02`, test témoin `test_cartesian_ceiling_is_currently_the_binding_limit` créé pour alerter si ça change. Ligne « accélération max en pas/s² » de `02` complétée (brute + après `safety_factor`), le code affichant les deux. | `03`, `02`, `09` |
| 2026-08-09 | Q4 tranchée : 250 000 baud confirmé sur le matériel réel. Pont USB-série identifié comme CH340 (VID:PID `1A86:7523`, COM5). Test d'écho (`echo_test_baudrate.ino` flashé via `arduino-cli`, `test_baudrate_250000.py`) : 100 000 octets envoyés, zéro erreur, 23 285 o/s effectifs. Pas de repli à 115 200 nécessaire. | `07`, `02`, `06`, `README`, `09` |
| 2026-08-09 | **Étape 3 implémentée** (`delta/motion/`, tâche 1.7) : `path` (segments, arcs, arrondi des coins), `limits` (σ_max(s)), `timing` (passe avant/arrière), `trajectory` (objet validé), `delta plan`, `tools/plot_timing.py`. 31 tests ajoutés (80 au total). **Premier temps de cycle : 1,100 s** sur le pick-and-place de référence. **Deux corrections de fond dans `03` :** (1) la simplification « ignorer `g'(s)·σ²` » y était annoncée *conservatrice* — c'est **faux**, elle rend le plan **optimiste** (13 600 °/s² mesurés pour une limite de 2 000, avec des plafonds cartésiens larges) ; le garde-fou réel est le contrôle a posteriori `validate()` sur les échantillons, pas l'algorithme. (2) La forme du dataclass `Trajectory` esquissée dans `03` ne correspondait pas à la règle « radians en aval » du projet — corrigée, avec `joint_speed` calculé à la demande plutôt que stocké. **Ajout non prévu par `03` :** une limite de courbure σ ≤ √(a_cart/κ), sans laquelle arrondir un coin ne coûterait rien. Effet de bord documenté : elle rend `corner_tolerance` sans effet sur l'accélération articulaire, dont le seul levier devient `cartesian_accel_max`. Deux tests témoins figent ces deux constats. | `03`, `08`, `README`, `09`, `01` |
| 2026-08-09 | **Audit de propagation** après clôture des 11 questions. Vérification fichier par fichier (`01`, `02`, `04`, `05`, `06`, `08`) : conforme. **Un oubli trouvé** — le § « À faire avant de coder » du `README` annonçait encore deux points durs dont un est résolu (Q5), et invitait à répondre à Q1/Q3 déjà tranchées. Section réécrite en « État des décisions », avec le détail des trois questions restées ouvertes et la raison pour laquelle aucune ne bloque le chemin critique. Checklist corrigée : `README` ajouté aux lignes Q5 et Q6, et une étape 4 générale ajoutée à la procédure. | `README`, `09` |
| 2026-08-09 | **Étape 4, première moitié : protocole et firmware simulé** (`delta/robot/protocol.py`, `delta/robot/fake.py`, tâche 8.1), 62 tests ajoutés (142 au total). **Cinq points que `05` laissait implicites ont dû être tranchés** pour que le code existe, tous propagés dans `05` et signalés par 🔧 : (1) **boutisme petit-boutiste** — les offsets étaient donnés sans l'ordre des octets, les deux implémentations auraient divergé en silence ; (2) **largeurs de champ de `STATUS`** — la somme naïve faisait 16 octets pour un total annoncé de 18, les deux manquants vont à `drapeaux` (uint16) et `seg_courant` (uint16) ; (3) **codes de `NAK`** énumérés (5 codes) ; (4) **`LEN` plafonné à 64** au lieu de 255, pour qu'un décodeur tombé sur un faux 0xA5 se resynchronise vite ; (5) **le critère qui distingue une fin de trajectoire normale d'un assèchement de buffer** — la machine d'état de `05` prévoyait les deux issues sans dire comment trancher, et la trame `SEGMENT` ne porte aucun drapeau de fin : retenu, la cadence du dernier segment exécuté, seuil 200 pas/s. **Une erreur de chiffre corrigée :** une trame `ACK` fait 8 octets et non 7 (l'octet `LEN` était oublié), donc 1 600 o/s montants et non 1 400 — dans `05` et `06`. Décidé aussi qu'une erreur de CRC en réception produit un `EVENT 0x05` et non un `NAK` (le `SEQ` d'une trame abîmée n'est pas fiable), et que toute commande acceptée est acquittée, pas seulement `SEGMENT`. | `05`, `06`, `08`, `01`, `README`, `09` |
| 2026-08-09 | **Banc 1 axe chargé : première mesure de couple, et révision des masses.** Bras de levier + masse variable ajoutés au banc (note `3.3` mise à jour). Firmware étendu (commandes `c` couple, `B` balayage d'accélération, `u`, `m`, `l`), `firmware/tools/run_bench_test.py` créé. **Mesuré :** couple de **maintien à l'arrêt** = 857 g à 110 mm, soit **0,925 N·m** en sortie / **0,093 N·m** au moteur (moteur 42BYTGH425, Vref 0,8 V, 1/8 de pas). Chute d'un bloc → courroie hors de cause ; courant inchangé → comportement normal d'un driver à découpage. **Couple utilisable en mouvement mesuré** (va-et-vient ±30°, 20 cycles, 25 RPM) : tient 300 g (0,324 N·m), décroche à 363 g (0,392 N·m) — soit **0,324 < utilisable < 0,392 N·m** en sortie. **Rapport utilisable/maintien = 0,38**, le résultat transposable de la séance : il dimensionne n'importe quel moteur candidat depuis son couple catalogue, `maintien requis = (0,0366 + 0,191 × charge_kg) / 0,38`. Vitesse et accélération éliminées comme causes (diviser l'une par 2 ou l'autre par 5,4 ne change rien, écart identique à la 2ᵉ décimale). Conséquence : **charge utile ≈ 0 g avec ce moteur**, il manque un facteur **2,1** pour les 200 g visés. **Masses révisées** : bras 150→**60 g**, paire d'avant-bras 60→**30 g**, plateau 200→**80 g** — désormais des *objectifs de conception*, la structure passant de 69 % à 39 % du budget de couple. **Relation établie :** `tau_moteur = 0,0366 + 0,191 × charge_kg`. **`payload` requalifiée en résultat**, pas en donnée d'entrée : 200 g ne tiennent que si le couple utilisable atteint 80 % du maintien. **Deux pistes fermées par la mesure** : baisser l'accélération est un mauvais levier (÷6 double le temps de cycle et ne rend que 23 % du couple — 72 % du couple est statique), et réduire la seule charge utile est un levier faible. **Rien décidé sur Q2 ni Q8** : les deux côtés du bilan restent inconnus. | `02`, `09`, notes `3.3`/`3.10`/`3.11`, `configs/delta_v1.yaml`, firmware banc |
| 2026-08-10 | **Réorganisation du dépôt, version 0.1.1.** Dossiers capitalisés passés en minuscules : `Documentations`→`documentations`, `Firmware`→`firmware`, `Simulation`→`simulation`, `ProjectTracker`→`project-tracker`. **Revient sur une décision du 2026-08-09**, où ce renommage avait été écarté comme « churn pur » — demandé explicitement par l'utilisateur pour homogénéiser la typographie du dépôt. Les 36 fichiers qui référençaient les anciens chemins ont été réécrits (docs, code, `CLAUDE.md`, hooks, `.gitignore`). **Ménage firmware :** 6 croquis sur 8 déplacés dans `firmware/_archive/` (4 diagnostics AS5147U dont la cause est trouvée, l'écho baudrate de Q4 tranchée, la rampe manuelle remplacée par la version à encodeur) ; `firmware/README.md` créé pour dire quel croquis sert à quoi. **Les croquis ne sont pas numérotés** contrairement au reste du dépôt : l'IDE Arduino impose qu'un nom de croquis commence par une lettre, un préfixe `3.9-` casserait la compilation — la table du README remplit ce rôle. **Correction `.gitignore` :** la règle `*.csv` masquait les relevés du banc alors que les `.log` passaient ; les mesures physiques sont irremplaçables, exception ajoutée. Vérifié après coup : 174 tests, `delta check` sur les deux configs, compilation du firmware. **Limite connue :** le dossier `Firmware` garde sa casse sur le disque local (verrou Windows non levable pendant la séance) ; l'index git, lui, est en minuscules — c'est lui qui fait foi au clonage. | tout le dépôt, `01`, `09`, `README`, `pyproject.toml` |
| 2026-08-10 | **Q8 TRANCHÉE — géométrie figée, déduite d'une mesure.** L1 200→**120 mm**, L2 400→**300 mm**, Rb et Re inchangés. Espace de travail r 120 / Z −315→−250 (65 mm de course, obtenu par balayage d'atteignabilité). **Charge utile 200→50 g**, non plus supposée mais *déduite* du couple utilisable mesuré. Masse de la paire d'avant-bras 30→22,5 g (∝ L2). **Contrainte assumée :** moteurs 42BYTGH425 de récupération, conservés à la demande de l'utilisateur ; la géométrie a été adaptée au moteur, et non l'inverse — un NEMA17 40 mm aurait permis de garder L1 = 200 avec une large marge. **Bilan :** 0,026 N·m requis contre 0,0326 disponibles (**20 % de marge**) ; temps de cycle **1,019 s** contre 1,100 s, la vitesse est préservée (contrainte posée par l'utilisateur). **Arbitrage L2 :** 400 mm donnait 90 mm de hauteur utile mais 8 % de marge seulement, jugé trop mince sur des masses qui ne sont que des objectifs ; 300 mm donne 65 mm et 20 %. **Deux points de vigilance :** le coin `(120 ; 0 ; −250)` ne garde que 0,2° au-delà de la marge de 3° ; et avec L1 = 120 le planificateur atteint 77 % des 2 000 °/s² de Q2, jamais mesurés — **Q2 devient plus critique qu'avant**. Périmés et non rejoués : les σ_max de `03`, l'exemple de waypoints de `04`. | `02`, `07`, `09`, `README`, `08`, `configs/delta_v1.yaml` |
| 2026-08-10 | **Kanban rattrapé sur les avancées du banc chargé.** `project-tracker/state.json` ne reflétait plus le travail fait le 2026-08-09/10 : tâches **1.8** (bilan de couple, note `3.10`), **2.2** (géométrie figée, Q8), **3.11** (corrélation position commandée/mesurée — couverte par l'essai va-et-vient sous charge, pas par le protocole `p` prévu à l'origine) et **3.13** (couple de maintien mesuré ; échauffement du driver non chiffré, accepté comme clôturé à la demande de l'utilisateur) passées à `done`. **Restent ouvertes** : 3.10 (signe `ENCODER_DIR_SIGN`, toujours à sa valeur par défaut, jamais validé explicitement) et 3.12 (accélération max avant décrochage — Q2 le dit explicitement non mesurée). 2.1 reste ouverte aussi : la précision cible n'est fixée nulle part malgré charge utile/course/cadence désormais connues. Ligne de propagation Q8 complétée (`project-tracker/state.json` n'y figurait pas). **Au passage, `README` était resté daté du 2026-08-09 et listait encore Q8 dans « ce qui reste ouvert » alors qu'elle est tranchée depuis le 2026-08-10** — section « État des décisions » corrigée (10/11 questions tranchées, Q8 déplacée vers les tranchées, Q2 seule restante). **Note créée** : [2.2-geometrie-figee.md](../notes/2.2-geometrie-figee.md), pour que la tâche 2.2 ait sa note dédiée comme toutes les autres tâches closes (1.8/3.11/3.13 pointent vers la note `3.10`, déjà existante). **Bug de hook corrigé** : `.claude/hooks/state-json-reminder.ps1` matchait encore `ProjectTracker/state.json` (ancienne casse, sans tiret) après le renommage du dossier en `project-tracker` — le hook ne se déclenchait plus depuis le 2026-08-10 et n'a signalé aucune des clôtures ci-dessus. Regex corrigée, revérifiée en se déclenchant sur l'édition suivante. | `project-tracker/state.json`, `README`, `.claude/hooks/state-json-reminder.ps1`, notes `2.2`, `09` |
| 2026-08-10 | **Q2 TRANCHÉE — accélération articulaire mesurée au banc, 9 000 °/s².** Balayage `B` (firmware `test_vitesse_accel_encodeur_delta.ino`) à 300 g/110 mm, charge proche du plafond de couple utilisable (3.10). Amplitude du balayage réduite de 70° à 30° en cours de séance (la masse ne tenait pas sur le banc au-delà). **Premier balayage grossier (pas ×1,3) trompeur** : 4 essais identiques cassant au même palier (605 733 → 787 452 pas/s², 13 037 → 16 948 °/s²) ont fait croire à un seuil net. **Un balayage fin (pas ×1,05) a révélé une dispersion d'environ 40 %** : 5 essais indépendants cassent entre 9 724 °/s² (pire cas) et 13 031 °/s² (meilleur cas), 3/5 regroupés à 11 820/12 411. La rupture reste nette à chaque essai (décrochage moteur confirmé au trait de feutre, courroie hors de cause) — c'est sa position qui varie, pas sa nature. **Valeur retenue : 9 000 °/s²**, sous le pire cas observé (marge ~8 %), décision assumée plutôt qu'optimum statistique (échantillon de 5 essais insuffisant pour caractériser la distribution). Conséquence cadence : le planificateur n'utilise que 17 % de cette limite (1 543 °/s²) contre 77 % de l'ancienne valeur d'attente — **le temps de cycle de référence (1,019 s) est confirmé, pas recalculé**. **Réserve explicite non levée** : une seule masse testée, pas de pente α_max(J), donc pas encore transposable à l'inertie réelle du robot monté (tâche 9.x). Incident en cours de séance : un balayage lancé s'est révélé impossible à interrompre depuis le PC (Ctrl-C sans effet), résolu en coupant l'alimentation 12 V directement — aucun outillage logiciel de coupure d'urgence n'existe encore côté PC (cf. Q6, câblage physique seul fiable à ce stade). | `documentations/notes/3.11`, `07`, `09`, `02`, `08`, `README`, `configs/delta_v1.yaml`, `configs/delta_bench_1axis.yaml`, `delta/cli.py`, `tools/plot_timing.py`, `project-tracker/state.json`, firmware banc |
| 2026-08-12 | **Étape 5 : le viewer** (`delta/server/`, `viewer/`, `delta sim`), 34 tests ajoutés (226 au total). Trois écarts avec `04`, tous détaillés là-bas : les graphes affichent le cycle entier avec une tête de lecture au lieu de défiler ; l'**enveloppe atteignable** est affichée à côté du cylindre déclaré (ajout non prévu, calculé par `kinematics/workspace.py::reach_envelope()`, nouveau) ; et c'est la caméra qui est redressée en Z (`camera.up`) plutôt que la scène tournée de −90°/X — la rotation reste à faire, mais sur la racine des GLTF, à l'étape 6. **Ce que la manipulation a appris :** relever `cartesian_speed_max` de 500 à 800 mm/s ne fait passer le cycle de référence que de 1,019 s à **0,979 s** (4 %) — la courbure des coins et les moteurs reprennent la main presque aussitôt, ce qui **contredit le « ~1,5× de performance disponible » qu'annonçait le `README`** (ligne corrigée). **Deux dépendances ajoutées** à `pyproject.toml` : `websockets` (extra `viewer` — sans elle uvicorn sert les fichiers mais refuse la négociation WebSocket, en silence) et `httpx` (extra `dev`, pour `fastapi.testclient`). **Un aiguillage `viewer/node_modules/three/`** de trois fichiers de redirection donne à node la résolution que le navigateur tient de l'importmap : sans lui, rien de ce qui touche à Three.js ne serait vérifiable hors d'un navigateur. `simulation/delta_robot_interactive.html` **archivé**, comme `08` le prévoyait pour cette étape. **Non couvert par les tests, et assumé : le rendu lui-même** — les tests garantissent que ce qui est dessiné est juste, pas qu'il est beau. | `04`, `08`, `09`, `README`, `pyproject.toml`, `simulation/README.md` |
| 2026-08-12 | **Tracker rattrapé sur l'étape 4.** `project-tracker/state.json` donnait encore **8.1, 8.2 et 8.3** en `todo` alors que la doc `08` les déclarait closes depuis le 2026-08-09 — les trois passent à `done`, avec la note [8.1](../notes/8.1-protocole-serie-et-streaming.md) créée pour les couvrir toutes les trois (même précédent que 1.8/3.11/3.13 pointant vers la note `3.10`). **8.4 passe à `blocked`** (et non `todo`) : le côté PC est prêt et éprouvé contre `fake.py`, mais aucun firmware n'est en face de `--port` — le tracker sait afficher cet état, il n'était simplement pas utilisé. **Phase 14 « Viewer 3D & simulation interactive » ajoutée** (tâches 14.1 à 14.6, note [14.1](../notes/14.1-viewer-3d.md)) : le viewer représentait un sous-système entier invisible du suivi. Ajoutée **en fin de liste plutôt qu'insérée à sa place chronologique**, pour ne renuméroter aucune tâche existante — tout le dossier de documentation les référence par leur numéro. Bilan : 14 phases, 84 tâches, 30 terminées (36 %), 3 bloquées (8.4, 14.5, 14.6). Au passage, les sous-commandes `delta run` / `home` / `jog` et l'approche automatique (`--approach`, `approach_program()`), écrites le 2026-08-12, sont consignées dans `08` § étape 4 et dans la note. | `project-tracker/state.json`, `project-tracker/kanban.html`, note `8.1`, `08`, `09` |
| 2026-09-03 | **`joint_speed_max: 300` VALIDÉ sur la machine assemblée** après flash de `jog_3axes` 0.6. **13 900 pas/s tenus sur les 3 axes menés de front**, soit **41 700 impulsions/s** — au-delà des 37 600 où la 0.5 s'effondrait — 5 aller-retours sans perte de pas, mouvement décrit comme parfait. La valeur ne CHANGE pas ; c'est son statut qui change : elle venait du **banc 1 axe** (tâche 3.9) et n'avait jamais valu pour le delta assemblé. Elle vaut désormais pour les deux. Conséquence directe : les 129 °/s qui allaient la remplacer auraient gravé un bug de firmware dans l'architecture, et **tous les chiffres dérivés en auraient hérité** (13 939 pas/s, les 12 545 après `safety_factor`, le seuil d'assèchement à 5 %, le cycle de référence, le budget série). Propagé dans `configs/delta_v1.yaml` (commentaire de provenance) et `02` § limits. **Reste ouvert :** `joint_accel_max` à 9 000 °/s² vient toujours du banc 1 axe et n'a pas été éprouvé séparément ici — les essais du jour ne l'ont jamais isolé de la vitesse (a ∝ v²). | `09`, `02`, `configs/delta_v1.yaml` |
| 2026-09-03 | **Le plafond de vitesse du delta était un artefact de firmware, pas une limite matérielle — `jog_3axes` 0.6.** La mise en service mesurait depuis deux séances un décrochage à partir de ~6 000 pas/s à trois axes, et `joint_speed_max: 300` allait être remplacé par **129 °/s**. **Il ne l'a pas été, et il ne doit pas l'être.** La variable réelle est le **total d'impulsions/s tous axes confondus** (seuil ~20 000), jamais la cadence par axe : *un axe seul à 12 545 pas/s est parfait, trois axes à la même cadence sautent* — même régime moteur, même courant. Écartés chacun par une mesure : alimentation (tension stable), tension de bus (**passage à 24 V sans aucun effet**), accélération (`g 0,0,-315`, moins exigeant, déjà sale), demande de couple (`delta/dynamics/torque.py` : 41 % du budget = propre à 6 000, 42 % = sale à 9 000), axe ou driver faible (les trois bons seuls). **Cause :** `serviceJog()` servait les trois axes l'un APRÈS l'autre, chacun payant impulsion (~11 µs) et calcul de délai (~17 µs) avant le suivant ; l'axe servi en dernier arrivait ~28 µs après le premier pour une échéance identique, quand l'intervalle nominal à 12 545 pas/s ne fait que 80 µs. **Piège de méthode à retenir :** la durée totale est AVEUGLE à cette panne — `nextStepUs += c` avance depuis l'échéance *prévue*, donc la boucle rattrape et le total reste nominal même à 37 600 imp/s où la gigue simulée atteint 11 ms. Une première conclusion « l'Uno est hors de cause », tirée d'un écart de durée de 0 %, était fausse. **Correction (0.6), sans toucher à la suite des délais :** impulsions groupées par **une seule écriture de PORTD** (STEP sur D2/D3/D4 = PD2/PD3/PD4, donc plus de mise en file), et `nextDelay` en **16 bits sur chemin rapide** gardé par `c < 16384 && den < 16384` — le 16 bits inconditionnel serait faux, `c0` atteint 191 000 µs à 200 pas/s sur 4 000 pas. Gigue simulée à 3 axes / 27 000 imp/s : **67 % de l'intervalle → 16 %**. **Vérifications :** `tools/sim_jog_firmware.py` rejoue les deux arithmétiques côte à côte (110 combinaisons, 288 550 pas, suites identiques, aucun débordement) et simule la boucle ; compilation propre (`--warnings all`, 5 336 o / 16 %, 383 o RAM) ; l'ELF lie bien `__udivmodhi4`, absent de la 0.5. **Non fait :** rien ne mesure la gigue sur le matériel réel — il faudrait que le firmware rapporte l'intervalle max observé. La 0.6 n'est pas encore flashée. | `09`, `Firmware/jog_3axes/`, `tools/sim_jog_firmware.py`, `tools/jog_console.py` |
| 2026-09-03 | **8.4 FAITE — le pick-and-place de référence tourne sur la machine, à vitesse pleine.** Bloquée depuis le 2026-08-12 faute de firmware en face de `--port`. Montée progressive de `traj 0.2` à **`traj 1`**, robot à vide, sans perte de pas. C'est le premier bout-en-bout complet du projet : YAML → cinématique inverse → planification → profil → segments → liaison série → interruption → moteurs. **Deux tâches se referment au passage.** **7.3** (profil trapézoïdal sur segment coordonné) est **résolue autrement que prévu, et c'est une décision d'architecture** : le profil est calculé côté PC (`motion/timing.py`, passe avant/arrière) et arrive au firmware déjà échantillonné en segments de durée imposée — le firmware n'a aucune rampe à calculer, il exécute la durée qu'on lui donne. C'est précisément ce qui permet à `motion.validate()` de vérifier *a posteriori* une trajectoire que le firmware ne peut plus altérer ; le jog, lui, garde sa rampe embarquée (Austin) parce qu'il n'a pas de planificateur en amont. **9.1** (première mise sous tension) est faite, avec une réserve qui n'est pas cosmétique : **il n'existe toujours aucun arrêt d'urgence**, ni matériel (Q6, câblage non fait) ni logiciel — la seule coupure fiable reste le 12 V débranché à la main, exactement la situation déjà rencontrée le 2026-08-10 quand un balayage s'est révélé impossible à interrompre depuis le PC. **Ce que ça ne démontre pas :** le robot est à vide (charge utile 50 g jamais portée), rien ne mesure la gigue sur le matériel, et la position affichée reste la position *commandée* — c'est le retour au repère à l'œil qui juge, pas le firmware. | `09`, `08`, `project-tracker/state.json` |
| 2026-09-03 | **`segment_3axes` 0.7 flashe et valide sur le materiel ; `traj` ajoutee a `jog_console`.** Premier firmware de trajectoire a tourner sur la carte. **Poignee de main** : protocole 1, firmware 0.7, 3 axes, buffer 32. **Test sans mouvement** (32 segments d'attente, dont 12 de 50 ms pour exercer le decoupage `pendingUs` > 30 ms) : `SET_POS` ouvre bien `READY`, buffer a 100 %, 0 erreur CRC, fin propre en `READY` sans fausse alerte d'assechement. **Base de temps mesuree exacte** : l'ecart est FIXE a ~62 ms sur 0,2 / 0,8 / 1,6 / 3,2 s -- aucune derive proportionnelle, ce qui confirme la correction de `armTimer` (si `TCNT1 = 0` etait reste, c'est le POURCENTAGE qui serait constant, pas les millisecondes). **Premier mouvement reel** : aller-retour de 200 pas/axe (4,3 deg) a 840 pas/s, position commandee exacte dans les deux sens, 0 CRC. **Decouverte qui change la procedure : le reset DTR n'est pas contournable.** Ouvrir le port sans armer DTR (`dtr = False` pose avant `open()`) laisse quand meme la carte repondre `BOOT` -- teste contre une ouverture normale, resultat identique. Donc **tout nouveau processus redemarre l'Uno et relache les moteurs**, et `delta run --zero-here` declare l'origine APRES l'affaissement des bras : le repere est faux et tout ce qui suit raisonne dedans. La seule sequence correcte garde le port ouvert, d'ou la commande **`traj [v]`** ajoutee a `tools/jog_console.py` : on se gare au jog, on pose le zero avec `z`, on lance -- sans reset entre les deux. Elle verifie les butees sur TOUTE la trajectoire (pas seulement aux extremites, et en pas depuis le zero declare, qui peut ne pas etre celui que la config suppose), reprend le bridage d'approche de `delta run`, et demande confirmation en affichant le debattement. `delta run --zero-here` reste valable quand les bras ne bougent pas au relachement, ce qui n'est pas verifie. | `09`, `tools/jog_console.py`, `Firmware/segment_3axes/` |
| 2026-09-03 | **`segment_3axes` recale sur `jog_3axes` 0.6.** Le croquis de trajectoire avait été écrit dans la journée en copiant le jog de la **0.5** — la version dont le diagnostic du soir a montré qu'elle saute à trois axes. Trois corrections. (1) **Portage du jog 0.6** : impulsions groupées en une écriture de PORTD et `nextDelay` en 16 bits sur chemin rapide. Le bloc est un portage, pas une réécriture : il doit rester identique à `jog_3axes.ino` de même version. Une nuance ajoutée au passage — le commentaire de la 0.6 affirme que « aucune interruption n'écrit PORTD », ce qui est vrai dans `jog_3axes` et **faux ici** (l'ISR de Timer1 l'écrit) ; c'est sans danger parce que jog et segments ne tournent jamais ensemble, mais c'est une garantie d'état, pas de code. (2) **`armTimer` ne remet plus `TCNT1` à zéro.** Même leçon que la gigue, appliquée à l'ISR : en CTC le matériel remet le compteur à zéro au dépassement, donc à l'entrée dans l'ISR `TCNT1` compte déjà la latence d'entrée. L'écraser la **jetait** — chaque pas partait avec ce retard et le retard s'accumulait, soit ~3,5 % de dérive à 7 000 pas/s pour 5 µs de latence. En la laissant courir, l'échéance devient absolue et se rattrape, comme `nextStepUs += c`. Garde ajoutée : programmer `OCR1A` dans le passé ne déclenche rien en CTC et coûterait un tour complet du compteur, soit 32 ms de trou. `armFirstSegment` reste le seul endroit autorisé à écrire `TCNT1` — il n'y a rien à rattraper au départ. (3) **Version 0.7 et non 0.6** : la numérotation est une seule ligne pour tous les croquis, et `jog_3axes` occupe la 0.6. **Compilation** : 7 340 o de flash (22 %), 685 o de RAM (33 %), zéro avertissement. `tools/sim_segment_firmware.py` rapporte désormais le **taux d'ISR** et le total d'impulsions/s — la variable du diagnostic — et dit explicitement qu'il ne voit pas la gigue. Différence d'architecture qui compte : ici le coût est payé **par passage d'interruption**, pas par impulsion (les trois axes dus partent dans une seule écriture), donc un tick à trois impulsions coûte le prix d'un tick à une seule ; la trajectoire de référence à `--speed 1.0` demande 7 246 ISR/s de pointe pour 9 157 impulsions au total. | `09`, `Firmware/segment_3axes/`, `tools/sim_segment_firmware.py`, `delta/cli.py` |
| 2026-09-03 | **`segment_3axes` compilé, et l'approche bridée.** Deux corrections le jour même. (1) **Le firmware compile** : `arduino-cli` n'est pas dans le PATH mais l'IDE Arduino en embarque un (`…/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe`) et le cœur AVR est installé — 7 114 o de flash (22 %), **685 o de RAM (33 %)**, zéro avertissement du croquis avec `--warnings all`. La note « pas de chaîne Arduino sur ce poste » était fausse ; la simulation Python reste nécessaire (elle voit l'arithmétique, pas la syntaxe) mais elle n'est plus le seul filet. (2) **`delta run --approach` bridait l'approche à la cadence de la trajectoire.** `approach_program` refuse de se brider elle-même, et sa docstring demande « une raison nouvelle » avant d'y toucher : la mise en service du 2026-09-03 en est une. **Attention à la justification, elle a changé dans la journée :** l'argument initial (« le simultané décroche bien avant l'axe isolé ») s'appuyait sur le plafond de ~6 000 pas/s, **réfuté le soir même** — la machine tient 13 900 pas/s à trois axes une fois la gigue du jog corrigée. Le bridage reste, mais comme garde de **prévisibilité** pendant la mise en service, pas comme garde de sécurité : quand on tape `--speed 0.3` pour y aller prudemment, on n'attend pas que le premier mouvement de la séance parte à 1,7 fois la pointe de la trajectoire qu'on voulait essayer. Il perdra sa raison d'être une fois la mise en service finie. Le point-à-point est assez long pour atteindre ce plafond quand la trajectoire, elle, reste bridée par ses contraintes cartésiennes : à `--speed 0.6` l'approche pointait à **7 560 pas/s pour une trajectoire à 4 329**. `--speed` était donc un mauvais bouton unique, et le premier mouvement de la séance aurait été le plus violent — celui qu'on n'essayait même pas. Le bridage vit dans `cmd_run` et non dans `approach_program` : il est propre à `run`, la fonction garde son contrat général. | `09`, `delta/cli.py`, `tools/sim_segment_firmware.py`, `firmware/README.md` |
| 2026-09-03 | **Firmware de trajectoire écrit : `Firmware/segment_3axes`** (tâches 7.2 et 7.4). Génération de pas par **interruption de Timer1** (CTC, prescaler 8, 0,5 µs de résolution) et non plus par `loop()` : à 300 °/s l'axe le plus rapide demande un pas toutes les 72 µs, et décoder une trame en coûte plus. Interpolation **Bresenham 3D**, plus un second Bresenham sur le **temps** — sans lui chaque segment perdrait jusqu'à `curN` µs et une trajectoire de 200 segments dériverait de son horaire. Buffer de 32 segments (256 o sur les 2 048 de l'Uno), file circulaire à un producteur (`loop`) et un consommateur (l'ISR). **Trois décisions prises pour que le code existe, toutes propagées dans `05` :** (1) **`SET_POS` mène en `READY`**, y compris depuis `ALARM` — le schéma d'état ne donnait que `HOMING` comme chemin, or les fins de course de Q9 ne sont pas montées : `READY` était inatteignable et *aucune trajectoire ne pouvait tourner*. Aligné dans `fake.py`. (2) **`HOLD` et `ABORT` mode 0 s'arrêtent à la fin du segment courant**, sans rampe — personne ne calculait la « décélération contrôlée » annoncée ; l'état d'arrivée (`READY`/`HOLD` ou `ALARM`) dépend de la vitesse que portait le segment coupé, même critère que l'assèchement. (3) La position est engagée **pas à pas** pendant une trajectoire, alors que le `JOG` l'engage dès l'acceptation. **Écart signalé et NON tranché :** sur un assèchement à vitesse non nulle le firmware répond `ALARM` là où `05` et `fake.py` disent `HOLD` ; leur raisonnement suppose la rampe qui n'existe pas, mais le PC traite l'évènement comme fatal dans les deux cas, donc rien n'a été aligné de force. **Croquis compilé le jour même** (voir l'entrée suivante) ; son arithmétique entière est en outre validée par `tools/sim_segment_firmware.py`, qui la rejoue avec les mêmes largeurs d'entiers sur des programmes issus de `to_steps` — pas déposés exacts, durées exactes à la microseconde, aucun débordement, intervalle le plus court 119 µs (pire trajectoire essayée) pour ~20 µs d'ISR estimés, plus 8 cas limites (`--selftest`) couvrant les segments d'attente et le découpage des échéances > 30 ms. **Côté PC :** `delta run --zero-here` ajouté — ouvrir le port fait basculer DTR donc redémarre l'Uno, donc un zéro posé dans une autre session ne survit pas ; et `cmd_run` n'alimentait jamais les moteurs. Chaîne complète vérifiée de bout en bout contre `fake.py` (approche + 203 segments). **Ce qui reste avant le matériel :** rien n'est compilé, `stop_rate` et `FLAG_JOG_ACTIVE` sont des valeurs miroir, et 7.3/7.5/7.6/7.7 restent ouvertes (`HOME` et `GRIPPER` sont refusés par un `NAK` explicite). | `05`, `09`, `delta/cli.py`, `delta/robot/fake.py`, `Firmware/segment_3axes/`, `firmware/README.md`, `tools/sim_segment_firmware.py`, `project-tracker/state.json` |
| 2026-08-09 | **Étape 4 terminée : `stepgen`, `transport`, `client`, `bench_stream`** (tâches 8.2 et 8.3), 62 tests ajoutés (174 au total). **Le point 🟠 de `06` est levé** : occupation minimale du buffer mesurée à **94 %** sur ce PC (69 % avec une pause de 50 ms injectée), pour un seuil d'alerte à 50 %. `transport.py` validé contre du matériel réel (Uno + CH340 sur COM5, sketch d'écho déjà flashé) : 200 trames `SEGMENT` en aller-retour sans erreur de CRC, 100 000 octets à 23 271 o/s — cohérent avec la mesure de Q4. **Quatre décisions prises et propagées dans `05` :** (1) assèchement de buffer → on abandonne proprement en v1, on ne reprend pas (reprendre voudrait dire exécuter une rampe que `validate()` n'a jamais vue) ; (2) segment perdu ou `ACK` abîmé → arrêt du mouvement, avec la limite assumée qu'on ne sait pas distinguer les deux cas ; (3) le contrôle de flux a besoin d'une **sonde** — le pseudo-code de `05` se bloquait en régime établi, buffer plein et rien en vol, faute d'`ACK` pour apprendre qu'une place s'était libérée ; (4) `--speed` s'applique en étirant les durées dans `stepgen`, sans toucher aux pas. **Deux corrections de chiffres :** le seuil fin-propre/assèchement passe de 200 pas/s à 5 % de la vitesse max — à 200, le dernier segment d'une trajectoire (1 pas minimum sur 5 ms) déclenchait une fausse alerte à *chaque* mouvement complet ; et `stepgen` fusionne désormais le résidu d'échantillonnage final (1 488 µs sur la trajectoire de référence). **Correction dans `03` :** le regroupement des segments immobiles ne les fond plus dans le mouvement suivant, ce qui l'étalait sur l'attente. **Piège d'instrumentation à retenir :** l'indicateur d'occupation du buffer mesurait le mauvais moment deux fois (minimum au lieu de maximum d'emplacements libres, et vidange finale comptée) — une pause délibérée de 50 ms passait inaperçue, le chiffre semblait excellent et ne mesurait rien. **Non fait, hors périmètre de l'étape :** `delta run`/`home`/`jog`, et le mouvement d'approche vers le point de départ d'une trajectoire (`client.run()` refuse si la position ne correspond pas). | `05`, `06`, `03`, `02`, `01`, `08`, `README`, `09` |
| 2026-09-04 | **14.6 FAITE — le viewer pilote le robot.** Poser ses points et cliquer « envoyer » suffit désormais : `delta/server/pilot.py` (nouveau) + un panneau dans `viewer/`. **Trois contraintes ont dicté la forme**, aucune n'est un choix de confort. (1) **Le port s'ouvre une fois et reste ouvert** — l'ouvrir bascule DTR, redémarre l'Uno, relâche les moteurs et efface l'origine posée à la main (pas de fins de course, Q9). Un bouton qui appellerait `delta run` en sous-processus reproduirait exactement le bug contourné le 2026-09-03. Conséquence : **le pilote vit sur `app.state`, pas sur la session WebSocket** — recharger l'onglet ne coûte pas la mise en service ; et **le jog et la pose du zéro sont dans le navigateur**, sinon parquer les bras obligerait à sortir du viewer, donc à rouvrir le port. (2) **`RobotClient.run()` bloque** plusieurs secondes : un fil dédié possède le client, une file de commandes l'alimente, une file sortante remonte état / avancement / rapport, et la WebSocket fait tourner **deux tâches** (réception + poussée) au lieu d'une boucle question/réponse. (3) **Il n'y a pas de bouton pause, et c'est une décision.** `HOLD` comme `ABORT` s'arrêtent à la fin du segment courant et passent en `ALARM` au-delà de **627 pas/s** (`finishRun`) ; une trajectoire en régime tourne à ~13 900 pas/s. Un « pause » serait un « perds ton origine » qui ment sur son nom — un seul **ARRÊT** rouge, et le panneau écrit ce qu'il coûte. **Ajouts au noyau :** `run(control=...)`, seule façon d'arrêter sans écrire sur le port depuis un autre fil (`RunReport.aborted` / `.end_state`) ; `RobotClient.wait_jog_done` et `motion.check_step_limits` **extraits de `jog_console`** plutôt que recopiés — une attente de jog et une garde de butées en double auraient fini par diverger sur la seule machine capable de les départager. **Garde ajoutée :** la géométrie n'est plus réglable en direct robot branché (le zéro posé se rapporte à des repères physiques). **Ce que le panneau ne prétend pas :** `check_step_limits` compare des pas à des butées ; elle ne rattrape **pas** un zéro déclaré au mauvais endroit, seul l'œil le fait. 24 tests ajoutés (255 au total). | `04`, `05`, `01`, `08`, `09`, `delta/server/pilot.py`, `delta/server/messages.py`, `delta/server/app.py`, `delta/robot/client.py`, `delta/motion/stepgen.py`, `tools/jog_console.py`, `viewer/index.html`, `viewer/src/robot-panel.js`, `viewer/src/main.js`, `project-tracker/state.json` |
| 2026-09-04 | **Défaut trouvé en faisant tourner l'application, pas en relisant : le pilote diffuse, il ne distribue pas.** Sa file sortante était unique ; deux auditeurs qui la vidaient (un onglet ouvert par `delta sim`, plus un script de pilotage à côté) se partageaient les messages au hasard de qui passait le premier. Symptôme : silence total côté script, et le fil du pilote **soupçonné à tort d'être mort** — il tournait, la trajectoire s'est exécutée jusqu'au bout. Corrigé par une file **par abonné** (`Pilot.subscribe` / `unsubscribe`, `drain(sub)`), bornée à 2 000 messages pour qu'un onglet figé ne fasse enfler ni la mémoire ni le fil qui parle au robot. Trois tests ajoutés, 258 au total. | `04`, `09`, `delta/server/pilot.py`, `delta/server/app.py`, `tests/test_pilot.py` |
| 2026-09-04 | **Le viewer suit le robot en temps réel** (suite de 14.6, après le premier essai réussi sur la machine). Quand une trajectoire part, le robot dessiné la joue **en même temps que le vrai**. Horloge de référence : celle du PC, qui alimente aussi le port série ; tête de lecture à 15 Hz **ancrée sur le passage réel en `RUNNING`** et non sur l'appel à `run()` — entre les deux il y a le premier remplissage du buffer, ~105 ms à 250 000 bauds, soit plus que l'écart qu'on cherche à respecter. L'approche est envoyée avec son chemin (elle n'est pas à l'écran) ; **la trajectoire ne l'est pas** — elle est déjà affichée, et la renvoyer ouvrirait un second chemin entre le plan et l'écran. Le décalage résiduel est l'exécution firmware, **~62 ms fixes mesurés en 8.4**, délibérément non compensés. **Défaut de fond trouvé en mesurant, pas en relisant :** la boucle de remplissage de `RobotClient.run()` tournait à vide sans jamais relâcher le GIL ; invisible tant que personne ne partageait le processus, elle affamait la boucle asyncio du serveur — poussée vers le navigateur toutes les **190 à 340 ms par rafales**, contre 60 ms dès que `_wait_until_done` prenait le relais (elle dort, donc relâche). Corrigé par un `sleep` **conditionné à `_poll_sleep`, nul par défaut** : `delta run` et `jog_console` gardent la boucle exacte qui a tenu 94 % sur la machine. Vérifié : `bench_stream` toujours à 94 %, pilote à 94 %, livraison passée à 60-66 ms (médiane 63). 5 tests ajoutés, 263 au total. | `04`, `09`, `delta/robot/client.py`, `delta/server/pilot.py`, `viewer/src/playback.js`, `viewer/src/main.js`, `tests/test_pilot.py`, `project-tracker/state.json` |
| 2026-09-04 | **Mise en page du viewer cassée en plein écran, corrigée.** Les deux `<canvas>` (scène 3D et graphes) avaient `height: 100%` dans une ligne de grille **implicite donc `auto`** : la hauteur ne se résolvait pas et ils retombaient sur leur **ratio intrinsèque 2:1**, si bien que leur hauteur suivait la LARGEUR de la fenêtre. Mesuré à 1920 : graphes de **474 px** dans un bandeau de 190, barre de transport (lecture, réglette, état du lien) rejetée **286 px sous le bas de l'écran** ; à 3440, le canevas 3D réclamait 1518 px pour une fenêtre de 1348. Invisible en petite fenêtre — **le défaut grandissait avec l'écran**, d'où sa survie à la recette du 2026-08-12. Corrigé par `grid-template-rows: 1fr auto` sur `#bottom` et en sortant les deux canevas du flux (`position: absolute; inset: 0`), leur taille venant alors d'un parent positionné donc défini. Vérifié à 1366, 1920 et 3440 : la hauteur de défilement du document égale exactement celle de la fenêtre. **Méthode :** capture et mesure du DOM en Edge sans interface — le défaut ne se voyait pas dans le code, seulement à l'écran. | `04`, `09`, `viewer/index.html` |
| 2026-09-04 | **Point projet : le kanban rattrape la machine.** Le tracker décrivait encore un projet sans robot alors que le delta est assemblé et rejoue une trajectoire — 23 tâches réécrites, 51 des 84 closes (61 %). Passées en terminé sur la foi de la machine en service : la CAO (**4.2 à 4.5**, **4.8**), toute la fabrication (**5.1 à 5.5**), le câblage et les contrôles par axe (**6.1**, **6.4**, **6.5**), la première mise sous tension (**9.1**), le budget CPU/RAM de l'Uno (**2.4** : 685 o de RAM sur 2 048, 13 900 pas/s à trois axes, plafond de gigue vers 20 000 imp/s tous axes confondus), et **7.1** — dont l'intention est remplie mais **autrement** : le banc 3 moteurs à vide n'a jamais existé, les trois axes ont été menés de front directement sur le robot. **Restent ouvertes, et ce sont elles qui bloquent maintenant :** les fins de course (**4.6**, **6.2**) — sans elles pas de homing (7.5) ni de zéro machine (9.2), donc une origine posée à la main qu'une ouverture de port suffit à perdre ; la **chaîne d'arrêt d'urgence** (**6.3**, Q6), toujours câblée sur RST, qui ne coupe pas la puissance d'une machine tournant désormais à 300 °/s ; et la **garde d'angle embarquée** (**7.6**), déclarée dans le firmware (`EV_SOFT_LIMIT`) mais jamais émise — elle n'existe que côté PC. **Documents remis d'accord avec la réalité** : `README` racine (« ce qui n'existe pas encore » et « ce qui bloque » parlaient encore de la CAO et du firmware), `README` du dossier (l'étape 7 n'attend plus rien, 263 tests), `08` (la phase 4 n'est plus en todo : c'est l'export qui manque), `07` (Q7, même correction), `03` (la tâche 1.7 y était encore annoncée comme inexistante). | `09`, `08`, `07`, `03`, `README` (×2), `project-tracker/` |
