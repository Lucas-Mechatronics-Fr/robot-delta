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
| Q2 | Accélération articulaire max | 🔴 ouverte | — | — |
| Q3 | Streaming ou autonome | ✅ tranchée | 2026-08-08 | Streaming |
| Q4 | 250 000 baud accepté | ✅ tranchée | 2026-08-09 | Confirmé : pont CH340, zéro erreur sur 100 000 octets au test d'écho |
| Q5 | Pince tout-ou-rien ou proportionnelle | ✅ tranchée | 2026-08-08 | Tout-ou-rien, module Grove — Electromagnet v1.1, broche D12 |
| Q6 | E-stop coupe la puissance | 🟠 principe tranché, dimensionnement ouvert | 2026-08-08 | Champignon + coupure physique du 12 V ; interrupteur vs contacteur en attente de la mesure de courant réelle (tâche 2.5) |
| Q7 | CAO exportée par pièce mobile | ✅ tranchée | 2026-08-08 | Onshape, export GLTF direct (pas de STEP) ; modèle pas encore fait, un bras d'abord puis dupliqué ×3 ; visserie exclue |
| Q8 | Géométrie figée | 🟢 ouverte | — | — |
| Q9 | Type de fin de course | ✅ tranchée | 2026-08-09 | Contacteurs mécaniques, NF, anti-rebond logiciel |
| Q10 | Orientation de l'effecteur | ✅ tranchée | 2026-08-09 | Non pour la v1 ; candidat v2 avec changement de microcontrôleur |
| Q11 | PC cible, empaquetage | ✅ tranchée | 2026-08-09 | Windows uniquement, installation Python (pas de PyInstaller) |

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
| `06` | L74–80 (débit série) | 2 600 / 1 400 o/s, occupation |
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
| `02` | L140–141 (valeurs dérivées) | longueur bras tendu |
| `07` | Q8 | les valeurs + le cahier des charges 2.1 qui les justifie |

**Peu contagieux** — c'est exactement le but du fichier de configuration. Aucun chiffre de `06` ne dépend de la géométrie (le budget CPU dépend du rapport de réduction, pas des longueurs).

En revanche, **tout résultat déjà calculé devient caduc** : temps de cycle, courbes σ_max, figures de `Simulation/*.png`. À rejouer.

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
| **13 939 pas/s** (Vmax) | Q1 × 50 RPM (note 3.9) | `02` L136,146 · `05` L84 · `06` L24,28,31,45 · `08` L40 |
| **46,465 pas/°** | Q1 | `02` L134–140 · `08` L40 |
| **16 727 pas/tour sortie** | Q1 | `02` L133 |
| **2 000 °/s²** (provisoire) | Q2 | `02` L79 · `07` L29 · `08` § étape 3 · `configs/delta_v1.yaml` · `delta/cli.py` (avertissement) |
| **~830 °/s²** (seuil de refus) | mesuré à l'implémentation de l'étape 3 | `08` § étape 3 · `09` § Q2 |
| **1,100 s** (cycle de référence) | `delta plan`, provisoire (Q2) | `README` L5 · `08` § étape 3 |
| **97 %** (part du trajet bridée par le plafond cartésien) | `delta plan` | `README` L5 · `08` § étape 3 |
| **1 mm** (`corner_tolerance`) | choix de conception | `02` · `03` § limite de courbure · `configs/delta_v1.yaml` |
| **250 000 baud** | Q4 | `02` L111 · `05` L90,164 · `06` L13,76–91 · `07` L64–68 |
| **5 ms** (`sample_period_ms`) | choix de conception | `02` L103,163 · `04` L129 · `05` L84,181,190 · `06` L97 · `README` L98 |
| **32 emplacements** (`buffer_slots`) | RAM de l'Uno | `02` L112 · `05` L191,241 · `06` § RAM |
| **160 ms** (réserve) | 32 × 5 ms | `05` L181,183 · `06` L14,95,97 |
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
| 2026-08-08 | Q6 : principe acté (champignon + coupure physique du 12 V). Dimensionnement du contact laissé ouvert — courant mesuré au banc (~0,2-0,3 A/moteur) en écart avec l'estimation initiale (4-6 A pour 3 moteurs), à vérifier avant de commander (tâche 2.5). Tâche 6.3 du suivi de projet marquée prioritaire avec cette note. | `07`, `06`, `09`, `ProjectTracker/state.json` |
| 2026-08-08 | Q7 tranchée : Onshape, export GLTF direct — le pipeline STEP→GLB (`tools/convert_cad.py`, voies A/B) devient inutile pour ce projet. Modèle pas encore réalisé : un bras d'abord (4.2), export pour valider le pipeline, puis duplication ×3. Visserie exclue de l'export. | `07`, `04`, `08`, `09`, `ProjectTracker/state.json` |
| 2026-08-09 | Q9 tranchée : fins de course mécaniques, contact NF, anti-rebond logiciel (D9/D10/D11 non filtrées matériellement par le shield). Séquence de homing en trois temps confirmée inchangée. | `07`, `05`, `06`, `09` |
| 2026-08-09 | Q10 tranchée : non pour la v1 (rien à changer, hypothèse déjà en place). Noté comme candidat v2, à l'occasion d'un changement de microcontrôleur — lié à la section « seuil de changement de carte » de `06`. | `07`, `06`, `09` |
| 2026-08-09 | Q11 tranchée : Windows uniquement, installation Python (pas de PyInstaller). Au passage, correction d'un oubli de la propagation Q7 : `01-arborescence.md` citait encore `cadquery`/`pythonocc-core` comme dépendance pour `tools/convert_cad.py`, alors que Q7 avait déjà rendu cet outil inutile pour ce projet — mis à jour. | `07`, `06`, `01`, `09` |
| 2026-08-09 | **Rangement du dépôt.** `__pycache__/` racine obsolète supprimé. `Simulation/` archivé : les deux `.py` d'origine déplacés dans `_archive/` (l'étape 2 étant faite) + `Simulation/README.md` créé — le dossier contenait une seconde implémentation non signalée de la cinématique, exactement le risque que l'architecture cherche à éviter. Le brochage du shield déplacé dans `Documentations/refs/` (place pour les futures datasheets), renommé sans espaces. Incohérence corrigée : `assets.enabled` valait `true` dans `02` et `false` dans le YAML réel. Non fait volontairement : renommer les dossiers capitalisés en minuscules (churn pur), fusionner `Firmware/tools/` avec le `tools/` racine (rôles différents, désormais documenté dans `01`). | `01`, `02`, `08`, `09`, notes 1.1/1.3/1.4/1.5/3.1/3.2, `Simulation/README.md` |
| 2026-08-09 | **Préparation de la première mise sous git.** Version figée à `0.1.0`, `README.md` racine créé. Suppression des figures et captures (4,8 Mo) : notes 1.4, 1.5, 1.6 mises à jour, `08` corrigé (il annonçait « conservés »). `graphify-out/` exclu en entier du dépôt — régénérable par `graphify update .`, et versionné il ne produisait que du bruit dans les diffs. | `README`, `08`, `09`, notes 1.4/1.5/1.6, `.gitignore` |
| 2026-08-09 | **Étapes 1 et 2 implémentées** (`delta/config`, `delta/kinematics`) + bilan de couple (`delta/dynamics`, tâche 1.8), 49 tests. Ajout d'un bloc `masses` à la configuration (utilisé uniquement par le bilan de couple) et d'un champ `transmission.efficiency` — à reporter dans `02`. Ajout d'un module `delta/dynamics/` non prévu par `01`. scipy retiré des dépendances : la FK utilise une trilatération analytique. | `02`, `01`, `09` |
| 2026-08-09 | **Correction de fond dans `03` et `02` après mesure.** Le document `03` affirmait que le rapport vitesse cartésienne / vitesse moteur varie « d'un ordre de grandeur » et que le bord de l'espace de travail est toujours plus contraignant. **Les deux sont faux** sur cette géométrie : rapport mesuré 2,8 dans le volume déclaré, et σ_max n'est pas monotone avec le rayon (maximum vers r ≈ 80 mm). Corollaire plus important : σ_max ne descend jamais sous 745 mm/s alors que `cartesian_speed_max` vaut 500 — **c'est le plafond de confort qui bride partout, pas les moteurs**, l'inverse de ce qu'annonçait `02`. Chiffres mesurés insérés dans `03`, avertissement ajouté dans `02`, test témoin `test_cartesian_ceiling_is_currently_the_binding_limit` créé pour alerter si ça change. Ligne « accélération max en pas/s² » de `02` complétée (brute + après `safety_factor`), le code affichant les deux. | `03`, `02`, `09` |
| 2026-08-09 | Q4 tranchée : 250 000 baud confirmé sur le matériel réel. Pont USB-série identifié comme CH340 (VID:PID `1A86:7523`, COM5). Test d'écho (`echo_test_baudrate.ino` flashé via `arduino-cli`, `test_baudrate_250000.py`) : 100 000 octets envoyés, zéro erreur, 23 285 o/s effectifs. Pas de repli à 115 200 nécessaire. | `07`, `02`, `06`, `README`, `09` |
| 2026-08-09 | **Étape 3 implémentée** (`delta/motion/`, tâche 1.7) : `path` (segments, arcs, arrondi des coins), `limits` (σ_max(s)), `timing` (passe avant/arrière), `trajectory` (objet validé), `delta plan`, `tools/plot_timing.py`. 31 tests ajoutés (80 au total). **Premier temps de cycle : 1,100 s** sur le pick-and-place de référence. **Deux corrections de fond dans `03` :** (1) la simplification « ignorer `g'(s)·σ²` » y était annoncée *conservatrice* — c'est **faux**, elle rend le plan **optimiste** (13 600 °/s² mesurés pour une limite de 2 000, avec des plafonds cartésiens larges) ; le garde-fou réel est le contrôle a posteriori `validate()` sur les échantillons, pas l'algorithme. (2) La forme du dataclass `Trajectory` esquissée dans `03` ne correspondait pas à la règle « radians en aval » du projet — corrigée, avec `joint_speed` calculé à la demande plutôt que stocké. **Ajout non prévu par `03` :** une limite de courbure σ ≤ √(a_cart/κ), sans laquelle arrondir un coin ne coûterait rien. Effet de bord documenté : elle rend `corner_tolerance` sans effet sur l'accélération articulaire, dont le seul levier devient `cartesian_accel_max`. Deux tests témoins figent ces deux constats. | `03`, `08`, `README`, `09`, `01` |
| 2026-08-09 | **Audit de propagation** après clôture des 11 questions. Vérification fichier par fichier (`01`, `02`, `04`, `05`, `06`, `08`) : conforme. **Un oubli trouvé** — le § « À faire avant de coder » du `README` annonçait encore deux points durs dont un est résolu (Q5), et invitait à répondre à Q1/Q3 déjà tranchées. Section réécrite en « État des décisions », avec le détail des trois questions restées ouvertes et la raison pour laquelle aucune ne bloque le chemin critique. Checklist corrigée : `README` ajouté aux lignes Q5 et Q6, et une étape 4 générale ajoutée à la procédure. | `README`, `09` |
