# 04 — Simulation et viewer 3D

Retour au [README](README.md).

C'est le deuxième point de la demande : poser des points de passage, prévisualiser la trajectoire avec les bonnes vitesses, et intégrer un modèle 3D pour l'esthétique.

> **✅ Implémenté le 2026-08-12** (étape 5 du [plan de migration](08-plan-de-migration.md)) : `delta/server/` + `viewer/`, lancés par `delta sim configs/delta_v1.yaml`. Saisie numérique des points, validation à la frappe par le port JS de l'IK, lecture à l'horloge murale, tube coloré par la vitesse, graphes d'angles et de vitesses, réglages en direct. 34 tests (24 côté serveur, 10 sous node).
>
> **Pas encore fait, et c'est voulu :** le placement à la souris (`TransformControls`) et le chargement GLTF sont l'**étape 6** ; le pilotage du robot depuis le viewer (`robot_cmd`) est l'**étape 7**, bloquée par le firmware 3 axes. Les trois sont câblés en refus explicite plutôt qu'en boutons morts.
>
> Les écarts entre ce document et ce qui a été écrit sont listés à la fin, dans « [Ce que l'implémentation a changé](#ce-que-limplémentation-a-changé) ».

---

## Pourquoi abandonner le rendu maison

L'existant (`simulation/delta_robot_interactive.html`) fait sa propre projection 3D → 2D en canvas, à la main (`project()`, `toScreen()`, `drawLine3D()`…). C'est un beau travail et ça a rendu service, mais ça s'arrête là :

| Besoin | Rendu maison | Three.js |
|---|---|---|
| Afficher des lignes et des triangles | ✅ ok | ✅ |
| Charger un modèle GLTF | ❌ à écrire entièrement (parseur binaire, matériaux, hiérarchie) | ✅ `GLTFLoader` |
| Attraper un point à la souris en 3D | ❌ inversion de projection à écrire à la main | ✅ `Raycaster` |
| Déplacer un point avec des poignées | ❌ plusieurs centaines de lignes délicates | ✅ `TransformControls` |
| Éclairage, ombres, matériaux | ❌ hors de portée raisonnable | ✅ natif |
| Tri de profondeur correct | ⚠️ tri par centroïde, faux dès que les objets s'interpénètrent | ✅ tampon de profondeur |

Trois des quatre choses demandées (GLTF, drag des points, esthétique) tombent précisément dans la colonne où le rendu maison demanderait de réécrire un moteur 3D. Le choix est vite fait.

**Ce qui est conservé** de l'existant : la logique métier de la page (le port JS de l'IK, la gestion de la liste de points, le calcul d'info de vitesse) migre dans `viewer/src/`. Seule la couche de dessin est remplacée.

Three.js est **déposé en local** dans `viewer/vendor/three/`, pas chargé depuis un CDN : le viewer doit fonctionner dans un atelier sans internet.

---

## Comment ça s'assemble

```
   Navigateur                                Python
   ┌────────────────────────────┐            ┌─────────────────┐
   │  main.js                   │            │  server/app.py  │
   │   ├─ scene.js       caméra │            │                 │
   │   ├─ robot-model.js        │◀──WS──────▶│  config         │
   │   ├─ waypoints.js          │   JSON     │  kinematics     │
   │   ├─ playback.js           │            │  motion         │
   │   ├─ kinematics-preview.js │            │  robot          │
   │   └─ ui/                   │            │                 │
   └────────────────────────────┘            └─────────────────┘
        affichage + interaction                 toute la vérité
```

Le serveur sert les fichiers statiques **et** tient une WebSocket. Une seule commande pour tout lancer :

```bash
pip install -e .[viewer]        # fastapi, uvicorn, websockets
python tools/fetch_three.py     # dépose Three.js dans viewer/vendor/ (une fois)
delta sim configs/delta_v1.yaml
# → http://127.0.0.1:8000  s'ouvre tout seul
```

*(le chemin de configuration est positionnel, comme pour `check`, `plan` et `run` — pas `--config` comme esquissé ici à l'origine.)*

### Le vocabulaire échangé (`server/messages.py`)

Du serveur vers le viewer :

| Message | Contenu | Quand |
|---|---|---|
| `config` | la config complète + les valeurs dérivées | à la connexion |
| `workspace` | maillage de l'enveloppe atteignable | à la connexion |
| `assets` | la liste des modèles 3D et leurs ancrages | à la connexion |
| `trajectory` | l'objet `Trajectory` échantillonné + la courbe σ_max(s) | après chaque replanification |
| `plan_error` | message d'erreur lisible + l'indice du point fautif | quand la planification échoue |
| `notice` | 🔧 message court (`info` / `warn` / `error`) à afficher tel quel | réglage accepté ou refusé, commande non câblée |
| `robot_state` | état, position, occupation du buffer | 10 Hz, quand un robot est connecté — **étape 7, pas implémenté** |

Du viewer vers le serveur :

| Message | Contenu |
|---|---|
| `set_waypoints` | la liste des points, avec leurs options (arrêt franc, tolérance de coin) |
| `set_param` | un paramètre modifié en direct (utile pour tâtonner sur la géométrie) |
| `request_plan` | « replanifie » |
| `robot_cmd` | `connect` / `home` / `run` / `hold` / `abort` — **répond un `notice` de refus** tant que l'étape 7 n'est pas faite |

**Règle :** le viewer n'envoie jamais de trajectoire, seulement des intentions. C'est Python qui planifie, toujours.

🔧 **`set_param` passe par une liste blanche** (`EDITABLE_PARAMS` dans `server/messages.py`) et **repasse par la validation pydantic complète** : régler `forearm` sous `upper_arm` à la souris est refusé exactement comme dans le YAML. Sans ce détour, le viewer serait une seconde porte d'entrée de la configuration, moins sévère que la première. Les modifications sont **volatiles** — le fichier YAML n'est jamais réécrit, et le panneau le dit.

---

## Poser des points de passage

### Phase 1 — saisie numérique

Un panneau latéral avec une ligne par point : X, Y, Z en millimètres, plus quelques options par point.

```
  ┌─ Points de passage ──────────────────────────┐
  │  #   X       Y       Z      Options          │
  │  1  -60,0   -60,0  -260,0   ○ arrêt          │
  │  2  -60,0   -60,0  -305,0   ● arrêt  1,5 s   │
  │  3   60,0    60,0  -305,0   ○ arrêt          │
  │  4   60,0    60,0  -260,0   ● arrêt          │
  │  [+ ajouter]  [importer JSON]  [exporter]    │
  │                                              │
  │  Durée du cycle : 1,019 s  ·  cadence 59/min │
  │  Bride : plafond cartésien, 96,9 % du trajet │
  └──────────────────────────────────────────────┘
```

*(chiffres réels du cycle de référence sur la géométrie figée — voir [08](08-plan-de-migration.md#étape-3--la-planification-cest-la-tâche-17--️-faite-le-2026-08-09).)*

Chaque champ est validé à la frappe : le point devient rouge s'il sort de l'espace autorisé, avec la raison (« A1 demanderait -24,7°, butée à -20° »).

L'option « arrêt » par point est ce qui distingue un point de dépose (où il faut vraiment s'arrêter à l'endroit exact) d'un point de passage (qu'on arrondit pour ne pas perdre de temps) — voir l'arrondi des angles dans [03](03-cinematique-et-planification.md).

### Phase 2 — placement à la souris

Ajouté ensuite, sans changer le reste :

- Clic sur un point → sélection, poignées `TransformControls` visibles.
- Glisser une poignée → le point suit, l'IK JS tourne à chaque image, le robot se repositionne en direct, et le point vire au rouge s'il sort du domaine.
- Au relâchement seulement, `set_waypoints` part vers Python, qui replanifie et renvoie la vraie trajectoire.

Deux raffinements qui changent beaucoup le confort et coûtent peu :

- **Contrainte par plan.** Sans contrainte, glisser dans une vue 3D est très ambigu. Verrouiller le déplacement dans le plan XY (ou Z seul) rend le geste prévisible. C'est ce que font `TransformControls` avec ses poignées d'axe.
- **Aimantation à l'enveloppe.** Quand on relâche un point juste en dehors du domaine autorisé, le ramener au point valide le plus proche plutôt que de le refuser. Beaucoup moins frustrant.

---

## Prévisualiser avec les bonnes vitesses

C'est le point qui demande le plus d'attention, parce que l'existant ne le fait pas : `animate_trajectory()` anime **par indice de frame**, pas par temps. Une trajectoire de 80 points s'affiche en 80 images, que le mouvement réel dure une demi-seconde ou dix secondes.

**Le viewer rejoue à l'horloge murale.** Dans la boucle de rendu :

```js
const tSim = (performance.now() - tStart) / 1000 * speedScale;
const pose = trajectory.sampleAt(tSim);   // interpolation entre 2 échantillons
```

Le rendu tourne à 60 im/s, les données sont échantillonnées à 200 Hz (`sample_period_ms: 5`) : on interpole entre deux échantillons. Si l'animation dure 2,84 s à l'écran, le robot mettra 2,84 s.

Ce qui est affiché pendant la lecture :

| Élément | Rendu |
|---|---|
| Le chemin | tube coloré par la vitesse — bleu = lent, rouge = à la limite |
| La position courante | sphère qui glisse le long du chemin |
| Les trois bras | mis à jour à chaque image depuis les angles |
| Les angles moteur | graphe défilant, avec les butées -20°/+90° en pointillés |
| La vitesse par axe | graphe défilant, avec `joint_speed_max` en pointillés |
| L'axe limitant | le bras responsable du bridage clignote à l'endroit concerné |

> Le tube coloré par la vitesse est, à mon avis, l'affichage qui rendra le plus service : il montre d'un coup d'œil *où* le mouvement est bridé, et donc quel waypoint déplacer pour gagner du temps de cycle. C'est une information qu'aucun tableau de chiffres ne donne aussi vite.

Une réglette 0,1× — 2× permet de ralentir pour observer, avec un affichage explicite du facteur pour qu'on ne confonde jamais le ralenti avec la réalité.

---

## Intégrer un modèle 3D

### La règle d'or

> **Le modèle 3D est décoratif. Il ne participe à aucun calcul.**

La cinématique positionne les maillages, jamais l'inverse. Le viewer sait toujours dessiner le robot **sans** modèle CAO, sous forme de segments et de cylindres calculés depuis la géométrie (`robot-model.js`, mode « procédural »). Le mode « CAO » ne fait que remplacer ces primitives par de jolis maillages placés aux mêmes endroits.

Conséquence pratique : un modèle absent, en retard ou faux n'empêche jamais de travailler. Et une divergence entre le modèle CAO et la géométrie configurée devient **visible** — le maillage n'est pas aligné avec le squelette — au lieu d'être silencieuse.

### GLTF : sans difficulté

`GLTFLoader` de Three.js. Format recommandé : **`.glb`** (variante binaire, un seul fichier, textures incluses).

Deux points de vigilance :

- **Unités.** Le projet travaille en millimètres, la convention GLTF est le mètre. Un facteur d'échelle explicite est déclaré dans `anchors.yaml` plutôt que subi.
- **Orientation.** Three.js est Y-vers-le-haut, la convention du projet est Z-vers-le-haut (comme la CAO). Une rotation de -90° autour de X, appliquée une seule fois à la racine de la scène, règle la question. Le faire à un seul endroit, jamais par pièce.

### STEP : la vraie limite

> **Tranché (Q7, 2026-08-08) : sans objet pour ce projet.** La CAO se fait sous **Onshape**, qui exporte du **GLTF directement** — aucun passage par STEP n'est nécessaire pour alimenter le viewer. La section ci-dessous reste comme référence (utile si un fichier STEP externe devait un jour être intégré), mais `tools/convert_cad.py` et les voies A/B ne sont **pas** sur le chemin critique.

**Three.js ne sait pas lire un STEP, et ne le saura pas.**

Ce n'est pas une lacune de la bibliothèque, c'est une différence de nature : un STEP décrit des surfaces mathématiques exactes (B-Rep — NURBS, congés, extrusions paramétriques), alors qu'un moteur 3D temps réel n'affiche que des triangles. Passer de l'un à l'autre s'appelle la *tessellation*, et ça exige un noyau CAO complet. Le seul disponible librement est OpenCascade (OCCT), qui pèse plusieurs dizaines de mégaoctets.

Deux voies :

**A. Conversion hors ligne — recommandée.**

```bash
python tools/convert_cad.py assets/src/bras.step -o assets/delta_v1/bras.glb \
       --tolerance 0.1 --max-triangles 50000
```

`cadquery` ou `pythonocc-core` (bindings OCCT) lisent le STEP, le tessellent, et écrivent un GLB. Fait une fois par pièce, versionné dans `assets/`. Le viewer ne voit jamais que du GLTF, et reste léger.

**B. Import STEP direct dans le navigateur.**
`occt-import-js` est OCCT compilé en WebAssembly. Ça fonctionne, et ça permettrait de déposer un fichier STEP par glisser-déposer. Le prix : ~8 Mo de WASM à charger, et une tessellation qui prend plusieurs secondes sur un assemblage complet, dans le fil principal du navigateur.

**Recommandation :** voie A pour commencer. La voie B ne se justifie que si l'on veut réellement essayer des variantes de CAO en direct, et elle pourra être ajoutée sans rien changer d'autre.

### La contrainte qui remonte jusqu'à la CAO

C'est le point le plus important de ce document, parce qu'il déborde du logiciel :

> **Un modèle CAO monolithique ne peut pas être animé.**

Pour que le robot bouge à l'écran, il faut **une pièce par corps mobile**, chacune exportée séparément, avec une origine placée à un endroit connu :

| Fichier | Origine attendue | Rôle |
|---|---|---|
| `base.glb` | centre du plateau fixe, Z vers le haut | fixe |
| `bras.glb` | **sur l'axe de rotation moteur**, X vers le coude | ×3, tourne de θᵢ |
| `avant_bras.glb` | sur l'axe de la rotule côté coude | ×3, s'oriente vers le point d'attache |
| `plateau.glb` | centre du plateau mobile | suit l'effecteur |
| `chassis.glb` | origine machine | décor fixe, peut être lourd et détaillé |

Si l'origine d'une pièce n'est pas sur son axe de rotation, elle tournera de travers et il faudra corriger à la main dans `anchors.yaml` — faisable, mais pénible et fragile.

**À porter dans la tâche 4.7 (revue d'assemblage CAO) : prévoir un export par corps mobile, origines sur les axes.** Ça ne coûte rien si c'est prévu dès le départ, et beaucoup si on s'en aperçoit après.

> **Q7 (2026-08-08) :** le modèle n'existe pas encore sous Onshape. Ordre de travail prévu : dessiner un seul bras (module d'axe réplicable, tâche 4.2), l'exporter en GLTF pour valider tout le pipeline (`anchors.yaml`, alignement des axes, échelle, orientation) sur une seule pièce, **avant** de dupliquer ×3 et de faire le reste de l'assemblage. Ça isole les erreurs d'origine/pivot sur un cas simple plutôt que de les découvrir sur un assemblage complet.

```yaml
# assets/delta_v1/anchors.yaml
scale: 0.001            # le GLB est en mètres, le projet en mm
up_axis: "Z"
parts:
  base:      { file: base.glb,     attach: world }
  arm:       { file: bras.glb,     attach: shoulder, repeat: 3 }
  forearm:   { file: avant_bras.glb, attach: elbow, repeat: 3 }
  platform:  { file: plateau.glb,  attach: effector }
  frame:     { file: chassis.glb,  attach: world, static: true }
```

### Poids des maillages

Une tessellation naïve d'un assemblage CAO produit facilement plusieurs millions de triangles — dont l'essentiel dans des filetages, des chanfreins et de la visserie invisibles à l'écran. Une pièce dépassant ~100 000 triangles fera ramer le viewer sans rien apporter visuellement.

Le script de conversion expose donc `--tolerance` (finesse de tessellation) et `--max-triangles`. Et le conseil qui économise le plus : **exclure la visserie de l'export**. Elle représente souvent la moitié des triangles pour zéro valeur visuelle.

---

## Ce que l'implémentation a changé

Six écarts avec ce qui est décrit plus haut. Aucun n'était prévu ; tous se sont imposés en écrivant.

**1. Les graphes ne défilent pas, ils affichent le cycle entier avec une tête de lecture.**
Un défilement ne montre jamais qu'une fenêtre glissante. Or la question qu'on se pose devant ces courbes — « à quel moment un axe s'approche-t-il de sa butée ? » — se lit sur la **forme complète**. Sur un cycle d'une seconde, le défilement n'apportait rien et coûtait la vue d'ensemble.

**2. L'enveloppe atteignable est affichée, pas seulement le cylindre déclaré.**
Non prévu ici, et c'est pourtant l'ajout le plus utile : l'enveloppe d'un delta n'est pas un cylindre — les trois bras à 120° lui donnent trois lobes — et `workspace.radius` est la plus grosse boîte conservatrice qu'on y a inscrite. Voir les deux ensemble, c'est voir **ce qu'on s'interdit**. Calculée par `kinematics/workspace.py::reach_envelope()`, une dichotomie sur le rayon azimut par azimut.

**3. La rotation de −90° autour de X n'est pas appliquée à la scène.**
Le document la prescrit « une seule fois à la racine de la scène ». En pratique, redresser la **caméra** (`camera.up = +Z`) fait mieux : tout le code du viewer parle alors les mêmes coordonnées que Python — mm, Z vers le haut — et il n'y a aucune conversion à oublier. La rotation reste à faire, mais à sa vraie place : sur la racine des modèles GLTF importés (convention glTF = Y en haut, mètres), à l'étape 6.

**4. Le tube coloré est construit à la main, pas avec `TubeGeometry`.**
`TubeGeometry` reparamètre la courbe par longueur d'arc : on ne sait plus quel anneau correspond à quel échantillon, donc à quelle vitesse. Un anneau = un échantillon, et la couleur redevient exacte. Le matériau est délibérément **non éclairé** : la couleur doit se lire comme une vitesse, pas comme une orientation par rapport à la lampe.

**5. Une dépendance de plus : `websockets`.**
Sans elle, uvicorn sert les fichiers mais refuse la négociation WebSocket — et le viewer reste muet **sans dire pourquoi**. Ajoutée à l'extra `viewer` de `pyproject.toml`.

**6. Un aiguillage `viewer/node_modules/three/` de trois fichiers.**
Le navigateur résout `three` par l'importmap de `index.html` ; node, lui, ne connaît que `node_modules`. Ces trois fichiers de redirection (aucune ligne de code) permettent de faire tourner sous node les tests de géométrie de la scène — sans eux, rien de ce qui touche à Three.js ne serait vérifiable ailleurs que dans un navigateur, à l'œil.

### Ce que ces tests couvrent, et ce qu'ils ne couvrent pas

| Vérifié automatiquement | Comment |
|---|---|
| la durée rejouée est celle du planificateur | `tests/test_server.py` + `viewer/test/playback.test.mjs` |
| le port JS de l'IK ne diverge pas de Python | `tools/check_js_parity.py` — 859 points, écart max 2,1·10⁻¹³ ° |
| les bras sont dessinés là où la cinématique les place | `viewer/test/scene.test.mjs` |
| l'enveloppe envoyée contient bien le cylindre déclaré | `tests/test_server.py` |
| un point hors domaine désigne **le** point fautif | `tests/test_server.py` |

**Non couvert, et non couvrable ainsi : le rendu.** Qu'une image soit belle, lisible, correctement éclairée, cadrée — ça se juge à l'œil, dans un navigateur. Les tests ci-dessus garantissent que ce qui est dessiné est *juste*, pas qu'il est *beau*.

---

## Ce que le viewer ne fera pas

- **Pas de détection de collision.** Le modèle est décoratif. Si le robot traverse son propre châssis à l'écran, c'est un problème réel de conception mécanique, mais le logiciel ne le signalera pas.
- **Pas d'édition de CAO.**
- **Pas de photoréalisme.** Éclairage simple, matériaux mats, ombres douces. Objectif : lisible et propre, pas une image de synthèse.
- **Pas de mode multi-utilisateur.** Un navigateur, une session.
