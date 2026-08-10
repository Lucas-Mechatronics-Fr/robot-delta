# 04 — Simulation et viewer 3D

Retour au [README](README.md).

C'est le deuxième point de la demande : poser des points de passage, prévisualiser la trajectoire avec les bonnes vitesses, et intégrer un modèle 3D pour l'esthétique.

---

## Pourquoi abandonner le rendu maison

L'existant (`Simulation/delta_robot_interactive.html`) fait sa propre projection 3D → 2D en canvas, à la main (`project()`, `toScreen()`, `drawLine3D()`…). C'est un beau travail et ça a rendu service, mais ça s'arrête là :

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
delta sim --config configs/delta_v1.yaml
# → http://localhost:8000  s'ouvre tout seul
```

### Le vocabulaire échangé (`server/messages.py`)

Du serveur vers le viewer :

| Message | Contenu | Quand |
|---|---|---|
| `config` | la config complète + les valeurs dérivées | à la connexion |
| `workspace` | maillage de l'enveloppe atteignable | à la connexion |
| `assets` | la liste des modèles 3D et leurs ancrages | à la connexion |
| `trajectory` | l'objet `Trajectory` échantillonné + la courbe σ_max(s) | après chaque replanification |
| `plan_error` | message d'erreur lisible + l'indice du point fautif | quand la planification échoue |
| `robot_state` | état, position, occupation du buffer | 10 Hz, quand un robot est connecté |

Du viewer vers le serveur :

| Message | Contenu |
|---|---|
| `set_waypoints` | la liste des points, avec leurs options (arrêt franc, tolérance de coin) |
| `set_param` | un paramètre modifié en direct (utile pour tâtonner sur la géométrie) |
| `request_plan` | « replanifie » |
| `robot_cmd` | `connect` / `home` / `run` / `hold` / `abort` |

**Règle :** le viewer n'envoie jamais de trajectoire, seulement des intentions. C'est Python qui planifie, toujours.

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
  │  Durée du cycle : 2,52 s   ·   cadence 23/min│
  │  Bride : axe A2 à s = 133 mm (bras tendu)    │
  └──────────────────────────────────────────────┘
```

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

## Ce que le viewer ne fera pas

- **Pas de détection de collision.** Le modèle est décoratif. Si le robot traverse son propre châssis à l'écran, c'est un problème réel de conception mécanique, mais le logiciel ne le signalera pas.
- **Pas d'édition de CAO.**
- **Pas de photoréalisme.** Éclairage simple, matériaux mats, ombres douces. Objectif : lisible et propre, pas une image de synthèse.
- **Pas de mode multi-utilisateur.** Un navigateur, une session.
