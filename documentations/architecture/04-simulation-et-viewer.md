# 04 — Simulation et viewer 3D

Retour au [README](README.md).

C'est le deuxième point de la demande : poser des points de passage, prévisualiser la trajectoire avec les bonnes vitesses, et intégrer un modèle 3D pour l'esthétique.

> **✅ Implémenté le 2026-08-12** (étape 5 du [plan de migration](08-plan-de-migration.md)) : `delta/server/` + `viewer/`, lancés par `delta sim configs/delta_v1.yaml`. Saisie numérique des points, validation à la frappe par le port JS de l'IK, lecture à l'horloge murale, tube coloré par la vitesse, graphes d'angles et de vitesses, réglages en direct. 34 tests (24 côté serveur, 10 sous node).
>
> **✅ Le pilotage depuis le viewer est arrivé le 2026-09-04** (étape 7, tâche 14.6), le verrou du firmware 3 axes ayant sauté avec `Firmware/segment_3axes` 0.7. Poser ses points et cliquer « envoyer » suffit : le panneau **Robot** porte toute la mise en service — connecter, moteurs, jog, déclarer l'origine, envoyer, arrêter. Voir « [Piloter le robot depuis le viewer](#piloter-le-robot-depuis-le-viewer) ».
>
> **Pas encore fait, et c'est voulu :** le placement à la souris (`TransformControls`) et le chargement GLTF sont l'**étape 6**, câblés en refus explicite plutôt qu'en boutons morts.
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
| `notice` | 🔧 message court (`info` / `warn` / `error`) à afficher tel quel | réglage accepté ou refusé, commande refusée, robot connecté |
| `robot_state` | état, position (pas **et** degrés), moteurs, firmware, emplacements libres, ce que le pilote est en train de faire | 10 Hz quand un robot est connecté, plus à chaque commande — et **dans le `hello`**, pour qu'un onglet rechargé retrouve la machine où il l'a laissée |
| `robot_ports` | les ports série visibles, avec leur description | à la demande (bouton ⟳) |
| `robot_progress` | phase (`approche` / `trajectoire`), segments envoyés sur le total | par tranche de 5 % pendant un mouvement |
| `robot_report` | segments, durée réelle contre durée annoncée, creux du buffer, CRC, état d'arrivée, position, conformité | à la fin d'un mouvement, arrêt compris |
| `robot_motion` | le tempo d'une phase (durée, échelle) — **plus son chemin pour l'approche seule**, qui n'est pas à l'écran | au départ de chaque phase |
| `robot_playhead` | où en est le mouvement, dans la base de temps de la trajectoire affichée | 15 Hz pendant un mouvement |
| `robot_motion_end` | la phase est finie ; l'écran rend la main | à la fin de chaque phase |

Du viewer vers le serveur :

| Message | Contenu |
|---|---|
| `set_waypoints` | la liste des points, avec leurs options (arrêt franc, tolérance de coin) |
| `set_param` | un paramètre modifié en direct (utile pour tâtonner sur la géométrie) |
| `request_plan` | « replanifie » |
| `robot_cmd` | `list_ports` / `connect` / `disconnect` / `motors` / `jog` / `zero` / `run` / `abort` |

**Règle :** le viewer n'envoie jamais de trajectoire, seulement des intentions. C'est Python qui planifie, toujours. `run` ne porte donc **ni segment ni durée**, seulement une vitesse : le serveur va chercher la **dernière planification affichée** et la convertit. Sans ça, « ce que tu vois est ce que le robot fait » ne tiendrait qu'à ce que deux calculs séparés tombent d'accord.

**Pas de `home`.** La commande existe dans le protocole, le firmware la refuse : les fins de course ne sont pas montées (Q9). Le chemin vers `READY` est `zero`, et lui seul.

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

## Piloter le robot depuis le viewer

> **✅ Fait le 2026-09-04** (tâche 14.6). `delta/server/pilot.py` + `viewer/src/robot-panel.js`.

Le but tient en une phrase : **poser ses points, puis cliquer « envoyer »**. Ce qui suit explique pourquoi ce bouton coûte un fichier entier, et pas trois lignes qui appelleraient `delta run`.

### La contrainte qui décide de tout : le port ne se rouvre pas

Ouvrir un port série fait basculer DTR, ce qui **redémarre l'Uno**. La carte repart en `BOOT`, moteurs relâchés, position à zéro. Sur une machine avec des fins de course, ce serait sans importance — on referait une prise d'origine. Ici il n'y en a pas (Q9) : le seul chemin vers `READY` est de **déclarer l'origine à la main**, les bras étant sur leurs repères. Un redémarrage l'efface.

Un bouton « envoyer » qui lancerait `delta run` dans un sous-processus rouvrirait donc le port, ferait tomber les bras, et poserait le zéro suivant sur une position affaissée. C'est exactement le piège rencontré le 2026-09-03 (tâche 8.4), et il n'est pas contournable en logiciel : `dtr = False` posé avant `open()` n'y change rien sur cette carte.

D'où trois conséquences qu'il faut lire ensemble :

| Décision | Ce qu'elle évite |
|---|---|
| **Le port s'ouvre une fois, et reste ouvert** toute la séance | reposer le zéro à chaque mouvement |
| **Le pilote vit sur `app.state`**, pas sur la session WebSocket | perdre la mise en service en rechargeant l'onglet |
| **Le jog et la pose du zéro sont dans le navigateur** | sortir du viewer pour parquer les bras — donc rouvrir le port |

Le panneau suit donc l'ordre de la mise en service, et pas un autre :

```
  ┌─ Robot ──────────────────────────────────────┐
  │  READY          COM5 · firmware 0.7          │
  │  [COM5 — CH340 ▾] [⟳] [connecter]            │
  │  ☐ faux robot (sans matériel)                │
  │  moteurs                    sous tension     │
  │  [moteurs ON]  [moteurs OFF]                 │
  │  position            0 ; 0 ; 0 pas           │
  │  angles       0,00° ; 0,00° ; 0,00°          │
  │  axe [1][2][3]  [−] 100 [+]  800 pas/s       │
  │  [déclarer l'origine ici]  0 °               │
  │  [▶ envoyer au robot]  ──○──────  0,2 ×      │
  │  [            ■ ARRÊT            ]           │
  └──────────────────────────────────────────────┘
```

`tools/jog_console.py` n'est pas remplacé : il reste le chemin **sans navigateur**, et les deux partagent le même code là où ça compte (`RobotClient.wait_jog_done`, `motion.check_step_limits`).

### Pourquoi un fil dédié, et pourquoi la WebSocket a deux tâches

`RobotClient.run()` est **bloquant** : il ne rend la main qu'à la fin du mouvement, soit plusieurs secondes. Trois problèmes en découlent, et une seule réponse les couvre tous :

- la boucle WebSocket ne doit pas se figer pendant ce temps ;
- le bouton d'arrêt doit pouvoir se faire entendre **pendant** ;
- personne d'autre ne doit écrire sur le port pendant qu'on le lit.

Un **seul fil** possède le client, consomme une file de commandes, et dépose ce qu'il a à dire dans une file sortante. La WebSocket fait tourner **deux tâches** — une qui reçoit du navigateur, une qui vide la file du pilote — au lieu d'une boucle question/réponse : le pilote parle sans qu'on lui demande rien (position pendant un jog, avancement, rapport), et pendant un mouvement aucun message n'arrive du navigateur.

Le seul chemin qui court-circuite la file est **l'arrêt** : un drapeau, lu par le rappel `control` passé à `run()`. Une demande d'arrêt qui ferait la queue derrière le mouvement qu'elle vise ne serait pas un arrêt.

### Il n'y a pas de bouton pause, et c'en est un

`HOLD` et `ABORT` s'arrêtent tous les deux **à la fin du segment courant**, sans rampe. Si ce segment portait plus de **627 pas/s**, le firmware coupe à vitesse non nulle : l'inertie du rotor dépasse le couple de maintien, des pas sont perdus sans qu'on sache combien, et la carte passe en `ALARM` (`segment_3axes.ino`, `finishRun`). Une trajectoire en régime tourne à ~13 900 pas/s, vingt fois le seuil.

Un bouton « pause » serait donc, vingt fois sur vingt, un bouton « perds ton origine » — sous un nom qui promet l'inverse. Le panneau n'en a pas. Il a **un ARRÊT**, rouge, et il écrit ce qu'il coûte juste en dessous. `robot_report` porte `end_state`, qui répond à la seule question utile après coup : faut-il reposer le zéro (`ALARM`) ou non (`READY`).

### L'écran suit la machine, en temps réel

**Fait le 2026-09-04**, après le premier essai réussi sur le robot. Quand une trajectoire part, le robot dessiné **la joue en même temps que le vrai**. C'est la promesse « ce que tu vois est ce que le robot fait » poussée jusqu'à son terme : le même objet, au même instant.

**L'horloge de référence est celle du PC** — qui est aussi celle qui alimente le port série. Ce n'est donc pas une animation lancée « à peu près en même temps » : le pilote émet une tête de lecture à **15 Hz**, ancrée sur le passage **réel** en `RUNNING` et non sur l'appel à `run()`. L'écart entre les deux n'est pas anodin : le premier remplissage du buffer fait 203 segments × 13 octets ≈ 2,6 ko, soit ~105 ms à 250 000 bauds. Ancrer au mauvais endroit mettrait l'écran un dixième de seconde en avance sur le bras.

Ce qui sépare encore l'écran de la machine, c'est l'exécution dans le firmware — **mesurée à la tâche 8.4 : un décalage FIXE d'environ 62 ms, sans dérive proportionnelle**, de 0,2 à 3,2 s de trajectoire. Une image et demie. **Il n'est pas compensé** : corriger d'un chiffre mesuré une fois, sur une seule machine, ferait mentir l'affichage le jour où il changerait.

| Phase | Ce que le serveur envoie | Pourquoi |
|---|---|---|
| **approche** | le chemin complet (temps, point, angles), échantillonné à ~20 ms | elle n'est pas à l'écran ; sans elle le robot dessiné sauterait d'un bond au départ pendant que le vrai bras y va en une seconde |
| **trajectoire** | **rien d'autre que le tempo** (durée, échelle) | elle est **déjà affichée**. La renvoyer ouvrirait un second chemin entre le plan et l'écran, donc la possibilité qu'ils divergent |

Le viewer ne pose pas les valeurs reçues telles quelles : quinze par seconde contre soixante images, ça ferait avancer le robot par saccades de 66 ms. Elles servent d'**ancrage**, et l'horloge du navigateur remplit les images intermédiaires (`Playback.follow`). Aucun lissage entre deux ancrages — ils viennent de l'horloge qui alimente le port, donc ils ne dérivent pas l'un par rapport à l'autre, et lisser masquerait un vrai décrochage le jour où il y en aurait un.

**Une garde, parce que la synchronisation peut mentir.** Au départ du mouvement, le viewer vérifie que `durée × échelle` retombe sur la durée qu'il affiche ; et si les points changent pendant l'exécution, il le dit. Une animation bien synchronisée sur une trajectoire qui n'est pas celle qui tourne serait pire que pas d'animation du tout.

🔧 **Ce que ça a coûté au noyau, et qu'on n'avait pas vu venir.** La boucle de remplissage de `RobotClient.run()` tournait à vide à plein régime sans jamais relâcher le GIL. Tant que personne ne partageait le processus, ça ne se voyait pas. Avec un serveur asyncio dans le même processus, la poussée vers le navigateur ne passait plus que **toutes les 190 à 340 ms**, par rafales — contre 60 ms dès que `_wait_until_done` prenait le relais, laquelle dort donc relâche. Corrigé par un `sleep` **conditionné à `_poll_sleep`, qui vaut zéro par défaut** : `delta run` et `jog_console` gardent exactement la boucle qui a tenu 94 % d'occupation de buffer sur la machine, et seul un appelant qui réclame explicitement un sondage — le pilote — accepte de dormir, 1 ms sur un buffer de 160. Vérifié après coup : `tools/bench_stream.py` rend toujours 94 %, et le pilote aussi. Livraison passée à 60-66 ms, médiane 63.

### Ce que le panneau vérifie avant d'envoyer

| Contrôle | Où | Ce qu'il attrape |
|---|---|---|
| une trajectoire valide est **affichée** | `messages.py` | envoyer ce que l'écran ne montre plus |
| vitesse dans `]0 ; 1]` | `messages.py` | une saisie aberrante |
| les **pas** restent dans les butées, sur tout le trajet | `motion.check_step_limits` | un arrondi de coin qui déborde, un réglage changé en direct |
| le robot est en `READY` et à l'arrêt | `pilot.py`, puis `_check_before_run` | partir sans origine posée |
| la position de départ est la bonne | `client._check_before_run` | rejouer la trajectoire **ailleurs** |
| l'approche ne va pas plus vite que la trajectoire | `pilot.py` | un premier mouvement plus rapide que celui qu'on voulait essayer |

Deux limites, dites franchement. `check_step_limits` compare des pas à des butées : elle **ne rattrape pas** un zéro déclaré au mauvais endroit — les mêmes nombres désignent alors un autre endroit physique, et seul l'œil de l'opérateur protège de ça. Et « position conforme » à la fin d'un mouvement veut dire *le firmware a compté ce qu'on lui a demandé* : en boucle ouverte, personne ne mesure l'arbre.

**Garde ajoutée au passage :** la géométrie n'est plus réglable en direct quand un robot est branché. Le zéro posé à la main se rapporte à des repères physiques ; déplacer `upper_arm` sous les pieds de l'opérateur changerait la trajectoire sans que rien ne bouge à l'écran. Les limites de vitesse, elles, restent réglables — elles ne déplacent aucun repère.

---

## Ce que l'implémentation a changé

Sept écarts avec ce qui est décrit plus haut. Aucun n'était prévu ; tous se sont imposés en écrivant — le dernier ne s'est vu qu'en regardant la page sur un grand écran.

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

**7. Un canevas sans hauteur définie prend sa proportion, et casse la mise en page.** *(Trouvé le 2026-09-04, signalé « l'interface est buguée en plein écran ».)*
Les deux `<canvas>` de la page — la scène 3D et les graphes — avaient `height: 100%` dans une ligne de grille **implicite**, donc `auto`. Une hauteur `auto` n'est pas définie : `100%` ne se résout pas, et le canevas retombe alors sur son **ratio intrinsèque de 2:1** (300 × 150). Sa hauteur suivait donc la **largeur de la fenêtre**.

Conséquence, mesurée sur un écran de 1920 : les graphes faisaient **474 px de haut** dans un bandeau de 190, et la barre de transport — lecture, réglette, état du lien — se retrouvait **286 px sous le bas de l'écran**. Sur un 3440 de large, le canevas 3D lui-même réclamait 1518 px pour une fenêtre de 1348. En petite fenêtre le calcul retombait sous la hauteur disponible et rien ne se voyait : **le défaut grandissait avec l'écran**, ce qui explique qu'il ait survécu à la recette du 2026-08-12.

Corrigé en donnant à `#bottom` ses deux lignes explicitement (`1fr auto`) et en **sortant les canevas du flux** (`position: absolute; inset: 0`) : leur taille vient alors de leur parent positionné, qui est définie, et aucune proportion intrinsèque n'entre plus en jeu. Vérifié à 1366, 1920 et 3440 de large — la hauteur de défilement du document égale exactement celle de la fenêtre.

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
| la séquence de mise en service tient (connecter → moteurs → jog → zéro → `READY`) | `tests/test_pilot.py`, contre `fake.py` |
| l'arrêt interrompt un mouvement **en cours**, et le pilote reste utilisable après | `tests/test_pilot.py` |
| l'approche ne part jamais plus vite que la trajectoire qu'elle prépare | `tests/test_pilot.py` |
| ce qui part au robot est le **dernier plan affiché** | `tests/test_server.py` |
| la garde de butées nomme l'axe et donne des degrés | `tests/test_stepgen.py` |
| la trajectoire **n'est pas renvoyée** au viewer : il rejoue ce qu'il affiche | `tests/test_pilot.py` |
| l'approche, elle, est envoyée avec son chemin complet | `tests/test_pilot.py` |
| la tête de lecture est croissante et reste dans la trajectoire affichée | `tests/test_pilot.py` |

**Non couvert, et non couvrable ainsi : le rendu.** Qu'une image soit belle, lisible, correctement éclairée, cadrée — ça se juge à l'œil, dans un navigateur. Les tests ci-dessus garantissent que ce qui est dessiné est *juste*, pas qu'il est *beau*.

**Non couvert non plus, et il faut le savoir : le coût réel d'un arrêt.** Tout ce qui touche au robot est éprouvé contre `fake.py`, qui ne modélise pas `lastFast` — un arrêt en pleine vitesse le laisse en `READY` là où la vraie carte passe en `ALARM`. Les tests figent donc la **mécanique** de l'arrêt (il interrompt, il rend un rapport, le pilote survit), pas ce qu'il coûte en position. Ça, seule la machine le dira. Le panneau, lui, affiche `end_state` sans l'interpréter.

---

## Ce que le viewer ne fera pas

- **Pas de détection de collision.** Le modèle est décoratif. Si le robot traverse son propre châssis à l'écran, c'est un problème réel de conception mécanique, mais le logiciel ne le signalera pas.
- **Pas d'édition de CAO.**
- **Pas de photoréalisme.** Éclairage simple, matériaux mats, ombres douces. Objectif : lisible et propre, pas une image de synthèse.
- **Pas de mode multi-utilisateur.** Un navigateur, une session — mais **un seul pilote pour le processus** : le port série n'a qu'un propriétaire, et deux onglets qui piloteraient la même machine chacun de son côté seraient bien pires qu'une limite assumée. Les messages du pilote, eux, sont diffusés à **chaque onglet** (une file par abonné) : partagée, une file unique en donnerait un à l'un, le suivant à l'autre, et celui qui rate le `robot_report` resterait sur une barre d'avancement sans fin.
- **Pas de pause en cours de trajectoire.** Ce n'est pas un manque d'implémentation : le firmware n'en a pas les moyens sans perdre la position (voir plus haut).
- **Pas de prise d'origine automatique.** `HOME` existe dans le protocole et le firmware le refuse : les fins de course ne sont pas montées (Q9).
