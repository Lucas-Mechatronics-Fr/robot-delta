# 01 — Arborescence des fichiers

Retour au [README](README.md).

L'idée : **un fichier = une responsabilité qu'on peut énoncer en une phrase.** Si tu ne peux pas dire ce que fait un fichier en une phrase, il en fait trop.

---

## Vue complète

```
Robot Delta/
│
├─ delta/                        ← LE PAQUET PYTHON (tout le calcul)
│  ├─ __init__.py
│  │
│  ├─ config/                    ← « quel robot ? »
│  │  ├─ __init__.py
│  │  ├─ schema.py               définit les champs valides et leurs bornes
│  │  ├─ loader.py               lit le YAML, valide, produit un RobotConfig
│  │  └─ derived.py              calculs dérivés (pas/degré, pas/s, ...)
│  │
│  ├─ kinematics/                ← « où est l'effecteur ? »
│  │  ├─ __init__.py
│  │  ├─ delta.py                IK et FK
│  │  ├─ jacobian.py             lien vitesse cartésienne ↔ vitesse moteur
│  │  └─ workspace.py            atteignabilité, enveloppe, marges
│  │
│  ├─ motion/                    ← « comment on y va, et en combien de temps ? »
│  │  ├─ __init__.py
│  │  ├─ path.py                 géométrie du chemin (sans temps)
│  │  ├─ limits.py               vitesse/accél. max admissibles le long du chemin
│  │  ├─ timing.py               calcul du profil temporel
│  │  ├─ trajectory.py           l'objet Trajectory (résultat validé)
│  │  └─ stepgen.py       ✅      conversion angles → pas moteur
│  │
│  ├─ dynamics/                  ← « quel moteur ? » (dimensionnement)
│  │  ├─ __init__.py
│  │  └─ torque.py               bilan de couple par axe, tâche 1.8
│  │
│  ├─ robot/                     ← « parler à la machine »
│  │  ├─ __init__.py      ✅
│  │  ├─ protocol.py      ✅      encodage/décodage des trames (aucune I/O)
│  │  ├─ transport.py     ✅      le port série concret
│  │  ├─ client.py        ✅      machine d'état, homing, streaming
│  │  └─ fake.py          ✅      robot simulé, pour tester sans matériel
│  │
│  ├─ server/                    ← « parler au navigateur »
│  │  ├─ __init__.py      ✅
│  │  ├─ app.py           ✅      serveur HTTP + WebSocket — un tuyau, rien d'autre
│  │  ├─ messages.py      ✅      le vocabulaire PC ↔ viewer, ET toute la logique
│  │  └─ pilot.py         ✅      possède le port série : un fil, une file
│  │
│  └─ cli.py              ✅      ligne de commande (point d'entrée unique)
│
├─ viewer/                       ← LE FRONT 3D (navigateur)
│  ├─ index.html          ✅      mise en page + CSS (pas de style.css séparé)
│  ├─ package.json        ✅      « type: module » — pour node, pas pour le navigateur
│  ├─ src/
│  │  ├─ main.js          ✅      assemble tout, boucle de rendu
│  │  ├─ ws.js            ✅      WebSocket vers Python (+ reconnexion)
│  │  ├─ scene.js         ✅      caméra, lumières, grille, contrôles
│  │  ├─ robot-model.js   ✅      construit et anime le robot (procédural)
│  │  ├─ workspace-view.js ✅     cylindre déclaré + enveloppe atteignable
│  │  ├─ path-tube.js     ✅      le chemin, coloré par la vitesse
│  │  ├─ waypoints.js     ✅      tableau de saisie + repères 3D
│  │  ├─ playback.js      ✅      lecture de la trajectoire à l'horloge réelle
│  │  ├─ charts.js        ✅      graphes d'angles et de vitesses (canvas 2D)
│  │  ├─ readout.js       ✅      panneau « résultat » + réglages en direct
│  │  ├─ robot-panel.js   ✅      panneau « robot » : mise en service et envoi
│  │  └─ kinematics-preview.js ✅ IK en JS, POUR L'AFFICHAGE UNIQUEMENT
│  ├─ test/               ✅      tests exécutés par node (playback, géométrie)
│  ├─ node_modules/three/ ✅      3 fichiers de redirection vers vendor/, pour node
│  └─ vendor/
│     └─ three/                  Three.js déposé en local (pas de CDN, hors git)
│
├─ configs/                      ← LES ROBOTS
│  ├─ delta_v1.yaml              le robot cible
│  ├─ delta_bench_1axis.yaml     le banc de test actuel
│  └─ README.md
│
├─ assets/                       ← LES MODÈLES 3D
│  └─ delta_v1/
│     ├─ base.glb
│     ├─ bras.glb
│     ├─ avant_bras.glb
│     ├─ plateau.glb
│     └─ anchors.yaml            où sont les points d'ancrage dans chaque maillage
│
├─ tools/                        ← SCRIPTS UTILITAIRES (hors app)
│  ├─ plot_timing.py     ✅       diagnostic du planificateur (σ_max, vitesses, chemin)
│  ├─ convert_cad.py             STEP → GLTF — inutile pour ce projet (Q7)
│  ├─ check_js_parity.py ✅       compare l'IK JS et l'IK Python
│  ├─ fetch_three.py     ✅       dépose Three.js dans viewer/vendor/
│  ├─ plot_workspace.py          figures matplotlib pour la doc
│  └─ bench_stream.py    ✅       mesure la robustesse du streaming série
│
├─ tests/
│  ├─ test_config.py     ✅
│  ├─ test_kinematics.py ✅
│  ├─ test_torque.py     ✅
│  ├─ test_motion.py     ✅       chemins, limites, profil, trajectoire
│  ├─ test_stepgen.py    ✅       pas de dérive, fusion, bornes de trame
│  ├─ test_protocol.py   ✅       CRC, resynchronisation, charges utiles
│  ├─ test_fake.py       ✅       machine d'état, contrôle de flux, pannes
│  ├─ test_client_with_fake.py ✅ contrôle de flux, pannes injectées
│  ├─ test_cli.py        ✅       home / jog / run, bout-en-bout contre fake.py
│  ├─ test_server.py     ✅       session, messages, WebSocket
│  └─ test_viewer_js.py  ✅       lance node : parité IK, géométrie de la scène
│
├─ firmware/                     ← firmware Arduino + ses outils hôte
│  ├─ README.md                  quel croquis sert à quoi
│  ├─ test_vitesse_accel_encodeur_delta/  LE banc 1 axe (3.9, 3.10, 3.11)
│  ├─ stream_position_as5147u/   streaming encodeur (3.8)
│  ├─ _archive/                  6 croquis dont la question est tranchée
│  └─ tools/                     outils qui PARLENT au firmware (série)
│                                  ≠ tools/ racine, qui outille le logiciel PC
├─ documentations/
│  ├─ architecture/              ce dossier
│  ├─ notes/                     notes techniques datées
│  │  └─ data/                   relevés bruts du banc (CSV + logs)
│  └─ refs/                      datasheets, brochages, docs constructeur
├─ project-tracker/              suivi des phases
├─ simulation/                   ← LEGACY, voir son README.md
│  └─ _archive/                  code d'origine, figé (référence de test)
│                                  y compris la page interactive, archivée
│                                  le 2026-08-12 avec l'étape 5
│
├─ pyproject.toml                dépendances + `pip install -e .`
└─ README.md
```

---

## Le rôle de chaque fichier

### `delta/config/` — quel robot ?

| Fichier | Une phrase |
|---|---|
| `schema.py` | Déclare tous les paramètres possibles, leur type, leur unité et leurs bornes de validité. C'est la référence : si un champ n'est pas ici, il n'existe pas. |
| `loader.py` | Lit un fichier YAML, le valide contre le schéma, et refuse de démarrer avec un message clair si quelque chose cloche. |
| `derived.py` | Calcule tout ce qui se déduit des paramètres : pas par degré, vitesse max en pas/s, longueur max de bras tendu… Ces valeurs ne sont jamais écrites à la main, pour qu'elles ne puissent pas être incohérentes. |

> **Pourquoi séparer `schema` et `derived` ?** Parce qu'un paramètre *saisi* et un paramètre *calculé* n'ont pas le même statut. Si tu changes le microstepping dans le YAML, les pas/degré doivent suivre automatiquement. Les mélanger, c'est garantir qu'un jour l'un des deux sera oublié.

### `delta/kinematics/` — où est l'effecteur ?

| Fichier | Une phrase |
|---|---|
| `delta.py` | Position ↔ angles moteur, dans les deux sens. C'est le portage direct de `delta_robot_simulation.py`. |
| `jacobian.py` | Répond à « si l'effecteur bouge de 1 mm dans cette direction, de combien tournent les moteurs ? ». Indispensable pour respecter la limite de 50 RPM. |
| `workspace.py` | Répond à « ce point est-il atteignable, et avec quelle marge ? ». Sait aussi produire l'enveloppe de l'espace de travail pour l'affichage. |

### `delta/motion/` — comment on y va ?

C'est le module le plus dense. Il est expliqué en détail dans [03](03-cinematique-et-planification.md).

| Fichier | Une phrase |
|---|---|
| `path.py` | La **forme** du trajet, sans aucune notion de temps : une courbe qu'on parcourt de 0 à L millimètres. |
| `limits.py` | Pour chaque endroit de cette courbe, la vitesse et l'accélération maximales que le robot peut y tenir. |
| `timing.py` | Décide **quand** on est où : transforme la courbe + les limites en une loi « position en fonction du temps ». |
| `trajectory.py` | Le résultat : une liste horodatée de poses, **validée**. Un objet `Trajectory` ne peut pas exister s'il viole une limite. |
| `stepgen.py` | Traduit les angles en nombres de pas entiers, en gérant l'accumulation des arrondis pour ne pas dériver. |

### `delta/robot/` — parler à la machine

| Fichier | Une phrase |
|---|---|
| `protocol.py` | Transforme une commande en octets et des octets en réponse. **Ne touche à aucun port** — c'est ce qui le rend testable sans matériel. |
| `transport.py` | Ouvre le port série, écrit et lit des octets. Ne comprend rien à ce qu'il transporte. |
| `client.py` | L'orchestrateur : connexion, homing, envoi d'une trajectoire avec contrôle de flux, arrêt d'urgence, suivi d'état. |
| `fake.py` | Un faux robot qui répond comme le vrai, avec un buffer simulé. Permet de développer et tester le streaming sans brancher quoi que ce soit. |

> **Pourquoi `protocol` séparé de `transport` ?** Parce que 90 % des bugs de communication sont des bugs d'encodage, et qu'on peut les traquer en une milliseconde avec un test unitaire si aucun port série n'est impliqué. C'est aussi ce qui permet à `fake.py` d'exister.

### `delta/server/` — parler au navigateur

| Fichier | Une phrase |
|---|---|
| `app.py` | Sert les fichiers du viewer et tient une connexion WebSocket ouverte avec lui. **Ne calcule rien.** |
| `messages.py` | Le vocabulaire échangé avec le viewer, dans les deux sens, **et toute la logique de session**. Le pendant de `protocol.py`, mais côté navigateur. |
| `pilot.py` | **Possède le port série**, sur un fil à lui. Reçoit des commandes par une file, rend état et rapports par une autre. |

> **Même partage que `protocol` / `transport`, pour la même raison.** `messages.py` se teste en lui passant un dictionnaire et en regardant ce qui sort — sans navigateur, sans socket, sans boucle asynchrone. Ce qui reste dans `app.py` est du routage : les seuls défauts qu'il peut introduire sont des défauts de transport.

> **`pilot.py` vit sur `app.state`, pas sur la session.** Il survit donc aux onglets. Ce n'est pas une optimisation : refermer le port redémarre l'Uno et efface l'origine posée à la main (voir [05](05-communication-robot.md#-qui-possède-le-port-et-pour-combien-de-temps)). Recharger la page ne doit pas coûter la mise en service. Il se teste comme `messages.py` — `submit()` dépose, `drain()` relève — contre `fake.py`.

### `viewer/` — l'écran

Détaillé dans [04](04-simulation-et-viewer.md). Le point à retenir :

> `kinematics-preview.js` est le **seul** fichier JS autorisé à faire du calcul cinématique, et uniquement pour le retour visuel immédiat pendant que tu déplaces un point. Rien de ce qu'il produit ne part jamais vers le robot.

> `robot-panel.js` non plus ne calcule rien : « envoyer » porte une vitesse, pas des pas. C'est `messages.py` qui va chercher la **dernière trajectoire affichée** et la convertit.

---

## Les règles de dépendance

Une règle simple qui, si elle est tenue, garde le projet propre :

```
config  ←  kinematics  ←  motion  ←  robot
                                  ←  server
                                        ↑
                                     viewer
```

**Chaque flèche se lit « peut importer ».** Et donc :

- `kinematics` peut lire `config`. Jamais l'inverse.
- `motion` peut lire `kinematics` et `config`. Il ignore l'existence de `robot` et de `server`.
- `robot` et `server` sont des **feuilles** : personne ne les importe, sauf `cli.py`.
- `viewer` ne parle qu'à `server`, par WebSocket. Jamais de logique métier dans le JS.

Si un jour tu te retrouves à vouloir importer `robot` depuis `motion`, c'est le signal qu'un morceau est mal placé.

---

## Dépendances Python

Volontairement minimal :

| Paquet | Pourquoi | Obligatoire ? |
|---|---|---|
| `numpy` | calcul vectoriel | oui (déjà utilisé) |
| ~~`scipy`~~ | ~~`fsolve` pour la FK numérique~~ | **non — retiré (2026-08-09)** : la FK utilise une trilatération analytique exacte, plus rapide, déterministe et sans dépendance |
| `pydantic` | validation du YAML avec messages d'erreur lisibles | oui — c'est ce qui rend la config sûre |
| `pyyaml` | lecture du YAML | oui |
| `pyserial` | port série | oui |
| `fastapi` + `uvicorn` + `websockets` | serveur HTTP + WebSocket | oui, pour le viewer (`pip install -e .[viewer]`) — **`websockets` comprise** : sans elle, uvicorn sert les fichiers mais refuse la négociation WebSocket, en silence |
| `matplotlib` | figures de documentation | non — seulement `tools/` |
| `pytest` + `httpx` | tests (`httpx` est requis par `fastapi.testclient`) | développement |
| *Node.js* (hors Python) | vérifier le port JS de la cinématique et la géométrie de la scène | non — les tests concernés sont sautés s'il est absent |

> `tools/convert_cad.py` (conversion STEP → GLB via `cadquery`/`pythonocc-core`) n'est **pas nécessaire pour ce projet** (Q7, [04](04-simulation-et-viewer.md#step--la-vraie-limite)) : la CAO se fait sous Onshape, qui exporte du GLTF directement. Gardé comme outil de repli si un STEP externe devait être intégré un jour, sans dépendance installée par défaut.
>
> **Empaquetage (Q11, 2026-08-09) : pas de PyInstaller.** Cible confirmée **Windows uniquement**, une installation Python classique est acceptable pour un usage personnel en atelier.

Three.js est **déposé en local** dans `viewer/vendor/`, pas chargé depuis un CDN : le viewer doit fonctionner sans internet, dans un atelier. Le dépôt se fait une fois, par `python tools/fetch_three.py` (version épinglée r0.169.0) ; `viewer/vendor/` est hors git — ce n'est pas du code du projet.

---

## Point d'entrée unique

Toutes les actions passent par une seule commande, ce qui évite d'avoir dix scripts qui se ressemblent :

```bash
delta check  configs/delta_v1.yaml    # valide une config et affiche les valeurs dérivées
delta torque configs/delta_v1.yaml    # bilan de couple par axe
delta plan   configs/delta_v1.yaml --waypoints "…" [--csv out.csv]
delta sim    configs/delta_v1.yaml    # ouvre le viewer dans le navigateur
delta home   configs/delta_v1.yaml --port COM5 [--sequential]
delta jog    configs/delta_v1.yaml --port COM5 --axis 1 --steps 200
delta run    configs/delta_v1.yaml --port COM5 --speed 0.1 [--approach]
```

**Écrit tel quel le 2026-08-12**, avec deux écarts par rapport à l'esquisse ci-dessus : le chemin de configuration est **positionnel et obligatoire** partout (une trajectoire n'a de sens que pour un robot donné), et `--fake` remplace `--port` pour parler au robot simulé — c'est aujourd'hui le seul mode éprouvé, le firmware 3 axes n'existant pas.

Le drapeau `--speed` est un multiplicateur global appliqué au profil temporel. Il existe pour la tâche 9.1 (« première mise sous tension, vitesse très réduite ») et il ne peut jamais dépasser 1,0.
