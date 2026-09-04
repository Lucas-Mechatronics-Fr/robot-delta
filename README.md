# Robot Delta

Robot delta 3 axes piloté depuis une simulation, cible : cycle pick-and-place.
Arduino Uno + CNC Shield V3 + A4988, boucle ouverte en v1.

**Version figée : `0.2.0` — 2026-08-12**

---

## État

| Domaine | État |
|---|---|
| Cinématique & simulation (phase 1) | ✅ complète — 1.7 (planification) et 1.8 (couple) closes |
| Specs machine (phase 2) | 🟠 géométrie figée (2.2) ; cahier des charges (2.1) et budgets broches/CPU/puissance à écrire |
| Banc de test 1 axe (phase 3) | ✅ vitesse, accélération et couple mesurés |
| Logiciel PC | ✅ **complet pour ce qui ne dépend de rien d'autre** — config, cinématique, couple, planification, protocole, viewer 3D |
| CAO, firmware 3 axes, robot réel | ❌ pas commencés — ce sont eux qui bloquent la suite |

### Ce qui tourne

```bash
pip install -e .
delta check  configs/delta_v1.yaml     # valide la config, affiche les valeurs dérivées
delta torque configs/delta_v1.yaml     # bilan de couple par axe (tâche 1.8)
delta plan   configs/delta_v1.yaml     # temps de cycle + ce qui bride, et où (tâche 1.7)
delta run    configs/delta_v1.yaml --fake --approach    # rejoue contre le robot simulé
pytest                                 # 263 tests

pip install -e .[viewer]               # fastapi, uvicorn, websockets
python tools/fetch_three.py            # dépose Three.js en local, une fois
delta sim    configs/delta_v1.yaml     # viewer 3D → http://127.0.0.1:8000
```

| Module | Contenu |
|---|---|
| `delta/config/` | schéma YAML validé, valeurs dérivées (pas/degré, pas/s…) |
| `delta/kinematics/` | IK, FK analytique, jacobien, atteignabilité, enveloppe |
| `delta/dynamics/` | bilan de couple — dimensionnement seul, hors pipeline |
| `delta/motion/` | chemin, limites σ_max(s), profil temporel, échantillonnage, export en pas |
| `delta/robot/` | protocole série + CRC, robot simulé, client avec contrôle de flux, port réel |
| `delta/server/` | HTTP + WebSocket pour le viewer ; `messages.py` porte toute la logique, `pilot.py` possède le port série |
| `viewer/` | Three.js local — robot procédural, points de passage, lecture à l'horloge murale, **pilotage de la machine** |
| `configs/` | `delta_v1.yaml` (robot cible), `delta_bench_1axis.yaml` (banc) |

**Vérifications qui comptent :** aller-retour IK→FK à 2,5·10⁻¹³ mm · non-régression exacte contre la cinématique d'origine · jacobien analytique = différences finies · parité Python/JavaScript à 2,1·10⁻¹³ ° sur 859 points · streaming éprouvé contre `fake.py` avec injection de fin de course, segment perdu, `ACK` abîmé et assèchement de buffer.

### Ce qui n'existe pas encore

Trois manques, tous matériels ou dépendants du matériel. **Les fins de course** ne sont pas montées (tâches 4.6 / 6.2) : sans elles, pas de homing, donc l'origine se pose à la main au jog et se perd à chaque ouverture du port série — `HOME` est refusé par le firmware. **L'arrêt d'urgence ne coupe pas la puissance** (tâche 6.3) : il est câblé sur RST, il redémarre l'Uno. **La pince n'existe pas** (phase 10) : `GRIPPER` est refusé, faute d'électro-aimant câblé. Côté logiciel, il manque l'export GLTF des pièces (la CAO vit sous Onshape, hors dépôt) et donc le chargement des modèles dans le viewer, et la garde d'angle embarquée dans le firmware (tâche 7.6, aujourd'hui assurée côté PC seulement).

**Ce qui a changé depuis :** le firmware de trajectoire existe (`Firmware/segment_3axes` 0.7) et le pick-and-place de référence tourne sur la machine assemblée à vitesse pleine (tâche 8.4, 2026-09-03). Depuis le 2026-09-04, il se lance **depuis le viewer** : poser ses points, cliquer « envoyer » (tâche 14.6). Le panneau porte aussi le jog et la pose de l'origine, parce que tout doit tenir dans une seule ouverture de port — l'ouvrir redémarre l'Uno et efface l'origine posée à la main.

---

## Chiffres clés

| | |
|---|---|
| Réduction | 11 → 115 (GT2, un étage) · NEMA17 200 pas/tour · microstep 1/8 |
| Résolution | 46,465 pas/degré (16 727 pas/tour de bras) |
| Vitesse max | 300 °/s = 50 RPM sortie = 13 939 pas/s — mesurée (note 3.9) |
| Accélération max | 9 000 °/s² — mesurée au banc, 300 g/110 mm (note 3.11) |
| Butées | -20° / +90° |
| Couple moteur **utilisable** | 32,6 mN·m mesurés · rapport utilisable/maintien = **0,35** |
| Géométrie | Rb 150 · Re 50 · L1 120 · L2 300 mm — **figée** (Q8) |
| Espace de travail | cylindre r 120 mm, Z −315 → −250 · charge utile **50 g** |
| Temps de cycle | **1,019 s** sur le pick-and-place de référence |

---

## Limites connues

- **Boucle ouverte.** Aucun retour de position ; la dérive par pertes de pas est le mode de défaillance à surveiller.
- **Masses estimées.** Le bilan de couple est structurellement juste, numériquement indicatif : les masses sont des *objectifs de conception* que la CAO devra tenir. Tout dépassement se paie directement sur les 50 g de charge utile.
- **Accélération mesurée sur un seul cas.** 9 000 °/s² à 300 g/110 mm, sur le banc 1 axe — pas de balayage multi-masses, donc pas transposable tel quel à l'inertie du robot monté. À remesurer en phase 9.
- **E-STOP câblé sur RST : ne coupe pas la puissance moteur.** Solution actée, câblage à faire (tâche 6.3).
- **Le réglage ne rend que 4 % de cadence.** Mesuré dans le viewer le 2026-08-12 : relever `cartesian_speed_max` de 500 à 800 mm/s fait passer le cycle de 1,019 s à 0,979 s. Le plafond cartésien bride bien 97 % du trajet, mais la courbure des coins et les moteurs reprennent la main dès qu'on le relâche. *(Cette ligne annonçait auparavant « ~1,5× de performance disponible » — c'était faux.)*
- **Le rendu 3D n'est pas testé automatiquement.** Les tests garantissent que le robot est dessiné là où la cinématique le place, pas que l'image est lisible. Ça se regarde.

---

## Questions ouvertes

Les 11 questions d'architecture sont tranchées. Une seule garde une part ouverte :

| # | Sujet | Ce qui manque |
|---|---|---|
| Q6 | Arrêt d'urgence | le principe est acté (champignon coupant le 12 V) ; le calibre du contact attend la mesure du courant réel des 3 moteurs (tâche 2.5) |

Ce qui bloque le projet n'est plus une décision, ni même la CAO ou le firmware — la machine est assemblée et rejoue une trajectoire complète. Ce sont **les fins de course** (4.6 / 6.2), qui commandent le homing et le zéro machine, et **la chaîne d'arrêt d'urgence** (6.3), qui commande la suite : plus la machine va vite, plus l'absence de coupure de puissance coûte cher.

---

## Documentation

| | |
|---|---|
| [documentations/architecture/](documentations/architecture/) | architecture logicielle — commencer par son `README.md` |
| [documentations/notes/](documentations/notes/) | notes techniques datées (mesures, décisions, root causes) |
| [project-tracker/kanban.html](project-tracker/kanban.html) | suivi des 13 phases |
| `graphify-out/` | graphe de connaissances — **non versionné**, à générer par `graphify update .` |

**Règle de maintenance :** toute décision listée dans `documentations/architecture/07-questions-ouvertes.md` doit être propagée via `09-tracabilite.md`. Voir `CLAUDE.md`.

---

## Environnement

Python 3.14 · numpy, pyyaml, pydantic, pyserial · Windows.
`scipy` n'est pas requis (FK analytique). Optionnels : `matplotlib` (figures), `fastapi`/`uvicorn`/`websockets` (viewer), `httpx` (tests du serveur).
**Node.js** est optionnel lui aussi : il ne sert qu'à vérifier le port JavaScript de la cinématique et la géométrie de la scène (`tests/test_viewer_js.py`, sautés s'il est absent).
