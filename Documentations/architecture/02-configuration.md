# 02 — Paramétrage du robot

Retour au [README](README.md).

C'est le premier point de la demande : *« paramétrer un robot Delta sur les dimensions / axes / vitesses max / accélérations »*.

---

## Principe

**Un seul fichier YAML décrit entièrement un robot.** Aucune dimension, aucune vitesse, aucune limite n'est écrite en dur dans le code. Changer de robot = changer de fichier.

Trois raisons pratiques :

1. Les paramètres géométriques ne sont **pas encore figés** (tâche 2.2 « todo »). Ils vont bouger, plusieurs fois. Il faut que ça coûte trente secondes.
2. Le banc de test 1 axe et le robot 3 axes sont deux machines différentes qui partagent le même code.
3. Après la calibration (tâche 9.3, « mesure des paramètres réels et recalage du modèle »), les vraies dimensions ne seront pas exactement les dimensions dessinées. Il faudra une version « théorique » et une version « mesurée ». Deux fichiers, aucune modification de code.

---

## Le fichier — `configs/delta_v1.yaml`

```yaml
# ============================================================
#  Robot Delta v1 — configuration de référence
#  Unités : mm, degrés, secondes.
#  ATTENTION : valeurs provisoires tant que la tâche 2.2 n'est pas close.
# ============================================================

name: "Delta v1"
revision: "0.1-provisoire"

# --- GÉOMÉTRIE ------------------------------------------------
# Convention : origine au centre du plateau fixe, Z vers le haut,
# donc l'espace de travail est à Z négatif.
geometry:
  base_radius: 150.0        # Rb — centre base → axe d'articulation moteur
  effector_radius: 50.0     # Re — centre plateau mobile → point d'attache
  upper_arm: 200.0          # L1 — bras entraîné par le moteur
  forearm: 400.0            # L2 — tige de parallélogramme
  arm_angles: [0.0, 120.0, 240.0]   # position des 3 bras autour de Z

# --- AXES -----------------------------------------------------
# Un bloc par axe. Permet de gérer des différences réelles
# entre les trois (offset de zéro, sens de rotation câblé).
axes:
  - name: "A1"
    arm_angle: 0.0
    angle_min: -20.0        # validé tâche 1.6
    angle_max: 90.0
    home_offset: 0.0        # angle réel quand le fin de course déclenche (tâche 9.2)
    direction: 1            # +1 ou -1 : sens de câblage du moteur
  - name: "A2"
    arm_angle: 120.0
    angle_min: -20.0
    angle_max: 90.0
    home_offset: 0.0
    direction: 1
  - name: "A3"
    arm_angle: 240.0
    angle_min: -20.0
    angle_max: 90.0
    home_offset: 0.0
    direction: 1

# --- TRANSMISSION ---------------------------------------------
# Du pas moteur à l'angle du bras. Identique sur les 3 axes.
# Confirmé tâche 4.2 / Q1 (2026-08-08) : courroie crantée GT2, un seul étage.
transmission:
  motor_steps_per_rev: 200  # NEMA17 1,8°, confirmé Q1
  microsteps: 8             # retenu tâche 3.9 (optimum vitesse/résonance)
  gear_ratio_in: 11         # dents poulie moteur, GT2   — confirmé Q1
  gear_ratio_out: 115       # dents poulie sortie, GT2   — confirmé Q1
  efficiency: 0.95          # rendement, utilisé par le bilan de couple (1.8)

# --- LIMITES --------------------------------------------------
# Les limites ARTICULAIRES sont les vraies au sens physique : c'est le
# moteur qui décroche, pas l'effecteur. Mais voir l'avertissement plus
# bas — avec la géométrie provisoire actuelle, ce sont les plafonds
# cartésiens qui brident en pratique.
limits:
  joint_speed_max: 300.0    # °/s — 50 RPM sortie, validé tâche 3.9
  joint_accel_max: 2000.0   # °/s² — ⚠ NON MESURÉ, valeur d'attente — Q2
  joint_jerk_max: null      # optionnel, non utilisé en v1

  # Plafonds cartésiens. ATTENTION : avec la géométrie provisoire
  # actuelle, ce sont EUX qui brident partout, pas les moteurs
  # (mesure du 2026-08-09, voir 03). σ_max ne descend jamais sous
  # 745 mm/s ni l'accélération admissible sous 4970 mm/s² dans le
  # volume déclaré. Il y a donc un facteur ~1,5 de performance
  # inexploité, à récupérer une fois la géométrie figée (Q8).
  cartesian_speed_max: 500.0    # mm/s
  cartesian_accel_max: 3000.0   # mm/s²

  # Marge de sécurité appliquée aux limites articulaires.
  # 0.9 = on n'utilise que 90 % de ce que le matériel supporte.
  safety_factor: 0.9

# --- ESPACE DE TRAVAIL AUTORISÉ -------------------------------
# Volume dans lequel on s'autorise à travailler. Toujours
# strictement inclus dans l'espace atteignable, avec une marge.
workspace:
  shape: "cylinder"
  radius: 120.0
  z_min: -500.0
  z_max: -380.0
  angle_margin: 3.0     # °, on refuse tout point à moins de 3° d'une butée

# --- PLANIFICATION --------------------------------------------
planner:
  sample_period_ms: 5.0     # pas d'échantillonnage temporel — voir 05
  corner_tolerance: 1.0     # mm, arrondi autorisé dans les angles vifs
  min_segment_steps: 1      # un segment envoyé doit faire au moins 1 pas

# --- LIAISON SÉRIE --------------------------------------------
io:
  port: "COM5"
  baudrate: 250000          # voir 06 : 0 % d'erreur à 16 MHz, confirmé par test d'écho (Q4)
  timeout_s: 1.0
  buffer_slots: 32          # taille du buffer côté firmware

# --- MASSES ---------------------------------------------------
# Lues UNIQUEMENT par le bilan de couple (tâche 1.8, delta/dynamics/).
# Aucun module du pipeline de mouvement ne les regarde : le planificateur
# ne connaît pas la dynamique, c'est un choix assumé (voir le README).
# ⚠ Valeurs ESTIMÉES — aucune pesée, aucune CAO. À remplacer dès que les
#   pièces existent : c'est ce qui donnera sa valeur au bilan.
masses:
  upper_arm: 0.150          # un bras supérieur, kg
  forearm_pair: 0.060       # une paire d'avant-bras, kg
  platform: 0.200           # plateau mobile nu, kg
  payload: 0.200            # charge utile visée, kg

# --- MODÈLES 3D -----------------------------------------------
# Reste à `false` tant que les .glb n'existent pas (Q7 : export Onshape,
# CAO pas encore faite). Le viewer sait dessiner le robot sans modèle.
assets:
  enabled: false
  path: "assets/delta_v1"
  anchors: "assets/delta_v1/anchors.yaml"
```

---

## Ce que le code en déduit (`config/derived.py`)

Ces valeurs ne sont **jamais** écrites à la main. Elles sont recalculées à chaque chargement, ce qui rend impossible une incohérence entre le microstepping et les pas/degré.

Avec les valeurs ci-dessus :

| Grandeur dérivée | Formule | Valeur |
|---|---|---|
| microsteps / tour moteur | `200 × 8` | 1 600 |
| rapport de réduction | `115 / 11` | 10,4545 |
| **microsteps / tour de bras** | `1600 × 10,4545` | **16 727,3** |
| **pas par degré** | `16727,3 / 360` | **46,465** |
| pas par radian | `16727,3 / 2π` | 2 662,0 |
| **vitesse max en pas/s** | `300 °/s × 46,465` | **13 939 pas/s** |
| vitesse max après `safety_factor` | `× 0,9` | 12 545 pas/s |
| accélération max en pas/s² (brute) | `2000 × 46,465` | 92 930 pas/s² |
| accélération max après `safety_factor` | `× 0,9` | 83 636 pas/s² |
| longueur bras tendu | `L1 + L2` | 600 mm |
| résolution angulaire | `1 / 46,465` | 0,0215 ° |

**Deux remarques importantes sur ces chiffres.**

*Sur la résolution :* 0,0215° par pas, c'est très fin. La précision réelle du robot ne sera pas limitée par là, mais par le jeu des rotules, la tension de la courroie et la rigidité du châssis — probablement d'un à deux ordres de grandeur au-dessus. Autrement dit, il n'y a aucun bénéfice de précision à gagner en augmentant le microstepping. Et la tâche 3.9 a montré qu'à l'inverse, le baisser ne fait pas gagner de vitesse de façon monotone. Le réglage 1/8 est donc bien à sa place, pour des raisons qui n'ont rien à voir avec la précision.

*Sur les 13 939 pas/s :* c'est le chiffre qui dimensionne tout le côté firmware. Il est analysé dans [06-limites-materielles.md](06-limites-materielles.md). Réponse courte : **ça passe**, avec une marge d'environ 2× sur un Uno, à condition d'utiliser un générateur de pas Bresenham sur timer unique (ce que prévoit déjà la tâche 7.2).

---

## Validation au chargement

`loader.py` refuse de démarrer si quelque chose est incohérent. Quelques contrôles qui valent la peine :

| Contrôle | Pourquoi |
|---|---|
| `forearm > upper_arm` | sinon la géométrie du delta est dégénérée |
| `base_radius > effector_radius` | condition d'un delta classique |
| l'espace de travail déclaré est **entièrement atteignable** | test sur une grille de points ; refuse au démarrage plutôt qu'en plein mouvement |
| `angle_min < angle_max` et écart ≥ 10° | détecte une inversion de saisie |
| `gear_ratio_out > gear_ratio_in` | on réduit, on ne multiplie pas |
| `microsteps` ∈ {1, 2, 4, 8, 16} | les seules valeurs câblables sur A4988 |
| `cartesian_speed_max` atteignable quelque part | sinon la valeur est décorative et masque un problème |
| `sample_period_ms` ≥ 1 ms | en dessous, le débit série ne suit plus |

> **Le contrôle « espace de travail entièrement atteignable » mérite un mot.** Il coûte une seconde au démarrage et il attrape la classe d'erreurs la plus pénible : celle où tout marche jusqu'au jour où tu poses un point dans un coin, et où le robot s'arrête au milieu d'un cycle. Mieux vaut échouer au chargement, dans le calme.

En cas d'échec, le message doit dire quoi faire :

```
configs/delta_v1.yaml : espace de travail non entièrement atteignable.
  Le point (120,0 ; 0,0 ; -380,0) demande un angle de -24,7° sur l'axe A1,
  hors de la plage [-20,0 ; 90,0].
  → réduire workspace.radius sous 108 mm, ou remonter workspace.z_max,
    ou revoir la géométrie (geometry.upper_arm / geometry.forearm).
```

---

## Le cas du banc 1 axe

`configs/delta_bench_1axis.yaml` décrit le banc actuel : même bloc `transmission`, même `limits`, mais un seul axe et pas de géométrie delta. Ça permet de piloter le banc avec le même outil (`delta jog`, `delta home`) et — surtout — de vérifier que les valeurs de transmission et de vitesse sont bien celles qui ont été mesurées en 3.9, sur le matériel qui a servi à les mesurer.

---

## Ce qui n'est *pas* dans la config

Volontairement :

- **Le brochage.** Il appartient au firmware ([3.1](../notes/3.1-pinout-cnc-shield.md)). Le PC n'a pas à savoir que STEP de X est sur D2 ; il envoie « axe 1 », le firmware traduit. Si le brochage était dupliqué des deux côtés, un recâblage exigerait deux modifications cohérentes — donc un jour une seule des deux.
- **Les paramètres du driver** (Vref, courant). C'est un réglage physique au tournevis, pas un paramètre logiciel. Il est consigné dans [3.9](../notes/3.9-vitesse-max-encodeur.md).
- **Les trajectoires.** Elles vivent dans leurs propres fichiers, séparément du robot. Un même programme doit pouvoir tourner sur deux robots.
