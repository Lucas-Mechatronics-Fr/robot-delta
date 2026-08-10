# Robot Delta

Robot delta 3 axes piloté depuis une simulation, cible : cycle pick-and-place.
Arduino Uno + CNC Shield V3 + A4988, boucle ouverte en v1.

**Version figée : `0.1.1` — 2026-08-10**

---

## État

| Domaine | État |
|---|---|
| Cinématique & simulation (phase 1) | ✅ modèle validé, 1.7 et 1.8 en cours |
| Specs machine (phase 2) | 🟠 géométrie non figée (2.2), CPU/RAM chiffrés |
| Banc de test 1 axe (phase 3) | ✅ Vmax mesurée à 50 RPM sortie |
| Logiciel PC | 🟠 socle livré (config + cinématique + couple) |
| CAO, firmware 3 axes, robot réel | ❌ pas commencés |

### Ce qui tourne

```bash
pip install -e .
delta check  configs/delta_v1.yaml     # valide la config, affiche les valeurs dérivées
delta torque configs/delta_v1.yaml     # bilan de couple par axe (tâche 1.8)
pytest                                 # 49 tests
```

| Module | Contenu |
|---|---|
| `delta/config/` | schéma YAML validé, valeurs dérivées (pas/degré, pas/s…) |
| `delta/kinematics/` | IK, FK analytique, jacobien, atteignabilité |
| `delta/dynamics/` | bilan de couple — dimensionnement seul, hors pipeline |
| `configs/` | `delta_v1.yaml` (robot cible), `delta_bench_1axis.yaml` (banc) |

**Vérifications :** aller-retour IK→FK à 2,5·10⁻¹³ mm sur 1737 points · non-régression exacte (10⁻¹²) contre `simulation/delta_robot_simulation.py` · jacobien analytique = différences finies.

### Ce qui n'existe pas encore

`delta/motion/` (planification), `delta/robot/` (protocole série), `delta/server/` + `viewer/` (simulation 3D), firmware 3 axes.

---

## Chiffres clés

| | |
|---|---|
| Réduction | 11 → 115 (GT2, un étage) · NEMA17 200 pas/tour · microstep 1/8 |
| Résolution | 46,465 pas/degré (16 727 pas/tour de bras) |
| Vitesse max | 300 °/s = 50 RPM sortie = 13 939 pas/s — mesurée (note 3.9) |
| Accélération max | 2 000 °/s² — **estimée, jamais mesurée** |
| Butées | -20° / +90° |
| Couple moteur requis | 123 mN·m au pire cas — masses estimées |
| Géométrie | Rb 150 · Re 50 · L1 200 · L2 400 mm — **provisoire** |

---

## Limites connues

- **Boucle ouverte.** Aucun retour de position ; la dérive par pertes de pas est le mode de défaillance à surveiller.
- **Accélération non mesurée.** Le seul paramètre du planificateur sans base expérimentale.
- **Géométrie non figée.** Tout chiffre d'espace de travail, de temps de cycle ou de couple est provisoire.
- **Masses estimées.** Le bilan de couple est structurellement juste, numériquement indicatif.
- **E-STOP câblé sur RST : ne coupe pas la puissance moteur.** Solution actée, câblage à faire (tâche 6.3).
- **Plafonds cartésiens sous-exploités.** Mesuré : ~1,5× de performance disponible non utilisée.

---

## Questions ouvertes

3 sur 11 restent ouvertes — aucune ne bloque le développement logiciel.

| # | Sujet | Manque |
|---|---|---|
| Q2 | Accélération articulaire max | une mesure sur le banc 1 axe |
| Q4 | 250 000 baud | un test d'écho (outillage prêt dans `firmware/`) |
| Q8 | Géométrie | des chiffres, issus du bilan de couple |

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
`scipy` n'est pas requis (FK analytique). `matplotlib` et `fastapi` sont optionnels.
