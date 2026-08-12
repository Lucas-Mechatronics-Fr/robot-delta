# Simulation — statut des fichiers

> **Ce dossier ne contient plus de code actif.** La cinématique de référence
> vit dans [`delta/kinematics/`](../delta/kinematics/). Les fichiers ci-dessous
> sont conservés comme **témoins historiques**, pas comme code à faire évoluer.

| Fichier | Statut |
|---|---|
| `_archive/delta_robot_simulation.py` | **Archivé le 2026-08-09.** Cinématique d'origine (tâches 1.1 à 1.6). Portée dans `delta/kinematics/delta.py` à l'étape 2 du plan de migration. Conservé comme référence de non-régression : `tests/test_kinematics.py` recopie son IK verbatim et vérifie que la nouvelle donne exactement les mêmes angles. **Ne tourne plus en l'état** — il importe `scipy`, retiré des dépendances. |
| `_archive/delta_simulation_interactive.py` | **Archivé le 2026-08-09.** Contenait la FK analytique par trilatération, désormais l'implémentation principale de `delta/kinematics/delta.py`. |
| `_archive/delta_robot_interactive.html` | **Archivé le 2026-08-12**, l'étape 5 étant faite. Son port JavaScript de la cinématique inverse est repris dans [`viewer/src/kinematics-preview.js`](../viewer/src/kinematics-preview.js) — cantonné à l'affichage, et surveillé par `tools/check_js_parity.py`, qui échoue s'il diverge de `delta/kinematics/delta.py`. Le rendu 3D maison (projection manuelle en canvas 2D) est remplacé par Three.js : c'est le seul vrai abandon de la migration, motivé dans [architecture/04](../documentations/architecture/04-simulation-et-viewer.md#pourquoi-abandonner-le-rendu-maison). |

## Pourquoi les garder

Deux copies d'une même formule finissent toujours par diverger — c'est le
risque que toute l'architecture cherche à éviter. Ces fichiers échappent à la
règle parce qu'ils sont **figés** : ils ne servent qu'à prouver que le portage
n'a rien changé. Si l'un d'eux est modifié un jour, il perd cet unique intérêt.

Voir [08-plan-de-migration.md](../documentations/architecture/08-plan-de-migration.md).
