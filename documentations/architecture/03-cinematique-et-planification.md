# 03 — Cinématique et planification de mouvement

Retour au [README](README.md).

C'est le cœur du logiciel (tâche 1.7, écrite le 2026-08-09 : `delta/motion/`). Ce document explique **pourquoi** le découpage en quatre étapes (`path` → `limits` → `timing` → `trajectory`) est le bon, avant de décrire chaque brique.

---

## Le problème, en une image

Tu veux que l'effecteur aille du point A au point B à 400 mm/s.

Sur un robot cartésien, c'est immédiat : chaque moteur bouge proportionnellement, la conversion est un simple facteur d'échelle.

Sur un delta, **non**. Le rapport entre « vitesse de l'effecteur » et « vitesse des moteurs » change du tout au tout selon l'endroit où tu te trouves :

### Ce que ça donne concrètement — recalculé le 2026-08-10

> Chiffres **mesurés sur la géométrie figée** (Q8 : Rb 150, Re 50, **L1 120, L2 300**), espace déclaré r = 120 / Z [−315 ; −250], avec `joint_speed_max` = 300 °/s et le facteur de sécurité de 0,9. Ils remplacent les mesures du 2026-08-09, faites sur L1 200 / L2 400, désormais périmées. Reproductible par `tests/test_kinematics.py`.

σ_max, la vitesse d'avancement maximale admissible avant qu'un moteur n'atteigne sa limite :

```
  Direction X, en descendant sur l'axe central     Direction X, en s'écartant à z = -285
    z = -250 mm  ....   713 mm/s                     r =   0 mm  ....   826 mm/s
    z = -270 mm  ....   780 mm/s                     r =  40 mm  ....   943 mm/s
    z = -290 mm  ....   840 mm/s                     r =  80 mm  ....   976 mm/s  ← maximum
    z = -315 mm  ....   899 mm/s                     r = 120 mm  ....   786 mm/s

  ---- au-delà de l'espace déclaré ----             Sur tout le volume déclaré :
    z = -350 mm  ....   940 mm/s                      min 487 · médiane 751 · max 1189 mm/s
    z = -390 mm  ....   811 mm/s                      rapport max/min = 2,4
    z = -400 mm  ....   653 mm/s
    z = -410 mm  ....  hors d'atteinte
```

**Deux constats qui survivent au changement de géométrie :**

1. **La variation n'est pas monotone avec le rayon.** σ_max *augmente* du centre jusqu'à r ≈ 80 mm, puis redescend. L'intuition « le bord est toujours plus contraignant » reste fausse — un test qui l'affirmait avait échoué en 2026-08-09, et c'est le test qui avait tort.
2. **Le rapport est de 2,4, pas d'un ordre de grandeur**, à l'intérieur de l'espace déclaré. La divergence vers zéro se produit **en dehors** du volume, vers z ≈ −407 (bras tendu à L1 + L2 = 420 mm). C'est le rôle de `angle_margin` que de garder cette zone hors d'atteinte.

### ⚠ Ce qui a changé de sens avec le gel de la géométrie

Avec L1 = 200 / L2 = 400, σ_max ne descendait **jamais** sous 745 mm/s, contre un `cartesian_speed_max` de 500 : le plafond de confort bridait partout, et les moteurs n'étaient jamais limitants. `02` et ce document l'affirmaient, et un test témoin le figeait.

**Ce n'est plus vrai.** σ_max descend maintenant à **487 mm/s**, soit **sous** le plafond de 500. Les moteurs redeviennent limitants à certains endroits du volume déclaré.

Conséquence pratique : l'argument « de toute façon le plafond cartésien bride partout, un planificateur jacobien n'est pas indispensable » n'est plus recevable. C'est exactement le cas que `motion/limits.py` sait traiter, en prenant en chaque point `min(σ_max, plafond)`. Le test témoin `test_motors_are_now_binding_somewhere_in_the_workspace` fige ce nouveau fait et alertera si la situation se réinverse.

### La conséquence, elle, tient toujours

- Une consigne « 400 mm/s » n'a pas le même coût moteur selon l'endroit : à volume constant, le facteur va du simple au triple.
- Un profil calculé en cartésien puis converti en angles **peut violer les limites moteur** à certains endroits du trajet. En boucle ouverte, cette violation ne se voit pas : elle se traduit par une perte de pas, donc une dérive de position sans le moindre message d'erreur ([2.6](../notes/2.6-strategie-boucle-ouverte.md)).
- Et surtout, la géométrie **n'est pas figée** (Q8). Ces chiffres changeront. Un planificateur qui raisonne sur le jacobien reste juste quand la géométrie bouge ; un plafond cartésien réglé à la main devra être re-réglé à chaque fois — et personne ne saura dire s'il l'a été correctement.

> **Nuance importante, à ne pas perdre de vue** ([06](06-limites-materielles.md) et [02](02-configuration.md)) : avec les valeurs actuelles, σ_max ne descend jamais sous 745 mm/s alors que `cartesian_speed_max` vaut 500 mm/s. **Aujourd'hui, c'est donc le plafond de confort qui bride partout, et jamais les moteurs.** La machinerie du jacobien reste nécessaire (géométrie non figée, contrainte d'accélération, marge à exploiter), mais il faut être honnête sur le fait qu'elle ne mord pas encore. Un test témoin (`test_cartesian_ceiling_is_currently_the_binding_limit`) échouera le jour où ça changera.

**D'où le découpage.** On sépare la *forme* du trajet du *timing* du trajet, et on calcule le timing en connaissant, en chaque point, ce que le trajet coûte réellement aux moteurs.

---

## Les quatre étapes

```
 waypoints          ┌──────────┐   courbe         ┌──────────┐
 [(x,y,z), ...] ───▶│  path.py │  paramétrée ────▶│ limits.py│
                    └──────────┘  par s∈[0,L]     └────┬─────┘
                                                       │ σ_max(s), a_max(s)
                                                       ▼
   Trajectory       ┌───────────────┐   σ(s)      ┌──────────┐
   horodatée   ◀────│ trajectory.py │◀────────────│ timing.py│
   + validée        └───────┬───────┘             └──────────┘
                            │
                            ▼
                     ┌────────────┐
                     │ stepgen.py │ ──▶ (Δpas₁, Δpas₂, Δpas₃, durée)
                     └────────────┘
```

---

## Étape 1 — `path.py` : la forme, sans le temps

Un `Path` est une courbe qu'on parcourt de `s = 0` à `s = L` (en mm d'abscisse curviligne). Il n'a **aucune notion de temps ni de vitesse**.

Interface :

```python
class Path:
    length: float                      # L, en mm
    def point(self, s) -> np.ndarray   # position (x,y,z)
    def tangent(self, s) -> np.ndarray # direction unitaire du mouvement
    def curvature(self, s) -> float    # utile pour les limites d'accélération
```

Trois implémentations suffisent pour commencer :

| Classe | Usage |
|---|---|
| `LineSegment` | A → B en ligne droite |
| `ArcSegment` | arc de cercle (reprend `trajectory_circle()` de l'existant) |
| `CompositePath` | enchaîne des segments, en **arrondissant les angles vifs** |

### L'arrondi des angles (`corner_tolerance`)

Si on enchaîne deux droites qui forment un angle, la direction change instantanément — ce qui exigerait une accélération infinie. Le planificateur n'a alors pas le choix : il doit **s'arrêter complètement** dans le coin.

Pour un pick-and-place, s'arrêter à chaque coin est une perte de temps considérable. La solution standard est d'insérer un petit arc de raccordement qui reste à moins de `corner_tolerance` millimètres du coin théorique :

```
        B                        B  (point théorique, jamais atteint)
        │                       ╱│
        │           →         ╱  │  ← l'écart max reste ≤ corner_tolerance
   A────┘              A────╯    ┘
   arrêt obligatoire        passage continu
```

C'est un compromis explicite entre précision et fluidité, exposé dans la config. Pour un point de dépose où la position exacte compte, on met une tolérance nulle sur ce point précis : le robot s'y arrête franchement.

---

## Étape 2 — `limits.py` : ce que le trajet coûte aux moteurs

### Le jacobien (`kinematics/jacobian.py`)

Le jacobien est la matrice qui répond à la question : *si l'effecteur bouge à la vitesse **v**, à quelle vitesse tournent les moteurs ?*

```
   θ̇ = J(P) · v          θ̇ : 3 vitesses moteur (rad/s)
                          v  : vitesse de l'effecteur (mm/s)
                          J  : matrice 3×3 qui dépend de la position P
```

Pour le delta, elle se dérive proprement. Pour chaque bras *i*, la contrainte mécanique est « la longueur de l'avant-bras est constante » :

```
   ‖ P + Re·u_i − E_i(θ_i) ‖ = L2
```

où `E_i(θ_i)` est la position du coude. En dérivant par rapport au temps et en notant **d**ᵢ le vecteur de l'avant-bras (du coude vers le point d'attache) :

```
   d_i · v  =  ( d_i · ∂E_i/∂θ_i ) · θ̇_i
```

ce qui donne directement chaque ligne de la matrice. Les cas à surveiller :

- **`d_i · ∂E_i/∂θ_i → 0`** : l'avant-bras devient perpendiculaire au déplacement possible du coude. La vitesse moteur nécessaire explose. C'est la singularité du bord de l'espace de travail, et c'est exactement ce contre quoi `workspace.angle_margin` protège.
- **Matrice `[d_1; d_2; d_3]` mal conditionnée** : le plateau perd le contrôle d'une direction. Ça arrive quand les trois avant-bras deviennent coplanaires — plutôt en haut de l'espace de travail sur un delta.

> **En pratique, pour la première version :** calcule le jacobien par **différences finies** sur l'IK existante (bouger le point de 0,01 mm dans chaque direction, regarder de combien les angles changent). C'est dix lignes, ça marche, et ça permet d'avancer. Le jacobien analytique viendra ensuite pour la vitesse d'exécution — et le test qui compare les deux est une excellente vérification que la formule analytique est juste.

### La courbe de vitesse limite

On note **σ** la vitesse d'avancement le long du chemin (en mm/s). Comme la direction du mouvement est imposée par le chemin, on a :

```
   v = tangent(s) · σ        et donc        θ̇ = [ J(P(s)) · tangent(s) ] · σ
                                                └──────── g(s) ────────┘
```

`g(s)` est un vecteur de 3 nombres : **« combien de °/s par mm/s »** pour chaque moteur, à cet endroit précis. Le respect de la limite moteur devient alors une simple division :

```
   σ_max(s) = min sur les 3 axes de  ( joint_speed_max / |g_j(s)| )
```

C'est cette courbe qu'on affiche dans le viewer. Elle est **le** diagnostic utile : elle montre d'un coup d'œil quel endroit du trajet bride tout le reste, et lequel des trois moteurs est en cause.

```
   σ_max
   (mm/s)
    600 ┤     ╭──────╮
        │    ╱        ╲
    400 ┤   ╱          ╲          ← ici A2 est le facteur limitant :
        │  ╱            ╲╮           le bras y est presque tendu
    200 ┤ ╱              ╰──╮
        │╱                  ╰────
      0 ┼──────────────────────────
        0                         L    s (mm)
```

On applique aussi les plafonds cartésiens de confort (`cartesian_speed_max`) et le `safety_factor`, en prenant à chaque fois le minimum.

---

## Étape 3 — `timing.py` : quand est-on où ?

On a maintenant, pour chaque endroit du chemin, la vitesse maximale admissible. Il reste à trouver un profil de vitesse **réalisable** : qui ne dépasse jamais cette courbe, qui part de zéro, qui finit à zéro, et qui respecte en plus l'accélération maximale.

L'algorithme standard, dit *passe avant / passe arrière*, tient en trois étapes et se dessine bien :

```
   σ  ┤ ····╱‾‾‾‾‾‾╲····            ···· courbe limite σ_max(s)
      │   ╱ ╲      ╱ ╲             ──── profil retenu
      │  ╱   ╲    ╱   ╲
      │ ╱     ╲  ╱     ╲
      │╱       ╲╱       ╲
    0 ┼──────────────────────
      0                    L

   1. PASSE AVANT   : on part de σ=0 et on accélère au maximum,
                      en se faisant écrêter par σ_max(s).
   2. PASSE ARRIÈRE : on part de la fin, σ=0, et on remonte
                      en décélérant au maximum.
   3. RÉSULTAT      : en chaque point, le minimum des deux.
```

La passe arrière est indispensable : sans elle, le robot accélérerait joyeusement jusqu'à un endroit où la limite chute brutalement, et il serait alors trop tard pour freiner. C'est exactement le raisonnement du « je vois le virage trop tard ».

Enfin, on intègre pour obtenir le temps : `t(s) = ∫ ds/σ(s)`.

### Simplification retenue pour la v1 — et son vrai coût

La contrainte d'accélération rigoureuse s'écrit :

```
   θ̈ = g(s)·σ̇ + g'(s)·σ²        avec  |θ̈_j| ≤ joint_accel_max
```

Le terme `g'(s)·σ²` est l'équivalent d'une force centrifuge : il consomme du budget d'accélération dans les virages, sans qu'on aille plus vite. Le prendre en compte proprement demande une intégration soignée avec détection des « points de commutation ».

**La v1 l'ignore** et traite l'accélération comme une simple borne `|σ̇| ≤ a_eff(s)` sur l'avancement. Cela tient en une centaine de lignes au lieu de plusieurs centaines avec des cas dégénérés pénibles à déboguer, et ne se justifie pas tant que le robot ne tourne pas.

> ⚠️ **Correction du 2026-08-09 — cette simplification n'est PAS conservatrice.**
> Ce document affirmait qu'elle l'était (« le robot ira un peu moins vite que le maximum théorique »). C'est faux, et l'implémentation le montre : le terme ignoré **consomme** du budget d'accélération, donc l'omettre produit un plan **optimiste**. Sur le pick-and-place de référence avec des plafonds cartésiens larges, l'accélération articulaire réelle atteint **13 600 °/s² pour une limite de 2 000** — un facteur 7.
>
> Ce qui protège le projet n'est donc pas l'algorithme, mais un **contrôle a posteriori** : `motion/trajectory.py::validate()` recalcule vitesse et accélération articulaires sur les échantillons réellement produits, et lève `PlanningError` si une limite est violée. La trajectoire optimiste est refusée, jamais envoyée. Le témoin `test_v1_simplification_is_optimistic_not_conservative` fige ce constat.

### La limite de courbure — ajout par rapport à ce document

Le planificateur applique une contrainte que ce document ne prévoyait pas :

```
   σ_max_courbure(s) = √( cartesian_accel_max / κ(s) )
```

**Pourquoi.** Sans elle, arrondir un coin ne coûterait rien — la courbe σ_max(s) issue du jacobien ne pénalise presque pas les virages — et le planificateur les prendrait à pleine vitesse. Le temps de cycle serait optimiste et l'arrondi absurde.

**Effet de bord à connaître.** Elle épingle l'accélération centripète à *exactement* `cartesian_accel_max` dans tous les coins, quel que soit le rayon de l'arc. Conséquence contre-intuitive, mesurée :

| Réglage modifié | Accélération articulaire de pointe |
|---|---|
| référence (`corner_tolerance` 1 mm, `cartesian_accel_max` 3 000) | 824 °/s² |
| `corner_tolerance` **3 mm** | 815 °/s² — **quasi inchangé** |
| `cartesian_accel_max` **1 000** | 353 °/s² — divisé par 2,3 |

Autrement dit : **quand l'accélération articulaire coince, le levier est `cartesian_accel_max`, pas `corner_tolerance`.** Le message d'erreur de `validate()` le dit explicitement, parce que l'intuition pousse dans l'autre sens.

---

## Étape 4 — `trajectory.py` : le résultat validé

Forme réelle, telle qu'implémentée le 2026-08-09 :

```python
@dataclass(frozen=True)
class Trajectory:
    times: np.ndarray          # (M,) secondes depuis le début
    points: np.ndarray         # (M, 3) effecteur, mm
    thetas: np.ndarray         # (M, 3) moteurs, RADIANS
    speeds: np.ndarray         # (M,) mm/s, vitesse cartésienne (viewer)
    sample_period: float       # s
    config_revision: str       # la config qui l'a produite
```

Deux écarts par rapport à la version esquissée dans ce document, tous deux assumés :

- **les angles sont en radians**, pas en degrés — la règle du projet est « degrés dans le YAML, radians partout en aval, conversion unique dans `config/derived.py` » ([delta/kinematics/delta.py](../../delta/kinematics/delta.py)). Mettre des degrés ici aurait créé une deuxième frontière de conversion ;
- **`joint_speed` n'est pas stocké** mais calculé à la demande par `joint_speeds()` (et `joint_accels()`), par différences finies sur l'échantillonnage réel. Stocker une grandeur dérivable, c'est se donner l'occasion qu'elle désynchronise.

**Une garantie structurelle :** un objet `Trajectory` ne peut être construit que par le planificateur, et le planificateur lève `PlanningError` plutôt que de produire une trajectoire qui viole une limite (`validate()`, appelé par `plan_path()`). Le module `robot` n'accepte **que** des `Trajectory`.

Le contrôle porte sur les **échantillons réellement produits**, pas sur le modèle continu : c'est ce qui sera envoyé au robot, et c'est ce qui rattrape la simplification optimiste de l'étape 3.

C'est la différence entre « il faut penser à vérifier avant d'envoyer » et « il est impossible d'envoyer quelque chose de non vérifié ». Sur une machine qui peut se casser toute seule en boucle ouverte, ça vaut le détour.

Le champ `config_revision` sert à empêcher un scénario réaliste et désagréable : calculer une trajectoire, modifier la config, et exécuter l'ancienne trajectoire sur les nouveaux réglages. `client.py` refuse si la révision ne correspond pas.

---

## `stepgen.py` : angles → pas, sans dérive

Conversion évidente en apparence, avec un piège classique.

**Ce qu'il ne faut pas faire :** convertir chaque *incrément* d'angle en un nombre entier de pas. L'erreur d'arrondi de chaque échantillon s'ajoute à la précédente, et sur 10 000 échantillons la position dérive de plusieurs degrés.

**Ce qu'il faut faire :** calculer à chaque échantillon la position absolue cible en pas, puis prendre la différence.

```python
target[k] = round(angles[k] * steps_per_deg)      # position ABSOLUE en pas
delta[k]  = target[k] - target[k-1]               # incrément à envoyer
```

L'erreur reste alors bornée à un demi-pas en permanence, quelle que soit la longueur du programme. Elle ne s'accumule jamais, parce que chaque cible est recalculée depuis l'angle absolu.

La sortie est la liste de segments envoyée au firmware :

```
   (Δpas₁, Δpas₂, Δpas₃, durée_µs)
```

Les segments à zéro pas sur les trois axes sont regroupés, pour ne pas gaspiller de bande passante avec des paquets qui ne font rien : 200 trames par seconde pour ne rien faire, c'est de la liaison et du CPU firmware pour rien. Le seuil est `planner.min_segment_steps`.

> **Correction à l'implémentation (2026-08-09) : le regroupement ne fond pas l'attente dans le mouvement suivant.** Cette page prescrivait « fusionnés avec le suivant » ; la durée totale est bien conservée, mais le mouvement se trouve **étalé sur l'attente qui le précède** — « attends 64 ms puis bouge en 5 ms » devient « bouge lentement pendant 69 ms ». Le robot arrive au même endroit au même instant, par un horaire différent. L'immobilité part donc dans ses propres trames (plafonnées à 65 535 µs par le `uint16` de `duration_us`). Sur un temps d'arrêt de 195 ms, ça fait 3 trames au lieu de 39 — l'essentiel de l'économie — sans toucher à l'horaire.
>
> **Deuxième correction, plus subtile :** le dernier segment est fusionné dans le précédent quand il est plus court qu'une période d'échantillonnage. `sample_trajectory` ajoute un échantillon final tombant exactement sur la fin du mouvement, donc l'intervalle qui le précède ne dure que le reste — 1 488 µs sur la trajectoire de référence. Un pas dans 1 488 µs *ressemble* à 672 pas/s alors que le robot est à l'arrêt, et le firmware s'en sert pour distinguer une fin propre d'un assèchement de buffer ([05](05-communication-robot.md#que-se-passe-t-il-si-le-buffer-se-vide-quand-même)). Sans cette fusion, **toute trajectoire complète se terminait par une fausse alerte.**

Enfin, `duration_us` est un `uint16` : tout segment dépassant 65 535 µs est redécoupé, en visant à chaque morceau la cible cumulée `round(total × j / n)` — la même technique que ci-dessus, pour que la somme des morceaux vaille exactement le total.

---

## Parité Python ↔ JavaScript

Le viewer a besoin d'une IK côté navigateur pour donner un retour immédiat quand tu déplaces un point à la souris — un aller-retour vers Python à chaque image serait fragile. Le port JS existe déjà dans `simulation/delta_robot_interactive.html` et il sera repris.

**Mais deux implémentations d'une même formule finissent toujours par diverger**, et une divergence silencieuse ici signifie que l'écran ment. Deux garde-fous :

1. **Règle stricte** : le JS ne sert qu'à colorer et positionner à l'écran. Aucune donnée produite par le JS ne part vers le robot. La trajectoire exécutée est toujours recalculée en Python.
2. **Test automatique** : `tools/check_js_parity.py` évalue l'IK Python et l'IK JS (via Node) sur une grille de quelques milliers de points de l'espace de travail, et échoue si l'écart dépasse 10⁻⁶ rad. Il tourne avec les tests.

Le second point est ce qui rend le premier tenable dans la durée.

---

## Tests

Les tests qui rapportent le plus, par ordre de valeur :

| Test | Ce qu'il attrape |
|---|---|
| **IK → FK ≈ identité** sur une grille de points | à peu près toute erreur de signe, de convention d'angle ou de repère. Le test le plus rentable du projet. Déjà fait à la main dans le `__main__` de l'existant — il suffit de l'automatiser. |
| Jacobien analytique ≈ jacobien par différences finies | valide la formule dérivée à la main |
| Aucun échantillon de `Trajectory` ne dépasse `joint_speed_max` | la propriété centrale du planificateur |
| Idem pour l'accélération (par différences sur `joint_speed`) | idem |
| `Σ Δpas × pas_par_degré ≈ angle final − angle initial` | valide `stepgen` et l'absence de dérive |
| Une trajectoire hors espace de travail **lève** une exception | valide que le garde-fou est bien un garde-fou |
| Parité JS ↔ Python | l'écran ne ment pas |
