# 07 — Questions ouvertes (à trancher ensemble)

Retour au [README](README.md).

Ces questions supposent, pour certaines, des changements de matériel. Elles sont classées par **impact sur l'architecture**, pas par difficulté. Les réponses se remplissent directement dans ce fichier.

**Légende :** 🔴 bloque l'écriture du code · 🟠 à trancher avant la fabrication · 🟢 peut attendre

---

## 🔴 Q1 — Le rapport de réduction est-il bien 11 → 115 ?

**Pourquoi ça compte.** Ce nombre est le facteur de conversion entre le monde du calcul (degrés) et le monde du moteur (pas). Il intervient dans *tout* : la vitesse max en pas/s, la taille des segments, le dimensionnement du buffer, la résolution. Le changer plus tard n'est pas grave côté logiciel (c'est une ligne de config) mais toutes les valeurs chiffrées de [02](02-configuration.md) et [06](06-limites-materielles.md) sont à refaire.

La valeur vient du libellé de la tâche 4.2 : *« moteur + réduction 11→115 + tension courroie »*. Elle n'est confirmée nulle part ailleurs.

**Sous-questions :**
- Poulies 11 et 115 dents, en courroie crantée ? Quel pas (GT2 ?) ?
- Un seul étage, ou deux étages en cascade ?
- Les moteurs sont-ils bien des NEMA17 à 200 pas/tour (1,8°) ? Ou 400 pas/tour (0,9°) ?

> **Réponse (2026-08-08) :** confirmé, 11 → 115. Poulies en courroie crantée GT2, **un seul étage** de réduction. Moteurs NEMA17 à 200 pas/tour (1,8°).
>
> Aucune valeur dérivée ne change : c'est exactement le couple qui était déjà utilisé à titre provisoire dans [02](02-configuration.md).

---

## 🔴 Q2 — Quelle accélération articulaire maximale ?

**Pourquoi ça compte.** C'est le seul paramètre du planificateur qui n'a **aucune base expérimentale**. La tâche 3.9 a mesuré la vitesse max (61 RPM dur, 50 RPM retenu) avec beaucoup de soin, mais pas l'accélération. La valeur de 2 000 °/s² dans la config est une valeur d'attente, posée au doigt mouillé.

Une accélération trop optimiste provoque un décrochage **au démarrage de chaque mouvement** — le mode de défaillance le plus insidieux en boucle ouverte, parce qu'il perd quelques pas à chaque cycle et que la dérive n'apparaît qu'après des dizaines de cycles (c'est exactement ce que cherche la tâche 11.3, endurance).

**Ce que je propose.** Le banc 1 axe et le firmware `test_vitesse_accel_encodeur_delta.ino` savent déjà faire un balayage automatique (commande `b`) avec l'encodeur AS5147U comme juge. Le même principe, appliqué à l'accélération : balayer `accelStepsPerSec2` à vitesse max fixée, et repérer la rupture nette. Une heure de manipulation, avec un montage qui existe déjà.

**Attention à un piège :** l'accélération admissible dépend de l'inertie entraînée. Le banc à vide donnera une valeur optimiste par rapport au robot complet, avec ses bras, son plateau et sa charge utile. Prévoir une marge, puis remesurer sur le robot monté (tâche 9.x).

> **Réponse : toujours ouverte, mais le contexte a changé (2026-08-10).**
>
> **Ce qui a été mesuré (note [3.10](../notes/3.10-couple-utilisable-banc-charge.md)) :** l'accélération **n'était pas** le facteur limitant des décrochages observés au banc chargé. À charge et vitesse identiques, passer de 1 076 °/s² à 200 °/s² — un facteur 5,4 — donne un écart identique **à la deuxième décimale**. C'est le couple de gravité seul qui décrochait.
>
> Cela ne mesure pas `joint_accel_max` pour autant : ça montre seulement que 200 et 1 076 °/s² sont tous deux *au-dessus* de ce que le couple disponible permettait à cette charge. **La valeur de 2 000 °/s² reste une valeur d'attente inventée.**
>
> **Et elle est devenue plus critique.** Avec L1 = 120 mm, la même vitesse cartésienne demande plus de rotation articulaire : sur le pick-and-place de référence, l'accélération articulaire de pointe atteint **1 543 °/s², soit 77 % des 2 000** — contre une marge bien plus large avec L1 = 200. Le planificateur travaille donc près d'une limite non mesurée.
>
> **Note (2026-08-08), close :** le **test de charge pignon/courroie** évoqué ici a été fait le 2026-08-09. La courroie et la liaison poulie/arbre sont **hors de cause** — chute d'un bloc sans cliquetis, et poulie 11 dents collée sur l'arbre, donc aucune vis de pression en jeu.
>
> ---
>
> **TRANCHÉE (2026-08-10).** Mesurée au banc 1 axe (firmware `test_vitesse_accel_encodeur_delta.ino`, commande `B`, note [3.11](../notes/3.11-acceleration-max-sous-charge.md)), à **300 g / 110 mm** — une charge délibérément proche du plafond de couple utilisable mesuré en [3.10](../notes/3.10-couple-utilisable-banc-charge.md) (0,324–0,392 N·m), donc à faible marge dynamique disponible.
>
> **Le décrochage n'est pas survenu à un seuil unique.** Un premier balayage grossier (pas ×1,3) trouvait le même palier de rupture sur 4 essais — un résultat trompeur : un second balayage fin (pas ×1,05) a montré que la rupture varie en réalité entre **9 724 °/s² (pire cas)** et **13 031 °/s² (meilleur cas)** sur 5 essais identiques, une dispersion d'environ 40 % que le pas grossier ne pouvait pas voir. La rupture elle-même reste nette à chaque essai (décrochage moteur confirmé, courroie hors de cause au trait de feutre) — c'est sa localisation qui varie, pas sa nature.
>
> **Valeur retenue : `joint_accel_max` = 9 000 °/s²** — sous le pire cas observé (9 724 °/s², tenu 5/5), marge d'environ 8 %. Décision assumée de rester sous la pire mesure plutôt que sous la moyenne (~12 000 °/s², où 3 essais sur 5 cassent).
>
> **Conséquence sur la cadence :** 9 000 °/s² représente **~4,5× la valeur d'attente (2 000)** et le planificateur n'en consomme que **17 %** (1 543 °/s², contre 77 % de l'ancienne valeur d'attente). Le temps de cycle de référence (1,019 s) est donc confirmé, pas à recalculer.
>
> **Réserve explicite :** une seule masse mesurée (300 g/110 mm), pas de balayage multi-masses — la pente qui transposerait proprement à l'inertie réelle du robot (bras + plateau + charge, différente de celle du banc) n'a pas été établie. À remesurer sur le robot monté une fois cette inertie connue (tâche 9.x). Détail complet, tableaux et décisions dans la note [3.11](../notes/3.11-acceleration-max-sous-charge.md).

---

## 🔴 Q3 — Streaming permanent, ou exécution autonome ?

**Pourquoi ça compte.** C'est la question la plus structurante de la liste, et la plus coûteuse à changer d'avis.

| | **Streaming** (retenu par défaut) | **Autonome** |
|---|---|---|
| Le PC | doit rester branché pendant tout le mouvement | lance et peut se déconnecter |
| Le programme est stocké | nulle part | sur carte SD |
| Matériel supplémentaire | aucun | lecteur SD (~5 €) + broches SPI |
| **Problème de broches** | — | SPI = D11/D12/D13, **or D11 est Z-limit et D12/D13 sont filtrés RC** → recâblage nécessaire |
| Usage réaliste | mise au point, essais, production supervisée | cellule qui tourne seule |
| Complexité firmware | faible | élevée (système de fichiers + planification embarquée) |

Le mode autonome n'est pas une simple option à cocher : il faudrait que le firmware sache lire un fichier **et** planifier, ce qui ramène toute la complexité qu'on a justement sortie du microcontrôleur en [05](05-communication-robot.md). Sur un Uno, c'est déraisonnable.

**Ma recommandation : streaming.** Ça correspond à l'usage décrit dans l'objectif du projet (« robot piloté depuis la simulation »), et un PC branché en permanence n'est pas une contrainte forte pour un projet d'atelier. Si l'autonomie devient un besoin, c'est un argument pour une carte 32 bits, pas pour complexifier l'Uno.

> **Réponse (2026-08-08) :** streaming, conformément à la recommandation. C'était déjà l'hypothèse de travail de tout le dossier — aucun document à modifier.

---

## 🟠 Q4 — Ta carte accepte-t-elle 250 000 baud ?

**Pourquoi ça compte.** À 16 MHz, 250 000 baud tombe exactement juste (0 % d'erreur d'horloge) alors que 115 200 a 2,1 % d'erreur — voir [06](06-limites-materielles.md#le-choix-du-débit--250-000-plutôt-que-115-200). C'est gratuit et strictement meilleur, mais les clones d'Arduino n'ont pas tous le même pont USB-série.

**Test :** cinq minutes. Un sketch qui renvoie en écho tout ce qu'il reçoit, à 250 000 baud, et un script Python qui envoie 100 000 octets aléatoires et compte les erreurs. Zéro erreur → on garde 250 000. Sinon, retour à 115 200, sans conséquence (l'occupation passe de 10 % à 23 %, ce qui reste confortable).

**Sous-question :** quel pont USB-série sur ta carte — ATmega16U2 (Arduino officiel) ou CH340 (clone) ?

> **Réponse (2026-08-09) :** **250 000 baud confirmé.** Pont USB-série identifié formellement comme **CH340** (VID:PID `1A86:7523`, port COM5). Sketch `echo_test_baudrate.ino` flashé via `arduino-cli`, puis `test_baudrate_250000.py --port COM5 --baud 250000` : **100 000 octets envoyés, zéro erreur**, 23 285 o/s effectifs. On garde 250 000 baud, pas de repli à 115 200 nécessaire.

---

## 🟠 Q5 — La pince sera-t-elle tout-ou-rien ou proportionnelle ?

**Pourquoi ça compte.** C'est le point dur nº 1 de [06](06-limites-materielles.md) : **les six broches PWM de l'Uno sont déjà toutes consommées**, et la bibliothèque `Servo` entre en conflit avec le Timer1 de la génération de pas.

| Choix | Conséquence |
|---|---|
| **Tout-ou-rien** (ventouse + électrovanne, ou pince pneumatique) | ✅ le problème disparaît. Une broche logique + un MOSFET suffisent. C'est aussi le choix classique pour un delta de pick-and-place. |
| **Servo proportionnel** | ⚠️ nécessite un PCA9685 en I2C sur A4/A5 (~3 €). Fonctionne bien, mais c'est un composant et un câblage de plus. |

Cette décision remonte aussi dans la CAO (tâche 4.5, interface de fixation d'effecteur) et dans le bilan de puissance (2.5) — mieux vaut la prendre avant de dessiner le plateau mobile.

**Sous-question :** quel type d'objet le robot doit-il saisir ? Ça détermine souvent la réponse à lui seul.

> **Réponse (2026-08-08) :** **tout-ou-rien**, avec un module **Grove — Electromagnet v1.1**. C'est un électro-aimant piloté par une simple broche logique (le module embarque déjà son transistor de commande) — exactement le cas « tout-ou-rien » recommandé par ce document. Ça implique que les objets saisis doivent être **ferromagnétiques**.
>
> Broche retenue : **D12** (`SpnEn` sur le CNC Shield), déjà repérée dans [06](06-limites-materielles.md#-point-dur-nº-1--plus-aucune-broche-pwm) comme le candidat filtré-RC sans conséquence pour du tout-ou-rien. Le point dur nº 1 de 06 est donc résolu.

---

## 🟠 Q6 — L'arrêt d'urgence coupera-t-il la puissance ?

**Pourquoi ça compte.** C'est le point dur nº 2 de [06](06-limites-materielles.md). Aujourd'hui, l'E-STOP est câblé sur RST : il redémarre le microcontrôleur mais **laisse les moteurs alimentés**. Un arrêt d'urgence doit retirer l'énergie des actionneurs par un contact physique, indépendamment du logiciel.

**Ce que je propose :** un bouton champignon à accrochage qui coupe le 12 V des drivers (directement ou via un contacteur selon le courant), avec un contact auxiliaire vers RST pour que le firmware sache qu'il repart de zéro. Quelques euros, une demi-heure de câblage. Tâche 6.3.

**Sous-question :** quel courant total sur le 12 V ? Trois moteurs à 1,0 A/phase donnent un ordre de grandeur de 4 à 6 A côté alimentation — au-delà de ~3 A, un interrupteur seul ne suffit plus et il faut un contacteur.

> **Réponse (2026-08-08) :** le principe est acté — **champignon à accrochage + coupure physique du 12 V**, avec contact auxiliaire vers RST. Tâche 6.3 du suivi de projet couvre ça, marquée prioritaire.
>
> **Sous-question, encore ouverte :** le courant mesuré au banc sur le moteur actuel est bien plus bas que prévu — **~0,2 à 0,3 A en DC**, contre l'ordre de grandeur de 4 à 6 A estimé ici (3 × 1,0 A/phase). L'alimentation disponible délivre **5 A**.
>
> Cet écart n'est pas forcément une erreur : le courant côté bus 12 V d'un driver à découpage (chopper) est généralement inférieur au courant de phase réglé par le Vref, surtout à faible vitesse — l'un est un courant de bobine, l'autre un courant moyen d'alimentation après hachage. Mais 0,2-0,3 A vient d'**un seul moteur, probablement à l'arrêt ou en mouvement lent** ; ce n'est pas encore la mesure qui compte, qui est le courant total des **trois moteurs**, sous charge réelle (le delta tient le plateau contre la gravité en permanence — voir tâche 2.5), à vitesse et accélération max.
>
> **Point d'attention avant de choisir interrupteur seul ou contacteur :** si le courant réel se rapproche de l'estimation initiale (4-6 A), c'est **déjà à la limite des 5 A disponibles** sur l'alimentation — ça mérite d'être mesuré tôt, avant même de dimensionner le contact de coupure. À vérifier avec la tâche 2.5 (bilan de puissance) et/ou au montage des 3 axes (6.1).

---

## 🟠 Q7 — Le modèle CAO sera-t-il exporté par pièce mobile ?

**Pourquoi ça compte.** C'est la contrainte détaillée en [04](04-simulation-et-viewer.md#la-contrainte-qui-remonte-jusquà-la-cao). **Un STEP monolithique ne peut pas être animé** : pour que les bras bougent à l'écran, il faut un fichier par corps mobile, avec l'origine placée sur l'axe de rotation.

Prévu dès le départ, ça ne coûte rien (c'est une case à cocher à l'export). Découvert après, ça oblige à retoucher l'assemblage ou à corriger des repères à la main.

**Sous-questions :**
- Quel logiciel de CAO ? (SolidWorks, Fusion 360, FreeCAD, Onshape…) — détermine si l'export GLTF direct est possible, ce qui éviterait le passage par STEP.
- Le modèle existe-t-il déjà, même partiellement ? La phase 4 est entièrement en « todo ».
- Peut-on exclure la visserie de l'export ? Elle représente souvent la moitié des triangles pour aucune valeur visuelle.

À porter dans la tâche 4.7 (revue d'assemblage CAO).

> **Réponse (2026-08-08) :**
> 1. **Onshape**, avec export **GLTF direct** — pas de passage par STEP pour le viewer. Confirmé par un usage professionnel de cet export.
> 2. **Le modèle n'existe pas encore.** Ordre de travail prévu : CAO d'un seul bras (module d'axe, tâche 4.2), puis duplication ×3.
>    *Mise à jour 2026-09-04 : ce point n'est plus vrai. La CAO a été faite hors dépôt (Onshape), les pièces fabriquées et la machine assemblée — tâches 4.2 à 4.5 et 4.8 closes. Ce qui manque est **l'export** GLTF par pièce mobile, jamais réalisé : c'est lui, et lui seul, qui tient la tâche 14.5 bloquée. Reporté sur la tâche 4.7.*
> 3. **Visserie exclue au maximum de l'export**, même pratique de simplification qu'en usage professionnel.
>
> Conséquence directe sur [04](04-simulation-et-viewer.md#step--la-vraie-limite) : la voie A/B de conversion STEP→GLB (`cadquery`/`pythonocc-core`, `tools/convert_cad.py`) devient **inutile pour ce projet** — Onshape court-circuite entièrement cette étape.

---

## 🟢 Q8 — Quand les paramètres géométriques seront-ils figés ?

Tâche 2.2. Les valeurs d'origine (Rb = 150, Re = 50, L1 = 200, L2 = 400) étaient explicitement des exemples — l'en-tête de `delta_robot_simulation.py` le disait : *« À ADAPTER »*. **Elles ne le sont plus depuis le 2026-08-10, voir la réponse en bas de section.**

**Ce n'est pas bloquant** — c'est justement l'intérêt de tout mettre en fichier de configuration. Mais tant que ces valeurs bougent, aucun chiffre de temps de cycle, d'espace de travail ou de bilan de couple n'a de sens durable.

**Sous-question, à l'envers :** quels sont la **course XY/Z utile**, la **charge utile** et la **cadence** visées (tâche 2.1) ? Ce sont ces exigences qui devraient déterminer la géométrie, pas l'inverse. Le logiciel peut aider : une fois `kinematics` et `workspace` en place, balayer des combinaisons (Rb, Re, L1, L2) et retenir celles qui couvrent la course voulue avec la meilleure marge angulaire est un calcul de quelques minutes.

> **Méthode actée (2026-08-08) :** partir du **couple utilisable des moteurs** (tâche 1.8, bilan de couple), et en déduire la **charge utile** qui laisse un **reach** acceptable — plutôt que de fixer le reach en premier et découvrir après coup qu'il n'est pas tenable en couple.
>
> ---
>
> **TRANCHÉE (2026-08-10). Géométrie figée :**
>
> | Paramètre | Avant | **Retenu** |
> |---|---|---|
> | `upper_arm` (L1) | 200 mm | **120 mm** |
> | `forearm` (L2) | 400 mm | **300 mm** |
> | `base_radius` (Rb) | 150 mm | 150 mm (inchangé) |
> | `effector_radius` (Re) | 50 mm | 50 mm (inchangé) |
> | Espace de travail | r 120, Z −500→−380 | **r 120, Z −315→−250** (65 mm de course) |
> | Charge utile | 200 g (supposée) | **50 g (déduite)** |
>
> **Le point de départ est une mesure, pas une hypothèse.** Le banc 1 axe chargé (note [3.10](../notes/3.10-couple-utilisable-banc-charge.md)) donne un **couple moteur utilisable de 0,0326 N·m** — la borne démontrée (300 g à 110 mm tenus 20 cycles ; 363 g décrochent), pas une interpolation.
>
> **Le facteur qui a tout décidé :** `utilisable / maintien = 0,35`. Le couple de maintien mesuré (0,093 N·m) n'est pas exploitable ; s'y fier faisait croire la géométrie L1 = 200 tenable alors qu'elle ne permettait **aucune charge utile**.
>
> **Contrainte assumée :** les moteurs (42BYTGH425) sont **de récupération** et l'utilisateur souhaite les conserver. La géométrie a donc été adaptée au moteur, et non l'inverse. Un NEMA17 de 40 mm (0,4 N·m de maintien) aurait permis de garder L1 = 200 avec une large marge — option écartée sciemment.
>
> **Bilan avec la géométrie retenue :** 0,026 N·m requis pour 50 g, soit **80 % du disponible** (20 % de marge). Temps de cycle **1,019 s** sur le pick-and-place de référence, contre 1,100 s avant : la vitesse est préservée, ce qui était la contrainte posée.
>
> **Arbitrage L2.** Raccourcir L2 réduit la hauteur utile mais achète de la marge de couple, de la compacité et de la rigidité :
>
> | L2 | Hauteur utile à r = 120 | Marge à 50 g |
> |---|---|---|
> | 400 mm | 90 mm | 8 % |
> | 350 mm | 80 mm | 14 % |
> | **300 mm** | **65 mm** | **20 %** |
>
> 300 mm retenu : 8 % de marge sur des masses qui ne sont encore que des **objectifs de conception** était jugé trop mince.
>
> **Ce qui reste à confirmer :** les masses (bras 60 g, paire d'avant-bras 22,5 g, plateau 80 g) sont des objectifs que la CAO (tâche 4.2) devra tenir. Le couple requis leur étant quasi proportionnel, **tout dépassement se paie directement sur la charge utile** — à 20 % de marge, une structure 20 % plus lourde annule la charge utile.

---

## 🟢 Q9 — Quel type de capteur de fin de course ?

**Pourquoi ça compte.** La séquence de prise d'origine décrite en [05](05-communication-robot.md#prise-dorigine-tâche-75) fait une approche lente pour la répétabilité, parce qu'un interrupteur mécanique a un point de bascule qui dépend de la vitesse d'approche. Un capteur optique ou inductif est bien plus répétable et permettrait de simplifier la séquence.

Ça influence aussi la précision du zéro machine (tâche 9.2), donc la précision absolue de tout le robot.

**Sous-questions :**
- Mécanique, optique ou inductif ?
- Contact NO ou NF ? (**le NF est plus sûr** : un fil coupé se voit immédiatement au lieu de passer inaperçu)
- Anti-rebond matériel prévu, ou logiciel ?

> **Réponse (2026-08-09) :** **contacteurs mécaniques**, en contact **NF**, avec un **anti-rebond logiciel** (fenêtre de garde de quelques ms dans le firmware — D9/D10/D11 ne sont pas filtrées matériellement par le CNC Shield, contrairement à D12/D13/A0-A3).
>
> Conséquence : la séquence de prise d'origine en trois temps (approche rapide → dégagement → approche lente, [05](05-communication-robot.md#prise-dorigine-tâche-75)) reste nécessaire telle quelle — elle ne se simplifie que pour un capteur sans contact, ce qui n'est pas le cas ici.

---

## 🟢 Q10 — L'effecteur doit-il pouvoir s'orienter ?

**Pourquoi ça compte.** Un delta à 3 bras donne 3 degrés de liberté en translation ; le plateau reste toujours parallèle à la base. Si les pièces à déposer doivent être **orientées**, il faut un quatrième axe (arbre télescopique central ou moteur embarqué sur le plateau).

Ce n'est pas une petite évolution : ça change la cinématique, la structure de `Trajectory` (une composante de plus), le protocole (un axe de plus), et le budget de broches de l'Uno — déjà saturé.

Rien dans le suivi de projet ne mentionne un 4ᵉ axe, donc je suppose **non**. Mais autant l'acter, parce que l'ajouter après coup coûte cher.

> **Réponse (2026-08-09) :** **non pour la v1.** Candidat explicite pour une **v2**, avec changement de microcontrôleur (l'Uno n'a plus la marge de broches ni, potentiellement, la marge CPU pour un 4ᵉ axe indépendant — voir [06](06-limites-materielles.md#le-seuil-au-delà-duquel-il-faudrait-changer-de-carte)). Rien à changer dans l'architecture v1 : c'était déjà l'hypothèse de travail.

---

## 🟢 Q11 — Sur quel PC, et faut-il un exécutable autonome ?

Le viewer tourne dans un navigateur, le cœur en Python. Deux choses à savoir :

- **Windows uniquement, ou aussi Linux ?** Sans importance pour le code, mais ça détermine ce qu'on teste.
- **Faut-il un exécutable double-cliquable**, ou une installation Python est-elle acceptable ? Empaqueter (PyInstaller) est faisable mais ajoute une étape de compilation et complique le déboguage. Pour un usage personnel en atelier, une installation Python est bien plus simple à maintenir.

> **Réponse (2026-08-09) :** **Windows uniquement**, **installation Python acceptable** — pas d'exécutable PyInstaller.

---

## Récapitulatif

| # | Question | Impact | Bloque |
|---|---|---|---|
| Q1 | Rapport de réduction 11→115 ? | 🔴 | tous les chiffres de conversion |
| Q2 | Accélération articulaire max ? | 🔴 ✅ tranchée | rien — 9 000 °/s² mesurés, cadence confirmée |
| Q3 | Streaming ou autonome ? | 🔴 | `robot/`, le firmware, le choix de carte |
| Q4 | 250 000 baud accepté ? | 🟠 ✅ tranchée | rien — confirmé, zéro erreur au test |
| Q5 | Pince tout-ou-rien ou proportionnelle ? | 🟠 | CAO 4.5, électronique, budget broches |
| Q6 | E-stop coupe la puissance ? | 🟠 | sécurité, tâche 6.3 |
| Q7 | CAO exportée par pièce mobile ? | 🟠 | l'esthétique du viewer, tâche 4.7 |
| Q8 | Géométrie figée quand ? | 🟢 ✅ tranchée | rien — L1=120, L2=300, charge 50 g |
| Q9 | Type de fin de course ? | 🟠 | répétabilité du homing |
| Q10 | Orientation de l'effecteur ? | 🟢 | toute l'architecture si la réponse est oui |
| Q11 | PC cible, empaquetage ? | 🟢 | rien |

**Les trois rouges (Q1, Q2, Q3) devraient être traitées en premier.** Q1 est une vérification de quelques minutes, Q3 est une décision à prendre, Q2 est une mesure d'une heure sur un banc qui existe déjà.
