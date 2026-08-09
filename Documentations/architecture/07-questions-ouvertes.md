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

> **Réponse :**
> _(à remplir — mesure à planifier ensemble, sur le banc 1 axe)_
>
> **Note (2026-08-08) :** en préparant cette mesure, un second test apparaît nécessaire — un **test de charge sur l'ensemble pignon/courroie** pour valider le couple disponible et dimensionner le robot (choix moteur/réduction). Distinct de la mesure d'accélération à vide : celle-ci valide *jusqu'où on peut accélérer*, celle-là valide *ce que la transmission peut réellement transmettre en couple*. À planifier avec la même session banc.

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

> **Réponse :**
> _(à remplir)_ — carte confirmée être un **clone** (pont probablement CH340, à vérifier). Test d'écho prévu **2026-08-09 matin**.
>
> Outil prêt : `Firmware/echo_test_baudrate/echo_test_baudrate.ino` (à flasher) + `Firmware/tools/test_baudrate_250000.py --port COMx` (envoie 100 000 octets aléatoires, compte les erreurs). Pour tester le repli à 115200, reflasher le sketch avec `BAUD = 115200` et relancer le script avec `--baud 115200`.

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
> 3. **Visserie exclue au maximum de l'export**, même pratique de simplification qu'en usage professionnel.
>
> Conséquence directe sur [04](04-simulation-et-viewer.md#step--la-vraie-limite) : la voie A/B de conversion STEP→GLB (`cadquery`/`pythonocc-core`, `tools/convert_cad.py`) devient **inutile pour ce projet** — Onshape court-circuite entièrement cette étape.

---

## 🟢 Q8 — Quand les paramètres géométriques seront-ils figés ?

Tâche 2.2, toujours en « todo ». Les valeurs actuellement dans le code (Rb = 150, Re = 50, L1 = 200, L2 = 400) sont explicitement des exemples — l'en-tête de `delta_robot_simulation.py` le dit : *« À ADAPTER »*.

**Ce n'est pas bloquant** — c'est justement l'intérêt de tout mettre en fichier de configuration. Mais tant que ces valeurs bougent, aucun chiffre de temps de cycle, d'espace de travail ou de bilan de couple n'a de sens durable.

**Sous-question, à l'envers :** quels sont la **course XY/Z utile**, la **charge utile** et la **cadence** visées (tâche 2.1) ? Ce sont ces exigences qui devraient déterminer la géométrie, pas l'inverse. Le logiciel peut aider : une fois `kinematics` et `workspace` en place, balayer des combinaisons (Rb, Re, L1, L2) et retenir celles qui couvrent la course voulue avec la meilleure marge angulaire est un calcul de quelques minutes.

> **Réponse (2026-08-08) :** reste ouverte sur les chiffres, mais la **méthode** est actée : partir du **couple utilisable des moteurs** (tâche 1.8, bilan de couple), et en déduire la **charge utile** qui laisse un **reach** acceptable — plutôt que de fixer le reach en premier et découvrir après coup qu'il n'est pas tenable en couple. Ordre cohérent avec le suivi de projet, où 1.8 est déjà marquée prioritaire et alimente directement 2.1 (cahier des charges).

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
| Q2 | Accélération articulaire max ? | 🔴 | le planificateur (`motion/timing.py`) |
| Q3 | Streaming ou autonome ? | 🔴 | `robot/`, le firmware, le choix de carte |
| Q4 | 250 000 baud accepté ? | 🟠 | rien (repli sans conséquence) |
| Q5 | Pince tout-ou-rien ou proportionnelle ? | 🟠 | CAO 4.5, électronique, budget broches |
| Q6 | E-stop coupe la puissance ? | 🟠 | sécurité, tâche 6.3 |
| Q7 | CAO exportée par pièce mobile ? | 🟠 | l'esthétique du viewer, tâche 4.7 |
| Q8 | Géométrie figée quand ? | 🟢 | rien (tout est en config) |
| Q9 | Type de fin de course ? | 🟠 | répétabilité du homing |
| Q10 | Orientation de l'effecteur ? | 🟢 | toute l'architecture si la réponse est oui |
| Q11 | PC cible, empaquetage ? | 🟢 | rien |

**Les trois rouges (Q1, Q2, Q3) devraient être traitées en premier.** Q1 est une vérification de quelques minutes, Q3 est une décision à prendre, Q2 est une mesure d'une heure sur un banc qui existe déjà.
