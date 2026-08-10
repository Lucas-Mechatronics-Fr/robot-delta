# 06 — Limites matérielles

Retour au [README](README.md).

Ce document chiffre ce que le matériel actuel (**Arduino Uno + CNC Shield V3 + A4988**) permet et interdit. Il alimente les tâches **2.3** (budget de broches) et **2.4** (budget CPU/RAM), toutes deux encore ouvertes.

**Résumé :** quatre voyants verts, un orange, **un rouge**. Le rouge restant concerne l'arrêt d'urgence — pas le mouvement lui-même.

| Sujet | Verdict |
|---|---|
| Génération des pas (CPU) | 🟢 marge ≈ 3× |
| RAM pour le buffer | 🟢 ≈ 40 % libre à 32 emplacements |
| Débit série | 🟢 10 % d'occupation à 250 000 baud |
| Réserve du buffer face à Windows | 🟢 **mesuré (2026-08-09) : occupation minimale 94 %** |
| **Broche pour la pince** | 🟢 **résolu (Q5) : électro-aimant tout-ou-rien sur D12** |
| **Arrêt d'urgence sur RST** | 🔴 **ne coupe pas la puissance moteur — solution actée (Q6), câblage à faire (tâche 6.3)** |

---

## 🟢 Budget CPU — la génération des pas passe

C'était l'inquiétude légitime de la tâche 2.4. Elle se lève, à une condition d'architecture précise.

**Le chiffre à tenir : 13 939 pas/s par axe** (50 RPM sortie, dérivé en [02](02-configuration.md)).

L'erreur à ne pas commettre serait de donner un timer à chaque axe. Le pire cas — trois axes à pleine vitesse — produirait alors 41 800 interruptions par seconde, soit 382 cycles disponibles par interruption à 16 MHz. Intenable une fois le prologue et l'épilogue d'ISR payés trois fois.

**Avec un Bresenham 3 axes sur un timer unique** (ce que prévoit déjà la tâche 7.2), le timer bat à la cadence de l'axe le plus rapide et **un seul** déclenchement pilote les trois. Le pire cas retombe à 13 939 interruptions/s :

```
   16 000 000 cycles/s ÷ 13 939 int/s  =  1 148 cycles par période de pas
```

Estimation de la dépense, à la façon de GRBL (une ISR pour lever les impulsions, une seconde pour les rabaisser) :

| Poste | Cycles | Part |
|---|---|---|
| Prologue + épilogue ISR de pas | ~70 | 6 % |
| Corps Bresenham 3 axes | ~130 | 11 % |
| ISR de retombée des impulsions | ~60 | 5 % |
| Réception série (2 600 o/s × ~50 cy) | ~10 équiv. | 1 % |
| CRC + gestion du buffer | ~15 équiv. | 1 % |
| **Total** | **~285** | **~25 %** |

**Environ 75 % du CPU reste libre.** Point de comparaison indépendant : GRBL atteint ~30 000 pas/s sur ce même matériel. On en demande 13 939, soit 46 %. Les deux estimations concordent.

> **La condition à ne pas perdre de vue :** ce verdict tient *uniquement* pour un firmware qui se contente d'exécuter des segments pré-calculés. Y ajouter la cinématique inverse ou une planification de trajectoire retournerait le résultat — c'est précisément le raisonnement qui a conduit au choix « le PC calcule tout » en [05](05-communication-robot.md).

---

## 🟢 Budget RAM — 2 048 octets, ça tient

| Poste | Octets |
|---|---|
| Buffer de segments : 32 × 14 o | 448 |
| Tampon série en réception (circulaire) | 128 |
| Tampon série en émission | 64 |
| État machine, positions, drapeaux, config | ~250 |
| Pile (appels + ISR imbriquées) | ~400 |
| **Total** | **~1 290 / 2 048** (63 %) |

Marge : ~750 octets. Passer à 64 emplacements coûterait 448 octets de plus (~1 740 o, 85 %) — faisable, mais la marge de pile deviendrait mince, et le débordement de pile sur AVR est une panne silencieuse et déroutante.

**Recommandation :** démarrer à 32 emplacements, faire remonter la RAM libre mesurée dans la trame `STATUS`, et n'augmenter qu'au vu du chiffre réel.

La Flash (32 ko) n'est pas un sujet : GRBL, bien plus riche, y tient.

---

## 🟢 Débit série

| Grandeur | Valeur |
|---|---|
| Descendant (segments) | 200/s × 13 o = **2 600 o/s** |
| Montant (ACK) | 200/s × 8 o = **1 600 o/s** |
| Capacité à 250 000 baud (8N1) | 25 000 o/s |
| **Occupation** | **~10 % descendant, ~6 % montant** |

> La ligne montante annonçait 7 octets par `ACK` : l'octet `LEN` était oublié dans le décompte. Corrigé le 2026-08-09 à l'implémentation du protocole. L'occupation reste inchangée à l'arrondi près (6,4 %).

### Le choix du débit : 250 000 plutôt que 115 200

Un détail qui a des conséquences réelles. L'UART de l'AVR dérive son horloge du quartz 16 MHz par un diviseur entier — tous les débits ne tombent donc pas juste :

| Débit visé | Diviseur | Débit réel | Erreur |
|---|---|---|---|
| 115 200 | 16 (avec U2X) | 117 647 | **+2,1 %** |
| **250 000** | 7 (avec U2X) | **250 000** | **0 %** |
| 500 000 | 3 (avec U2X) | 500 000 | 0 % |

En 8N1, l'échantillonnage se désynchronise au-delà d'environ 2,5 % d'écart cumulé entre les deux extrémités. À 115 200, on consomme déjà 2,1 % de ce budget rien qu'avec l'Arduino — ça fonctionne, mais sans marge pour la dérive thermique ou un câble médiocre.

**250 000 baud est exact et parfaitement supporté** par les ponts USB-série (CH340, ATmega16U2). C'est ce que fait Marlin par défaut, pour cette raison exacte. **Confirmé sur cet exemplaire (Q4) :** pont CH340 (VID:PID `1A86:7523`), test d'écho de 100 000 octets à 250 000 baud, zéro erreur.

---

## 🟢 Réserve du buffer : 160 ms face à Windows — mesuré

32 emplacements × 5 ms = **160 ms d'avance** sur le mouvement.

C'était le point faible connu de l'architecture « le PC calcule tout ». Windows n'est pas un système temps réel : un antivirus, une indexation de disque ou un ramasse-miettes Python peuvent geler un thread plus longtemps que ça.

**Mesure du 2026-08-09** (`tools/bench_stream.py`, ce PC, pick-and-place de référence, 220 segments, 12 passes) :

| Condition | Occupation minimale du buffer | Écart d'horaire |
|---|---|---|
| usage normal | **94 %** (30/32 emplacements) | +38 ms |
| pause de 50 ms injectée en plein mouvement | **69 %** (22/32) | +39 ms |

Le buffer ne descend jamais à plus de deux emplacements sous le plein en marche normale. Une pause délibérée de 50 ms coûte exactement les 10 emplacements attendus (50 ms / 5 ms) et reste très au-dessus du seuil de 50 %. **La réserve de 160 ms est confortable sur cette machine** ; le verdict 🟠 passe au vert.

Trois précautions avant de considérer l'affaire close :

- La mesure est faite **contre `fake.py`**, donc sans la latence USB réelle (0,5 à 2 ms par aller-retour sur Windows). Elle mesure la capacité du PC à produire et à écrire, pas la liaison — qui, elle, a été mesurée séparément à 23 271 o/s pour 2 600 o/s nécessaires.
- Elle est **propre à ce PC** (Q11 : Windows uniquement, cette machine). À refaire si la cible change.
- Elle a été prise **sans session longue ni charge de fond réelle**. Le vrai test est de la relancer un jour où l'antivirus se réveille — d'où le drapeau `--charge`, qui simule ce cas.

L'écart d'horaire de +38 ms est constant et n'est pas une dérive : c'est le coût fixe de la poignée de main et du remplissage initial du buffer, payé une fois avant que le mouvement ne démarre.

Le comportement en cas de vidage reste **sûr** (décélération contrôlée, aucun pas perdu) — c'est un incident de production, pas de sécurité. Si un jour la réserve descend sous 50 %, allonger les segments à 10 ms (320 ms de réserve) coûte une ligne de config.

---

## 🟢 Point dur nº 1 (résolu) — plus aucune broche PWM, mais la pince n'en a pas besoin

### Le constat

L'Uno a exactement **six** sorties PWM matérielles : D3, D5, D6, D9, D10, D11. Voici ce qu'en fait la machine complète, d'après [3.1](../notes/3.1-pinout-cnc-shield.md) et [3.2](../notes/3.2-fins-de-course-abort-hold-resume.md) :

| Broche | PWM ? | Affectation |
|---|---|---|
| D0 / D1 | — | série USB — intouchables |
| D2 | non | X STEP |
| **D3** | **oui** | **Y STEP** |
| D4 | non | Z STEP |
| **D5** | **oui** | **X DIR** |
| **D6** | **oui** | **Y DIR** |
| D7 | non | Z DIR |
| D8 | non | EN (câblé en dur sur le shield) |
| **D9** | **oui** | **X limit** |
| **D10** | **oui** | **Y limit** |
| **D11** | **oui** | **Z limit** |
| **D12** | non | SpnEn — **GRIPPER** (électro-aimant Grove, tout-ou-rien — Q5), filtré RC |
| D13 | non | SpnDir — libre, filtré RC |
| A0–A3 | non | Abort / Hold / Resume / CoolEn — **filtrés RC** |
| A4 / A5 | non | I2C — libres |
| RST | — | E-STOP |

**Les six broches PWM sont consommées.** Il n'en resterait aucune pour un servo proportionnel (tâche 10.x, phase « Effecteur »).

### Et le contournement logiciel ne marche pas non plus

La bibliothèque `Servo` d'Arduino n'utilise pas de PWM matériel : elle génère les impulsions par interruption, sur **Timer1**. Or Timer1 est le timer 16 bits, c'est-à-dire exactement celui que la génération de pas va réclamer (c'est le choix de GRBL, et le bon). **Conflit direct.**

Reste Timer2 (8 bits), mais générer une impulsion servo de 1 à 2 ms avec une précision de quelques microsecondes, sur un CPU qui est interrompu 28 000 fois par seconde par la génération de pas, produira une gigue importante. Un servo alimenté par un signal instable vibre et chauffe.

### Les options, par ordre de préférence

| Option | Coût | Verdict |
|---|---|---|
| **Effecteur tout-ou-rien** (ventouse + électrovanne, ou pince pneumatique) piloté par une broche logique + MOSFET | ~0 € | ✅ **le plus simple**. Le filtrage RC de D12/A3 ralentit les fronts de quelques millisecondes — sans importance pour un tout-ou-rien. Et une ventouse est de toute façon le choix classique pour un delta de pick-and-place. |
| **Driver PWM externe PCA9685 en I2C** sur A4/A5 | ~3 € | ✅ propre. 16 canaux PWM matériels, timing généré par le composant donc insensible à la charge CPU. La solution si un servo est indispensable. |
| Servo piloté uniquement à l'arrêt, impulsion générée en bloquant les interruptions | 0 € | ⚠️ ne fonctionne que robot immobile. Acceptable pour une pince (on serre à l'arrêt), mais fragile. |
| Passer à un MCU 32 bits | changement de carte | à n'envisager que si d'autres raisons s'y ajoutent |

> **Tranché (Q5, 2026-08-08) : tout-ou-rien**, avec un module **Grove — Electromagnet v1.1**. Ce point dur disparaît entièrement : une broche logique (**D12**, filtrée RC — sans conséquence pour du tout-ou-rien) suffit à piloter le module, qui embarque son propre transistor de commande. Aucun PCA9685, aucun conflit de timer.
>
> Implication : les objets saisis doivent être **ferromagnétiques**. Décision qui remonte aussi dans la CAO (tâche 4.5, interface de fixation d'effecteur) et le bilan de puissance (2.5).

---

## 🔴 Point dur nº 2 — l'arrêt d'urgence ne coupe pas la puissance

### Le constat

[3.2](../notes/3.2-fins-de-course-abort-hold-resume.md) place l'E-STOP sur **RST**. Appuyer redémarre le microcontrôleur. Trois conséquences :

1. **La puissance moteur n'est pas coupée.** L'alimentation des drivers est indépendante du MCU. Pendant le reset, D8 (EN) repasse en haute impédance ; or l'entrée `ENABLE` de l'A4988 est active à l'état bas avec un tirage interne vers la masse — les drivers restent donc **actifs**, moteurs alimentés au courant de maintien.
2. **Les lignes STEP flottent** pendant le reset. Peu probable qu'elles génèrent des pas, mais ce n'est pas garanti par conception.
3. **La position est perdue.** Après reset, le firmware ne sait plus où il est. Une prise d'origine est obligatoire — c'est déjà ce qu'impose la machine d'état de [05](05-communication-robot.md) (`ALARM` ne se quitte que par `HOME`).

Le point 1 est le vrai problème. Un arrêt d'urgence dont la fonction est d'empêcher un mouvement dangereux doit **retirer l'énergie des actionneurs**, par un contact physique, pas par un logiciel qui redémarre.

### Ce qu'il faut faire

Le principe de sécurité machine est qu'un arrêt d'urgence doit être **câblé**, et fonctionner même si le logiciel est planté ou absent.

```
   Secteur ──┬── Alim 12 V ──[ CONTACTEUR ]── Puissance moteurs
             │                     ▲
             │                     │  bobine
             └───────────[ CHAMPIGNON À ACCROCHAGE ]
                                   │
                                   └──▶ (contact auxiliaire) ──▶ RST Arduino
```

- Un **bouton champignon à accrochage** (il reste enfoncé, on le déverrouille par rotation) coupe l'alimentation des drivers par un contact ou un contacteur.
- Un **contact auxiliaire** du même bouton tire RST, pour que le firmware sache qu'il doit repartir de zéro.
- Le déverrouillage ne redémarre **pas** le mouvement : la machine revient en `IDLE` et exige une prise d'origine.

Le coût est de quelques euros et une demi-heure de câblage. Il relève de la tâche 6.3 (« arrêt d'urgence physique », phase Électronique machine).

> **Tranché (Q6, 2026-08-08) : principe confirmé** — champignon à accrochage + coupure physique du 12 V. Reste à dimensionner le contact (interrupteur simple ou contacteur, seuil ~3 A) : le courant mesuré au banc sur un seul moteur (~0,2-0,3 A DC) est nettement plus bas que l'estimation ci-dessus (4-6 A pour 3 moteurs), mais ne couvre ni les 3 axes ni la charge réelle sous gravité. À trancher avec la tâche 2.5 (bilan de puissance) avant de commander le contact — l'alimentation ne délivre que 5 A, ce qui laisse peu de marge si l'estimation initiale se confirme.

> Ce n'est pas du zèle. Le robot delta a des bras longs, il est rapide, et la mise en service (tâche 9.1) prévoit explicitement « main sur l'arrêt d'urgence ». Autant que ce bouton fasse ce qu'on croit qu'il fait.

---

## Ce qui n'est pas limitant

Utile aussi de savoir où ne pas s'inquiéter :

- **La résolution.** 46,5 pas par degré, soit 0,0215°. La précision réelle sera fixée par le jeu des rotules, la tension de la courroie et la rigidité du châssis, sans doute d'un à deux ordres de grandeur au-dessus.
- **La largeur d'impulsion STEP.** L'A4988 demande au minimum 1 µs à l'état haut, soit 16 cycles à 16 MHz. Trivial devant les 1 148 cycles disponibles.
- **Les fins de course.** D9/D10/D11 sont des entrées ordinaires, non filtrées, sans conflit. Contacteurs mécaniques NF retenus (Q9) : l'absence de filtrage RC matériel sur ces broches impose un anti-rebond **logiciel**, décidé pour cette raison.
- **La Flash.** 32 ko largement suffisants.

---

## Le seuil au-delà duquel il faudrait changer de carte

Pour référence, si le projet devait évoluer, l'Uno deviendrait insuffisant à partir de :

| Besoin | Pourquoi l'Uno ne suit plus |
|---|---|
| Vitesse au-delà de ~25 000 pas/s par axe | on approche du plafond mesuré de GRBL |
| Cinématique inverse embarquée | pas de FPU, `acos`/`atan2` en logiciel |
| Boucle fermée 3 axes (phase 12) | 3 quadratures en X4 par interruption, en plus des pas — c'est exactement le risque non chiffré évoqué en [2.6](../notes/2.6-strategie-boucle-ouverte.md) |
| Buffer de plus de ~64 segments | 2 ko de RAM |
| Plus de 2 sorties supplémentaires | budget de broches épuisé |

Une carte 32 bits (RP2040, Teensy 4.x, STM32) lèverait les cinq d'un coup. **Ce n'est pas nécessaire aujourd'hui** — le point de cette section est justement que la v1 tient sur l'Uno. Mais si la phase 12 (boucle fermée) est réactivée, ce sera le moment de reposer la question, et l'architecture logicielle proposée ici n'aurait pas à changer : seul le firmware serait à porter, derrière le même protocole.

**Sixième raison potentielle, actée en Q10 (2026-08-09) :** un 4ᵉ axe d'orientation d'effecteur, explicitement écarté pour la v1 mais envisagé pour une v2 — précisément à l'occasion d'un changement de carte. Le connecteur « axe A » du CNC Shield V3 n'apporte pas de broches indépendantes (c'est un clone par jumper de D12/D13, voir [3.1](../notes/3.1-pinout-cnc-shield.md)), donc un vrai 4ᵉ axe sur Uno demanderait de toute façon un câblage hors shield.
