# 05 — Communication avec le robot

Retour au [README](README.md).

Ce document est la spécification de la **tâche 8.1** (« définir le protocole série : format de commande, acquittement, contrôle de flux »). Le firmware n'est pas dans le périmètre, mais le contrat qu'il devra respecter est ici entièrement défini.

> **Implémenté le 2026-08-09** — tout le côté PC existe : `protocol.py`, `fake.py`, `transport.py`, `client.py`, plus `motion/stepgen.py` et `tools/bench_stream.py`. 94 tests. **L'autorité est désormais le code**, ce document en est la description. Les points que cette spécification laissait implicites, et qu'il a fallu trancher pour que le code existe, sont signalés par 🔧 dans les sections concernées : c'est le contrat que le firmware devra respecter.
>
> `transport.py` a été validé **contre du matériel réel** (Uno + CH340 sur COM5, sketch `echo_test_baudrate.ino`) : 200 trames `SEGMENT` en aller-retour sans erreur de CRC, 100 000 octets à 23 271 o/s, et `read()` qui rend la main en 0,03 ms. Le protocole lui-même, lui, n'a pas encore vu de matériel — le firmware 3 axes n'existe pas.

---

## Le choix structurant : qui calcule quoi ?

Deux répartitions sont possibles, et il faut trancher avant tout le reste.

| | **A — le PC calcule tout** | **B — le firmware est intelligent** |
|---|---|---|
| Le PC envoie | des incréments en pas moteur, déjà échantillonnés dans le temps | des cibles cartésiennes, façon G-code |
| Le firmware fait | avancer les moteurs, point | cinématique inverse, rampes, planification |
| Débit série | ~2,6 ko/s | ~0,1 ko/s |
| Le PC doit rester branché | **oui, en permanence** | oui, mais moins critique |
| Complexité firmware | faible | élevée |

**Retenu : A.** Trois raisons, dans l'ordre d'importance :

1. **La cinématique inverse du delta est hors de portée d'un Uno.** Elle demande trois `atan2` et trois `acos` en flottant, plus des racines carrées. Sur un AVR 16 MHz sans FPU, chacune coûte des dizaines de microsecondes. À 200 points par seconde, on y passerait l'essentiel du CPU — celui-là même qui doit générer 14 000 pas par seconde.
2. **Toute la cinématique est déjà écrite et validée en Python** (tâches 1.1–1.6). La réécrire en C sur un microcontrôleur, c'est créer une deuxième implémentation à maintenir et à faire concorder.
3. **Ça garantit la promesse du README** : ce que la simulation affiche est *exactement* ce que le firmware exécute, parce que ce sont les mêmes octets.

Le prix à payer, à assumer clairement : **le PC doit alimenter le robot en continu pendant tout le mouvement.** Une déconnexion USB, une mise en veille, un pic de charge Windows au mauvais moment, et le buffer s'assèche. Le mécanisme de gestion est décrit plus bas, et c'est la question **Q3** de [07](07-questions-ouvertes.md).

---

## Format des trames

Binaire, à trames délimitées. Identique dans les deux sens.

```
 ┌──────┬──────┬──────┬──────┬─────────────────┬──────┐
 │ SYNC │ TYPE │ SEQ  │ LEN  │    PAYLOAD      │ CRC8 │
 │ 0xA5 │ 1 o  │ 1 o  │ 1 o  │   LEN octets    │ 1 o  │
 └──────┴──────┴──────┴──────┴─────────────────┴──────┘
   CRC-8 (polynôme 0x07, init 0x00) sur TYPE+SEQ+LEN+PAYLOAD
```

- `SEQ` s'incrémente à chaque trame et repasse à 0 après 255. Avec un buffer de 32 emplacements, aucune ambiguïté possible.
- **Pas d'échappement d'octets.** L'octet 0xA5 peut apparaître dans les données ; comme `LEN` est connu, le récepteur lit un nombre fixe d'octets et vérifie le CRC. Si le CRC échoue, il se resynchronise en cherchant le prochain 0xA5. C'est plus simple à écrire, et plus rapide, que du *byte stuffing*.

🔧 **Boutisme : petit-boutiste, partout.** Ce document donnait les offsets sans préciser l'ordre des octets — impossible à laisser flou, les deux implémentations auraient divergé silencieusement. Petit-boutiste est le natif de l'AVR : le firmware peut faire un `memcpy` direct dans ses structures, sans inversion, et Python n'a qu'à écrire `<` dans ses formats `struct`.

🔧 **`LEN` est plafonné à 64**, alors qu'un octet en autoriserait 255. Raison : un décodeur tombé sur un faux 0xA5 lit un `LEN` aléatoire. Avec une borne à 255, il attend jusqu'à 255 octets qui n'arriveront jamais avant de comprendre ; avec une borne à 64, il rejette l'en-tête immédiatement. Aucune trame définie ne dépasse 18 octets de charge utile.

🔧 **Point de reprise après un CRC faux : l'octet *suivant* le 0xA5 fautif**, jamais la fin de la trame supposée. Une trame tronquée dont le `LEN` déborde sur les trames d'après doit rendre ces octets, sinon une seule perturbation en fait disparaître trois. C'est le comportement figé par `test_une_trame_tronquee_ne_mange_pas_les_suivantes`.

> **Pourquoi du binaire plutôt que du texte façon G-code ?** Pour la compacité, mais surtout pour le CRC. Une ligne de texte tronquée par un parasite se lit comme une ligne valide et différente — le robot exécute alors un mouvement que personne n'a demandé. Un CRC transforme cette faute silencieuse en erreur détectée. Sur une machine qui bouge, ça vaut la complexité supplémentaire.
>
> Un canal texte lisible reste disponible pour le diagnostic : le type `LOG` transporte une chaîne ASCII que le PC se contente d'afficher.

---

## Commandes (PC → firmware)

| Type | Nom | Charge utile | Effet |
|---|---|---|---|
| `0x01` | `PING` | — | test de liaison |
| `0x02` | `GET_INFO` | — | demande version et capacités |
| `0x10` | `SEGMENT` | 8 o (voir ci-dessous) | ajoute un segment au buffer |
| `0x11` | `START` | — | démarre l'exécution du buffer |
| `0x12` | `ABORT` | 1 o : 0 = décél. contrôlée, 1 = arrêt immédiat | interrompt |
| `0x13` | `HOLD` | — | décélération contrôlée et pause |
| `0x14` | `RESUME` | — | reprend après un `HOLD` |
| `0x15` | `FLUSH` | — | vide le buffer (à l'arrêt uniquement) |
| `0x20` | `HOME` | 1 o : masque d'axes | lance la séquence de prise d'origine |
| `0x21` | `SET_POS` | 12 o : 3 × int32 | force la position courante en pas |
| `0x22` | `JOG` | 7 o : axe, int32 pas, uint16 pas/s | mouvement manuel d'un axe ; un `JOG` par axe peut courir en parallèle |
| `0x30` | `MOTORS` | 1 o : 0 = off, 1 = on | pilote la broche EN (D8) |
| `0x31` | `GET_STATUS` | — | demande un état complet |
| `0x32` | `GRIPPER` | 1 o : 0 = off, 1 = on | pilote l'électro-aimant (D12) — tout-ou-rien, Q5 |

### La trame `SEGMENT`

C'est la seule qui circule en volume.

```
 offset  taille  champ        type     domaine
   0       2     d_axis1      int16    pas (signé)
   2       2     d_axis2      int16
   4       2     d_axis3      int16
   6       2     duration_us  uint16   µs, 1 000 … 65 535
```

**Trame complète : 13 octets.** Sémantique : *« exécute d_axis1/2/3 pas, répartis uniformément, en duration_us microsecondes. »* Le firmware interpole les trois axes par un Bresenham 3D sur un timer unique (tâche 7.2).

Dimensionnement, avec `sample_period_ms: 5` et la vitesse max de 13 939 pas/s :

- au plus **70 pas** par axe et par segment → `int16` largement suffisant ;
- 5 000 µs tient dans un `uint16` (max 65 ms) ;
- **200 segments/s × 13 o = 2 600 o/s**, soit 26 000 bits/s en 8N1.

À 250 000 baud, on utilise **10 %** de la liaison. À 115 200 baud, 23 %. Confortable dans les deux cas.

---

## Réponses (firmware → PC)

| Type | Nom | Charge utile |
|---|---|---|
| `0x80` | `ACK` | 3 o : `seq_acquittée`, `emplacements_libres`, `état` |
| `0x81` | `NAK` | 2 o : `seq`, `code_erreur` |
| `0x82` | `STATUS` | 18 o : `état`, `drapeaux`, 3 × int32 position, `emplacements_libres`, `seg_courant` |
| `0x83` | `EVENT` | 2 o : `code_événement`, `donnée` |
| `0x84` | `INFO` | 5 o : version protocole, firmware majeur, firmware mineur, nb d'axes, taille buffer |
| `0x85` | `LOG` | chaîne ASCII (diagnostic), 64 octets au plus |

**Chaque `SEGMENT` reçu déclenche un `ACK`.** Coût amont : 200 × 8 = **1 600 o/s**. Sans importance.

> Ce document annonçait 7 octets par `ACK` : il oubliait l'octet `LEN`. Une trame `ACK` fait 4 (en-tête) + 3 (charge) + 1 (CRC) = **8 octets**. Corrigé le 2026-08-09, le chiffre reste négligeable devant les 250 000 baud.

🔧 **Découpage de `STATUS`.** Le total de 18 octets était annoncé sans les largeurs de champ, et la somme naïve n'en fait que 16. Les deux octets manquants vont aux deux seuls champs qui peuvent les absorber :

```
 offset  taille  champ                type
   0       1     état                 uint8   (voir machine d'état)
   1       2     drapeaux             uint16
   3      12     position             3 x int32   pas, depuis l'origine
  15       1     emplacements_libres  uint8
  16       2     seg_courant          uint16      compteur modulo 65 536
```

🔧 **Bits de `drapeaux`.** Même défaut que les codes de `NAK` : le champ était déclaré sur 2 octets sans qu'aucun bit ne soit défini.

| Bit | Nom | Signification |
|---|---|---|
| `0x0001` | `JOG_ACTIVE` | **au moins un** axe est en cours de `JOG` |

**Pourquoi ce bit existe.** Un `JOG` ne change pas d'état : le firmware reste en `IDLE` pendant tout le mouvement. Le PC n'avait donc aucun moyen de distinguer « à l'arrêt » de « en train de jogger ». Il enchaînait le `JOG` suivant trop tôt et récoltait un `NAK BAD_STATE` dont le message désignait `IDLE` — l'état qui, précisément, allait bien. Constaté sur le matériel réel le 2026-08-30.

**Un bit pour trois axes.** Plusieurs `JOG` peuvent courir de front, un par axe — c'est ce qui permet de rejoindre une position sans que les bras se suivent. Le bit ne dit donc pas *lequel* bouge, seulement qu'il en reste un. C'est suffisant pour le seul usage qu'en fait le PC : savoir quand tout est arrêté. Si un jour il faut distinguer les axes, ce sont trois bits réservés à prendre, pas celui-ci à redéfinir — un firmware ancien répondrait sinon *faux* au lieu de répondre *moins*.

Les 15 autres bits sont réservés. Un PC qui en voit un levé doit l'ignorer, pas refuser la trame.

🔧 **Codes de `NAK`.** Le champ était déclaré sans être énuméré :

| Code | Nom | Quand |
|---|---|---|
| `0x01` | `BAD_LENGTH` | `LEN` ne correspond pas au type reçu |
| `0x02` | `UNKNOWN_TYPE` | `TYPE` inconnu du firmware |
| `0x03` | `BUFFER_FULL` | `SEGMENT` reçu sans emplacement libre |
| `0x04` | `BAD_STATE` | commande interdite dans l'état courant |
| `0x05` | `BAD_PARAM` | valeur hors domaine (`duration_us`, numéro d'axe…) |

**Une erreur de CRC en réception ne produit pas de `NAK` mais un `EVENT 0x05`** : la trame étant abîmée, son `SEQ` n'est pas fiable — on ne saurait pas quoi mettre dans le `NAK`. La donnée de l'événement porte le nombre d'erreurs depuis le dernier envoi.

**Toute commande acceptée est acquittée**, pas seulement `SEGMENT` — sinon le PC ne peut pas confirmer un `HOME` ou un `MOTORS`. Les deux exceptions sont `GET_INFO` et `GET_STATUS`, dont la réponse *est* l'acquittement.

### Codes d'événement

| Code | Signification | Réaction du PC |
|---|---|---|
| `0x01` | fin de course atteinte (donnée = axe) | passage en `ALARM`, arrêt du streaming |
| `0x02` | limite logicielle d'angle franchie | idem |
| `0x03` | **buffer vidé en cours de mouvement** | voir plus bas |
| `0x04` | homing terminé | passage en `READY` |
| `0x05` | erreur de CRC en réception | **arrêt du mouvement en cours** — voir ci-dessous |
| `0x06` | chien de garde déclenché | passage en `ALARM` |

---

## Machine d'état

Le PC et le firmware tiennent la même, et le firmware la renvoie dans chaque `ACK`. Toute divergence est une erreur.

```
        mise sous tension
              │
              ▼
          ┌────────┐  MOTORS on  ┌──────┐
          │  BOOT  │────────────▶│ IDLE │◀─────────────┐
          └────────┘             └──┬───┘              │
                                    │ HOME             │
                                    ▼                  │
                                ┌────────┐             │
                                │ HOMING │             │
                                └──┬─────┘             │
                                   │ terminé           │
                                   ▼                   │
                                ┌───────┐              │
              ┌────────────────▶│ READY │              │
              │                 └──┬────┘              │
              │  buffer vide       │ START             │
              │                    ▼                   │
              │                ┌─────────┐  HOLD   ┌──────┐
              └────────────────│ RUNNING │◀───────▶│ HOLD │
                               └────┬────┘  RESUME └──────┘
                                    │ fin de course / limite
                                    │ / chien de garde
                                    ▼
                                ┌───────┐
                                │ ALARM │──▶ ne sort que par HOME
                                └───────┘
```

Trois transitions que le schéma ne montre pas, et qui sont dans le code :

- **`MOTORS off` ramène en `BOOT`**, depuis n'importe quel état sauf `RUNNING` (refusé). Relâcher les moteurs fait tomber le plateau : la position n'a plus de sens, il faut re-référencer.
- **`ABORT` mode 1 (arrêt immédiat) mène en `ALARM`**, pas en `READY`. Couper les impulsions net à pleine vitesse fait perdre des pas sans qu'on sache combien — c'est exactement la définition d'une position inconnue. `ABORT` mode 0 (décélération) rend la main en `READY`.
- **`HOME` exige les moteurs alimentés**, sinon `NAK BAD_STATE`.

🔧 **`SET_POS` mène en `READY` quand les moteurs sont alimentés** — y compris depuis `ALARM`. Décidé le 2026-09-03, en écrivant le firmware `segment_3axes`.

Le schéma ci-dessus ne donnait qu'un chemin vers `READY` : `HOMING`. Or Q9 a bien tranché le *type* de fin de course, mais les contacteurs ne sont pas montés : aucun firmware n'implémente `HOME`. `READY` était donc inatteignable, `START` toujours refusé, et **aucune trajectoire ne pouvait tourner** — le blocage était dans la machine d'état, pas dans le code.

`SET_POS` **est** la prise d'origine de cette machine ; c'est tout le sens de `delta setzero`. Il ouvre donc la même porte, y compris depuis `ALARM` : ce que `ALARM` exige, c'est un re-référencement, et déclarer la position est le re-référencement disponible.

Ce que ça coûte est assumé et n'est pas nouveau : la répétabilité de l'origine devient celle du repère physique et de l'œil. C'est déjà le cas depuis que `setzero` existe — la machine d'état cessait simplement de le refléter. Quand les fins de course seront montées (7.5), `HOME` redeviendra le chemin normal sans que celui-ci ait à disparaître.

> **Conséquence côté PC.** Ouvrir le port fait basculer DTR, donc redémarre l'Uno, donc remet la position à zéro : un zéro posé dans une session ne survit pas à la suivante (voir l'en-tête de `tools/jog_console.py`). `delta run --zero-here` alimente les moteurs et déclare la position **physique** courante comme origine, avant de partir. Les bras doivent donc déjà être sur leur repère : tout ce qui suit en dépend, butées comprises.

**`ALARM` ne se quitte que par un re-référencement.** C'est volontairement strict : en boucle ouverte, dès qu'un événement anormal survient, la position réelle n'est plus connue avec certitude. Reprendre sans re-référencer, c'est travailler avec une position supposée — exactement le mode de défaillance décrit en [2.6](../notes/2.6-strategie-boucle-ouverte.md). `HOME` et `SET_POS` sont les deux formes de ce re-référencement ; rien d'autre ne sort d'`ALARM`.

### 🔧 Arrêter un mouvement : à la fin du segment, jamais au milieu

Décidé le 2026-09-03, en écrivant `segment_3axes`. La doc parlait de « décélération contrôlée » pour `HOLD` et `ABORT` mode 0 sans dire qui la calculait. Personne ne la calcule : le planificateur produit une trajectoire complète avant le départ, et le firmware n'a ni la place ni les données pour en fabriquer une nouvelle en cours de route.

La règle retenue est donc plus simple, et surtout vraie : **on laisse finir le segment courant, puis on coupe.** Il n'y a pas de rampe. L'état d'arrivée dépend alors d'une seule question, la même que pour l'assèchement du buffer :

| Le segment coupé portait… | Interprétation | État |
|---|---|---|
| moins de `stop_rate_steps_per_s` | on était déjà quasi à l'arrêt, la coupure est propre | `HOLD` (buffer gardé) ou `READY` |
| plus | coupure nette à vitesse non nulle, des pas peuvent manquer | `ALARM` |

C'est exactement le raisonnement qui vaut déjà à `ABORT` mode 1 de mener en `ALARM` : l'inertie du rotor dépasse le couple de maintien, et personne ne mesure la position pour savoir de combien.

🔧 **Conséquence pour l'interface, tirée le 2026-09-04 (tâche 14.6) : il n'y a pas de bouton « pause ».** `stop_rate_steps_per_s` vaut 627 pas/s et une trajectoire en régime tourne à ~13 900 : la ligne du tableau qui s'applique est donc la seconde, vingt fois sur vingt. `HOLD` ne met pas en pause une trajectoire lancée — il perd l'origine en prétendant mettre en pause. Le viewer n'offre qu'un **ARRÊT**, et affiche `end_state` pour dire ce qu'il a coûté : `READY`, on repart ; `ALARM`, le zéro est à reposer.

> **Écart connu et non tranché — assèchement de buffer.** Sur le même critère, `segment_3axes` répond `ALARM` là où ce document et `delta/robot/fake.py` prescrivent `HOLD`. Leur raisonnement (« décélérer ne fait pas quitter le chemin, aucun pas n'est perdu ») suppose la rampe qui n'existe pas. En pratique la différence ne se voit pas : le PC range `BUFFER_UNDERRUN` dans `STREAM_FATAL_EVENTS` et abandonne dans les deux cas. `fake.py` n'a donc **pas** été aligné — c'est une décision à prendre, pas un oubli.

---

## 🔧 Qui possède le port, et pour combien de temps

**Décidé le 2026-09-04 (tâche 14.6).** Ce document décrivait des trames sans dire qui tient le fil. Sur cette machine, la réponse n'est pas un détail d'implémentation :

> **Ouvrir le port série redémarre l'Uno.** DTR bascule, le bootloader repart, la carte revient en `BOOT` — moteurs relâchés, position à zéro. Comme les fins de course ne sont pas montées (Q9), le seul chemin vers `READY` est de **déclarer l'origine à la main** ; un redémarrage l'efface. Vérifié sur cette carte le 2026-09-03 : poser `dtr = False` avant `open()` n'y change rien.

Deux règles en découlent, et elles s'appliquent à tout ce qui parle au robot :

1. **Une séance de travail = une ouverture de port.** Tout ce qui doit précéder un mouvement — mettre les moteurs sous tension, jogger jusqu'aux repères, déclarer le zéro — doit tenir dans la **même** ouverture. C'est la raison d'être de `tools/jog_console.py`, et celle du panneau robot du viewer.
2. **Un seul fil possède le client.** `RobotClient.run()` est bloquant pendant toute la trajectoire ; émettre un `ABORT` depuis un autre fil écrirait sur le port pendant qu'on le lit, et brouillerait le compte des séquences. D'où `run(control=...)` : un rappel sondé à chaque tour de boucle, qui rend `"abort"` quand l'opérateur le demande. Le fil qui lit est celui qui écrit, du début à la fin.

`delta run` reste un processus à lui seul, donc soumis à la règle 1 : il ne convient qu'aux séances où l'origine peut être déclarée dans la même invocation (`--zero-here`).

---

## Contrôle de flux (tâche 8.3)

Objectif : le buffer du firmware ne doit **jamais** être vide pendant un mouvement, ni jamais déborder.

### Fenêtre à crédit, pas de ping-pong

L'approche naïve — envoyer un segment, attendre l'`ACK`, envoyer le suivant — impose un aller-retour complet entre chaque segment. À 250 000 baud plus la latence USB (0,5 à 2 ms sur Windows), le buffer se viderait à chaque cycle.

À la place, le PC tient un compteur d'**en vol** et remplit tant qu'il reste de la place :

```python
in_flight = 0
for seg in segments:
    while in_flight >= free_slots_reported:
        process_acks()                  # bloquant, avec délai de garde
    send(seg); in_flight += 1
# chaque ACK reçu : in_flight -= 1 ; free_slots_reported = ack.free_slots
```

Le firmware annonce dans chaque `ACK` le nombre d'emplacements réellement libres, ce qui recale l'estimation du PC en permanence — y compris si une trame a été perdue.

🔧 **Ce pseudo-code a un trou, découvert à l'implémentation.** En régime établi, le buffer est plein et tout est acquitté : plus rien n'est en vol, donc **plus aucun `ACK` n'arrive**. Or `free_slots` ne vient que des `ACK`. Le PC attendrait indéfiniment une place libérée depuis longtemps.

Le client sonde donc avec un `PING` toutes les `sample_period_ms` quand son crédit est épuisé — un segment est consommé à cette cadence, inutile de demander plus souvent. Coût : 200 trames/s de plus dans chaque sens, soit ~2 ko/s, sur 25 disponibles. Le buffer ne descend jamais à plus d'un emplacement sous le plein (mesuré : 94 %, voir [06](06-limites-materielles.md)).

Deux détails qui ont chacun coûté un bug :

- **La sonde se relance sur le temps, pas sur « plus rien en vol ».** Si une sonde se perd, attendre son acquittement fige le flux jusqu'à l'assèchement — avec, en prime, un diagnostic trompeur (« le PC n'a pas suivi » alors qu'une trame s'était perdue).
- **Les `PING` ne comptent pas dans le crédit.** Il faut deux compteurs distincts : les trames en attente d'acquittement (qui détectent une perte) et les *segments* en vol (seuls à occuper un emplacement). Les confondre fait croire au PC qu'une sonde consomme de la place, donc réduit son crédit à chaque sonde.

### Le dimensionnement, et le vrai risque

Avec 32 emplacements de 5 ms : **160 ms de réserve.**

C'est le chiffre à regarder en face. Windows n'est pas temps réel ; un antivirus qui se réveille, une indexation de disque, un ramasse-miettes Python peuvent bloquer un thread bien plus de 160 ms. Le buffer se videra, un jour.

Les parades, par ordre d'efficacité :

1. **Un thread dédié au streaming**, qui ne fait que ça, avec une file pré-remplie à l'avance. Aucun calcul, aucune I/O disque, aucun accès à l'interface dans ce thread.
2. **Toute la trajectoire convertie en segments avant de démarrer.** Rien n'est calculé pendant le mouvement.
3. **Priorité de processus élevée** (`psutil.HIGH_PRIORITY_CLASS`).
4. **Allonger les segments quand c'est possible.** Sur une portion à vitesse constante, un segment de 20 ms est aussi fidèle qu'un de 5 ms et quadruple la réserve. Le seul endroit où il faut des segments courts, c'est pendant les rampes.
5. **Augmenter `buffer_slots`** — limité par les 2 ko de RAM de l'Uno, voir [06](06-limites-materielles.md).

**Et surtout : mesurer.** `tools/bench_stream.py` fait tourner une trajectoire longue contre `robot/fake.py` et enregistre l'occupation minimale du buffer. Si le minimum descend sous 50 %, il y a un problème à traiter avant d'y mettre du matériel.

**Mesuré le 2026-08-09 : 94 %** en usage normal, 69 % avec une pause de 50 ms injectée. Détail dans [06](06-limites-materielles.md#-réserve-du-buffer--160-ms-face-à-windows--mesuré).

> **Définition exacte du chiffre, parce qu'il est facile à calculer faux.** L'occupation minimale se relève à chaque `ACK`, et **seulement tant qu'il reste des segments à envoyer**. Deux pièges, tombés tous les deux à l'implémentation :
>
> - retenir le *minimum* d'emplacements libres donne zéro dès que le buffer a été plein une fois, donc 100 % d'occupation quoi qu'il arrive. C'est le **maximum** d'emplacements libres qu'il faut garder ;
> - compter la vidange finale du buffer — normale, elle va jusqu'à zéro — fait lire ~40 % sur une exécution parfaite.
>
> Avec ces deux erreurs, une pause délibérée de 50 ms passait totalement inaperçue. Le chiffre semblait bon et ne mesurait rien.

### Que se passe-t-il si le buffer se vide quand même

🔧 **D'abord : comment le firmware sait-il que c'est un problème ?** Un buffer vide en `RUNNING`, c'est *soit* la fin normale d'une trajectoire, *soit* un PC qui n'a pas suivi — et la machine d'état ci-dessus prévoit les deux issues (`READY` d'un côté, `HOLD` + `EVENT 0x03` de l'autre) sans dire comment trancher. La trame `SEGMENT` ne porte aucun drapeau de fin, et lui en ajouter un coûterait un octet sur la seule trame qui circule en volume.

Le critère retenu est celui des firmwares de CNC : **la cadence du dernier segment exécuté**. Le planificateur termine toujours à l'arrêt, donc les derniers segments d'une trajectoire complète ne portent presque plus de pas. Un buffer qui se vide alors que le dernier segment tournait encore vite ne peut être qu'un assèchement.

| Cadence du dernier segment | Interprétation | Suite |
|---|---|---|
| < **5 % de la vitesse articulaire max** (~630 pas/s) | fin de rampe planifiée | → `READY`, silencieux |
| ≥ 5 % | le PC n'a pas suivi | → `HOLD` + `EVENT 0x03` |

Le seuil est un paramètre (`stop_rate_steps_per_s`), calculé depuis la config et non gravé. **Une valeur absolue basse ne marche pas**, et c'est la trajectoire de référence qui l'a montré : un segment ne peut pas porter moins d'un pas, donc le dernier segment d'une trajectoire — quand le robot est déjà à l'arrêt — lit toujours au moins `1 pas / durée`, soit 200 pas/s pour une période de 5 ms. Un seuil à 200 pas/s déclenchait donc une fausse alerte à la fin de *chaque* trajectoire complète.

À 5 % de la vitesse max (630 pas/s, soit 14 °/s en sortie), la marge est confortable des deux côtés : s'arrêter net depuis 14 °/s ne coûte rien, et un mouvement en régime tourne vingt fois plus vite. Le firmware devra utiliser le même seuil.

> Correctif associé, côté PC : `motion/stepgen.py` fusionne le dernier segment dans le précédent quand il est plus court qu'une période d'échantillonnage. `sample_trajectory` ajoute un échantillon final tombant exactement sur la fin du mouvement, et le résidu (1 488 µs sur la trajectoire de référence) faisait lire 672 pas/s à un robot immobile.

Une fois le diagnostic posé, le firmware **décélère de façon contrôlée jusqu'à l'arrêt**, puis passe en `HOLD` et émet `EVENT 0x03`.

C'est le point subtil, et la bonne nouvelle : décélérer ne fait pas quitter le chemin. Le Bresenham conserve le rapport entre les trois axes ; ralentir puis s'arrêter laisse le robot **sur la trajectoire géométrique**, simplement en retard sur l'horaire. Aucun pas n'est perdu, la position reste parfaitement connue.

Le firmware renvoie alors le numéro du segment courant et le nombre de pas déjà exécutés dedans. Le PC pourrait, en principe :

- **reprendre** en renvoyant le reste du segment interrompu puis la suite — le mouvement reprend depuis un arrêt, avec une rampe d'accélération ;
- **abandonner** proprement.

> **Tranché pour la v1 (2026-08-09) : on abandonne.** Reprendre voudrait dire repartir d'un arrêt au milieu d'un profil que le planificateur a calculé *sans* cet arrêt — donc avec une rampe d'accélération que `validate()` n'a jamais vue. Sur une machine en boucle ouverte, exécuter un mouvement non validé pour rattraper un incident de production est un mauvais échange. Un assèchement doit rester rare : c'est ce que `bench_stream.py` sert à établir (94 % d'occupation minimale mesurée), pas quelque chose dont il faut savoir bien se relever.
>
> La reprise reste possible plus tard : le firmware fournit déjà tout ce qu'il faut dans `STATUS`.

### Un segment perdu, en revanche, n'est jamais rattrapable

Distinct de l'assèchement, et plus grave. Si une trame `SEGMENT` n'arrive pas — perdue, ou rejetée par le CRC — elle n'entre pas dans le buffer : **des pas manquent, et toute la suite du mouvement est décalée.** La retransmettre ne servirait à rien, le buffer étant une file FIFO déjà avancée : le segment se replacerait au mauvais endroit.

Le client détecte le trou par les numéros de séquence — les acquittements arrivent dans l'ordre d'émission, donc un `SEQ` sauté est une trame qui n'a pas abouti — et **arrête le mouvement en décélérant**. La position reste connue, la trajectoire est simplement abandonnée.

> **Limite assumée :** le PC ne sait pas distinguer « le segment n'est jamais arrivé » de « son acquittement s'est perdu au retour ». Dans le second cas la trajectoire serait intacte et l'arrêt inutile. Les deux sont traités comme fatals : en boucle ouverte, personne ne mesure la position, donc deviner n'est pas une option. La liaison ayant été mesurée à zéro erreur sur 100 000 octets, l'évènement doit rester exceptionnel — s'il ne l'est pas, c'est le câblage qu'il faut regarder, pas la politique de reprise.

L'arrêt brutal (couper les impulsions net à pleine vitesse) est à proscrire : l'inertie du rotor dépasse le couple de maintien et **des pas sont perdus**, sans qu'on sache combien. C'est la seule situation, en fonctionnement normal, où la position devient réellement inconnue.

---

## Prise d'origine (tâche 7.5)

Séquence classique en trois temps, par axe :

1. **Approche rapide** vers le fin de course, à vitesse réduite (25 % de `joint_speed_max`), avec un nombre de pas maximal au-delà duquel on déclare une panne de capteur.
2. **Dégagement** de quelques millimètres, capteur relâché.
3. **Approche lente** (2 % de la vitesse max) jusqu'au déclenchement. C'est cette seconde approche qui donne la répétabilité — le point de bascule d'un interrupteur mécanique dépend de la vitesse d'approche.

La position est alors fixée à `home_offset` (config, tâche 9.2).

> **Tranché (Q9, 2026-08-09) :** contacteurs mécaniques, contact **NF** (un fil coupé se voit immédiatement comme un fin de course déclenché, plutôt que de passer inaperçu). Anti-rebond **logiciel** — une fenêtre de garde de quelques ms après le premier front, sans composant supplémentaire. La séquence en trois temps ci-dessus reste donc nécessaire ; elle ne se serait simplifiée qu'avec un capteur sans contact.

Les trois axes peuvent être référencés **en parallèle** — ils sont mécaniquement indépendants tant que le plateau suit. Prudence toutefois : sur un delta, les trois bras sont liés par le plateau mobile. Si un axe atteint son origine alors que les deux autres sont loin, la géométrie peut être contrainte au-delà du débattement des rotules.

> **Recommandation : référencer les axes un par un pour la première mise en service** (tâche 9.1), quitte à passer en parallèle une fois le débattement réel vérifié en 4.7. Le temps gagné ne vaut pas le risque d'arracher une rotule.

---

## Chien de garde

Pendant `RUNNING`, si le firmware ne reçoit **aucune trame pendant 250 ms**, il décélère, passe en `ALARM` et émet `EVENT 0x06`.

Ça couvre le cas où le PC plante, où le câble USB est débranché, ou où le port série se ferme sans prévenir — situations où le firmware continuerait sinon à exécuter son buffer sans plus personne à l'autre bout. Le PC envoie un `PING` s'il n'a rien d'autre à dire.

---

## Poignée de main à la connexion

À l'ouverture du port, `client.py` :

1. attend 2 s (l'Uno redémarre à l'ouverture du port série — c'est le `DTR` du bootloader, et l'oublier fait perdre beaucoup de temps) ;
2. envoie `GET_INFO` ;
3. vérifie que la **version de protocole** correspond ;
4. vérifie que la **taille de buffer annoncée** correspond à `io.buffer_slots` de la config ;
5. vérifie que le **nombre d'axes** correspond ;
6. refuse de continuer en cas de désaccord, avec un message explicite.

Le point 4 évite un piège désagréable : une config déclarant 64 emplacements face à un firmware qui n'en a que 16 provoquerait un débordement silencieux du buffer, donc des segments perdus, donc une trajectoire fausse — sans le moindre message d'erreur.

---

## Développement sans matériel

**Fait le 2026-08-09.** `robot/fake.py` expose la même interface qu'un port série (`write`, `read`, `in_waiting`) : il décode les trames pour de vrai, simule un buffer qui se vide en temps réel, tient la machine d'état ci-dessus, et sait tomber en panne sur commande.

Ça a permis d'écrire et de valider tout le contrôle de flux, la machine d'état et la gestion d'erreur **avant** que le firmware 3 axes n'existe — et de rejouer à volonté des pannes qu'on ne saurait pas provoquer sur commande avec du vrai matériel. Depuis que `Firmware/segment_3axes` existe (2026-09-03), il sert toujours : c'est ce qui permet d'éprouver le panneau robot du viewer, `delta run` et `jog_console` sans immobiliser la machine, et le viewer offre une case **« faux robot »** pour ça.

| Panne injectable | Appel | Ce que ça éprouve |
|---|---|---|
| CRC faux en émission | `corrupt_next_tx(n)` | le PC jette la trame et se resynchronise sans perdre le fil |
| Réponse perdue sur le fil | `drop_next_tx(n)` | l'`ACK` manquant est rattrapé par le `free_slots` du suivant |
| Commande perdue sur le fil | `drop_next_rx(n)` | silence total côté PC, le segment n'entre jamais dans le buffer |
| Fin de course / limite logicielle | `trigger_endstop(axe)`, `trigger_soft_limit(axe)` | passage en `ALARM`, buffer jeté, sortie par `HOME` seulement |
| Assèchement du buffer | cesser d'alimenter | décélération, `HOLD`, `EVENT 0x03`, aucun pas perdu |
| Chien de garde | cesser d'émettre 250 ms | `ALARM`, `EVENT 0x06` |

**Le temps vient d'une horloge injectable** (`ManualClock` dans les tests, `time.monotonic` en production). C'est ce qui rend un assèchement de buffer reproductible à la microseconde près, là où une vraie liaison le ferait dépendre de l'ordonnanceur Windows.

**Ce que le faux robot n'est pas :** un simulateur de moteur pas-à-pas. Il ne modélise ni l'inertie, ni le décrochage, ni la résonance ; un segment demandant une cadence impossible sera « exécuté » sans broncher. C'est au planificateur, en amont, de ne pas le produire — et `motion.validate()` le vérifie déjà.

> **Ces tests sont, pour l'instant, la seule définition exécutable du comportement attendu du firmware.** Quand celui-ci arrivera, les mêmes scénarios devront passer contre lui.
