# 05 — Communication avec le robot

Retour au [README](README.md).

Ce document est la spécification de la **tâche 8.1** (« définir le protocole série : format de commande, acquittement, contrôle de flux »). Le firmware n'est pas dans le périmètre, mais le contrat qu'il devra respecter est ici entièrement défini.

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
| `0x22` | `JOG` | 7 o : axe, int32 pas, uint16 pas/s | mouvement manuel d'un axe |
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
| `0x84` | `INFO` | version protocole, version firmware, nb d'axes, taille buffer |
| `0x85` | `LOG` | chaîne ASCII (diagnostic) |

**Chaque `SEGMENT` reçu déclenche un `ACK`.** Coût amont : 200 × 7 = 1 400 o/s. Sans importance.

### Codes d'événement

| Code | Signification | Réaction du PC |
|---|---|---|
| `0x01` | fin de course atteinte (donnée = axe) | passage en `ALARM`, arrêt du streaming |
| `0x02` | limite logicielle d'angle franchie | idem |
| `0x03` | **buffer vidé en cours de mouvement** | voir plus bas |
| `0x04` | homing terminé | passage en `READY` |
| `0x05` | erreur de CRC en réception | retransmission |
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

**`ALARM` ne se quitte que par une prise d'origine.** C'est volontairement strict : en boucle ouverte, dès qu'un événement anormal survient, la position réelle n'est plus connue avec certitude. Reprendre sans re-référencer, c'est travailler avec une position supposée — exactement le mode de défaillance décrit en [2.6](../notes/2.6-strategie-boucle-ouverte.md).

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

### Que se passe-t-il si le buffer se vide quand même

Le firmware **décélère de façon contrôlée jusqu'à l'arrêt**, puis passe en `HOLD` et émet `EVENT 0x03`.

C'est le point subtil, et la bonne nouvelle : décélérer ne fait pas quitter le chemin. Le Bresenham conserve le rapport entre les trois axes ; ralentir puis s'arrêter laisse le robot **sur la trajectoire géométrique**, simplement en retard sur l'horaire. Aucun pas n'est perdu, la position reste parfaitement connue.

Le firmware renvoie alors le numéro du segment courant et le nombre de pas déjà exécutés dedans. Le PC peut :

- **reprendre** en renvoyant le reste du segment interrompu puis la suite — le mouvement reprend depuis un arrêt, avec une rampe d'accélération ;
- **abandonner** proprement.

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

`robot/fake.py` implémente la même interface que le vrai client : il décode les trames, simule un buffer qui se vide en temps réel, répond avec les bons `ACK`, et sait simuler à la demande des CRC faux, des trames perdues, des fins de course et des vidages de buffer.

Ça permet d'écrire et de valider tout le contrôle de flux, la machine d'état et la gestion d'erreur **avant** que le firmware 3 axes n'existe (phase 7 non commencée) — et de rejouer à volonté des pannes qu'on ne saurait pas provoquer sur commande avec du vrai matériel.
