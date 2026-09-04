# firmware/ — croquis Arduino

Quatre croquis sont **vivants**. Les six autres sont dans [`_archive/`](_archive/) : ils ont servi, la question qu'ils posaient est tranchée, et ils ne sont plus à flasher.

## Croquis vivants

| Croquis | Rôle | Note |
|---|---|---|
| `test_vitesse_accel_encodeur_delta/` | **le banc 1 axe.** Vitesse, accélération, et depuis le 2026-08-09 les essais sous charge (couple, va-et-vient, balayage d'accélération) | [3.9](../documentations/notes/3.9-vitesse-max-encodeur.md), [3.10](../documentations/notes/3.10-couple-utilisable-banc-charge.md), [3.11](../documentations/notes/3.11-acceleration-max-sous-charge.md) |
| `stream_position_as5147u/` | streaming de la position encodeur, utilisé par `tools/capture_position.py` | [3.8](../documentations/notes/3.8-encodeur-cnc-shield.md) |
| `jog_3axes/` | **la mise en service du delta 3 axes.** Sous-ensemble du protocole de la doc 05 : `PING`, `GET_INFO`, `GET_STATUS`, `MOTORS`, `JOG`, `SET_POS`. Piloté par `tools/jog_console.py` (jog axe par axe, zéro posé à la main, `g x,y,z`). **`SEGMENT` et `START` sont refusés** : `delta run` ne fonctionne pas contre lui, c'est voulu | [05](../documentations/architecture/05-communication-robot.md) |
| `segment_3axes/` | **la trajectoire, phase 7** (0.7). Surensemble de `jog_3axes` : il ajoute `SEGMENT`, `START`, `ABORT`, `HOLD`, `RESUME`, `FLUSH`, un buffer de 32 segments et un générateur de pas Bresenham 3D sur interruption de Timer1. C'est lui que `delta run` attend. `HOME` et `GRIPPER` restent refusés (pas de fins de course montées, pas d'électro-aimant câblé). Son bloc jog est un **portage de `jog_3axes` 0.6** — à garder identique | [05](../documentations/architecture/05-communication-robot.md) |

## Pilotage depuis le PC

`tools/run_bench_test.py` envoie les séquences et journalise les CSV dans `documentations/notes/data/`. Il évite le recopiage à la main depuis le moniteur série, qui est le meilleur moyen de perdre un palier.

```bash
python firmware/tools/run_bench_test.py --test sens
python firmware/tools/run_bench_test.py --test va-et-vient --masse 300 --rayon 110 --vitesse 25 --accel 200
python firmware/tools/run_bench_test.py --send p        # commande isolée
```

## Pourquoi les croquis ne sont pas numérotés

Le reste du dépôt préfixe les fichiers par un numéro. Pas ici : **l'IDE Arduino impose que le nom d'un croquis commence par une lettre ou un underscore**, et que le dossier porte exactement le nom du `.ino`. Un préfixe `3.9-` casserait la compilation. La colonne « Note » du tableau ci-dessus remplit le même rôle de repérage.

## Contenu de `_archive/`

| Croquis | Ce qu'il a servi à établir |
|---|---|
| `echo_test_baudrate/` | **Q4 tranchée** — 250 000 baud confirmé sur le pont CH340, 100 000 octets sans erreur |
| `diag_as5147u_pwm/` | diagnostic de la sortie PWM de l'AS5147U ([3.7](../documentations/notes/3.7-diagnostic-pwm-as5147u.md)) |
| `diag_as5147u_abi_direct/` | lecture ABI directe, piste écartée |
| `diag_as5147u_edges/` | comptage brut de fronts, pour isoler un décodage défaillant d'un signal absent |
| `diag_as5147u_shield_i2c/` | validation du mapping A4/A5 — **c'est lui qui a résolu** le signal muet ([3.6](../documentations/notes/3.6-signal-encodeur-muet-root-cause.md)) |
| `test_vitesse_accel_manuel_delta/` | rampe trapézoïdale sans encodeur ; base du croquis vivant, qui lui ajoute la vérification par encodeur |

Ils sont conservés plutôt que supprimés parce qu'ils documentent un chemin de diagnostic, et que l'encodeur peut redonner des signes de faiblesse. Aucun ne doit être flashé sans raison — le banc attend le croquis vivant.

## Compiler sans ouvrir l'IDE

`arduino-cli` n'est pas dans le PATH, mais **l'IDE Arduino en embarque un**, et
le cœur AVR est installé :

```
CLI="$LOCALAPPDATA/Programs/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe"
"$CLI" compile --fqbn arduino:avr:uno --warnings all Firmware/segment_3axes
```

Le rapport donne l'occupation flash **et RAM** — c'est la seconde qui compte
sur un Uno, où le buffer de 32 segments (256 o) et les tampons série tiennent
dans 2 Ko. `segment_3axes` 0.7 au 2026-09-03 : 7 340 o de flash (22 %), 685 o
de RAM (33 %), zéro avertissement du croquis.

Compiler ne suffit pas. Ce qui casse dans un générateur de pas n'est pas la
syntaxe mais l'**arithmétique entière**, que le compilateur ne voit pas non
plus. D'où une **simulation Python** qui rejoue le même calcul avec les mêmes
largeurs d'entiers :

```
python tools/sim_segment_firmware.py configs/delta_v1.yaml
python tools/sim_segment_firmware.py --selftest
```

Elle vérifie qu'un segment dépose exactement les pas qu'il annonce, que
la somme des intervalles vaut exactement sa durée, et qu'aucun
intermédiaire ne déborde. Elle ne dit **rien** du décrochage moteur, ni
du temps que met vraiment une interruption : ça, seul le matériel le
dira.

Plusieurs constantes du croquis sont des **valeurs miroir** — elles
existent aussi côté PC et doivent rester d'accord (`STOP_RATE_STEPS_S`,
`FLAG_JOG_ACTIVE`, `BUFFER_SLOTS`). La liste tenue à jour est dans
[09-tracabilite.md](../documentations/architecture/09-tracabilite.md).
