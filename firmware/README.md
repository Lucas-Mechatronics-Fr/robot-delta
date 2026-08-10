# firmware/ — croquis Arduino

Deux croquis sont **vivants**. Les six autres sont dans [`_archive/`](_archive/) : ils ont servi, la question qu'ils posaient est tranchée, et ils ne sont plus à flasher.

## Croquis vivants

| Croquis | Rôle | Note |
|---|---|---|
| `test_vitesse_accel_encodeur_delta/` | **le banc 1 axe.** Vitesse, accélération, et depuis le 2026-08-09 les essais sous charge (couple, va-et-vient, balayage d'accélération) | [3.9](../documentations/notes/3.9-vitesse-max-encodeur.md), [3.10](../documentations/notes/3.10-couple-utilisable-banc-charge.md), [3.11](../documentations/notes/3.11-acceleration-max-sous-charge.md) |
| `stream_position_as5147u/` | streaming de la position encodeur, utilisé par `tools/capture_position.py` | [3.8](../documentations/notes/3.8-encodeur-cnc-shield.md) |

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
