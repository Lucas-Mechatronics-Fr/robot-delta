"""
Tests des sous-commandes home/jog/run (doc 08, etape 4 -> CLI).

Le firmware 3 axes n'existe pas encore (phase 7) : ces tests parlent
tous a `delta/robot/fake.py` via `--fake`, comme le reste du module
robot depuis l'etape 4. `test_run_bout_en_bout` reproduit, en passant
par la ligne de commande cette fois, le meme scenario que
`test_client_with_fake.py::test_trajectoire_de_reference_complete` --
mais en tapant `home` puis `jog` x3 puis `run`, exactement le geste que
l'operateur fera devant le robot (doc 08, etape 7).
"""

from __future__ import annotations

from pathlib import Path as FsPath

import pytest

from delta.cli import DEFAULT_WAYPOINTS, _parse_waypoints, main
from delta.config import load_config
from delta.kinematics import DeltaKinematics
from delta.motion import plan_waypoints, to_steps
from delta.robot import FakeRobot

CONFIG = str(FsPath(__file__).resolve().parents[1] / "configs" / "delta_v1.yaml")


def _reference_start_steps() -> tuple[int, int, int]:
    """Les pas de depart du pick-and-place par defaut de la CLI."""
    cfg, der = load_config(CONFIG)
    kin = DeltaKinematics(cfg, der)
    waypoints = _parse_waypoints(DEFAULT_WAYPOINTS)
    traj = plan_waypoints(kin, waypoints, cfg, der).trajectory
    return to_steps(traj, cfg, der).start_steps


@pytest.fixture
def robot(monkeypatch) -> FakeRobot:
    """UN faux robot, partage par tous les appels a `main()` du test.

    Deux raisons, et la seconde n'est pas cosmetique :

      1. `--fake` reconstruit sinon un FakeRobot neuf a chaque invocation
         (ce qui imite un port serie tout aussi neuf). Plusieurs commandes
         `delta` successives contre le MEME robot physique -- ce que voit
         l'operateur -- demandent de forcer la reutilisation.
      2. `homing_duration_s` vaut 2 s par defaut, en temps REEL. Les trois
         tests `home` passaient donc 10 s a dormir, soit la moitie de la
         duree de la suite complete, pour ne rien eprouver de plus.
    """
    cfg, _der = load_config(CONFIG)
    robot = FakeRobot.from_config(cfg, homing_duration_s=0.0)
    monkeypatch.setattr("delta.cli._open_link", lambda args, cfg: robot)
    return robot


# --------------------------------------------------------------- home


def test_home_toutes_axes_ensemble(robot, capsys):
    assert main(["home", CONFIG, "--fake"]) == 0
    out = capsys.readouterr().out
    assert "READY" in out
    assert "(0, 0, 0)" in out


def test_home_sequentiel(robot, capsys):
    assert main(["home", CONFIG, "--fake", "--sequential"]) == 0
    out = capsys.readouterr().out
    assert "A1 (1/3)" in out
    assert "A3 (3/3)" in out
    assert "READY" in out


def test_home_un_seul_axe(robot, capsys):
    """Ce que ce test attrape vraiment : le masque `1 << (axis - 1)`.

    Le faux robot valide le masque (`0 < mask <= 0b111`) puis le prend
    pour argent comptant -- il ramene les trois axes quoi qu'il arrive.
    On ne peut donc pas verifier ICI que seul l'axe 2 a bouge ; ce qu'on
    verifie, c'est qu'un decalage d'un cran (masque 0 ou 8) serait refuse
    en BAD_PARAM et ferait sortir la commande en erreur.
    """
    assert main(["home", CONFIG, "--fake", "--axis", "2"]) == 0
    assert "READY" in capsys.readouterr().out


def test_home_exige_port_ou_fake():
    with pytest.raises(SystemExit):
        main(["home", CONFIG])


def test_home_refuse_port_et_fake_ensemble():
    with pytest.raises(SystemExit):
        main(["home", CONFIG, "--fake", "--port", "COM5"])


# ---------------------------------------------------------------- jog


def test_jog_deplace_l_axe(robot, capsys):
    assert main(["jog", CONFIG, "--fake", "--axis", "1", "--steps", "500"]) == 0
    out = capsys.readouterr().out
    assert "A1" in out
    assert "(500, 0, 0)" in out
    assert robot.position == (500, 0, 0)


def test_jog_axe_hors_domaine(capsys):
    assert main(["jog", CONFIG, "--fake", "--axis", "9", "--steps", "10"]) == 1
    assert "attendu entre 1 et 3" in capsys.readouterr().err


def test_jog_cadence_hors_domaine(capsys):
    assert main(["jog", CONFIG, "--fake", "--axis", "1", "--steps", "10",
                 "--rate", "0"]) == 1
    assert "hors domaine" in capsys.readouterr().err


def test_jog_cadence_par_defaut_prudente(robot, capsys):
    """10 % de la vitesse articulaire max -- jamais 0, jamais le plafond.

    Le mouvement manuel n'est protege par aucune rampe : la cadence par
    defaut est le seul garde-fou, elle merite d'etre verifiee sur ce que
    la CLI emploie REELLEMENT.

    Une version anterieure de ce test recopiait la formule et la
    comparait a elle-meme, sans jamais appeler `main()` : elle serait
    passee tout aussi bien si `cmd_jog` avait envoye la vitesse maximale.
    D'ou la lecture de la cadence annoncee par la commande.
    """
    _cfg, der = load_config(CONFIG)
    attendu = max(1, round(0.1 * der.joint_speed_max_steps_s))

    assert main(["jog", CONFIG, "--fake", "--axis", "1", "--steps", "10"]) == 0

    assert f"a {attendu} pas/s" in capsys.readouterr().out
    assert 0 < attendu < der.joint_speed_max_steps_s


# ---------------------------------------------------------------- run


def test_run_refuse_si_pas_pret(capsys):
    """Fake robot tout neuf : BOOT, jamais de prise d'origine."""
    assert main(["run", CONFIG, "--fake"]) == 1
    assert "READY" in capsys.readouterr().err


def test_run_refuse_vitesse_hors_domaine(capsys):
    assert main(["run", CONFIG, "--fake", "--speed", "1.5"]) == 1
    assert "PLANIFICATION IMPOSSIBLE" in capsys.readouterr().err


def test_run_avec_approche_bout_en_bout(robot, capsys):
    """home -> run --approach, en ligne de commande, contre le meme
    faux robot d'un appel a l'autre.

    C'est le geste que --approach remplace : plutot que 3 `jog`
    independants (qui bougent les bras l'un apres l'autre), un seul
    mouvement synchronise amene les 3 axes ensemble jusqu'au point de
    depart, puis la trajectoire s'enchaine sans repasser par un ARRET.
    """
    start = _reference_start_steps()

    assert main(["home", CONFIG, "--fake"]) == 0
    assert robot.position == (0, 0, 0)

    assert main(["run", CONFIG, "--fake", "--approach", "--quiet"]) == 0
    out = capsys.readouterr().out
    assert "approche" in out
    assert str(start) in out


def test_run_sans_approche_refuse_et_ne_bouge_pas(robot, capsys):
    """Sans --approach, le comportement reste celui d'avant : un refus
    explicite, sans effet de bord."""
    assert main(["home", CONFIG, "--fake"]) == 0
    assert main(["run", CONFIG, "--fake"]) == 1
    assert "--approach" in capsys.readouterr().err
    assert robot.position == (0, 0, 0)


def test_run_bout_en_bout(robot, capsys):
    """home -> jog (x3, jusqu'au point de depart) -> run, en ligne de
    commande, contre le MEME faux robot d'un appel a l'autre.

    Depuis --approach, ce n'est plus le geste recommande : c'est celui
    qu'un operateur fera quand même, en amenant les axes un par un. Il
    reste le seul test ou `run` demarre SANS --approach et reussit,
    parce que le robot se trouve deja au point de depart.
    """
    start = _reference_start_steps()

    assert main(["home", CONFIG, "--fake"]) == 0
    assert robot.position == (0, 0, 0)

    for axis, steps in enumerate(start, start=1):
        if steps == 0:
            continue
        assert main(["jog", CONFIG, "--fake", "--axis", str(axis),
                     "--steps", str(steps), "--rate", "20000"]) == 0
    assert robot.position == start

    assert main(["run", CONFIG, "--fake"]) == 0
    out = capsys.readouterr().out
    assert "OK -" in out
    assert "occupation minimale du buffer" in out
