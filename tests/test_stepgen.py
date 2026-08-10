"""
Tests du generateur de pas (etape 4, tache 8.2).

Le seul vrai risque de ce module est la DERIVE : une erreur d'arrondi
qui s'accumule ne se voit pas sur dix echantillons, se voit a peine sur
mille, et met le robot a plusieurs degres de sa cible sur un programme
long. Elle ne produit aucune exception, aucun symptome, et en boucle
ouverte personne ne la corrige.

D'ou l'ordre des tests :

  1. LE TEMOIN DE LA METHODE NAIVE. Il montre que l'approche « arrondir
     chaque increment » perd effectivement les pas, et de combien. Sans
     lui, la methode absolue ressemble a une precaution gratuite.
  2. LA BORNE D'ERREUR. A tout instant, la position en pas est a moins
     d'un demi-pas de la position ideale. C'est la propriete qui rend la
     derive impossible par construction, pas seulement improbable.
  3. LA CONSERVATION. Fusion et decoupage ne doivent ni perdre ni
     inventer un pas, ni une microseconde.
  4. LES BORNES DE LA TRAME. duration_us est un uint16 avec un plancher
     a 1 000 : tout segment produit doit y tenir, sinon le firmware le
     refusera au moment le plus inopportun.
"""

from __future__ import annotations

from pathlib import Path as FsPath

import numpy as np
import pytest

from delta.config import load_config
from delta.kinematics import DeltaKinematics
from delta.motion import (
    DURATION_MAX_US,
    DURATION_MIN_US,
    PlanningError,
    Trajectory,
    joint_steps,
    plan_waypoints,
    to_steps,
)

CONFIG = FsPath(__file__).resolve().parents[1] / "configs" / "delta_v1.yaml"

#: Le pick-and-place de reference de la doc 08.
WAYPOINTS = np.array(
    [
        [80.0, 0.0, -300.0],
        [80.0, 0.0, -265.0],
        [-80.0, 0.0, -265.0],
        [-80.0, 0.0, -300.0],
    ]
)


@pytest.fixture(scope="module")
def setup():
    cfg, der = load_config(CONFIG)
    kin = DeltaKinematics(cfg, der)
    return cfg, der, kin


@pytest.fixture(scope="module")
def reference(setup):
    cfg, der, kin = setup
    return plan_waypoints(kin, WAYPOINTS, cfg, der).trajectory


def synthetic(thetas: np.ndarray, dt: float = 0.005) -> Trajectory:
    """Une Trajectory fabriquee a la main, pour eprouver stepgen seul.

    Passer par le planificateur donnerait des angles realistes mais peu
    maitrises ; ici on veut choisir exactement les increments qui font
    deriver la methode naive.
    """
    m = len(thetas)
    times = np.arange(m) * dt
    zeros = np.zeros((m, 3))
    return Trajectory(
        times=times,
        points=zeros,
        thetas=thetas,
        speeds=np.zeros(m),
        sample_period=dt,
        config_revision="test",
    )


# ------------------------------------------------------- 1. Le temoin


def test_la_methode_naive_perd_bien_les_pas(setup):
    """Le piege que ce module existe pour eviter.

    Mille echantillons qui avancent chacun de 0,4 pas : la methode
    naive arrondit chaque increment a 0 et le robot ne bouge JAMAIS,
    alors que l'angle demande a progresse de 400 pas. Aucune exception,
    aucun symptome -- juste un robot qui n'est pas la ou on croit.
    """
    _cfg, der, _kin = setup
    increment_rad = 0.4 / der.steps_per_rad
    angles = np.arange(1_000)[:, None] * increment_rad * np.ones(3)

    naif = int(np.sum(np.rint(np.diff(angles[:, 0]) * der.steps_per_rad)))
    absolu = int(joint_steps(angles, der)[-1, 0])

    assert naif == 0
    assert absolu == 400


def test_pas_de_derive_sur_un_programme_long(setup):
    """La meme chose vue par to_steps() : 20 000 echantillons, et le
    cumul des increments tombe exactement sur la cible."""
    _cfg, der, _kin = setup
    increment_rad = 0.4 / der.steps_per_rad
    angles = np.arange(20_000)[:, None] * increment_rad * np.ones(3)
    cfg, der2, _ = setup

    program = to_steps(synthetic(angles), cfg, der2)

    assert program.total_steps == (8_000, 8_000, 8_000)
    assert program.end_steps == (8_000, 8_000, 8_000)


# ------------------------------------------------- 2. La borne d'erreur


def test_erreur_bornee_a_un_demi_pas_partout(setup, reference):
    """La propriete centrale : a AUCUN instant la position en pas ne
    s'ecarte de plus d'un demi-pas de la position ideale. Ce n'est pas
    « la derive est faible », c'est « la derive n'existe pas »."""
    _cfg, der, _kin = setup
    ideal = (reference.thetas - der.home_offset_rad) * der.steps_per_rad * der.direction
    reel = joint_steps(reference.thetas, der)

    assert np.max(np.abs(reel - ideal)) <= 0.5 + 1e-9


def test_le_pas_zero_est_a_home_offset(setup):
    """La convention tranchee le 2026-08-09, celle que la prise
    d'origine du firmware devra respecter."""
    cfg, der, _kin = setup
    home = der.home_offset_rad[None, :] * np.ones((2, 3))

    assert np.all(joint_steps(home, der) == 0)


def test_direction_inverse_le_comptage(setup):
    """`direction` porte le sens de cablage du moteur. Il n'intervient
    qu'ici : la cinematique travaille en angles physiques et ignore
    comment le moteur est branche."""
    cfg, der, _kin = setup
    angles = np.full((2, 3), np.deg2rad(10.0))
    normal = joint_steps(angles, der)

    inverse = der.__class__(**{**der.__dict__, "direction": -der.direction})
    assert np.all(joint_steps(angles, inverse) == -normal)


# -------------------------------------------------- 3. La conservation


def test_les_pas_survivent_a_la_fusion_et_au_decoupage(setup, reference):
    cfg, der, _kin = setup
    program = to_steps(reference, cfg, der)

    attendu = tuple(
        int(a - b) for a, b in zip(program.end_steps, program.start_steps)
    )
    assert program.total_steps == attendu


def test_la_duree_totale_est_preservee(setup, reference):
    """Le robot doit mettre exactement le temps annonce par `delta plan`.
    C'est la promesse « ce que tu vois est ce que le robot fait »,
    reduite a une soustraction."""
    cfg, der, _kin = setup
    program = to_steps(reference, cfg, der)

    assert program.duration == pytest.approx(reference.duration, abs=1e-3)


def test_l_immobilite_est_regroupee_sans_etre_etalee(setup):
    """Un echantillon qui ne bouge aucun axe ne merite pas une trame :
    200 paquets par seconde qui ne font rien, c'est de la bande passante
    et du CPU firmware pour rien.

    Mais l'attente garde ses propres trames. Fondue dans le mouvement
    suivant -- ce que prescrivait `03` -- elle l'etalerait : le robot
    arriverait au meme endroit au meme instant, par un horaire different.
    """
    cfg, der, _kin = setup
    fige = np.zeros((40, 3)) + der.home_offset_rad
    bouge = np.arange(1, 11)[:, None] * (5.0 / der.steps_per_rad) * np.ones(3)
    angles = np.vstack([fige, fige[-1] + bouge])

    program = to_steps(synthetic(angles), cfg, der)
    immobiles = [s for s in program.segments if s.is_idle]

    # 49 intervalles : 39 d'attente (195 ms) + 10 qui bougent. Sans
    # regroupement, 49 trames. Avec, 13 : les 195 ms d'attente tiennent
    # en 3 trames (plafonnees a 65 535 µs par le uint16), et les 10
    # segments de mouvement sont intacts.
    assert program.n_segments == 13
    assert len(immobiles) == 3
    assert sum(s.duration_us for s in immobiles) == 39 * 5_000
    assert program.duration == pytest.approx(49 * 0.005, abs=1e-6)


# ----------------------------------------------- 4. Bornes de la trame


def test_toutes_les_durees_tiennent_dans_la_trame(setup, reference):
    cfg, der, _kin = setup
    for speed in (1.0, 0.5, 0.1, 0.02):
        program = to_steps(reference, cfg, der, speed=speed)
        for seg in program.segments:
            assert DURATION_MIN_US <= seg.duration_us <= DURATION_MAX_US


def test_tous_les_increments_tiennent_dans_un_int16(setup, reference):
    cfg, der, _kin = setup
    program = to_steps(reference, cfg, der)
    for seg in program.segments:
        assert all(-32_768 <= d <= 32_767 for d in seg.deltas)


def test_speed_etire_le_temps_sans_toucher_aux_pas(setup, reference):
    """Le mode de premiere mise sous tension (tache 9.1) : meme chemin,
    memes pas, quatre fois plus lentement. Vitesses ET accelerations
    diminuent, donc c'est toujours sur."""
    cfg, der, _kin = setup
    plein = to_steps(reference, cfg, der, speed=1.0)
    lent = to_steps(reference, cfg, der, speed=0.25)

    assert lent.total_steps == plein.total_steps
    assert lent.duration == pytest.approx(4 * plein.duration, rel=1e-6)
    assert lent.peak_rate < plein.peak_rate


@pytest.mark.parametrize("speed", [1.5, 0.0, -0.1])
def test_speed_hors_domaine_refuse(setup, reference, speed):
    """Au-dela de 1,0 on executerait plus vite que ce que le
    planificateur a valide -- exactement ce que `validate()` interdit
    en amont."""
    cfg, der, _kin = setup
    with pytest.raises(PlanningError, match="multiplicateur"):
        to_steps(reference, cfg, der, speed=speed)


def test_le_debit_reste_dans_le_budget(setup, reference):
    """Le chiffre de la doc 06 : 2 600 o/s descendants, pour 25 000
    disponibles a 250 000 baud. Ce test le mesure sur une vraie
    trajectoire plutot que sur l'hypothese « 200 segments/s »."""
    cfg, der, _kin = setup
    program = to_steps(reference, cfg, der)

    debit = program.byte_count() / program.duration
    assert debit < 3_000
