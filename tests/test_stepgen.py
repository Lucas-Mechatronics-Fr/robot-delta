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
from delta.config.derived import derive
from delta.config.schema import RobotConfig
from delta.kinematics import DeltaKinematics
from delta.motion import (
    DURATION_MAX_US,
    DURATION_MIN_US,
    PlanningError,
    Trajectory,
    approach_program,
    check_step_limits,
    joint_steps,
    plan_waypoints,
    to_steps,
)

CONFIG = FsPath(__file__).resolve().parents[1] / "configs" / "delta_v1.yaml"
BENCH_CONFIG = FsPath(__file__).resolve().parents[1] / "configs" / "delta_bench_1axis.yaml"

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
    """La meme chose vue par to_steps(), qui fusionne et redecoupe : le
    cumul des increments doit tomber exactement sur la cible.

    2 000 echantillons suffisent (10 s de mouvement a 5 ms) : ce que la
    longueur eprouve ici, c'est la chaine complete, pas la borne d'erreur
    -- celle-ci est demontree point par point juste en dessous, et ne
    devient pas plus vraie en la mesurant sur dix fois plus de points.
    """
    cfg, der, _kin = setup
    increment_rad = 0.4 / der.steps_per_rad
    angles = np.arange(2_000)[:, None] * increment_rad * np.ones(3)

    program = to_steps(synthetic(angles), cfg, der)

    assert program.total_steps == (800, 800, 800)
    assert program.end_steps == (800, 800, 800)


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



# --------------------------------------- 5. Le mouvement d'approche


def test_approche_sur_place_ne_produit_rien(setup):
    """Deja au point de depart : aucun segment, pas une trame perdue
    a attendre pour rien."""
    cfg, der, _kin = setup
    program = approach_program((10, -20, 30), (10, -20, 30), cfg, der)

    assert program.n_segments == 0
    assert program.total_steps == (0, 0, 0)
    assert program.start_steps == program.end_steps == (10, -20, 30)


def test_approche_conserve_exactement_les_pas(setup):
    """La meme propriete que to_steps() : aucun pas perdu ni invente,
    quelle que soit la disparite entre axes (l'un immobile, un autre
    parcourant des milliers de pas)."""
    cfg, der, _kin = setup
    current = (0, 0, 0)
    target = (2_250, -17, 8_431)

    program = approach_program(current, target, cfg, der)

    assert program.total_steps == tuple(t - c for t, c in zip(target, current))
    assert program.start_steps == current
    assert program.end_steps == target


def test_approche_synchronise_les_axes(setup):
    """La propriete qui justifie ce module : a AUCUN instant un axe n'a
    fini de bouger pendant qu'un autre est encore loin de sa cible. Le
    reproche fait a une suite de jog independants -- forcer le plateau
    hors de son debattement le temps que les axes en retard rattrapent
    les autres -- ne doit pas se reproduire ici.

    Verifie en comparant, a chaque instant, la fraction de trajet
    parcourue par chaque axe a celle du deplacement dominant : l'ecart
    doit rester borne a moins d'un pas (l'arrondi independant par axe),
    jamais a une fraction significative du trajet.
    """
    cfg, der, _kin = setup
    current = (0, 0, 0)
    target = (9_000, 3_000, -450)  # un axe dominant, deux tres differents
    dominant = max(abs(t - c) for t, c in zip(target, current))

    program = approach_program(current, target, cfg, der)

    pos = np.array(current, dtype=np.int64)
    cumulative_dominant = 0
    for seg in program.segments:
        pos += np.asarray(seg.deltas, dtype=np.int64)
        cumulative_dominant += max(abs(d) for d in seg.deltas) if any(seg.deltas) else 0
        # A ce point du programme, la fraction dominante avancee :
        frac = cumulative_dominant / dominant if dominant else 0.0
        for axis, (c, t) in enumerate(zip(current, target)):
            ideal = c + frac * (t - c)
            assert abs(pos[axis] - ideal) <= 1.0 + 1e-6, (
                f"axe {axis} desynchronise : {pos[axis]} vs ideal {ideal:.1f}"
            )


def test_approche_respecte_la_vitesse_max(setup, reference):
    cfg, der, _kin = setup
    program = approach_program((0, 0, 0), (5_000, -2_000, 1_500), cfg, der)

    # Tolerance large : c'est l'echantillonnage a sample_period_ms qui
    # produit un leger depassement du plafond continu, pas un bug.
    assert program.peak_rate <= der.joint_speed_max_steps_s * 1.05


def test_approche_speed_etire_le_temps_sans_toucher_aux_pas(setup):
    cfg, der, _kin = setup
    current, target = (0, 0, 0), (4_000, 1_000, -800)

    plein = approach_program(current, target, cfg, der, speed=1.0)
    lent = approach_program(current, target, cfg, der, speed=0.2)

    assert lent.total_steps == plein.total_steps
    # Tolerance plus large que l'equivalent to_steps() : chaque segment
    # arrondit sa propre duree a la microseconde, et cette approche n'a
    # que quelques dizaines de segments sur lesquels lisser l'erreur.
    assert lent.duration == pytest.approx(5 * plein.duration, rel=1e-4)


@pytest.mark.parametrize("speed", [1.5, 0.0, -0.1])
def test_approche_speed_hors_domaine_refuse(setup, speed):
    cfg, der, _kin = setup
    with pytest.raises(PlanningError, match="multiplicateur"):
        approach_program((0, 0, 0), (100, 0, 0), cfg, der, speed=speed)


def test_approche_refuse_un_nombre_d_axes_incoherent(setup):
    cfg, der, _kin = setup
    with pytest.raises(PlanningError, match="axe"):
        approach_program((0, 0, 0), (100, 0), cfg, der)


def test_approche_toutes_les_durees_tiennent_dans_la_trame(setup):
    cfg, der, _kin = setup
    for speed in (1.0, 0.5, 0.1, 0.02):
        program = approach_program((0, 0, 0), (6_000, -1_200, 900), cfg, der, speed=speed)
        for seg in program.segments:
            assert DURATION_MIN_US <= seg.duration_us <= DURATION_MAX_US


def test_approche_marche_a_un_seul_axe():
    """Le banc 1 axe n'a qu'un moteur : la fonction ne doit pas supposer
    3 axes en dur."""
    cfg, der = load_config(BENCH_CONFIG)

    program = approach_program((0,), (12_000,), cfg, der)

    assert program.total_steps == (12_000,)
    assert program.n_segments > 0


def test_le_debit_reste_dans_le_budget(setup, reference):
    """Le chiffre de la doc 06 : 2 600 o/s descendants, pour 25 000
    disponibles a 250 000 baud. Ce test le mesure sur une vraie
    trajectoire plutot que sur l'hypothese « 200 segments/s »."""
    cfg, der, _kin = setup
    program = to_steps(reference, cfg, der)

    debit = program.byte_count() / program.duration
    assert debit < 3_000

def test_les_butees_en_pas_correspondent_aux_angles_de_la_config(setup):
    """La garde du jog compte des pas ; la config declare des degres.

    Si cette conversion diverge de `joint_steps`, la garde protege un
    repere pendant que le mouvement en suit un autre.
    """
    from delta.motion import joint_step_limits

    cfg, der, _kin = setup
    lo, hi = joint_step_limits(der)

    for i, axis in enumerate(cfg.axes):
        attendu_min = axis.angle_min * der.steps_per_deg
        attendu_max = axis.angle_max * der.steps_per_deg
        assert lo[i] == pytest.approx(attendu_min, abs=1)
        assert hi[i] == pytest.approx(attendu_max, abs=1)
        assert lo[i] < 0 < hi[i]      # le pas zero est dans les butees


def test_direction_inverse_echange_les_butees(setup):
    """Le piege de la conversion.

    Avec `direction = -1`, l'angle minimal devient le pas MAXIMAL. Un
    code qui supposerait « min_rad donne min_pas » inverserait la garde
    et laisserait passer exactement les mouvements qu'elle doit refuser.
    """
    from delta.motion import joint_step_limits

    _cfg, der, _kin = setup
    lo, hi = joint_step_limits(der)

    inverse = der.__class__(**{**der.__dict__, "direction": -der.direction})
    lo_inv, hi_inv = joint_step_limits(inverse)

    assert np.all(lo_inv == -hi)
    assert np.all(hi_inv == -lo)
    assert np.all(lo_inv < hi_inv)    # l'ordre reste croissant


# ---------------------------------------------------------------- butees


def test_span_couvre_le_milieu_de_la_trajectoire_pas_seulement_les_bouts(setup, reference):
    """Un chemin peut sortir puis revenir. Les extremites n'en diraient rien."""
    cfg, der, _kin = setup
    prog = to_steps(reference, cfg, der)
    bas, haut = prog.step_span()

    for i in range(len(bas)):
        assert bas[i] <= min(prog.start_steps[i], prog.end_steps[i])
        assert haut[i] >= max(prog.start_steps[i], prog.end_steps[i])

    # Et le parcours reconstitue exactement, sans qu'un increment traine.
    pos = list(prog.start_steps)
    for seg in prog.segments:
        for i, d in enumerate(seg.deltas):
            pos[i] += d
    assert tuple(pos) == prog.end_steps


def test_check_step_limits_se_tait_sur_une_trajectoire_saine(setup, reference):
    cfg, der, _kin = setup
    assert check_step_limits(to_steps(reference, cfg, der), cfg, der) == []


def test_check_step_limits_designe_l_axe_et_l_angle_fautifs(setup, reference):
    """Le dernier controle avant le port serie, dans l'unite du firmware.

    On resserre la butee de l'axe 1 sous ce que la trajectoire parcourt
    reellement. Le message doit nommer l'axe et donner des DEGRES : « 5
    200 pas » ne dit rien a personne, « 62 deg pour une butee a 30 » se
    comprend sans calculer.
    """
    cfg, der, _kin = setup
    prog = to_steps(reference, cfg, der)

    data = cfg.model_dump()
    data["axes"][0]["angle_max"] = 30.0
    serre = RobotConfig.model_validate(data)
    lignes = check_step_limits(prog, serre, derive(serre))

    assert len(lignes) == 1
    assert lignes[0].startswith(cfg.axes[0].name)
    assert "30.0" in lignes[0]          # la butee, telle que la config la donne


def test_check_step_limits_signale_chaque_axe_fautif(setup, reference):
    cfg, der, _kin = setup
    prog = to_steps(reference, cfg, der)

    # Debattement minimal impose par la config (10 deg) : on descend
    # juste au-dessus, ce qui suffit largement -- la trajectoire de
    # reference balaie plus de 40 deg sur chaque axe.
    data = cfg.model_dump()
    for axe in data["axes"]:
        axe["angle_min"] = -5.0
        axe["angle_max"] = 6.0
    serre = RobotConfig.model_validate(data)

    assert len(check_step_limits(prog, serre, derive(serre))) == len(cfg.axes)
