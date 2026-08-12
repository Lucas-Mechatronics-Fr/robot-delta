"""
Tests de la cinematique.

Trois familles, par ordre de valeur :

  1. GEL DE LA FORMULE : l'IK doit donner exactement les memes angles
     que le script d'origine (Simulation/_archive/delta_robot_simulation.py,
     taches 1.1-1.6), dont une copie litterale vit plus bas.
     ATTENTION -- ce n'est plus un filet de migration : le portage est
     fait et commite, sa surveillance est consommee. Ce que ces deux
     tests protegent desormais, c'est la FORMULE elle-meme contre une
     modification involontaire. Corollaire : toute evolution VOLONTAIRE
     de l'IK devra etre ecrite deux fois, ici et dans le module. C'est le
     prix assume d'un golden master, pas un test a ajuster en silence.
  2. PROPRIETE : IK -> FK doit reboucler sur le point de depart. Ce seul
     test attrape a peu pres toute erreur de signe, de convention d'angle
     ou de repere.
  3. COHERENCE : le jacobien analytique doit coincider avec le jacobien
     par differences finies.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from delta.config import load_config
from delta.kinematics import (
    DeltaKinematics,
    check_point,
    cylinder_samples,
    is_reachable,
    jacobian,
    jacobian_numeric,
    max_path_speed,
    validate_workspace,
)

CONFIGS = Path(__file__).resolve().parents[1] / "configs"


@pytest.fixture(scope="module")
def kin() -> DeltaKinematics:
    cfg, der = load_config(CONFIGS / "delta_v1.yaml")
    return DeltaKinematics(cfg, der)


@pytest.fixture(scope="module")
def points(kin) -> np.ndarray:
    return cylinder_samples(kin, n_radial=6, n_theta=16, n_z=6)


# ----------------------------------------------------------------------
# 1. Non-regression contre le script d'origine
# ----------------------------------------------------------------------
def _legacy_inverse_kinematics(x, y, z, Rb=150.0, Re=50.0, L1=200.0, L2=400.0):
    """Copie litterale de l'IK de simulation/delta_robot_simulation.py.

    Reproduite ici plutot qu'importee : le module d'origine importe scipy
    au chargement (pour fsolve), or scipy n'est volontairement plus une
    dependance du projet. La formule, elle, est recopiee sans y toucher.

    Les valeurs par defaut sont celles du script d'origine et ne sont PAS
    celles du robot : depuis le gel de la geometrie (Q8, 2026-08-10), la
    config vaut L1=120 / L2=300. Les appels passent donc explicitement la
    geometrie courante -- ce test compare une FORMULE, pas des dimensions.
    """
    PHI = np.deg2rad([0.0, 120.0, 240.0])
    thetas = []
    for phi in PHI:
        radial = x * np.cos(phi) + y * np.sin(phi)
        tangent = -x * np.sin(phi) + y * np.cos(phi)
        y0 = radial + Re - Rb
        z0 = z
        v = tangent

        L2_eff_sq = L2**2 - v**2
        if L2_eff_sq < 0:
            thetas.append(None)
            continue

        A, B = y0, -z0
        C = (y0**2 + z0**2 + L1**2 - L2_eff_sq) / (2.0 * L1)
        R = np.hypot(A, B)
        if abs(C) > R:
            thetas.append(None)
            continue

        theta = np.arctan2(B, A) - np.arccos(C / R)
        thetas.append(theta)
    return thetas


def test_inverse_matches_legacy_implementation(kin, points):
    """Le portage ne doit RIEN changer aux angles calcules."""
    new = kin.inverse(points)
    for i, p in enumerate(points):
        legacy = _legacy_inverse_kinematics(*p, Rb=kin.Rb, Re=kin.Re, L1=kin.L1, L2=kin.L2)
        for j in range(3):
            if legacy[j] is None:
                assert not np.isfinite(new[i, j]), f"point {p}, bras {j}"
            else:
                assert new[i, j] == pytest.approx(legacy[j], abs=1e-12), f"point {p}, bras {j}"


def test_inverse_matches_legacy_outside_workspace(kin):
    """Y compris sur des points hors d'atteinte, ou les deux doivent
    renoncer aux memes endroits."""
    rng = np.random.default_rng(12345)
    pts = rng.uniform([-400, -400, -700], [400, 400, -50], size=(400, 3))
    new = kin.inverse(pts)
    for i, p in enumerate(pts):
        legacy = _legacy_inverse_kinematics(*p, Rb=kin.Rb, Re=kin.Re, L1=kin.L1, L2=kin.L2)
        for j in range(3):
            if legacy[j] is None:
                assert not np.isfinite(new[i, j]), f"point {p}, bras {j}"
            else:
                assert new[i, j] == pytest.approx(legacy[j], abs=1e-12), f"point {p}, bras {j}"


# ----------------------------------------------------------------------
# 2. Proprietes
# ----------------------------------------------------------------------
def test_roundtrip_ik_fk(kin, points):
    """FK(IK(p)) == p, sur tout l'espace de travail."""
    thetas = kin.inverse(points)
    recon = kin.forward(thetas)
    assert np.all(np.isfinite(recon)), "la FK a echoue sur au moins un point atteignable"
    err = np.linalg.norm(recon - points, axis=1)
    assert err.max() < 1e-9, f"ecart max {err.max():.2e} mm"


def test_roundtrip_fk_ik(kin):
    """Dans l'autre sens : IK(FK(theta)) == theta."""
    rng = np.random.default_rng(7)
    thetas = np.deg2rad(rng.uniform(0.0, 70.0, size=(200, 3)))
    p = kin.forward(thetas)
    ok = np.all(np.isfinite(p), axis=1)
    assert ok.sum() > 100, "trop peu de poses valides pour que le test ait du sens"
    back = kin.inverse(p[ok])
    assert np.abs(back - thetas[ok]).max() < 1e-9


def test_symmetric_pose_gives_equal_angles(kin):
    """Sur l'axe central, les trois bras sont geometriquement equivalents :
    leurs angles doivent etre rigoureusement egaux."""
    for z in (-260.0, -282.0, -310.0):
        th = kin.inverse([0.0, 0.0, z])
        assert np.all(np.isfinite(th))
        assert th.max() - th.min() < 1e-12


def test_forearm_length_is_preserved(kin, points):
    """La contrainte mecanique fondamentale : la distance coude -> attache
    vaut toujours exactement L2."""
    thetas = kin.inverse(points)
    d = kin.forearm_vectors(points[0], thetas[0])
    assert np.allclose(np.linalg.norm(d, axis=1), kin.L2, atol=1e-9)

    for i in range(0, len(points), 37):
        d = kin.attaches(points[i]) - kin.elbows(thetas[i])
        assert np.allclose(np.linalg.norm(d, axis=1), kin.L2, atol=1e-9)


def test_unreachable_points_return_nan(kin):
    """Loin sous le robot : hors d'atteinte, donc NaN, pas une exception
    ni une valeur silencieusement fausse."""
    th = kin.inverse([0.0, 0.0, -2000.0])
    assert not np.all(np.isfinite(th))
    assert not is_reachable(kin, [0.0, 0.0, -2000.0])


def test_shapes(kin):
    """Un point seul renvoie (3,), N points renvoient (N, 3).

    Le point etait a z = -450 : depuis le gel de la geometrie (Q8), il
    est hors d'atteinte (L1 + L2 = 420), et le test ne verifiait donc que
    la forme d'un tableau de NaN. z = -282 est dans le volume declare.
    """
    assert kin.inverse([0.0, 0.0, -282.0]).shape == (3,)
    assert kin.inverse([[0.0, 0.0, -282.0]] * 5).shape == (5, 3)
    assert kin.elbows(np.zeros(3)).shape == (3, 3)
    assert kin.elbows(np.zeros((4, 3))).shape == (4, 3, 3)


# ----------------------------------------------------------------------
# 3. Jacobien
# ----------------------------------------------------------------------
def test_jacobian_matches_finite_differences(kin, points):
    """La formule analytique doit coincider avec la derivee numerique.

    C'est ce qui valide la derivation faite a la main dans la doc 03 :
    une erreur de signe ou un terme oublie se voit immediatement.
    """
    checked = 0
    for p in points[::23]:
        Ja = jacobian(kin, p)
        Jn = jacobian_numeric(kin, p, eps=1e-3)
        if not (np.all(np.isfinite(Ja)) and np.all(np.isfinite(Jn))):
            continue
        assert np.abs(Ja - Jn).max() < 1e-7, f"point {p}\nanalytique\n{Ja}\nnumerique\n{Jn}"
        checked += 1
    assert checked > 20, "trop peu de points valides pour conclure"


def test_jacobian_predicts_joint_motion(kin):
    """Verification independante : un petit deplacement reel doit produire
    la variation d'angle annoncee par le jacobien."""
    p = np.array([30.0, -20.0, -275.0])
    J = jacobian(kin, p)
    step = np.array([0.02, -0.015, 0.01])  # mm

    predicted = J @ step
    actual = kin.inverse(p + step) - kin.inverse(p)
    assert np.abs(predicted - actual).max() < 1e-7


def test_jacobian_is_nan_when_unreachable(kin):
    assert not np.all(np.isfinite(jacobian(kin, [0.0, 0.0, -2000.0])))


def test_max_path_speed_saturates_one_axis(kin):
    """Par construction, a la vitesse maximale admissible, au moins un
    moteur doit etre pile a sa limite -- ni au-dessus, ni en dessous."""
    omega_max = kin.der.joint_speed_max_rad_s
    p = np.array([60.0, 40.0, -290.0])
    direction = np.array([1.0, 0.3, -0.2])

    sigma = max_path_speed(kin, p, direction, omega_max)
    assert 0.0 < sigma < 1e6

    tangent = direction / np.linalg.norm(direction)
    joint_speed = np.abs(jacobian(kin, p) @ (tangent * sigma))
    assert joint_speed.max() == pytest.approx(omega_max, rel=1e-9)
    assert np.all(joint_speed <= omega_max * (1 + 1e-9))


def test_max_path_speed_varies_across_workspace(kin):
    """Le fait qui justifie le module motion : a vitesse cartesienne egale,
    le cout moteur n'est pas le meme partout.

    Attention a l'intuition : la variation n'est PAS monotone avec le
    rayon. Sur cette geometrie, sigma_max augmente de r=0 a r~80 mm puis
    redescend. Une premiere version de ce test affirmait « le bord est
    toujours plus contraignant que le centre » -- c'est faux, mesure a
    l'appui. On teste donc l'amplitude de la variation, pas son sens.
    """
    omega_max = kin.der.joint_speed_max_rad_s
    pts = cylinder_samples(kin, n_radial=6, n_theta=16, n_z=6)
    dirs = np.array([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0], [1.0, 0, 1.0]])

    vals = np.array(
        [
            s
            for p in pts
            for d in dirs
            if np.isfinite(s := max_path_speed(kin, p, d, omega_max)) and s > 0
        ]
    )
    assert vals.size > 500
    assert vals.max() / vals.min() > 2.0, (
        f"variation de seulement x{vals.max() / vals.min():.2f} "
        "-- si c'etait vrai, un simple plafond cartesien suffirait"
    )


def test_max_path_speed_collapses_near_full_extension(kin):
    """La singularite du bord : quand les bras se tendent, la vitesse
    admissible s'effondre vers zero.

    C'est ce contre quoi workspace.angle_margin protege, et la raison pour
    laquelle un planificateur doit connaitre le jacobien plutot que de
    faire confiance a une vitesse cartesienne fixe.
    """
    omega_max = kin.der.joint_speed_max_rad_s
    direction = np.array([1.0, 0.0, 0.0])

    # Altitudes recalees sur la geometrie figee (Q8) : le bras est tendu a
    # L1 + L2 = 420 mm, la singularite est donc vers z = -407 et non -592.
    profile = [
        max_path_speed(kin, [0.0, 0.0, z], direction, omega_max)
        for z in (-350.0, -390.0, -400.0, -405.0)
    ]
    assert all(b < a for a, b in zip(profile, profile[1:])), profile
    assert profile[-1] < 0.5 * profile[0]

    # Au-dela, plus de solution du tout.
    assert max_path_speed(kin, [0.0, 0.0, -410.0], direction, omega_max) == 0.0


def test_motors_are_now_binding_somewhere_in_the_workspace(kin):
    """TEMOIN -- documente un fait mesure, pas une propriete eternelle.

    HISTORIQUE. Ce test s'appelait auparavant
    `test_cartesian_ceiling_is_currently_the_binding_limit` et affirmait
    l'INVERSE : avec la geometrie provisoire (L1=200 / L2=400) et l'ancien
    workspace, sigma_max ne descendait jamais sous 745 mm/s alors que
    cartesian_speed_max vaut 500 -- c'etait donc le plafond de confort qui
    bridait partout, jamais les moteurs. Sa docstring annoncait qu'il
    echouerait au gel de la geometrie (Q8) et qu'il faudrait alors relire
    les docs 02 et 03. C'est exactement ce qui s'est passe le 2026-08-10.

    LE FAIT NOUVEAU. Avec la geometrie figee (L1=120 / L2=300, workspace
    r=120 / Z [-315 ; -250]), sigma_max descend a ~487 mm/s, soit SOUS le
    plafond cartesien de 500. Les moteurs redeviennent donc limitants a
    certains endroits du volume declare.

    Consequence pratique : on ne peut plus supposer qu'un plafond cartesien
    fixe suffit. C'est precisement ce que `motion/limits.py` sait gerer, en
    prenant en chaque point le min(sigma_max, plafond) -- mais l'argument
    << de toute facon le plafond bride partout >> n'est plus recevable.
    """
    omega_max = kin.der.joint_speed_max_rad_s
    pts = cylinder_samples(kin, n_radial=7, n_theta=24, n_z=7)
    dirs = np.array([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0], [1.0, 1.0, 0], [1.0, 0, 1.0]])

    worst = min(
        s
        for p in pts
        for d in dirs
        if np.isfinite(s := max_path_speed(kin, p, d, omega_max)) and s > 0
    )
    assert worst < kin.cfg.limits.cartesian_speed_max, (
        f"sigma_max minimal {worst:.0f} mm/s vs plafond cartesien "
        f"{kin.cfg.limits.cartesian_speed_max:.0f} mm/s -- si ce test echoue, "
        "les moteurs ne brident plus nulle part : relire 02 et 03, qui "
        "decrivent desormais la situation inverse"
    )


def test_max_path_speed_is_zero_when_unreachable(kin):
    """Un planificateur qui recoit 0 s'arrete ; il ne fonce pas."""
    assert max_path_speed(kin, [0.0, 0.0, -2000.0], [1.0, 0.0, 0.0], 5.0) == 0.0


# ----------------------------------------------------------------------
# Espace de travail
# ----------------------------------------------------------------------
def test_declared_workspace_is_fully_reachable(kin):
    assert validate_workspace(kin) == []


def test_margin_shrinks_towards_the_edge(kin):
    centre = check_point(kin, [0.0, 0.0, -275.0])
    bord = check_point(kin, [119.0, 0.0, -314.0])
    assert centre.reachable and bord.reachable
    assert centre.margin_deg > bord.margin_deg


def test_reach_report_explains_the_failure(kin):
    """Un point refuse doit dire quel axe coince et pourquoi."""
    report = check_point(kin, [0.0, 0.0, -415.0])
    assert not report.reachable
    assert report.reason
    assert "atteinte" in report.reason or "hors de la plage" in report.reason
