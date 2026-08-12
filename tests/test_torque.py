"""
Tests du bilan de couple (tache 1.8).

On ne peut pas verifier ce module contre une valeur "vraie" : il n'y a
pas de mesure a laquelle le comparer tant que la machine n'existe pas.
Ce qu'on peut faire -- et qui attrape les erreurs grossieres, notamment
de signe et d'unites -- c'est verifier des proprietes physiques que le
resultat DOIT avoir quelle que soit la valeur exacte.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from delta.config import load_config
from delta.dynamics import torque_at, worst_case_scan
from delta.kinematics import DeltaKinematics, cylinder_samples

CONFIGS = Path(__file__).resolve().parents[1] / "configs"


@pytest.fixture(scope="module")
def setup():
    cfg, der = load_config(CONFIGS / "delta_v1.yaml")
    return DeltaKinematics(cfg, der), cfg.masses, cfg, der


def test_symmetric_pose_gives_equal_torques(setup):
    """Sur l'axe central, sans acceleration laterale, les trois axes sont
    geometriquement equivalents : leurs couples doivent etre egaux.

    C'est le test le plus severe sur les signes -- une erreur dans le
    jacobien transpose casse cette symetrie immediatement.
    """
    kin, masses, _, _ = setup
    res = torque_at(kin, masses, [0.0, 0.0, -282.0])
    assert res is not None
    assert res.total.max() - res.total.min() < 1e-12


def test_vertical_acceleration_preserves_symmetry(setup):
    """Idem avec une acceleration purement verticale."""
    kin, masses, _, _ = setup
    res = torque_at(kin, masses, [0.0, 0.0, -282.0], accel=[0.0, 0.0, -3000.0])
    assert res is not None
    assert res.total.max() - res.total.min() < 1e-12


def test_lateral_acceleration_breaks_symmetry(setup):
    """A l'inverse, une acceleration laterale doit charger les axes
    inegalement -- sinon le calcul ne voit pas la direction."""
    kin, masses, _, _ = setup
    res = torque_at(kin, masses, [0.0, 0.0, -282.0], accel=[3000.0, 0.0, 0.0])
    assert res is not None
    assert res.total.max() - res.total.min() > 1e-3


def test_torque_grows_with_payload(setup):
    """Doubler la charge doit augmenter le couple, de facon monotone."""
    kin, masses, _, _ = setup
    peaks = []
    for payload in (0.0, 0.2, 0.5, 1.0):
        m = masses.model_copy(update={"payload": payload})
        res = torque_at(kin, m, [0.0, 0.0, -282.0])
        assert res is not None
        peaks.append(res.motor_peak)
    assert all(b > a for a, b in zip(peaks, peaks[1:])), peaks


def test_static_torque_scales_linearly_with_platform_mass(setup):
    """La composante statique cote plateau est proportionnelle a la masse :
    c'est une verification d'unites autant que de formule."""
    kin, masses, _, _ = setup
    m1 = masses.model_copy(update={"payload": 0.0, "platform": 1.0, "forearm_pair": 0.0})
    m2 = masses.model_copy(update={"payload": 0.0, "platform": 2.0, "forearm_pair": 0.0})

    r1 = torque_at(kin, m1, [20.0, -30.0, -290.0])
    r2 = torque_at(kin, m2, [20.0, -30.0, -290.0])
    assert r1 is not None and r2 is not None
    assert np.allclose(r2.platform_static, 2.0 * r1.platform_static, rtol=1e-12)


def test_static_torque_order_of_magnitude(setup):
    """Verification d'unites par le calcul de coin de table.

    Le couple statique total sur les trois axes doit correspondre, en
    ordre de grandeur, au poids soutenu multiplie par un bras de levier
    de l'ordre de L1. Si on s'est trompe d'un facteur 1000 (mm vs m), ca
    se voit ici et nulle part ailleurs.
    """
    kin, masses, _, _ = setup
    res = torque_at(kin, masses, [0.0, 0.0, -282.0])
    assert res is not None

    m_hanging = masses.platform + masses.payload + 3 * masses.forearm_pair / 2
    weight = m_hanging * 9.81  # N
    lever = kin.L1 / 1000.0  # m
    plausible = weight * lever  # N.m

    total_static = float(np.abs(res.platform_static).sum())
    assert 0.1 * plausible < total_static < 10.0 * plausible, (
        f"{total_static:.3f} N.m attendu dans [{0.1*plausible:.3f} ; {10*plausible:.3f}]"
    )


def test_arm_gravity_follows_the_cosine_law(setup):
    """La composante gravitaire propre du bras varie en cos(theta).

    Ce test s'appelait `..._vanishes_when_arm_is_vertical` et se
    contentait de comparer deux poses. L'annulation exacte n'est pas
    verifiable sur cette geometrie : theta = 90 deg (bras droit vers le
    bas) n'est PAS atteignable -- sur l'axe central, theta plafonne a
    ~86,6 deg a z = -400, juste avant l'extension complete a 420 mm.

    Ce qu'on verifie donc est la loi elle-meme, sans recopier la formule
    du module : le rapport arm_static / cos(theta) doit etre le MEME
    partout et sur les trois axes -- c'est ce qui distingue un cos d'un
    sin, ou d'un bras de levier dependant de la pose. Et, corollaire, la
    composante s'effondre vers zero a mesure qu'on approche la verticale.
    """
    kin, masses, _, _ = setup

    ratios = []
    for p in ([0.0, 0.0, -255.0], [0.0, 0.0, -300.0], [40.0, -25.0, -280.0],
              [-60.0, 30.0, -310.0], [0.0, 0.0, -400.0]):
        res = torque_at(kin, masses, p)
        assert res is not None
        cos_t = np.cos(np.deg2rad(res.thetas_deg))
        ratios.extend(res.arm_static / cos_t)

    ratios = np.array(ratios)
    assert np.allclose(ratios, ratios[0], rtol=1e-12), ratios

    # A ~86,6 deg, cos vaut 0,06 : il ne reste presque rien du couple
    # gravitaire du bras compare a la pose haute (~19 deg, cos = 0,95).
    haut = torque_at(kin, masses, [0.0, 0.0, -250.0])
    quasi_vertical = torque_at(kin, masses, [0.0, 0.0, -400.0])
    assert np.abs(quasi_vertical.arm_static).max() < 0.1 * np.abs(haut.arm_static).max()


def test_zero_acceleration_gives_zero_dynamic_terms(setup):
    kin, masses, _, _ = setup
    res = torque_at(kin, masses, [10.0, 10.0, -282.0])
    assert res is not None
    assert np.allclose(res.platform_dynamic, 0.0)
    assert np.allclose(res.arm_dynamic, 0.0)


def test_unreachable_pose_returns_none(setup):
    kin, masses, _, _ = setup
    assert torque_at(kin, masses, [0.0, 0.0, -2000.0]) is None


def test_motor_torque_accounts_for_reduction_and_efficiency(setup):
    kin, masses, cfg, der = setup
    res = torque_at(kin, masses, [0.0, 0.0, -282.0])
    assert res is not None
    expected = res.total / der.gear_ratio / cfg.transmission.efficiency
    assert np.allclose(res.motor, expected)


def test_worst_case_scan_finds_a_worse_case_than_the_centre(setup):
    """Le balayage doit trouver pire que la pose la plus favorable,
    sinon il ne sert a rien."""
    kin, masses, cfg, der = setup
    pts = cylinder_samples(kin, n_radial=4, n_theta=8, n_z=4)
    worst, results = worst_case_scan(
        kin, masses, pts,
        cartesian_accel=cfg.limits.cartesian_accel_max,
        joint_accel_rad_s2=der.joint_accel_max_rad_s2,
    )
    assert worst is not None
    assert len(results) > 50

    centre = torque_at(kin, masses, [0.0, 0.0, -282.0])
    assert worst.motor_peak > centre.motor_peak
