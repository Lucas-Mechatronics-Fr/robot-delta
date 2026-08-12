"""
Tests de la planification (etape 3, tache 1.7).

Quatre familles, par ordre de valeur :

  1. COHERENCE ENTRE IMPLEMENTATIONS : le g(s) vectorise de motion/limits
     doit coincider avec le jacobien scalaire de kinematics/jacobian. Les
     deux calculent la meme chose par deux chemins differents ; c'est le
     meme genre de filet que le test de non-regression de la cinematique.
  2. PROPRIETE DU PROFIL : le resultat de la passe avant/arriere doit
     rester sous la courbe limite, partir et finir a l'arret, et ne
     jamais violer l'acceleration. Ces trois proprietes attrapent a peu
     pres toute erreur d'algorithme.
  3. GEOMETRIE : un arrondi de coin doit rester dans la tolerance
     annoncee, et un chemin doit etre continu.
  4. LA VERIFICATION DE LA DOC 08 : sur le pick-and-place de reference,
     aucun echantillon ne depasse la limite articulaire.

Ce que ces tests ne font PAS : verifier un temps de cycle attendu. Ce
nombre depend de joint_accel_max, qui n'est pas mesuree (Q2) ; l'ecrire
en dur ici en ferait un faux temoin, qui casserait le jour ou la vraie
valeur arrivera. On teste la contrainte, pas le resultat.
"""

from __future__ import annotations

from pathlib import Path as FsPath

import numpy as np
import pytest

from delta.config import load_config
from delta.kinematics import DeltaKinematics, jacobian, max_path_speed
from delta.motion import (
    BINDING_CORNER,
    ArcSegment,
    CompositePath,
    LineSegment,
    PlanningError,
    blend_corners,
    circle_path,
    corner_radius,
    forward_backward,
    joint_ratio,
    limit_curve,
    plan_profile,
    plan_waypoints,
)

CONFIGS = FsPath(__file__).resolve().parents[1] / "configs"

# Le pick-and-place de reference du projet, utilise depuis la tache 1.5.
# REDEFINI le 2026-08-10 : la geometrie a ete figee (Q8, L1 200->120 et
# L2 400->300), et l'espace de travail est passe de Z [-500 ; -380] a
# Z [-315 ; -250]. Les anciens points (-420 / -480) sont desormais hors
# du volume declare. Meme forme de trajectoire - descente, translation
# diagonale, remontee - transposee dans le nouveau volume.
REFERENCE_WAYPOINTS = np.array(
    [[-60.0, -60.0, -260.0], [-60.0, -60.0, -305.0],
     [60.0, 60.0, -305.0], [60.0, 60.0, -260.0]]
)


@pytest.fixture(scope="module")
def setup():
    cfg, der = load_config(CONFIGS / "delta_v1.yaml")
    return cfg, der, DeltaKinematics(cfg, der)


@pytest.fixture(scope="module")
def reference_plan(setup):
    cfg, der, kin = setup
    return plan_waypoints(kin, REFERENCE_WAYPOINTS, cfg, der)


# ----------------------------------------------------------------------
# 1. Coherence entre les deux implementations du jacobien
# ----------------------------------------------------------------------


def test_vectorised_g_matches_scalar_jacobian(setup):
    """motion/limits calcule g(s) en une passe vectorisee ; kinematics
    le fait point par point. Les deux doivent donner la meme chose."""
    _, _, kin = setup
    path = blend_corners(REFERENCE_WAYPOINTS, 1.0)
    s = np.linspace(0.0, path.length, 40)
    pts, tans = path.point(s), path.tangent(s)

    g_vec = joint_ratio(kin, pts, tans)
    for i in range(len(s)):
        g_ref = jacobian(kin, pts[i]) @ tans[i]
        assert np.allclose(g_vec[i], g_ref, atol=1e-12), f"ecart a s = {s[i]:.1f} mm"


def test_sigma_max_matches_max_path_speed(setup):
    """La courbe sigma_max doit redonner max_path_speed la ou c'est le
    moteur qui bride (et non un plafond cartesien)."""
    cfg, der, kin = setup
    path = blend_corners(REFERENCE_WAYPOINTS, 1.0)
    lim = limit_curve(kin, path, cfg, der, step=2.0)

    omega = der.joint_speed_max_rad_s
    for i in range(0, len(lim.s), 7):
        ref = max_path_speed(kin, path.point(lim.s[i]), path.tangent(lim.s[i]), omega)
        # sigma_max est le min de plusieurs plafonds : il ne peut que
        # rester sous la limite purement articulaire.
        assert lim.sigma_max[i] <= ref + 1e-6


# ----------------------------------------------------------------------
# 2. Proprietes du profil de vitesse
# ----------------------------------------------------------------------


def test_profile_never_exceeds_limit_curve(setup):
    cfg, der, kin = setup
    path = blend_corners(REFERENCE_WAYPOINTS, cfg.planner.corner_tolerance)
    lim = limit_curve(kin, path, cfg, der)
    sigma = forward_backward(lim)
    assert np.all(sigma <= lim.sigma_max + 1e-9)


def test_profile_starts_and_ends_at_rest(reference_plan):
    prof = reference_plan.profile
    assert prof.sigma[0] == pytest.approx(0.0, abs=1e-12)
    assert prof.sigma[-1] == pytest.approx(0.0, abs=1e-12)


def test_profile_respects_acceleration_bound(setup):
    """Sur chaque intervalle, (sigma2^2 - sigma1^2) / (2*ds) est
    l'acceleration effective. Elle ne doit pas depasser a_max."""
    cfg, der, kin = setup
    path = blend_corners(REFERENCE_WAYPOINTS, cfg.planner.corner_tolerance)
    lim = limit_curve(kin, path, cfg, der)
    sigma = forward_backward(lim)

    ds = np.diff(lim.s)
    ok = ds > 1e-9
    accel = (sigma[1:] ** 2 - sigma[:-1] ** 2) / (2.0 * np.where(ok, ds, 1.0))
    a_edge = np.minimum(lim.accel_max[:-1], lim.accel_max[1:])
    assert np.all(np.abs(accel[ok]) <= a_edge[ok] * (1.0 + 1e-6))


def test_time_is_strictly_increasing(reference_plan):
    """Strictement : deux echantillons distincts de s ne peuvent pas
    tomber au meme instant. Un `>= 0` laisserait passer un profil qui
    stagne -- c'est-a-dire un morceau de chemin parcouru a vitesse nulle,
    donc jamais parcouru."""
    prof = reference_plan.profile
    ds = np.diff(prof.s)
    dt = np.diff(prof.t)

    assert np.all(ds > 0.0), "grille en s non strictement croissante"
    assert np.all(dt > 0.0), f"dt minimal {dt.min():.3e} s"
    assert prof.t[-1] > 0.0


def test_backward_pass_is_what_allows_stopping(setup):
    """Sans passe arriere, le profil finirait a pleine vitesse. Le test
    verifie que la passe arriere est bien ce qui ramene a zero, et pas
    un effet de bord de la courbe limite."""
    cfg, der, kin = setup
    path = LineSegment([0.0, 0.0, -282.0], [100.0, 0.0, -282.0])
    lim = limit_curve(kin, path, cfg, der)
    # La courbe limite, elle, est franchement non nulle a l'arrivee.
    assert lim.sigma_max[-1] > 100.0
    sigma = forward_backward(lim)
    assert sigma[-1] == pytest.approx(0.0, abs=1e-12)


def test_symmetric_path_gives_symmetric_profile(setup):
    """Un aller simple en ligne droite au centre : le profil doit etre
    symetrique (meme montee que descente)."""
    cfg, der, kin = setup
    path = LineSegment([-80.0, 0.0, -282.0], [80.0, 0.0, -282.0])
    prof = plan_profile(limit_curve(kin, path, cfg, der))
    mirrored = np.interp(path.length - prof.s, prof.s, prof.sigma)
    assert np.allclose(prof.sigma, mirrored, atol=1e-3 * max(prof.peak_speed, 1.0))


# ----------------------------------------------------------------------
# 3. Geometrie des chemins
# ----------------------------------------------------------------------


def test_line_segment_basics():
    seg = LineSegment([0, 0, 0], [3, 4, 0])
    assert seg.length == pytest.approx(5.0)
    assert np.allclose(seg.point(2.5), [1.5, 2.0, 0.0])
    assert np.allclose(seg.tangent(0.0), [0.6, 0.8, 0.0])
    assert seg.curvature(1.0) == pytest.approx(0.0)


def test_arc_segment_is_arc_length_parameterised():
    arc = circle_path([0, 0, -450], radius=50.0)
    assert arc.length == pytest.approx(2.0 * np.pi * 50.0)
    s = np.linspace(0, arc.length, 200)
    pts = arc.point(s)
    # Tous les points sont sur le cercle...
    r = np.linalg.norm(pts[:, :2], axis=1)
    assert np.allclose(r, 50.0)
    # ...et l'espacement est uniforme : c'est ce que veut dire
    # « parametre par l'abscisse curviligne ».
    step = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    assert np.std(step) / np.mean(step) < 1e-6


def test_arc_tangent_is_unit_and_orthogonal_to_radius():
    arc = circle_path([0, 0, -450], radius=50.0)
    s = np.linspace(0, arc.length, 50)
    tans = arc.tangent(s)
    assert np.allclose(np.linalg.norm(tans, axis=1), 1.0)
    radial = arc.point(s) - arc.center
    assert np.allclose(np.einsum("ij,ij->i", tans, radial), 0.0, atol=1e-9)


def test_composite_path_is_continuous():
    path = blend_corners(REFERENCE_WAYPOINTS, 1.0)
    s = np.linspace(0.0, path.length, 5000)
    pts = path.point(s)
    steps = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    expected = path.length / (len(s) - 1)
    # Aucun saut : le pas reel ne s'ecarte pas du pas nominal.
    assert np.max(steps) < expected * 1.05


def test_blend_stays_within_corner_tolerance():
    """La promesse de corner_tolerance : l'arc ne s'ecarte jamais de plus
    de N mm du sommet theorique."""
    tol = 1.0
    corner = np.array([0.0, 0.0, -282.0])
    wp = np.array([[-100.0, 0.0, -282.0], corner, [0.0, 100.0, -282.0]])
    path = blend_corners(wp, tol)

    # Exactement : le point de l'arc le plus proche du sommet est celui
    # de son milieu, sur la bissectrice.
    arc = next(seg for seg in path.segments if isinstance(seg, ArcSegment))
    deviation = float(np.linalg.norm(arc.point(np.asarray(arc.length / 2.0)) - corner))
    assert deviation == pytest.approx(tol)

    # Et aucun autre endroit du chemin ne s'en approche davantage.
    # (echantillonne : le 1e-3 couvre le pas de la grille, pas la geometrie)
    s = np.linspace(0.0, path.length, 20000)
    closest = np.min(np.linalg.norm(path.point(s) - corner, axis=1))
    assert closest <= tol + 1e-3
    # L'arrondi est bien utilise : on ne passe pas non plus par le coin.
    assert closest > 0.5 * tol


def test_corner_radius_inverts_the_deviation():
    """corner_radius(theta, tol) doit rendre un rayon dont l'ecart au
    sommet vaut exactement tol."""
    for theta_deg in (15.0, 45.0, 90.0, 135.0):
        theta = np.deg2rad(theta_deg)
        r = corner_radius(theta, 1.0)
        deviation = r * (1.0 / np.cos(theta / 2.0) - 1.0)
        assert deviation == pytest.approx(1.0)


def test_zero_tolerance_gives_pure_line_segments():
    path = blend_corners(REFERENCE_WAYPOINTS, 0.0)
    assert isinstance(path, CompositePath)
    assert all(isinstance(seg, LineSegment) for seg in path.segments)
    assert len(path.segments) == 3


def test_blend_produces_arcs_when_tolerance_allows():
    path = blend_corners(REFERENCE_WAYPOINTS, 1.0)
    assert sum(isinstance(seg, ArcSegment) for seg in path.segments) == 2


def test_collinear_points_produce_no_arc():
    wp = np.array([[0.0, 0, -450], [50.0, 0, -450], [100.0, 0, -450]])
    path = blend_corners(wp, 1.0)
    assert all(isinstance(seg, LineSegment) for seg in path.segments)
    assert path.length == pytest.approx(100.0)


def test_stop_at_disables_blending_on_that_point():
    """Un point de depose, ou la position exacte compte : on veut y
    passer exactement, quitte a s'arreter."""
    corner = np.array([0.0, 0.0, -282.0])
    wp = np.array([[-100.0, 0.0, -282.0], corner, [0.0, 100.0, -282.0]])
    path = blend_corners(wp, 1.0, stop_at={1})
    assert all(isinstance(seg, LineSegment) for seg in path.segments)
    # Le sommet est atteint exactement, a l'abscisse de la jonction.
    assert np.allclose(path.point(np.asarray(100.0)), corner)
    assert path.tangent_breaks() == pytest.approx([100.0])


def test_sharp_corner_forces_a_full_stop(setup):
    """Sans arc de raccordement, changer de direction demanderait une
    acceleration infinie : le planificateur DOIT s'arreter."""
    cfg, der, kin = setup
    wp = np.array([[-80.0, 0.0, -282.0], [0.0, 0.0, -282.0], [0.0, 80.0, -282.0]])
    path = blend_corners(wp, 0.0)
    lim = limit_curve(kin, path, cfg, der)
    prof = plan_profile(lim)

    assert np.any(lim.binding == BINDING_CORNER)
    i = int(np.argmin(np.abs(lim.s - 80.0)))
    assert prof.sigma[i] == pytest.approx(0.0, abs=1e-9)


def test_rounded_corner_is_faster_than_a_full_stop(setup):
    """La raison d'etre de l'arrondi : gagner du temps de cycle."""
    cfg, der, kin = setup
    stopped = plan_waypoints(kin, REFERENCE_WAYPOINTS, cfg, der, stop_at={1, 2})
    rounded = plan_waypoints(kin, REFERENCE_WAYPOINTS, cfg, der)
    assert rounded.profile.duration < stopped.profile.duration


# ----------------------------------------------------------------------
# 4. La verification demandee par la doc 08
# ----------------------------------------------------------------------


def test_reference_trajectory_respects_joint_speed_limit(setup, reference_plan):
    """LE test de l'etape 3 : sur le pick-and-place de reference, aucun
    echantillon ne depasse la limite articulaire de 300 deg/s."""
    cfg, _, _ = setup
    peak = reference_plan.trajectory.peak_joint_speed_deg()
    assert peak <= cfg.limits.joint_speed_max, f"pointe a {peak:.1f} deg/s"


def test_reference_trajectory_respects_joint_accel_limit(setup, reference_plan):
    cfg, _, _ = setup
    peak = reference_plan.trajectory.peak_joint_accel_deg()
    assert peak <= cfg.limits.joint_accel_max, f"pointe a {peak:.0f} deg/s2"


def test_trajectory_endpoints_are_the_waypoints(reference_plan):
    traj = reference_plan.trajectory
    assert np.allclose(traj.points[0], REFERENCE_WAYPOINTS[0], atol=1e-6)
    assert np.allclose(traj.points[-1], REFERENCE_WAYPOINTS[-1], atol=1e-6)


def test_trajectory_duration_matches_the_profile(reference_plan):
    """« Ce que tu vois est ce que le robot fera » : l'echantillonnage ne
    doit pas raccourcir ni rallonger le mouvement."""
    traj, prof = reference_plan.trajectory, reference_plan.profile
    assert traj.duration == pytest.approx(prof.duration, rel=1e-12)


def test_trajectory_sampling_period_is_respected(setup, reference_plan):
    cfg, _, _ = setup
    traj = reference_plan.trajectory
    dt = np.diff(traj.times)
    expected = cfg.planner.sample_period_ms / 1000.0
    # Tous les pas sont a la periode nominale, sauf le dernier qui est
    # tronque pour tomber pile sur la fin du mouvement.
    assert np.allclose(dt[:-1], expected)
    assert 0.0 < dt[-1] <= expected + 1e-12


def test_every_sample_is_inside_the_workspace(setup, reference_plan):
    from delta.kinematics import is_reachable

    _, _, kin = setup
    assert np.all(is_reachable(kin, reference_plan.trajectory.points))


# ----------------------------------------------------------------------
# Refus francs
# ----------------------------------------------------------------------


def test_v1_simplification_is_optimistic_not_conservative(setup):
    """TEMOIN -- documente un fait mesure, contre ce qu'annonce la doc 03.

    Ignorer le terme g'(s)*sigma^2 ne rend PAS le plan conservateur : ce
    terme consomme du budget d'acceleration, donc l'omettre produit un
    plan qui peut violer joint_accel_max. Ce qui protege le projet est le
    controle a posteriori de validate(), pas l'algorithme.

    Ce test echouera le jour ou le planificateur prendra le terme
    centrifuge en compte. Ce sera une bonne nouvelle : il faudra alors
    corriger la doc 03 dans l'autre sens, et supprimer ce temoin.
    """
    from delta.config.derived import derive

    cfg, _, _ = setup
    # Un plafond cartesien large : c'est lui qui gouverne l'acceleration
    # centripete dans les coins, donc le terme ignore.
    loose = cfg.model_copy(
        update={
            "limits": cfg.limits.model_copy(
                update={"cartesian_speed_max": 5000.0, "cartesian_accel_max": 80000.0}
            )
        }
    )
    der = derive(loose)
    kin = DeltaKinematics(loose, der)

    with pytest.raises(PlanningError, match="acceleration articulaire de pointe"):
        plan_waypoints(kin, REFERENCE_WAYPOINTS, loose, der)


def test_corner_tolerance_is_not_the_lever_on_joint_accel(setup):
    """Corollaire du precedent, et raison d'etre du message d'erreur.

    La limite de courbure epingle l'acceleration centripete a
    cartesian_accel_max quel que soit le rayon de l'arc. Elargir
    l'arrondi ne soulage donc pas les moteurs -- baisser le plafond
    cartesien, si.
    """
    from delta.config.derived import derive

    cfg, _, _ = setup

    def peak_accel(corner_tol: float, a_cart: float) -> float:
        c = cfg.model_copy(
            update={
                "planner": cfg.planner.model_copy(update={"corner_tolerance": corner_tol}),
                "limits": cfg.limits.model_copy(update={"cartesian_accel_max": a_cart}),
            }
        )
        d = derive(c)
        return plan_waypoints(
            DeltaKinematics(c, d), REFERENCE_WAYPOINTS, c, d
        ).trajectory.peak_joint_accel_deg()

    base = peak_accel(1.0, 3000.0)
    wider = peak_accel(3.0, 3000.0)
    softer = peak_accel(1.0, 1000.0)

    assert wider > 0.9 * base, "elargir l'arrondi ne devrait presque rien changer"
    assert softer < 0.6 * base, "baisser le plafond cartesien devrait, lui, soulager"


def test_unreachable_path_raises_with_a_useful_message(setup):
    """Mieux vaut refuser que produire une trajectoire avec un trou."""
    cfg, der, kin = setup
    wp = np.array([[0.0, 0.0, -282.0], [0.0, 0.0, -2000.0]])
    with pytest.raises(PlanningError, match="espace atteignable"):
        plan_waypoints(kin, wp, cfg, der)


def test_duplicate_waypoints_are_collapsed(setup):
    cfg, der, kin = setup
    wp = np.array([[0.0, 0, -282], [0.0, 0, -282], [60.0, 0, -282]])
    result = plan_waypoints(kin, wp, cfg, der)
    assert result.path.length == pytest.approx(60.0)


def test_single_point_is_refused():
    with pytest.raises(ValueError, match="au moins deux points"):
        blend_corners(np.array([[0.0, 0.0, -282.0]]), 1.0)
