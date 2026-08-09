"""
La Trajectory : l'objet que la simulation et le robot consomment tous les deux.

C'est le pivot de toute l'architecture. La liste horodatee de positions
produite ici est :

  - rejouee telle quelle par le viewer, a l'horloge murale ;
  - convertie en pas moteur par motion/stepgen.py (etape 4) et envoyee
    sur le port serie.

Les deux partent du MEME objet. C'est ce qui donne son sens a « ce que
tu vois est ce que le robot fera » : si l'animation dure 4,2 s a
l'ecran, le robot met 4,2 s.

L'echantillonnage est a pas de TEMPS constant (planner.sample_period_ms),
pas a pas d'espace constant : c'est ce dont le viewer et le generateur de
pas ont besoin.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..config.derived import Derived
from ..config.schema import RobotConfig
from ..kinematics.delta import DeltaKinematics
from .limits import LimitCurve, PlanningError, limit_curve
from .path import Path, blend_corners
from .timing import Profile, plan_profile


@dataclass(frozen=True)
class Trajectory:
    """Une trajectoire echantillonnee, prete a etre rejouee ou envoyee."""

    times: np.ndarray  # (M,) secondes depuis le debut
    points: np.ndarray  # (M, 3) mm
    thetas: np.ndarray  # (M, 3) rad -- angles moteur
    speeds: np.ndarray  # (M,) mm/s, vitesse cartesienne (pour le viewer)
    sample_period: float  # s
    config_revision: str = "?"
    # Empeche un scenario realiste et desagreable : calculer une
    # trajectoire, modifier la config, puis executer l'ancienne
    # trajectoire avec les nouveaux reglages. robot/client.py (etape 4)
    # refusera si la revision ne correspond pas a la config chargee.

    @property
    def duration(self) -> float:
        return float(self.times[-1])

    @property
    def n_samples(self) -> int:
        return len(self.times)

    def joint_speeds(self) -> np.ndarray:
        """Vitesses articulaires par differences finies. (M, 3) rad/s.

        Calculees a POSTERIORI, sur l'echantillonnage reellement produit :
        c'est ce qui permet de verifier la limite des 50 RPM sur ce qui
        sera vraiment envoye, et pas sur le modele continu.
        """
        return np.gradient(self.thetas, self.times, axis=0)

    def joint_accels(self) -> np.ndarray:
        """Accelerations articulaires par differences finies. (M, 3) rad/s^2."""
        return np.gradient(self.joint_speeds(), self.times, axis=0)

    def peak_joint_speed_deg(self) -> float:
        return float(np.max(np.abs(np.rad2deg(self.joint_speeds()))))

    def peak_joint_accel_deg(self) -> float:
        return float(np.max(np.abs(np.rad2deg(self.joint_accels()))))


@dataclass(frozen=True)
class PlanResult:
    """Tout ce que la planification a produit, y compris le diagnostic.

    On garde la courbe de limites et le profil, pas seulement la
    trajectoire : quand une cadence est decevante, la question suivante
    est toujours « qu'est-ce qui bride, et ou ? ».
    """

    trajectory: Trajectory
    profile: Profile
    limits: LimitCurve
    path: Path


def sample_trajectory(
    kin: DeltaKinematics,
    path: Path,
    profile: Profile,
    sample_period_ms: float,
    config_revision: str = "?",
) -> Trajectory:
    """Rechantillonne le profil a pas de temps constant."""
    dt = sample_period_ms / 1000.0
    duration = profile.duration
    if duration <= 0.0:
        raise PlanningError("duree nulle : rien a echantillonner")

    times = np.arange(0.0, duration, dt)
    # Le dernier echantillon tombe exactement sur la fin du mouvement,
    # sinon la trajectoire s'arreterait avant le point d'arrivee.
    if times[-1] < duration - 1e-12:
        times = np.append(times, duration)

    # t(s) est strictement croissante (sigma > 0 sauf aux arrets ponctuels),
    # donc inversible par interpolation.
    s = np.interp(times, profile.t, profile.s)
    points = path.point(s)
    thetas = kin.inverse(points)
    speeds = np.interp(times, profile.t, profile.sigma)

    if not np.all(np.isfinite(thetas)):
        i = int(np.flatnonzero(~np.all(np.isfinite(thetas), axis=1))[0])
        x, y, z = points[i]
        raise PlanningError(
            f"echantillon inatteignable a t = {times[i]:.3f} s "
            f"({x:.1f} ; {y:.1f} ; {z:.1f}) -- le chemin frole la limite"
        )

    return Trajectory(
        times=times,
        points=points,
        thetas=thetas,
        speeds=speeds,
        sample_period=dt,
        config_revision=config_revision,
    )


def validate(traj: Trajectory, cfg: RobotConfig) -> None:
    """Refuse une trajectoire qui viole une limite. Leve PlanningError.

    La verification porte sur les echantillons REELLEMENT produits, pas
    sur le modele continu : c'est ce qui sera envoye au robot, et
    l'echantillonnage a 5 ms peut, en principe, couper un coin que le
    profil continu respectait.

    C'est la garantie structurelle annoncee dans la doc 03 : la seule
    facon d'obtenir une Trajectory est de passer par le planificateur, et
    le planificateur leve plutot que de rendre un objet invalide. La
    difference entre « il faut penser a verifier avant d'envoyer » et
    « il est impossible d'envoyer quelque chose de non verifie ».
    """
    peak_v = traj.peak_joint_speed_deg()
    if peak_v > cfg.limits.joint_speed_max:
        raise PlanningError(
            f"vitesse articulaire de pointe {peak_v:.1f} deg/s > limite "
            f"{cfg.limits.joint_speed_max:.0f} deg/s. Reduis cartesian_speed_max, "
            "ou eloigne le chemin du bord de l'espace de travail."
        )

    peak_a = traj.peak_joint_accel_deg()
    if peak_a > cfg.limits.joint_accel_max:
        raise PlanningError(
            f"acceleration articulaire de pointe {peak_a:.0f} deg/s2 > limite "
            f"{cfg.limits.joint_accel_max:.0f} deg/s2.\n"
            "  Le levier est cartesian_accel_max, PAS corner_tolerance : en v1 le "
            "terme centrifuge g'(s)*sigma^2 n'est pas planifie (doc 03), et dans "
            "les coins il domine l'acceleration articulaire. Comme sigma y est "
            "deja bride par la courbure a exactement cartesian_accel_max de "
            "centripete, elargir l'arrondi ne change presque rien : c'est le "
            "plafond cartesien qu'il faut baisser."
        )


def plan_path(
    kin: DeltaKinematics,
    path: Path,
    cfg: RobotConfig,
    der: Derived,
    grid_step: float = 0.25,
) -> PlanResult:
    """Chemin geometrique -> trajectoire horodatee. Le pipeline complet."""
    limits = limit_curve(kin, path, cfg, der, step=grid_step)
    profile = plan_profile(limits)
    traj = sample_trajectory(
        kin, path, profile, cfg.planner.sample_period_ms, cfg.revision
    )
    validate(traj, cfg)
    return PlanResult(trajectory=traj, profile=profile, limits=limits, path=path)


def plan_waypoints(
    kin: DeltaKinematics,
    waypoints: np.ndarray,
    cfg: RobotConfig,
    der: Derived,
    stop_at: set[int] | None = None,
    grid_step: float = 0.25,
) -> PlanResult:
    """Raccourci : points de passage -> trajectoire, avec arrondi des coins.

    La tolerance d'arrondi vient de `planner.corner_tolerance`.
    """
    path = blend_corners(waypoints, cfg.planner.corner_tolerance, stop_at=stop_at)
    return plan_path(kin, path, cfg, der, grid_step=grid_step)
