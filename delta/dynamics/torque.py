"""
Bilan de couple par axe -- tache 1.8.

MODULE DE DIMENSIONNEMENT, PAS DE PILOTAGE. Rien dans le pipeline de
mouvement n'importe ce fichier : le planificateur ne connait pas la
dynamique, c'est un choix assume (voir le README d'architecture). Il sert
a repondre a « quel moteur, quelle reduction, quelle charge utile ? »,
c'est-a-dire au point de depart reclame par la reponse a la question Q8.

MODELE ET SES LIMITES -- a lire avant d'utiliser les chiffres
-------------------------------------------------------------
C'est un modele a parametres localises, standard pour le dimensionnement
d'un delta. Il n'est PAS une dynamique de corps rigides complete.

  1. Bras superieur : barre homogene de masse m_bras, longueur L1, en
     rotation autour de l'axe moteur. Inertie (1/3)*m*L1^2.
  2. Avant-bras (la paire) : moitie de la masse ramenee au coude, moitie
     au plateau. C'est LA simplification classique du delta ; elle est
     bonne parce que l'avant-bras est une bielle a deux rotules, donc
     quasiment sans moment propre.
  3. Plateau + charge utile : masse ponctuelle a la position de
     l'effecteur.
  4. Le transfert plateau -> moteurs passe par le jacobien transpose
     (principe des travaux virtuels) : J^T @ tau = F.
  5. Aucun frottement modelise en dehors du rendement de transmission.
  6. Le couple des avant-bras autour de leurs propres rotules est neglige.

Ce que ca ne capture pas : les effets de Coriolis et centrifuges du
plateau (petits aux vitesses visees), la souplesse de la courroie, et
les efforts lateraux sur les rotules. Pour un dimensionnement de premiere
intention, avec une marge, c'est le bon niveau de detail.

Unites : masses en kg, longueurs en mm (converties en m en interne),
couples en N.m, angles en rad.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..config.schema import Masses
from ..kinematics.delta import DeltaKinematics
from ..kinematics.jacobian import jacobian

G = 9.81  # m/s^2


@dataclass(frozen=True)
class TorqueBreakdown:
    """Decomposition du couple sur les 3 axes, en N.m.

    Toutes les composantes sont ALGEBRIQUES (signees, dans le sens des
    theta croissants = bras vers le bas). Elles peuvent se compenser
    partiellement -- c'est pour ca qu'on ne somme pas des valeurs
    absolues, et que `total` est la seule grandeur a regarder pour
    dimensionner.
    """

    point: np.ndarray
    thetas_deg: np.ndarray
    platform_static: np.ndarray  # tenir le plateau + charge contre la gravite
    platform_dynamic: np.ndarray  # accelerer le plateau + charge
    arm_static: np.ndarray  # tenir le bras et le demi-avant-bras
    arm_dynamic: np.ndarray  # accelerer l'inertie propre du bras
    total: np.ndarray  # couple a l'arbre de sortie (apres reduction)
    motor: np.ndarray  # couple demande au moteur (avant reduction)

    @property
    def worst_axis(self) -> int:
        return int(np.argmax(np.abs(self.motor)))

    @property
    def motor_peak(self) -> float:
        return float(np.max(np.abs(self.motor)))


def torque_at(
    kin: DeltaKinematics,
    masses: Masses,
    p: np.ndarray,
    accel: np.ndarray | None = None,
    theta_ddot: np.ndarray | None = None,
) -> TorqueBreakdown | None:
    """Couple requis sur chaque axe pour une pose et une acceleration.

    p          : position de l'effecteur, mm
    accel      : acceleration de l'effecteur, mm/s^2 (defaut : 0)
    theta_ddot : acceleration angulaire des bras, rad/s^2 (defaut : 0)

    Renvoie None si la pose est inatteignable ou singuliere.
    """
    p = np.asarray(p, dtype=float)
    accel = np.zeros(3) if accel is None else np.asarray(accel, dtype=float)
    theta_ddot = np.zeros(3) if theta_ddot is None else np.asarray(theta_ddot, dtype=float)

    thetas = kin.inverse(p)
    if not np.all(np.isfinite(thetas)):
        return None

    J = jacobian(kin, p, thetas)  # rad/mm
    if not np.all(np.isfinite(J)):
        return None
    try:
        JT_inv = np.linalg.inv(J.T)
    except np.linalg.LinAlgError:
        return None

    L1_m = kin.L1 / 1000.0
    cos_t = np.cos(thetas)

    # --- cote plateau ---------------------------------------------------
    # Masse vue par le plateau : plateau + charge + la moitie de chaque
    # paire d'avant-bras (l'autre moitie est ramenee au coude).
    m_platform = masses.platform + masses.payload + 3.0 * masses.forearm_pair / 2.0

    # Newton sur le plateau : F_bras + m*g_vec = m*a  ->  F_bras = m*(a - g_vec)
    g_vec = np.array([0.0, 0.0, -G])
    a_ms2 = accel / 1000.0

    f_static = m_platform * (-g_vec)  # N, ce qui tient le plateau en l'air
    f_dynamic = m_platform * a_ms2  # N, ce qui l'accelere

    # Travaux virtuels : tau = J^-T @ F. Avec F en N et J en rad/mm,
    # le resultat est en N.mm -> /1000.
    platform_static = (JT_inv @ f_static) / 1000.0
    platform_dynamic = (JT_inv @ f_dynamic) / 1000.0

    # --- cote bras ------------------------------------------------------
    # Gravite sur le bras (barre homogene, CG a L1/2) et sur le demi
    # avant-bras ramene au coude (a L1). Le couple gravitaire agit dans le
    # sens des theta croissants ; le moteur doit fournir l'oppose.
    lever = masses.upper_arm * (L1_m / 2.0) + (masses.forearm_pair / 2.0) * L1_m
    arm_static = -lever * G * cos_t

    # Inertie propre du bras autour de son axe.
    inertia = masses.upper_arm * L1_m**2 / 3.0 + (masses.forearm_pair / 2.0) * L1_m**2
    arm_dynamic = inertia * theta_ddot

    total = platform_static + platform_dynamic + arm_static + arm_dynamic
    motor = total / kin.der.gear_ratio / kin.cfg.transmission.efficiency

    return TorqueBreakdown(
        point=p,
        thetas_deg=np.rad2deg(thetas),
        platform_static=platform_static,
        platform_dynamic=platform_dynamic,
        arm_static=arm_static,
        arm_dynamic=arm_dynamic,
        total=total,
        motor=motor,
    )


def worst_case_scan(
    kin: DeltaKinematics,
    masses: Masses,
    points: np.ndarray,
    cartesian_accel: float,
    joint_accel_rad_s2: float,
) -> tuple[TorqueBreakdown | None, list[TorqueBreakdown]]:
    """Balaye des poses et des directions d'acceleration, garde le pire cas.

    On teste six directions d'acceleration (les trois axes, dans les deux
    sens) plutot qu'une seule : sur un delta, la direction la plus
    couteuse depend de l'endroit, et une acceleration verticale vers le
    bas peut soulager alors qu'une acceleration horizontale en bord
    d'espace de travail est le vrai cas dimensionnant.

    Renvoie (pire cas, tous les cas evalues).
    """
    directions = np.array(
        [
            [1.0, 0.0, 0.0],
            [-1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, -1.0],
        ]
    )

    results: list[TorqueBreakdown] = []
    worst: TorqueBreakdown | None = None

    for p in np.atleast_2d(points):
        for d in directions:
            accel = d * cartesian_accel
            # Signe de theta_ddot pris dans le sens qui AJOUTE au couple
            # gravitaire : c'est le cas defavorable, celui qu'on dimensionne.
            probe = torque_at(kin, masses, p, accel, np.zeros(3))
            if probe is None:
                continue
            sign = np.sign(probe.platform_static + probe.arm_static)
            sign[sign == 0.0] = 1.0
            res = torque_at(kin, masses, p, accel, sign * joint_accel_rad_s2)
            if res is None:
                continue
            results.append(res)
            if worst is None or res.motor_peak > worst.motor_peak:
                worst = res

    return worst, results
