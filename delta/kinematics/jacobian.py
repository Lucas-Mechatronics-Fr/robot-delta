"""
Jacobien du delta : le lien entre vitesse de l'effecteur et vitesses moteur.

C'est la piece qui manquait au projet, et celle sans laquelle on ne peut
pas respecter la limite des 50 RPM (note 3.9) : sur un delta, une vitesse
cartesienne constante ne correspond PAS a une vitesse moteur constante,
et le rapport entre les deux varie d'un ordre de grandeur dans l'espace
de travail.

    theta_point = J(p) @ p_point        J en rad/mm

Derivation (detaillee dans documentations/architecture/03) : pour chaque
bras, la longueur de l'avant-bras est constante, donc

    || p + Re*u_i - E_i(theta_i) ||  =  L2

En derivant par rapport au temps, avec d_i le vecteur de l'avant-bras :

    d_i . p_point  =  ( d_i . dE_i/dtheta_i ) * theta_point_i

d'ou chaque ligne de J. Le denominateur s'annule quand l'avant-bras
devient perpendiculaire au deplacement possible du coude : c'est la
singularite du bord de l'espace de travail, celle contre laquelle
workspace.angle_margin protege.
"""

from __future__ import annotations

import numpy as np

from .delta import DeltaKinematics

# En dessous de cette valeur, le denominateur est considere nul et la
# configuration singuliere. L'echelle est en mm^2 (produit de deux
# longueurs), d'ou un seuil qui n'est pas 1e-12.
SINGULARITY_EPS = 1e-6


def jacobian(kin: DeltaKinematics, p: np.ndarray, thetas: np.ndarray | None = None) -> np.ndarray:
    """Jacobien analytique en un point. (3, 3), en rad/mm.

    Renvoie une matrice de NaN si le point est inatteignable ou si la
    configuration est singuliere -- plutot qu'une matrice de valeurs
    enormes qui contaminerait silencieusement le calcul de vitesse.
    """
    p = np.asarray(p, dtype=float)
    if thetas is None:
        thetas = kin.inverse(p)
    thetas = np.asarray(thetas, dtype=float)

    if not np.all(np.isfinite(thetas)):
        return np.full((3, 3), np.nan)

    d = kin.forearm_vectors(p, thetas)  # (3, 3), coude -> attache

    # dE_i/dtheta_i : vitesse du coude i par radian
    #   E_i = [ (Rb + L1 cos t) cos phi, (Rb + L1 cos t) sin phi, -L1 sin t ]
    s, c = np.sin(thetas), np.cos(thetas)
    dE = np.stack(
        [
            -kin.L1 * s * kin.cos_phi,
            -kin.L1 * s * kin.sin_phi,
            -kin.L1 * c,
        ],
        axis=1,
    )  # (3, 3)

    denom = np.einsum("ij,ij->i", d, dE)  # (3,)
    if np.any(np.abs(denom) < SINGULARITY_EPS):
        return np.full((3, 3), np.nan)

    return d / denom[:, None]


def jacobian_numeric(kin: DeltaKinematics, p: np.ndarray, eps: float = 1e-4) -> np.ndarray:
    """Jacobien par differences finies centrees. (3, 3), en rad/mm.

    Sert de reference pour valider la formule analytique : une erreur de
    signe ou de terme dans la derivation se voit immediatement en
    comparant les deux. Ce n'est pas la version a utiliser en production
    (6 appels a l'IK par point).
    """
    p = np.asarray(p, dtype=float)
    J = np.zeros((3, 3))
    for axis in range(3):
        dp = np.zeros(3)
        dp[axis] = eps
        th_plus = kin.inverse(p + dp)
        th_minus = kin.inverse(p - dp)
        if not (np.all(np.isfinite(th_plus)) and np.all(np.isfinite(th_minus))):
            return np.full((3, 3), np.nan)
        J[:, axis] = (th_plus - th_minus) / (2.0 * eps)
    return J


def joint_speed_for(kin: DeltaKinematics, p: np.ndarray, velocity: np.ndarray) -> np.ndarray:
    """Vitesses moteur (rad/s) pour une vitesse d'effecteur donnee (mm/s)."""
    J = jacobian(kin, p)
    return J @ np.asarray(velocity, dtype=float)


def max_path_speed(
    kin: DeltaKinematics,
    p: np.ndarray,
    direction: np.ndarray,
    joint_speed_max_rad_s: float,
) -> float:
    """Vitesse maximale admissible le long d'une direction donnee, en mm/s.

    C'est la brique de base de la courbe sigma_max(s) du planificateur
    (module motion, a venir) : en un point du chemin, avec une direction
    de deplacement imposee, quelle est la vitesse d'avancement qui amene
    le moteur le plus sollicite pile a sa limite ?

        theta_point = J @ (tangente * sigma) = g * sigma
        sigma_max   = min_j ( omega_max / |g_j| )

    Renvoie 0.0 si le point est inatteignable ou singulier -- c'est le
    choix sur : un planificateur qui recoit 0 s'arrete, il ne fonce pas.
    """
    direction = np.asarray(direction, dtype=float)
    norm = np.linalg.norm(direction)
    if norm < 1e-12:
        return 0.0
    tangent = direction / norm

    J = jacobian(kin, p)
    if not np.all(np.isfinite(J)):
        return 0.0

    g = J @ tangent  # (3,) rad/s par mm/s
    g_abs = np.abs(g)
    if np.all(g_abs < 1e-12):
        return float("inf")  # ce deplacement ne sollicite aucun moteur

    with np.errstate(divide="ignore"):
        limits = np.where(g_abs > 1e-12, joint_speed_max_rad_s / g_abs, np.inf)
    return float(np.min(limits))
