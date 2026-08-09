"""
Ce que le trajet coute aux moteurs, endroit par endroit.

Le chemin impose la direction du mouvement. En notant sigma la vitesse
d'avancement le long du chemin (mm/s) :

    v = tangent(s) * sigma        donc      theta_point = g(s) * sigma
                                            g(s) = J(p(s)) @ tangent(s)

g(s) est un vecteur de 3 nombres : « combien de rad/s par mm/s » pour
chaque moteur, a cet endroit precis. Les deux limites en decoulent par
une simple division :

    sigma_max(s) = min_j ( omega_max / |g_j(s)| )
    a_max(s)     = min_j ( alpha_max / |g_j(s)| )

La seconde utilise la simplification assumee de la v1 (doc 03) : on
ignore le terme g'(s)*sigma^2 de la contrainte d'acceleration complete

    theta_pointpoint = g(s)*sigma_point + g'(s)*sigma^2

qui est l'equivalent d'une force centrifuge cote articulaire. Cela tient
en cent lignes au lieu de plusieurs centaines avec des points de
commutation a debusquer.

ATTENTION -- la doc 03 annonce que cette simplification est
CONSERVATRICE. C'est faux, et la mesure le montre : le terme ignore
CONSOMME du budget d'acceleration, donc l'ignorer rend le plan
OPTIMISTE. Dans les coins serres, l'acceleration articulaire reelle peut
depasser plusieurs fois joint_accel_max. Ce qui protege le projet n'est
donc pas l'algorithme, mais le controle a posteriori de
trajectory.validate(), qui refuse la trajectoire echantillonnee si elle
viole une limite. Corriger le planificateur lui-meme est le chantier
« v2 » evoque dans la doc 03.

Un ecart assume par rapport a la doc 03 : on ajoute une limite de
courbure cartesienne, sigma <= sqrt(a_cart / kappa). Sans elle, arrondir
les coins ne couterait rien et le planificateur les prendrait a pleine
vitesse -- ce qui rendrait le temps de cycle optimiste et l'arrondi
absurde. Effet de bord a connaitre : elle epingle l'acceleration
centripete a exactement cartesian_accel_max dans tous les coins, donc
c'est ce plafond-la -- et pas corner_tolerance -- qui gouverne
l'acceleration articulaire de pointe.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..config.derived import Derived
from ..config.schema import RobotConfig
from ..kinematics.delta import DeltaKinematics
from ..kinematics.jacobian import SINGULARITY_EPS
from .path import CompositePath, Path

# Un moteur dont |g_j| est sous ce seuil n'est pas sollicite par ce
# deplacement : il ne doit pas imposer de limite (division par ~0).
G_EPS = 1e-12

# Code de `binding` quand ce n'est aucun moteur qui bride.
BINDING_CARTESIAN = -1
BINDING_CURVATURE = -2
BINDING_CORNER = -3


class PlanningError(RuntimeError):
    """Le chemin demande ne peut pas etre planifie tel quel."""


@dataclass(frozen=True)
class LimitCurve:
    """La courbe sigma_max(s), et ce qui la produit.

    C'est LE diagnostic utile du planificateur : elle montre d'un coup
    d'oeil quel endroit du trajet bride tout le reste, et lequel des
    trois moteurs en est la cause.
    """

    s: np.ndarray  # (N,) abscisses, mm
    sigma_max: np.ndarray  # (N,) mm/s
    accel_max: np.ndarray  # (N,) mm/s^2
    binding: np.ndarray  # (N,) indice d'axe, ou BINDING_CARTESIAN / _CURVATURE
    g: np.ndarray  # (N, 3) rad/s par mm/s -- garde pour le diagnostic

    @property
    def worst(self) -> tuple[float, float, int]:
        """(abscisse, sigma, cause) du point le plus bridant."""
        i = int(np.argmin(self.sigma_max))
        return float(self.s[i]), float(self.sigma_max[i]), int(self.binding[i])

    def binding_label(self, code: int, cfg: RobotConfig) -> str:
        if code == BINDING_CARTESIAN:
            return f"plafond cartesien ({cfg.limits.cartesian_speed_max:.0f} mm/s)"
        if code == BINDING_CURVATURE:
            return "courbure (arrondi de coin)"
        if code == BINDING_CORNER:
            return "angle vif (arret impose)"
        return f"moteur {cfg.axes[code].name}"


def path_grid(path: Path, step: float = 0.25, max_points: int = 40_000) -> np.ndarray:
    """Grille d'abscisses assez fine pour capter les arcs de raccordement.

    Les jonctions entre segments sont ajoutees explicitement : c'est la
    que la courbure saute, et une grille reguliere peut les manquer -- un
    arc de coin ne fait que quelques millimetres.
    """
    n = int(np.ceil(path.length / step)) + 1
    n = int(np.clip(n, 2, max_points))
    s = np.linspace(0.0, path.length, n)

    if isinstance(path, CompositePath):
        s = np.unique(np.concatenate([s, path.breakpoints]))
    return s


def joint_ratio(kin: DeltaKinematics, points: np.ndarray, tangents: np.ndarray) -> np.ndarray:
    """g(s) = J(p) @ tangent, pour tout un ensemble de points. (N, 3) rad/mm.

    Version vectorisee du jacobien : une seule IK pour les N points, puis
    de l'algebre. La version scalaire de kinematics/jacobian.py fait 6
    appels a l'IK par point ; ici on en fait un pour tout le chemin.

    Renvoie NaN sur les points inatteignables ou singuliers.
    """
    pts = np.atleast_2d(np.asarray(points, dtype=float))
    tan = np.atleast_2d(np.asarray(tangents, dtype=float))

    thetas = kin.inverse(pts)  # (N, 3)
    d = kin.forearm_vectors(pts, thetas)  # (N, 3, 3) coude -> attache

    s, c = np.sin(thetas), np.cos(thetas)
    dE = np.stack(
        [-kin.L1 * s * kin.cos_phi, -kin.L1 * s * kin.sin_phi, -kin.L1 * c],
        axis=-1,
    )  # (N, 3, 3)

    denom = np.einsum("nij,nij->ni", d, dE)  # (N, 3)
    bad = (np.abs(denom) < SINGULARITY_EPS) | ~np.isfinite(denom)

    with np.errstate(invalid="ignore", divide="ignore"):
        J = d / denom[..., None]  # (N, 3, 3)
        g = np.einsum("nij,nj->ni", J, tan)  # (N, 3)

    g[bad] = np.nan
    return g


def limit_curve(
    kin: DeltaKinematics,
    path: Path,
    cfg: RobotConfig,
    der: Derived,
    step: float = 0.25,
) -> LimitCurve:
    """Calcule sigma_max(s) et a_max(s) le long du chemin.

    Leve PlanningError si un point du chemin est inatteignable : mieux
    vaut refuser franchement que produire une trajectoire avec un trou
    au milieu. Le message dit ou.
    """
    s = path_grid(path, step)
    pts = path.point(s)
    tan = path.tangent(s)
    kappa = np.abs(path.curvature(s))

    g = joint_ratio(kin, pts, tan)

    unreachable = ~np.all(np.isfinite(g), axis=1)
    if np.any(unreachable):
        i = int(np.flatnonzero(unreachable)[0])
        x, y, z = pts[i]
        raise PlanningError(
            f"le chemin sort de l'espace atteignable a s = {s[i]:.1f} mm "
            f"sur {path.length:.1f} : point ({x:.1f} ; {y:.1f} ; {z:.1f}). "
            "Deplace ce point de passage, ou verifie workspace dans la config."
        )

    g_abs = np.abs(g)
    usable = g_abs > G_EPS

    omega_max = der.joint_speed_max_rad_s  # deja multiplie par safety_factor
    alpha_max = der.joint_accel_max_rad_s2

    with np.errstate(divide="ignore"):
        sigma_axis = np.where(usable, omega_max / g_abs, np.inf)  # (N, 3)
        accel_axis = np.where(usable, alpha_max / g_abs, np.inf)

    sigma_joint = np.min(sigma_axis, axis=1)
    binding = np.argmin(sigma_axis, axis=1).astype(int)
    accel_joint = np.min(accel_axis, axis=1)

    # Plafonds cartesiens de confort. Le safety_factor s'y applique
    # aussi : c'est le meme esprit -- n'utiliser qu'une fraction de ce
    # qu'on croit possible.
    sf = cfg.limits.safety_factor
    sigma_cart = cfg.limits.cartesian_speed_max * sf
    accel_cart = cfg.limits.cartesian_accel_max * sf

    # Limite de courbure : sur un arc de rayon R, l'acceleration
    # centripete vaut sigma^2 / R et consomme le budget cartesien.
    with np.errstate(divide="ignore"):
        sigma_curve = np.where(kappa > G_EPS, np.sqrt(accel_cart / np.maximum(kappa, G_EPS)), np.inf)

    sigma_max = np.minimum(sigma_joint, sigma_cart)
    binding = np.where(sigma_cart < sigma_joint, BINDING_CARTESIAN, binding)
    binding = np.where(sigma_curve < sigma_max, BINDING_CURVATURE, binding)
    sigma_max = np.minimum(sigma_max, sigma_curve)

    accel_max = np.minimum(accel_joint, accel_cart)

    # Angles vifs non arrondis : la direction saute, il faut s'y arreter.
    if isinstance(path, CompositePath):
        for s_break in path.tangent_breaks():
            i = int(np.argmin(np.abs(s - s_break)))
            sigma_max[i] = 0.0
            binding[i] = BINDING_CORNER

    return LimitCurve(s=s, sigma_max=sigma_max, accel_max=accel_max, binding=binding, g=g)
