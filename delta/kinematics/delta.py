"""
Cinematique du robot delta a 3 bras.

Portage direct des formules validees dans simulation/delta_robot_simulation.py
(taches 1.1 a 1.6), avec deux changements et un seul :

  1. les constantes globales (Rb, Re, L1, L2, PHI) deviennent une
     configuration passee en parametre ;
  2. la cinematique DIRECTE utilise une trilateration analytique exacte
     au lieu de scipy.optimize.fsolve -- c'est exact, ~100x plus rapide,
     deterministe (pas de point de depart a deviner), et ca supprime la
     dependance a scipy.

Conventions -- les memes que le script d'origine :
  - origine au centre du plateau fixe, Z vers le haut, espace de travail
    a Z negatif ;
  - theta_i : angle du bras superieur i par rapport a l'horizontale,
    POSITIF vers le bas ;
  - les angles sont en RADIANS dans tout ce module. La configuration est
    en degres ; la conversion se fait une seule fois, dans config/derived.py.

Une pose inatteignable renvoie NaN plutot que de lever une exception :
ca permet d'evaluer des grilles entieres de points d'un coup, et de
laisser l'appelant decider quoi faire des trous.
"""

from __future__ import annotations

import numpy as np

from ..config.derived import Derived, derive
from ..config.schema import RobotConfig


class DeltaKinematics:
    """Cinematique d'un delta, pour une configuration donnee.

    Les grandeurs qui ne dependent que de la configuration (cosinus et
    sinus des orientations de bras) sont calculees une fois a la
    construction, pas a chaque appel.
    """

    def __init__(self, cfg: RobotConfig, der: Derived | None = None) -> None:
        if cfg.geometry is None:
            raise ValueError(
                f"la configuration '{cfg.name}' n'a pas de bloc 'geometry' : "
                "ce n'est pas un delta (kind='bench' ?)"
            )
        self.cfg = cfg
        self.der = der if der is not None else derive(cfg)

        g = cfg.geometry
        self.Rb = float(g.base_radius)
        self.Re = float(g.effector_radius)
        self.L1 = float(g.upper_arm)
        self.L2 = float(g.forearm)

        phi = np.deg2rad(np.asarray(g.arm_angles, dtype=float))  # (3,)
        self.phi = phi
        self.cos_phi = np.cos(phi)
        self.sin_phi = np.sin(phi)
        # Vecteurs unitaires radiaux des 3 bras, (3, 3)
        self.u = np.stack([self.cos_phi, self.sin_phi, np.zeros(3)], axis=1)

    # ------------------------------------------------------------------
    # Cinematique inverse
    # ------------------------------------------------------------------
    def inverse(self, p: np.ndarray) -> np.ndarray:
        """Angles moteur (rad) pour amener l'effecteur en p.

        p      : (3,) ou (N, 3), en mm
        retour : (3,) ou (N, 3), en rad ; NaN sur les bras qui ne peuvent
                 pas atteindre le point.

        Branche retenue : « coude bas », la meme que le script d'origine.
        """
        p = np.asarray(p, dtype=float)
        single = p.ndim == 1
        pts = np.atleast_2d(p)  # (N, 3)

        x = pts[:, 0:1]  # (N, 1)
        y = pts[:, 1:2]
        z = pts[:, 2:3]

        # Passage dans le repere de chaque bras : (N, 3)
        radial = x * self.cos_phi + y * self.sin_phi
        tangent = -x * self.sin_phi + y * self.cos_phi

        # Decalage radial de la cible par rapport a l'epaule.
        y0 = radial + self.Re - self.Rb
        z0 = np.broadcast_to(z, y0.shape)

        # La composante tangentielle est absorbee par l'avant-bras :
        # il n'en reste que la projection dans le plan du bras.
        l2_eff_sq = self.L2**2 - tangent**2

        with np.errstate(invalid="ignore", divide="ignore"):
            # y0*cos(t) - z0*sin(t) = C  ->  A*cos(t) + B*sin(t) = C
            C = (y0**2 + z0**2 + self.L1**2 - l2_eff_sq) / (2.0 * self.L1)
            R = np.hypot(y0, z0)
            ratio = C / R
            theta = np.arctan2(-z0, y0) - np.arccos(ratio)

        # Hors d'atteinte : avant-bras trop court en tangentiel, ou pas de
        # solution a l'equation trigonometrique, ou epaule confondue avec
        # la cible (R == 0).
        bad = (l2_eff_sq < 0.0) | (np.abs(ratio) > 1.0) | (R == 0.0) | ~np.isfinite(theta)
        theta = np.where(bad, np.nan, theta)

        return theta[0] if single else theta

    # ------------------------------------------------------------------
    # Cinematique directe
    # ------------------------------------------------------------------
    def forward(self, thetas: np.ndarray) -> np.ndarray:
        """Position (x, y, z) de l'effecteur a partir des 3 angles moteur (rad).

        thetas : (3,) ou (N, 3)
        retour : (3,) ou (N, 3), NaN si les angles ne correspondent a
                 aucune pose physiquement possible.

        Methode : trilateration. Le point d'attache i est a distance L2 du
        coude i ; en ramenant chaque contrainte au CENTRE du plateau (on
        translate le coude de -Re*u_i), le probleme devient « trouver le
        point a distance L2 de trois centres connus » -- l'intersection de
        trois spheres de meme rayon, qui a une solution analytique.
        """
        thetas = np.asarray(thetas, dtype=float)
        single = thetas.ndim == 1
        th = np.atleast_2d(thetas)  # (N, 3)

        elbows = self.elbows(th)  # (N, 3, 3)
        centers = elbows - self.Re * self.u[None, :, :]  # (N, 3, 3)

        out = np.full((th.shape[0], 3), np.nan)
        for k in range(th.shape[0]):
            if not np.all(np.isfinite(centers[k])):
                continue
            out[k] = _trilaterate(centers[k], self.L2)

        return out[0] if single else out

    # ------------------------------------------------------------------
    # Geometrie
    # ------------------------------------------------------------------
    def shoulders(self) -> np.ndarray:
        """Position des 3 axes d'articulation moteur. (3, 3)"""
        return self.Rb * self.u

    def elbows(self, thetas: np.ndarray) -> np.ndarray:
        """Position des 3 coudes. (3, 3) ou (N, 3, 3)"""
        thetas = np.asarray(thetas, dtype=float)
        single = thetas.ndim == 1
        th = np.atleast_2d(thetas)  # (N, 3)

        r = self.Rb + self.L1 * np.cos(th)  # (N, 3)
        e = np.stack(
            [r * self.cos_phi, r * self.sin_phi, -self.L1 * np.sin(th)],
            axis=-1,
        )  # (N, 3, 3)
        return e[0] if single else e

    def attaches(self, p: np.ndarray) -> np.ndarray:
        """Points d'attache des avant-bras sur le plateau mobile. (3, 3) ou (N, 3, 3)"""
        p = np.asarray(p, dtype=float)
        single = p.ndim == 1
        pts = np.atleast_2d(p)
        a = pts[:, None, :] + self.Re * self.u[None, :, :]
        return a[0] if single else a

    def forearm_vectors(self, p: np.ndarray, thetas: np.ndarray | None = None) -> np.ndarray:
        """Vecteurs coude -> attache, pour une pose. (3, 3)

        C'est la grandeur centrale du jacobien : la direction dans laquelle
        chaque avant-bras peut transmettre un effort.
        """
        p = np.asarray(p, dtype=float)
        if thetas is None:
            thetas = self.inverse(p)
        return self.attaches(p) - self.elbows(thetas)


def _trilaterate(centers: np.ndarray, radius: float) -> np.ndarray:
    """Intersection de trois spheres de meme rayon.

    centers : (3, 3), les trois centres
    retour  : (3,) le point d'intersection de plus basse cote Z,
              ou NaN s'il n'y en a pas.

    On choisit systematiquement la solution la plus basse : un delta
    travaille sous sa base, l'autre solution est son image miroir
    au-dessus du plan des trois centres et n'est pas physique ici.
    """
    c1, c2, c3 = centers

    v12 = c2 - c1
    d = np.linalg.norm(v12)
    if d < 1e-9 or d > 2.0 * radius:
        return np.full(3, np.nan)
    ex = v12 / d

    v13 = c3 - c1
    i = float(ex @ v13)
    temp = v13 - i * ex
    j = np.linalg.norm(temp)
    if j < 1e-9:  # les trois centres sont alignes : pas de solution unique
        return np.full(3, np.nan)
    ey = temp / j
    ez = np.cross(ex, ey)

    # Rayons egaux -> x se simplifie en d/2
    x = d / 2.0
    y = (i * i + j * j) / (2.0 * j) - (i / j) * x
    z_sq = radius * radius - x * x - y * y
    if z_sq < 0.0:
        return np.full(3, np.nan)

    z = np.sqrt(z_sq)
    base = c1 + x * ex + y * ey
    p_low = base - z * ez
    p_high = base + z * ez
    return p_low if p_low[2] <= p_high[2] else p_high
