"""
Chemins geometriques : OU passe l'effecteur, sans aucune notion de temps.

C'est la difference avec les `trajectory_circle()` / `trajectory_waypoints()`
du script d'origine, qui melangeaient la forme et la vitesse. Ici un chemin
ne sait pas a quelle vitesse il sera parcouru ; il sait seulement, pour une
abscisse curviligne s en mm :

    point(s)      ou on est
    tangent(s)    dans quelle direction on va (unitaire)
    curvature(s)  a quel point ca tourne (1/mm)

Le temps est calcule ensuite, par limits.py puis timing.py. Cette
separation est ce qui permet de rejouer exactement la meme geometrie a
des vitesses differentes -- et de dire *pourquoi* un endroit du trajet
est lent.

Toutes les longueurs sont en mm, les angles en radians.
"""

from __future__ import annotations

from abc import ABC, abstractmethod

import numpy as np

# En dessous de cette longueur, un segment est considere inexistant et
# supprime plutot que garde avec une tangente indefinie.
MIN_SEGMENT_LENGTH = 1e-9

# Deux directions dont l'angle est sous ce seuil sont considerees
# colineaires : le coin n'existe pas, il n'y a rien a arrondir.
COLLINEAR_EPS = 1e-6

# Au-dela de cet angle de deviation, le mouvement fait pratiquement
# demi-tour : aucun arc ne peut raccorder, il FAUT s'arreter.
MAX_BLEND_ANGLE = np.pi - 1e-3


class Path(ABC):
    """Une courbe parametree par son abscisse curviligne."""

    length: float

    @abstractmethod
    def point(self, s: np.ndarray) -> np.ndarray:
        """Position en mm. s scalaire -> (3,) ; s de forme (N,) -> (N, 3)."""

    @abstractmethod
    def tangent(self, s: np.ndarray) -> np.ndarray:
        """Direction unitaire du mouvement. Memes formes que point()."""

    @abstractmethod
    def curvature(self, s: np.ndarray) -> np.ndarray:
        """Courbure en 1/mm : 0 en ligne droite, 1/R sur un arc."""

    def sample(self, n: int) -> tuple[np.ndarray, np.ndarray]:
        """Grille reguliere de n abscisses et les points correspondants."""
        s = np.linspace(0.0, self.length, n)
        return s, self.point(s)


class LineSegment(Path):
    """A -> B en ligne droite."""

    def __init__(self, a: np.ndarray, b: np.ndarray) -> None:
        self.a = np.asarray(a, dtype=float)
        self.b = np.asarray(b, dtype=float)
        delta = self.b - self.a
        self.length = float(np.linalg.norm(delta))
        if self.length < MIN_SEGMENT_LENGTH:
            raise ValueError(f"segment de longueur nulle en {self.a}")
        self.direction = delta / self.length

    def point(self, s: np.ndarray) -> np.ndarray:
        s = np.clip(np.asarray(s, dtype=float), 0.0, self.length)
        return self.a + s[..., None] * self.direction

    def tangent(self, s: np.ndarray) -> np.ndarray:
        s = np.asarray(s, dtype=float)
        return np.broadcast_to(self.direction, s.shape + (3,)).copy()

    def curvature(self, s: np.ndarray) -> np.ndarray:
        return np.zeros_like(np.asarray(s, dtype=float))

    def __repr__(self) -> str:
        return f"LineSegment({self.length:.1f} mm)"


class ArcSegment(Path):
    """Arc de cercle, decrit par son centre et son repere local.

    u et v sont deux vecteurs unitaires orthogonaux du plan de l'arc :
    u pointe du centre vers le point de depart, v donne le sens de
    parcours. L'arc va de l'angle 0 a l'angle `sweep`.
    """

    def __init__(
        self,
        center: np.ndarray,
        u: np.ndarray,
        v: np.ndarray,
        radius: float,
        sweep: float,
    ) -> None:
        if radius <= 0.0:
            raise ValueError(f"rayon d'arc invalide : {radius}")
        if sweep <= 0.0:
            raise ValueError(f"angle d'arc invalide : {sweep}")
        self.center = np.asarray(center, dtype=float)
        self.u = np.asarray(u, dtype=float)
        self.v = np.asarray(v, dtype=float)
        self.radius = float(radius)
        self.sweep = float(sweep)
        self.length = self.radius * self.sweep

    def _angle(self, s: np.ndarray) -> np.ndarray:
        s = np.clip(np.asarray(s, dtype=float), 0.0, self.length)
        return s / self.radius

    def point(self, s: np.ndarray) -> np.ndarray:
        a = self._angle(s)
        return self.center + self.radius * (
            np.cos(a)[..., None] * self.u + np.sin(a)[..., None] * self.v
        )

    def tangent(self, s: np.ndarray) -> np.ndarray:
        a = self._angle(s)
        return -np.sin(a)[..., None] * self.u + np.cos(a)[..., None] * self.v

    def curvature(self, s: np.ndarray) -> np.ndarray:
        return np.full_like(np.asarray(s, dtype=float), 1.0 / self.radius)

    def __repr__(self) -> str:
        return f"ArcSegment(R={self.radius:.2f} mm, {np.rad2deg(self.sweep):.0f} deg)"


class CompositePath(Path):
    """Enchainement de segments, reparametre par l'abscisse globale."""

    def __init__(self, segments: list[Path]) -> None:
        segments = [seg for seg in segments if seg.length > MIN_SEGMENT_LENGTH]
        if not segments:
            raise ValueError("chemin vide")
        self.segments = segments
        lengths = np.array([seg.length for seg in segments])
        # starts[i] = abscisse ou commence le segment i
        self.starts = np.concatenate([[0.0], np.cumsum(lengths)])
        self.length = float(self.starts[-1])

    def _dispatch(self, s: np.ndarray, method: str, width: int) -> np.ndarray:
        """Applique `method` segment par segment sur un tableau d'abscisses."""
        s_arr = np.asarray(s, dtype=float)
        flat = np.atleast_1d(s_arr).ravel()
        flat = np.clip(flat, 0.0, self.length)

        # searchsorted donne l'indice du segment ; -1 car starts commence a 0.
        idx = np.searchsorted(self.starts, flat, side="right") - 1
        idx = np.clip(idx, 0, len(self.segments) - 1)

        out = np.empty(flat.shape + ((width,) if width > 1 else ()))
        for k, seg in enumerate(self.segments):
            mask = idx == k
            if not np.any(mask):
                continue
            out[mask] = getattr(seg, method)(flat[mask] - self.starts[k])

        shape = s_arr.shape + ((width,) if width > 1 else ())
        return out.reshape(shape)

    def point(self, s: np.ndarray) -> np.ndarray:
        return self._dispatch(s, "point", 3)

    def tangent(self, s: np.ndarray) -> np.ndarray:
        return self._dispatch(s, "tangent", 3)

    def curvature(self, s: np.ndarray) -> np.ndarray:
        return self._dispatch(s, "curvature", 1)

    @property
    def breakpoints(self) -> np.ndarray:
        """Abscisses des jonctions entre segments.

        Utile au planificateur : c'est la que la courbure saute, donc la
        que la grille d'echantillonnage doit avoir un point.
        """
        return self.starts.copy()

    def tangent_breaks(self, tol: float = 1e-9) -> np.ndarray:
        """Abscisses ou la DIRECTION du mouvement saute.

        Ce sont les coins qui n'ont pas ete arrondis (tolerance nulle,
        point d'arret demande, ou demi-tour). Le planificateur doit y
        imposer une vitesse nulle : sans arc de raccordement, changer de
        direction instantanement exigerait une acceleration infinie.

        A ne pas confondre avec `breakpoints`, qui inclut aussi les
        jonctions lisses ligne/arc -- la, seule la courbure saute, et le
        mouvement peut continuer.
        """
        breaks = []
        for k in range(1, len(self.segments)):
            prev, nxt = self.segments[k - 1], self.segments[k]
            t_out = prev.tangent(np.asarray(prev.length))
            t_in = nxt.tangent(np.asarray(0.0))
            if float(t_out @ t_in) < 1.0 - tol:
                breaks.append(self.starts[k])
        return np.asarray(breaks, dtype=float)

    def __repr__(self) -> str:
        return f"CompositePath({len(self.segments)} segments, {self.length:.1f} mm)"


# ----------------------------------------------------------------------
# Construction a partir de points de passage
# ----------------------------------------------------------------------


def _dedupe(points: np.ndarray) -> np.ndarray:
    """Supprime les points consecutifs confondus."""
    keep = [points[0]]
    for p in points[1:]:
        if np.linalg.norm(p - keep[-1]) > MIN_SEGMENT_LENGTH:
            keep.append(p)
    return np.asarray(keep)


def corner_radius(deviation_angle: float, tolerance: float) -> float:
    """Rayon de l'arc qui reste a `tolerance` mm du coin theorique.

    L'ecart maximal entre l'arc et le sommet vaut R*(1/cos(theta/2) - 1),
    ou theta est l'angle de DEVIATION (0 = tout droit). On inverse.
    """
    half = deviation_angle / 2.0
    c = np.cos(half)
    return float(tolerance * c / (1.0 - c))


def blend_corners(
    waypoints: np.ndarray,
    tolerance: float,
    stop_at: set[int] | None = None,
) -> CompositePath:
    """Construit un chemin continu passant par des points de passage.

    Les angles vifs sont remplaces par un arc de raccordement qui reste a
    moins de `tolerance` mm du sommet theorique. C'est un compromis
    explicite : sans arc, la direction changerait instantanement, ce qui
    exige une acceleration infinie -- le planificateur n'aurait alors pas
    d'autre choix que de s'arreter completement dans chaque coin.

    `stop_at` liste les indices de points ou l'on veut au contraire un
    arret franc (un point de depose, ou la position exacte compte). Ces
    coins ne sont pas arrondis.

    Le rayon est en plus limite pour qu'un arc ne mange jamais plus de la
    moitie d'un segment adjacent : deux coins proches ne peuvent donc pas
    se chevaucher.
    """
    pts = _dedupe(np.asarray(waypoints, dtype=float))
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f"waypoints doit etre de forme (N, 3), recu {pts.shape}")
    if len(pts) < 2:
        raise ValueError("il faut au moins deux points de passage distincts")

    stop_at = stop_at or set()
    n = len(pts)

    directions = np.diff(pts, axis=0)
    seg_len = np.linalg.norm(directions, axis=1)
    directions = directions / seg_len[:, None]

    # Pour chaque coin interieur i : le recul t le long des deux segments,
    # et l'arc a inserer (None si on s'arrete franchement).
    trims = np.zeros(n)  # trims[i] : recul applique de part et d'autre du point i
    arcs: dict[int, ArcSegment] = {}

    for i in range(1, n - 1):
        if tolerance <= 0.0 or i in stop_at:
            continue

        d1, d2 = directions[i - 1], directions[i]
        theta = float(np.arccos(np.clip(float(d1 @ d2), -1.0, 1.0)))
        if theta < COLLINEAR_EPS or theta > MAX_BLEND_ANGLE:
            continue

        radius = corner_radius(theta, tolerance)
        t = radius * np.tan(theta / 2.0)

        # Ne jamais consommer plus de la moitie d'un segment adjacent.
        t_max = 0.5 * min(seg_len[i - 1], seg_len[i])
        if t > t_max:
            t = t_max
            radius = t / np.tan(theta / 2.0)
        if t < MIN_SEGMENT_LENGTH or radius < MIN_SEGMENT_LENGTH:
            continue

        p_in = pts[i] - t * d1
        # Bissectrice interieure du coin : elle pointe vers le centre.
        bisector = d2 - d1
        norm = np.linalg.norm(bisector)
        if norm < COLLINEAR_EPS:
            continue
        bisector = bisector / norm

        center = pts[i] + bisector * (radius / np.cos(theta / 2.0))
        u = (p_in - center) / radius
        arcs[i] = ArcSegment(center=center, u=u, v=d1, radius=radius, sweep=theta)
        trims[i] = t

    segments: list[Path] = []
    for i in range(n - 1):
        start = pts[i] + trims[i] * directions[i]
        end = pts[i + 1] - trims[i + 1] * directions[i]
        if np.linalg.norm(end - start) > MIN_SEGMENT_LENGTH:
            segments.append(LineSegment(start, end))
        if (i + 1) in arcs:
            segments.append(arcs[i + 1])

    return CompositePath(segments)


def circle_path(center: np.ndarray, radius: float, plane: str = "xy") -> ArcSegment:
    """Cercle complet, repris de `trajectory_circle()` du script d'origine.

    Rendu comme un arc de 2*pi : la notion de temps a disparu, seule la
    geometrie subsiste.
    """
    axes = {
        "xy": (np.array([1.0, 0, 0]), np.array([0, 1.0, 0])),
        "xz": (np.array([1.0, 0, 0]), np.array([0, 0, 1.0])),
        "yz": (np.array([0, 1.0, 0]), np.array([0, 0, 1.0])),
    }
    if plane not in axes:
        raise ValueError(f"plan inconnu : {plane!r} (attendu xy, xz ou yz)")
    u, v = axes[plane]
    return ArcSegment(center=np.asarray(center, dtype=float), u=u, v=v,
                      radius=radius, sweep=2.0 * np.pi)
