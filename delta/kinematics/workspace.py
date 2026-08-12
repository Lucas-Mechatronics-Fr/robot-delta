"""
Atteignabilite et validation de l'espace de travail.

Deux usages :
  - en ligne : « ce point est-il atteignable, et avec quelle marge ? »,
    pour le retour visuel du viewer et les garde-fous du planificateur ;
  - au chargement : « l'espace de travail declare dans la configuration
    est-il ENTIEREMENT atteignable ? ». Ce controle coute une seconde et
    attrape la classe d'erreurs la plus penible -- celle ou tout marche
    jusqu'au jour ou l'on pose un point dans un coin, et ou le robot
    s'arrete au milieu d'un cycle.

C'est ici, et pas dans config/loader.py, parce que la validation
geometrique a besoin de la cinematique -- et que config ne doit jamais
dependre de kinematics (regle de dependance, doc d'architecture 01).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .delta import DeltaKinematics


@dataclass(frozen=True)
class ReachReport:
    """Verdict detaille sur un point, pour pouvoir dire POURQUOI ca coince."""

    point: np.ndarray
    reachable: bool
    thetas_deg: np.ndarray  # NaN sur les bras sans solution
    margin_deg: float  # marge angulaire la plus faible des 3 axes ; <0 = viole
    worst_axis: int | None
    reason: str

    def describe(self) -> str:
        x, y, z = self.point
        if self.reachable:
            return (
                f"({x:.1f} ; {y:.1f} ; {z:.1f}) atteignable, "
                f"marge {self.margin_deg:.1f} deg (axe le plus juste : "
                f"{self.worst_axis + 1 if self.worst_axis is not None else '-'})"
            )
        return f"({x:.1f} ; {y:.1f} ; {z:.1f}) : {self.reason}"


def check_point(kin: DeltaKinematics, p: np.ndarray, use_margin: bool = True) -> ReachReport:
    """Evalue un point et explique le verdict."""
    cfg = kin.cfg
    p = np.asarray(p, dtype=float)
    thetas = kin.inverse(p)
    thetas_deg = np.rad2deg(thetas)

    margin = float(cfg.workspace.angle_margin) if (use_margin and cfg.workspace) else 0.0

    if not np.all(np.isfinite(thetas)):
        missing = [i + 1 for i in range(3) if not np.isfinite(thetas[i])]
        return ReachReport(
            point=p,
            reachable=False,
            thetas_deg=thetas_deg,
            margin_deg=float("-inf"),
            worst_axis=missing[0] - 1,
            reason=(
                f"hors d'atteinte geometrique -- l'avant-bras {missing[0]} "
                "ne peut pas relier le coude au plateau"
            ),
        )

    lo = np.array([a.angle_min for a in cfg.axes]) + margin
    hi = np.array([a.angle_max for a in cfg.axes]) - margin

    margins = np.minimum(thetas_deg - lo, hi - thetas_deg)
    worst = int(np.argmin(margins))
    worst_margin = float(margins[worst])

    if worst_margin < 0.0:
        axis = cfg.axes[worst]
        return ReachReport(
            point=p,
            reachable=False,
            thetas_deg=thetas_deg,
            margin_deg=worst_margin,
            worst_axis=worst,
            reason=(
                f"l'axe {axis.name} demande {thetas_deg[worst]:.1f} deg, "
                f"hors de la plage utile [{lo[worst]:.1f} ; {hi[worst]:.1f}] "
                f"(butees [{axis.angle_min:.1f} ; {axis.angle_max:.1f}], "
                f"marge de securite {margin:.1f} deg)"
            ),
        )

    return ReachReport(
        point=p,
        reachable=True,
        thetas_deg=thetas_deg,
        margin_deg=worst_margin,
        worst_axis=worst,
        reason="ok",
    )


def is_reachable(kin: DeltaKinematics, p: np.ndarray, use_margin: bool = True) -> np.ndarray | bool:
    """Version vectorisee et rapide, sans explication. (N,) booleens."""
    cfg = kin.cfg
    p = np.asarray(p, dtype=float)
    single = p.ndim == 1
    pts = np.atleast_2d(p)

    thetas_deg = np.rad2deg(kin.inverse(pts))  # (N, 3)
    margin = float(cfg.workspace.angle_margin) if (use_margin and cfg.workspace) else 0.0
    lo = np.array([a.angle_min for a in cfg.axes]) + margin
    hi = np.array([a.angle_max for a in cfg.axes]) - margin

    ok = np.all(np.isfinite(thetas_deg) & (thetas_deg >= lo) & (thetas_deg <= hi), axis=1)
    return bool(ok[0]) if single else ok


def cylinder_samples(kin: DeltaKinematics, n_radial: int = 9, n_theta: int = 24, n_z: int = 9) -> np.ndarray:
    """Grille de points couvrant le cylindre de travail declare. (N, 3)

    Echantillonnage en coordonnees cylindriques plutot qu'en boite : ca
    concentre naturellement les points sur le bord exterieur, qui est
    l'endroit ou les butees sont atteintes en premier.
    """
    ws = kin.cfg.workspace
    if ws is None:
        raise ValueError("la configuration n'a pas de bloc 'workspace'")

    radii = np.linspace(0.0, ws.radius, n_radial)
    angles = np.linspace(0.0, 2.0 * np.pi, n_theta, endpoint=False)
    zs = np.linspace(ws.z_min, ws.z_max, n_z)

    pts = []
    for z in zs:
        for r in radii:
            if r == 0.0:
                pts.append((0.0, 0.0, z))
                continue
            for a in angles:
                pts.append((r * np.cos(a), r * np.sin(a), z))
    return np.asarray(pts, dtype=float)


def reach_envelope(
    kin: DeltaKinematics,
    n_z: int = 13,
    n_theta: int = 36,
    use_margin: bool = True,
    z_range: tuple[float, float] | None = None,
    iterations: int = 30,
) -> tuple[np.ndarray, np.ndarray]:
    """Bord de l'espace atteignable, en coordonnees cylindriques.

    retour : (z, radius) avec z de forme (n_z,) et radius (n_z, n_theta),
             NaN sur les hauteurs ou meme l'axe central est hors d'atteinte.

    Pour chaque hauteur et chaque azimut, on cherche par dichotomie le
    plus grand rayon encore atteignable. L'enveloppe d'un delta n'est PAS
    un cylindre et n'est meme pas de revolution -- les trois bras a 120
    deg lui donnent trois lobes. C'est exactement ce que le viewer doit
    montrer : le cylindre declare dans la configuration est une boite
    conservatrice inscrite dedans, et voir l'ecart entre les deux dit
    d'un coup d'oeil ce qu'on s'interdit.

    Le calcul est purement geometrique (cinematique + butees) : il ne
    depend d'aucun reglage de vitesse.
    """
    ws = kin.cfg.workspace
    if z_range is None:
        if ws is None:
            raise ValueError("sans bloc 'workspace', il faut fournir z_range")
        span = ws.z_max - ws.z_min
        z_range = (ws.z_min - 0.5 * span, ws.z_max + 0.5 * span)

    z = np.linspace(z_range[0], z_range[1], n_z)
    theta = np.linspace(0.0, 2.0 * np.pi, n_theta, endpoint=False)
    cos_t, sin_t = np.cos(theta), np.sin(theta)

    # Toutes les (hauteur, azimut) sont traitees en une seule dichotomie
    # vectorisee : n_z * n_theta rayons cherches en parallele.
    zz = np.repeat(z, n_theta)  # (K,)
    ct = np.tile(cos_t, n_z)
    st = np.tile(sin_t, n_z)

    def reachable_at(r: np.ndarray) -> np.ndarray:
        pts = np.stack([r * ct, r * st, zz], axis=1)
        return np.asarray(is_reachable(kin, pts, use_margin=use_margin))

    # Le centre sert de borne basse : s'il n'est pas atteignable a cette
    # hauteur, aucun rayon ne l'est et la ligne entiere est vide.
    centre_ok = reachable_at(np.zeros_like(zz))

    lo = np.zeros_like(zz)
    hi = np.full_like(zz, float(kin.L1 + kin.L2))
    for _ in range(iterations):
        mid = 0.5 * (lo + hi)
        ok = reachable_at(mid)
        lo = np.where(ok, mid, lo)
        hi = np.where(ok, hi, mid)

    radius = np.where(centre_ok, lo, np.nan).reshape(n_z, n_theta)
    return z, radius


def validate_workspace(kin: DeltaKinematics, max_reported: int = 3) -> list[ReachReport]:
    """Verifie que TOUT l'espace de travail declare est atteignable.

    Renvoie la liste (tronquee) des points fautifs, vide si tout va bien.
    Les points sont tries du pire au moins pire, pour que le premier
    message soit le plus informatif.
    """
    pts = cylinder_samples(kin)
    ok = is_reachable(kin, pts)
    bad_idx = np.flatnonzero(~np.asarray(ok))
    if bad_idx.size == 0:
        return []

    reports = [check_point(kin, pts[i]) for i in bad_idx]
    reports.sort(key=lambda r: r.margin_deg)
    return reports[:max_reported]


def suggest_fix(kin: DeltaKinematics, reports: list[ReachReport]) -> str:
    """Propose une correction concrete a partir des points fautifs.

    Un message d'erreur qui dit seulement « invalide » fait perdre du
    temps ; celui-ci dit quel reglage bouger et dans quel sens.
    """
    if not reports:
        return ""
    ws = kin.cfg.workspace
    worst = reports[0]
    radius_needed = float(np.hypot(worst.point[0], worst.point[1]))

    lines = ["  -> pistes :"]
    if radius_needed > 1e-6:
        lines.append(
            f"     - reduire workspace.radius sous {radius_needed:.0f} mm "
            f"(actuellement {ws.radius:.0f})"
        )
    lines.append(
        f"     - remonter workspace.z_max ou z_min "
        f"(actuellement [{ws.z_min:.0f} ; {ws.z_max:.0f}])"
    )
    lines.append(
        "     - revoir geometry.upper_arm / geometry.forearm, ou les butees "
        "angle_min / angle_max des axes"
    )
    if ws.angle_margin > 0:
        lines.append(
            f"     - reduire workspace.angle_margin (actuellement "
            f"{ws.angle_margin:.1f} deg) -- au prix de la marge de securite"
        )
    return "\n".join(lines)
