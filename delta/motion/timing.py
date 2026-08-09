"""
Quand est-on ou ? Le profil de vitesse le long du chemin.

On connait, pour chaque abscisse s, la vitesse d'avancement maximale
admissible sigma_max(s) (limits.py). Il reste a trouver un profil
REALISABLE : qui ne depasse jamais cette courbe, qui part de zero, qui
finit a zero, et qui respecte en plus l'acceleration maximale.

L'algorithme est la passe avant / passe arriere :

    sigma ┤ ····╱‾‾‾‾‾‾╲····        ···· courbe limite sigma_max(s)
          │   ╱ ╲      ╱ ╲         ──── profil retenu
          │  ╱   ╲    ╱   ╲
          │ ╱     ╲  ╱     ╲
        0 ┼──────────────────
          0                  L

    1. PASSE AVANT   : partir de sigma = 0, accelerer au maximum, en se
                       faisant ecreter par sigma_max(s).
    2. PASSE ARRIERE : partir de la fin, sigma = 0, remonter en
                       decelerant au maximum.
    3. RESULTAT      : en chaque point, le minimum des deux.

La passe arriere n'est pas un raffinement : sans elle, le robot
accelererait joyeusement jusqu'a un endroit ou la limite chute
brutalement, et il serait alors trop tard pour freiner. C'est le
raisonnement du « je vois le virage trop tard ».

Le lien entre les deux passes est la relation cinematique elementaire
sur un intervalle ou l'acceleration est constante :

    sigma_suivant^2  =  sigma^2 + 2 * a * ds
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .limits import LimitCurve, PlanningError


@dataclass(frozen=True)
class Profile:
    """Le profil de vitesse retenu, et le temps qui en decoule."""

    s: np.ndarray  # (N,) abscisses, mm
    sigma: np.ndarray  # (N,) vitesse d'avancement retenue, mm/s
    t: np.ndarray  # (N,) instant de passage, s

    @property
    def duration(self) -> float:
        return float(self.t[-1])

    @property
    def length(self) -> float:
        return float(self.s[-1])

    @property
    def peak_speed(self) -> float:
        return float(np.max(self.sigma))

    @property
    def mean_speed(self) -> float:
        return self.length / self.duration if self.duration > 0 else 0.0


def forward_backward(limits: LimitCurve) -> np.ndarray:
    """Les deux passes. Renvoie le profil sigma(s) retenu. (N,) mm/s."""
    s = limits.s
    sigma_lim = limits.sigma_max
    a = limits.accel_max
    n = len(s)
    if n < 2:
        raise PlanningError("chemin trop court pour etre planifie")

    ds = np.diff(s)
    # Sur un intervalle, on retient la plus contraignante des deux bornes
    # d'acceleration : c'est le choix conservateur.
    a_edge = np.minimum(a[:-1], a[1:])

    # --- passe avant : on part a l'arret et on accelere ---
    fwd = np.empty(n)
    fwd[0] = 0.0
    for i in range(n - 1):
        reachable = np.sqrt(fwd[i] ** 2 + 2.0 * a_edge[i] * ds[i])
        fwd[i + 1] = min(sigma_lim[i + 1], reachable)

    # --- passe arriere : on doit pouvoir s'arreter a la fin ---
    bwd = np.empty(n)
    bwd[-1] = 0.0
    for i in range(n - 2, -1, -1):
        reachable = np.sqrt(bwd[i + 1] ** 2 + 2.0 * a_edge[i] * ds[i])
        bwd[i] = min(fwd[i], reachable)

    return bwd


def integrate_time(s: np.ndarray, sigma: np.ndarray) -> np.ndarray:
    """t(s) = integrale de ds / sigma(s). (N,) secondes.

    Sur chaque intervalle, sigma varie lineairement en fonction du temps
    (acceleration constante), donc la vitesse moyenne est la moyenne
    arithmetique des deux bornes :  dt = 2*ds / (sigma_i + sigma_i+1).
    """
    ds = np.diff(s)
    sum_sigma = sigma[:-1] + sigma[1:]

    if np.any(sum_sigma <= 0.0):
        i = int(np.flatnonzero(sum_sigma <= 0.0)[0])
        raise PlanningError(
            f"vitesse nulle sur tout l'intervalle [{s[i]:.2f} ; {s[i + 1]:.2f}] mm : "
            "le mouvement ne peut pas progresser. Un point du chemin est probablement "
            "en butee ou sur une singularite."
        )

    dt = 2.0 * ds / sum_sigma
    return np.concatenate([[0.0], np.cumsum(dt)])


def plan_profile(limits: LimitCurve) -> Profile:
    """Enchaine les deux passes et l'integration temporelle."""
    sigma = forward_backward(limits)
    t = integrate_time(limits.s, sigma)
    return Profile(s=limits.s, sigma=sigma, t=t)
