"""
Valeurs deduites de la configuration.

Aucune de ces valeurs n'est jamais ecrite a la main : elles sont
recalculees a chaque chargement. C'est ce qui rend impossible une
incoherence entre, par exemple, le microstepping et les pas/degre.

C'est aussi le SEUL endroit du projet ou l'on convertit des degres en
radians. Tout ce qui est en aval travaille en radians ; tout ce qui est
en amont (le fichier YAML) est en degres.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .schema import RobotConfig


@dataclass(frozen=True)
class Derived:
    """Grandeurs derivees. Toutes en unites SI-coherentes du projet :
    mm, radians, secondes, pas."""

    # --- transmission ---
    microsteps_per_motor_rev: float
    gear_ratio: float
    steps_per_output_rev: float
    steps_per_deg: float
    steps_per_rad: float
    angular_resolution_deg: float

    # --- limites, apres application du safety_factor ---
    joint_speed_max_rad_s: float
    joint_accel_max_rad_s2: float
    joint_speed_max_steps_s: float
    joint_accel_max_steps_s2: float

    # --- limites brutes, sans safety_factor (pour l'affichage/diagnostic) ---
    joint_speed_max_steps_s_raw: float

    # --- geometrie (None pour un banc sans geometrie delta) ---
    max_reach: float | None
    arm_angles_rad: np.ndarray | None

    # --- butees, en radians, dans l'ordre des axes ---
    angle_min_rad: np.ndarray
    angle_max_rad: np.ndarray

    # --- reference du comptage de pas, dans l'ordre des axes ---
    home_offset_rad: np.ndarray
    direction: np.ndarray
    # Convention, tranchee le 2026-08-09 : LE PAS 0 CORRESPOND A L'ANGLE
    # home_offset. C'est ce qui rend coherents la prise d'origine du
    # firmware (qui remet son compteur a zero au declenchement du fin de
    # course) et motion/stepgen.py (qui convertit un angle absolu en
    # position absolue en pas). `direction` porte le sens de cablage du
    # moteur : il n'apparait qu'ici et dans stepgen, jamais dans la
    # cinematique, qui travaille en angles physiques.

    def summary_rows(self) -> list[tuple[str, str]]:
        """Lignes (libelle, valeur) pour l'affichage de `delta check`."""
        rows = [
            ("microsteps / tour moteur", f"{self.microsteps_per_motor_rev:,.0f}"),
            ("rapport de reduction", f"{self.gear_ratio:.4f}"),
            ("microsteps / tour de sortie", f"{self.steps_per_output_rev:,.1f}"),
            ("pas par degre", f"{self.steps_per_deg:.3f}"),
            ("pas par radian", f"{self.steps_per_rad:,.1f}"),
            ("resolution angulaire", f"{self.angular_resolution_deg:.4f} deg"),
            ("vitesse max (brute)", f"{self.joint_speed_max_steps_s_raw:,.0f} pas/s"),
            ("vitesse max (avec marge)", f"{self.joint_speed_max_steps_s:,.0f} pas/s"),
            ("acceleration max (avec marge)", f"{self.joint_accel_max_steps_s2:,.0f} pas/s2"),
        ]
        if self.max_reach is not None:
            rows.append(("longueur bras tendu", f"{self.max_reach:.1f} mm"))
        return rows


def derive(cfg: RobotConfig) -> Derived:
    """Calcule toutes les valeurs derivees d'une configuration."""
    t = cfg.transmission
    lim = cfg.limits

    microsteps_per_motor_rev = t.motor_steps_per_rev * t.microsteps
    gear_ratio = t.gear_ratio_out / t.gear_ratio_in
    steps_per_output_rev = microsteps_per_motor_rev * gear_ratio
    steps_per_deg = steps_per_output_rev / 360.0
    steps_per_rad = steps_per_output_rev / (2.0 * math.pi)

    # Le safety_factor s'applique aux limites articulaires, pas a la geometrie.
    speed_eff_deg_s = lim.joint_speed_max * lim.safety_factor
    accel_eff_deg_s2 = lim.joint_accel_max * lim.safety_factor

    max_reach = None
    arm_angles_rad = None
    if cfg.geometry is not None:
        max_reach = cfg.geometry.upper_arm + cfg.geometry.forearm
        arm_angles_rad = np.deg2rad(np.asarray(cfg.geometry.arm_angles, dtype=float))

    return Derived(
        microsteps_per_motor_rev=microsteps_per_motor_rev,
        gear_ratio=gear_ratio,
        steps_per_output_rev=steps_per_output_rev,
        steps_per_deg=steps_per_deg,
        steps_per_rad=steps_per_rad,
        angular_resolution_deg=1.0 / steps_per_deg,
        joint_speed_max_rad_s=math.radians(speed_eff_deg_s),
        joint_accel_max_rad_s2=math.radians(accel_eff_deg_s2),
        joint_speed_max_steps_s=speed_eff_deg_s * steps_per_deg,
        joint_accel_max_steps_s2=accel_eff_deg_s2 * steps_per_deg,
        joint_speed_max_steps_s_raw=lim.joint_speed_max * steps_per_deg,
        max_reach=max_reach,
        arm_angles_rad=arm_angles_rad,
        angle_min_rad=np.deg2rad([a.angle_min for a in cfg.axes]),
        angle_max_rad=np.deg2rad([a.angle_max for a in cfg.axes]),
        home_offset_rad=np.deg2rad([a.home_offset for a in cfg.axes]),
        direction=np.asarray([a.direction for a in cfg.axes], dtype=float),
    )
