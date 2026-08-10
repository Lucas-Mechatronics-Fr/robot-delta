"""
Tests de la configuration.

Le test qui compte vraiment est `test_derived_matches_documentation` : il
verrouille les valeurs publiees dans documentations/architecture/02, pour
qu'aucune modification du code ne puisse les faire deriver en silence. Si
ce test casse, ce n'est pas lui qu'il faut ajuster -- c'est soit le code,
soit le document, et il faut trancher lequel a raison.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from delta.config import ConfigError, RobotConfig, derive, load_config

CONFIGS = Path(__file__).resolve().parents[1] / "configs"


def test_delta_v1_loads():
    cfg, der = load_config(CONFIGS / "delta_v1.yaml")
    assert cfg.kind == "delta"
    assert len(cfg.axes) == 3
    assert der.gear_ratio == pytest.approx(115 / 11)


def test_bench_loads_without_geometry():
    cfg, der = load_config(CONFIGS / "delta_bench_1axis.yaml")
    assert cfg.kind == "bench"
    assert cfg.geometry is None
    assert der.max_reach is None


def test_derived_matches_documentation():
    """Verrouille le tableau des valeurs derivees de la doc 02."""
    _, der = load_config(CONFIGS / "delta_v1.yaml")

    assert der.microsteps_per_motor_rev == pytest.approx(1600)
    assert der.gear_ratio == pytest.approx(10.4545, abs=1e-4)
    assert der.steps_per_output_rev == pytest.approx(16727.3, abs=0.1)
    assert der.steps_per_deg == pytest.approx(46.465, abs=1e-3)
    assert der.steps_per_rad == pytest.approx(2662.2, abs=0.5)
    assert der.angular_resolution_deg == pytest.approx(0.0215, abs=1e-4)
    assert der.joint_speed_max_steps_s_raw == pytest.approx(13939, abs=1)
    assert der.joint_speed_max_steps_s == pytest.approx(12545, abs=1)
    # L1 + L2, geometrie figee le 2026-08-10 (Q8) : 120 + 300.
    assert der.max_reach == pytest.approx(420.0)


def test_derived_units_are_consistent():
    """Les conversions degres <-> radians et pas <-> angle doivent boucler."""
    cfg, der = load_config(CONFIGS / "delta_v1.yaml")
    speed_eff_deg = cfg.limits.joint_speed_max * cfg.limits.safety_factor

    assert der.joint_speed_max_rad_s == pytest.approx(math.radians(speed_eff_deg))
    assert der.joint_speed_max_steps_s == pytest.approx(speed_eff_deg * der.steps_per_deg)
    assert der.steps_per_rad == pytest.approx(der.steps_per_deg * 180.0 / math.pi)


def _valid_dict() -> dict:
    return {
        "name": "T",
        "kind": "delta",
        "geometry": {
            "base_radius": 150.0,
            "effector_radius": 50.0,
            "upper_arm": 200.0,
            "forearm": 400.0,
            "arm_angles": [0.0, 120.0, 240.0],
        },
        "axes": [
            {"name": f"A{i+1}", "arm_angle": a, "angle_min": -20.0, "angle_max": 90.0}
            for i, a in enumerate([0.0, 120.0, 240.0])
        ],
        "transmission": {
            "motor_steps_per_rev": 200,
            "microsteps": 8,
            "gear_ratio_in": 11,
            "gear_ratio_out": 115,
        },
        "limits": {
            "joint_speed_max": 300.0,
            "joint_accel_max": 2000.0,
            "cartesian_speed_max": 500.0,
            "cartesian_accel_max": 3000.0,
            "safety_factor": 0.9,
        },
        "workspace": {"radius": 120.0, "z_min": -500.0, "z_max": -380.0, "angle_margin": 3.0},
        "planner": {"sample_period_ms": 5.0, "corner_tolerance": 1.0, "min_segment_steps": 1},
        "io": {"port": "COM5", "baudrate": 250000, "timeout_s": 1.0, "buffer_slots": 32},
    }


@pytest.mark.parametrize(
    "mutate, expect",
    [
        (lambda d: d["geometry"].update(forearm=100.0), "forearm"),
        (lambda d: d["geometry"].update(effector_radius=200.0), "effector_radius"),
        (lambda d: d["geometry"].update(arm_angles=[0.0, 180.0]), "3 bras"),
        (lambda d: d["transmission"].update(gear_ratio_out=5), "gear_ratio_out"),
        (lambda d: d["transmission"].update(microsteps=3), "microsteps"),
        (lambda d: d["axes"][0].update(angle_min=90.0, angle_max=-20.0), "inversee"),
        (lambda d: d["axes"][0].update(angle_min=0.0, angle_max=5.0), "debattement"),
        (lambda d: d["limits"].update(safety_factor=1.5), "safety_factor"),
        (lambda d: d["planner"].update(sample_period_ms=0.1), "sample_period_ms"),
        (lambda d: d["workspace"].update(z_min=0.0, z_max=-100.0), "z_min"),
        (lambda d: d.update(axes=d["axes"][:2]), "3 axes"),
        (lambda d: d["axes"][1].update(arm_angle=45.0), "arm_angles"),
        (lambda d: d.update(vitesse_max=12), "vitesse_max"),  # champ inconnu
    ],
)
def test_invalid_configs_are_rejected(mutate, expect):
    """Chaque erreur de saisie plausible doit etre attrapee, avec un
    message qui contient de quoi la localiser."""
    data = _valid_dict()
    mutate(data)
    with pytest.raises(Exception) as exc:
        RobotConfig.model_validate(data)
    assert expect.lower() in str(exc.value).lower()


def test_missing_file_message():
    with pytest.raises(ConfigError, match="introuvable"):
        load_config(CONFIGS / "n_existe_pas.yaml")


def test_delta_without_geometry_is_rejected():
    data = _valid_dict()
    del data["geometry"]
    with pytest.raises(Exception, match="geometry"):
        RobotConfig.model_validate(data)
