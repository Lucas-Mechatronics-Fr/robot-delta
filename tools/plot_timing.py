"""
Figures de diagnostic du planificateur.

    python tools/plot_timing.py configs/delta_v1.yaml
    python tools/plot_timing.py configs/delta_v1.yaml --out figures/ --show

Trois graphes, dans l'ordre ou l'on se pose les questions :

  1. sigma_max(s) et le profil retenu -- « qu'est-ce qui bride, et ou ? »
  2. vitesses articulaires au cours du temps -- « est-on sous les 50 RPM ? »
  3. le chemin vu de dessus et de cote -- « est-ce bien la forme voulue ? »

Ce script est un OUTIL, pas une brique du logiciel : rien dans delta/ ne
l'importe, et matplotlib reste une dependance optionnelle (extra
« plots »). C'est volontaire -- le pipeline de mouvement ne doit pas
dependre d'une bibliotheque de trace.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from delta.cli import DEFAULT_WAYPOINTS, _parse_waypoints  # noqa: E402
from delta.config import load_config  # noqa: E402
from delta.kinematics import DeltaKinematics  # noqa: E402
from delta.motion import plan_waypoints  # noqa: E402


def plot_speed_limit(ax, result, cfg) -> None:
    lim, prof = result.limits, result.profile
    ax.plot(lim.s, lim.sigma_max, lw=1.0, ls=":", color="tab:red",
            label="sigma_max(s) : ce que le materiel autorise")
    ax.plot(prof.s, prof.sigma, lw=1.8, color="tab:blue",
            label="profil retenu (passe avant / arriere)")
    ax.axhline(cfg.limits.cartesian_speed_max * cfg.limits.safety_factor,
               lw=0.8, ls="--", color="gray",
               label="plafond cartesien x safety_factor")

    # Marquer le point le plus bridant : c'est l'information qu'on vient
    # chercher dans ce graphe.
    s_w, sig_w, cause = lim.worst
    ax.plot([s_w], [sig_w], "o", ms=6, color="tab:red")
    ax.annotate(f"{sig_w:.0f} mm/s\n{lim.binding_label(cause, cfg)}",
                xy=(s_w, sig_w), xytext=(8, 14), textcoords="offset points",
                fontsize=8, color="tab:red")

    ax.set_xlabel("abscisse curviligne s (mm)")
    ax.set_ylabel("vitesse d'avancement (mm/s)")
    ax.set_title("Ce qui bride le trajet")
    ax.set_ylim(bottom=0)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="lower center")


def plot_joint_speeds(ax, result, cfg) -> None:
    traj = result.trajectory
    speeds = np.rad2deg(traj.joint_speeds())
    for i, axis in enumerate(cfg.axes):
        ax.plot(traj.times, speeds[:, i], lw=1.2, label=axis.name)

    limit = cfg.limits.joint_speed_max
    ax.axhline(limit, lw=0.9, ls="--", color="tab:red")
    ax.axhline(-limit, lw=0.9, ls="--", color="tab:red")
    ax.annotate(f"limite {limit:.0f} deg/s (50 RPM, tache 3.9)",
                xy=(0.02, 0.95), xycoords="axes fraction", fontsize=8, color="tab:red")

    ax.set_xlabel("temps (s)")
    ax.set_ylabel("vitesse articulaire (deg/s)")
    ax.set_title(f"Vitesses moteur - cycle de {traj.duration:.3f} s")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)


def plot_geometry(ax_top, ax_side, result, waypoints) -> None:
    pts = result.trajectory.points
    for ax, (i, j), labels in (
        (ax_top, (0, 1), ("X (mm)", "Y (mm)")),
        (ax_side, (0, 2), ("X (mm)", "Z (mm)")),
    ):
        ax.plot(pts[:, i], pts[:, j], lw=1.4, color="tab:blue")
        ax.plot(waypoints[:, i], waypoints[:, j], "o--", ms=5, lw=0.7,
                color="tab:orange", alpha=0.8, label="points de passage")
        ax.set_xlabel(labels[0])
        ax.set_ylabel(labels[1])
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(alpha=0.3)
    ax_top.set_title("Chemin vu de dessus")
    ax_side.set_title("Chemin vu de cote")
    ax_top.legend(fontsize=8)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Figures de diagnostic du planificateur")
    parser.add_argument("config", help="chemin du fichier YAML")
    parser.add_argument("--waypoints", default=DEFAULT_WAYPOINTS)
    parser.add_argument("--out", default=None, help="dossier ou ecrire les PNG")
    parser.add_argument("--show", action="store_true", help="ouvre la fenetre matplotlib")
    args = parser.parse_args(argv)

    import matplotlib

    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    cfg, der = load_config(args.config)
    kin = DeltaKinematics(cfg, der)
    waypoints = _parse_waypoints(args.waypoints)
    result = plan_waypoints(kin, waypoints, cfg, der)

    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    plot_speed_limit(axes[0, 0], result, cfg)
    plot_joint_speeds(axes[0, 1], result, cfg)
    plot_geometry(axes[1, 0], axes[1, 1], result, waypoints)

    fig.suptitle(
        f"{cfg.name} - cycle {result.profile.duration:.3f} s "
        f"(acceleration NON MESUREE, Q2 : {cfg.limits.joint_accel_max:.0f} deg/s2)",
        fontsize=11,
    )
    fig.tight_layout()

    if args.out:
        out_dir = Path(args.out)
        out_dir.mkdir(parents=True, exist_ok=True)
        target = out_dir / "planification.png"
        fig.savefig(target, dpi=130)
        print(f"figure ecrite : {target}")
    if args.show:
        plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
