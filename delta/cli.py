"""
Ligne de commande.

Point d'entree unique du projet, pour eviter d'avoir dix scripts qui se
ressemblent. A ce stade, deux sous-commandes :

    delta check configs/delta_v1.yaml
    delta torque configs/delta_v1.yaml [--payload 0.3]

Les autres (plan, sim, run, home, jog) arriveront avec les modules
correspondants.
"""

from __future__ import annotations

import argparse
import sys

import numpy as np

from .config import ConfigError, load_config


def _rule(title: str = "", width: int = 62) -> str:
    if not title:
        return "-" * width
    return f"--- {title} " + "-" * max(0, width - len(title) - 5)


def cmd_check(args: argparse.Namespace) -> int:
    """Valide une configuration et affiche les valeurs derivees."""
    try:
        cfg, der = load_config(args.config)
    except ConfigError as exc:
        print(f"\nCONFIGURATION INVALIDE\n{exc}\n", file=sys.stderr)
        return 1

    print(f"\n{cfg.name}  (revision {cfg.revision}, kind={cfg.kind})")
    print(_rule("valeurs derivees"))
    for label, value in der.summary_rows():
        print(f"  {label:.<38} {value}")

    print(_rule("limites articulaires"))
    lim = cfg.limits
    print(f"  vitesse max ........................... {lim.joint_speed_max:.1f} deg/s"
          f"  ({lim.joint_speed_max / 6.0:.1f} RPM sortie)")
    print(f"  acceleration max ...................... {lim.joint_accel_max:.1f} deg/s2")
    print(f"  facteur de securite ................... {lim.safety_factor:.2f}")
    for axis in cfg.axes:
        print(f"  {axis.name} : butees [{axis.angle_min:+.1f} ; {axis.angle_max:+.1f}] deg"
              f"   sens {axis.direction:+d}   offset home {axis.home_offset:+.1f} deg")

    if cfg.kind != "delta":
        print(_rule())
        print("  (pas de geometrie delta : validation de l'espace de travail ignoree)\n")
        return 0

    # Import tardif : seul le cas delta a besoin de la cinematique.
    from .kinematics import DeltaKinematics, suggest_fix, validate_workspace

    kin = DeltaKinematics(cfg, der)

    print(_rule("espace de travail"))
    ws = cfg.workspace
    print(f"  cylindre rayon {ws.radius:.0f} mm, Z de {ws.z_min:.0f} a {ws.z_max:.0f} mm")
    print(f"  marge angulaire conservee sous les butees : {ws.angle_margin:.1f} deg")

    bad = validate_workspace(kin)
    if bad:
        print(f"\n  ECHEC : l'espace de travail declare n'est pas entierement atteignable.")
        for report in bad:
            print(f"    - {report.describe()}")
        print(suggest_fix(kin, bad))
        print()
        return 1

    # Un repere utile : la marge la plus faible sur tout le volume.
    from .kinematics import check_point, cylinder_samples

    pts = cylinder_samples(kin)
    margins = np.array([check_point(kin, p).margin_deg for p in pts])
    tightest = int(np.argmin(margins))
    print(f"  OK - tout le volume est atteignable ({len(pts)} points testes)")
    print(f"  point le plus juste : {check_point(kin, pts[tightest]).describe()}")

    print(_rule("verification IK -> FK"))
    err = _roundtrip_error(kin, pts)
    print(f"  ecart max sur {len(pts)} points : {err:.2e} mm")
    if err > 1e-6:
        print("  ATTENTION : ecart anormalement eleve, la cinematique est suspecte.")
        return 1

    print()
    return 0


def cmd_torque(args: argparse.Namespace) -> int:
    """Bilan de couple par axe (tache 1.8)."""
    try:
        cfg, der = load_config(args.config)
    except ConfigError as exc:
        print(f"\nCONFIGURATION INVALIDE\n{exc}\n", file=sys.stderr)
        return 1

    if cfg.kind != "delta":
        print("le bilan de couple ne s'applique qu'a une configuration delta", file=sys.stderr)
        return 1
    if cfg.masses is None:
        print(f"{args.config} : bloc 'masses' absent, requis pour le bilan de couple",
              file=sys.stderr)
        return 1

    from .dynamics import worst_case_scan
    from .kinematics import DeltaKinematics, cylinder_samples

    masses = cfg.masses
    if args.payload is not None:
        masses = masses.model_copy(update={"payload": args.payload})

    kin = DeltaKinematics(cfg, der)
    pts = cylinder_samples(kin, n_radial=5, n_theta=12, n_z=5)

    worst, results = worst_case_scan(
        kin,
        masses,
        pts,
        cartesian_accel=cfg.limits.cartesian_accel_max,
        joint_accel_rad_s2=der.joint_accel_max_rad_s2,
    )

    print(f"\nBilan de couple - {cfg.name}")
    print(_rule("hypotheses"))
    print(f"  masses : bras {masses.upper_arm:.3f} kg | avant-bras {masses.forearm_pair:.3f} kg"
          f" | plateau {masses.platform:.3f} kg | charge {masses.payload:.3f} kg")
    print(f"  acceleration cartesienne testee ....... {cfg.limits.cartesian_accel_max:.0f} mm/s2")
    print(f"  acceleration articulaire testee ....... {cfg.limits.joint_accel_max:.0f} deg/s2"
          f"  (x{cfg.limits.safety_factor:.2f})")
    print(f"  reduction {der.gear_ratio:.3f} : 1, rendement {cfg.transmission.efficiency:.2f}")
    print(f"  {len(results)} cas evalues ({len(pts)} poses x 6 directions)")

    if worst is None:
        print("\n  aucune pose evaluable\n", file=sys.stderr)
        return 1

    print(_rule("pire cas"))
    x, y, z = worst.point
    print(f"  pose ({x:+.0f} ; {y:+.0f} ; {z:+.0f}) mm"
          f"   angles [{worst.thetas_deg[0]:+.1f} {worst.thetas_deg[1]:+.1f}"
          f" {worst.thetas_deg[2]:+.1f}] deg")
    print()
    print("        axe |  plateau   plateau  |   bras     bras    |   TOTAL   MOTEUR")
    print("            |  statique  dynam.   |  statique  dynam.  |   (N.m)   (N.m)")
    print("  " + "-" * 68)
    for i, axis in enumerate(cfg.axes):
        print(f"  {axis.name:>9} | {worst.platform_static[i]:+8.3f}  {worst.platform_dynamic[i]:+8.3f}"
              f"  | {worst.arm_static[i]:+8.3f}  {worst.arm_dynamic[i]:+8.3f}"
              f"  | {worst.total[i]:+7.3f}  {worst.motor[i]:+7.3f}")

    peak = worst.motor_peak
    print(_rule("conclusion"))
    print(f"  couple moteur maximal requis .......... {peak:.3f} N.m ({peak * 1000:.0f} mN.m)")
    print(f"  avec 50 % de marge .................... {peak * 1.5:.3f} N.m")
    print()
    print("  Rappel : modele a parametres localises, masses ESTIMEES tant que la")
    print("  CAO n'existe pas. A refaire avec les masses reelles (voir delta/dynamics/torque.py).")
    print()
    return 0


def _roundtrip_error(kin, points) -> float:
    """Ecart max entre p et FK(IK(p)) sur un ensemble de points."""
    thetas = kin.inverse(points)
    recon = kin.forward(thetas)
    ok = np.all(np.isfinite(recon), axis=1) & np.all(np.isfinite(thetas), axis=1)
    if not np.any(ok):
        return float("nan")
    return float(np.max(np.linalg.norm(recon[ok] - points[ok], axis=1)))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="delta", description="Robot delta - outillage")
    sub = parser.add_subparsers(dest="command", required=True)

    p_check = sub.add_parser("check", help="valide une configuration")
    p_check.add_argument("config", help="chemin du fichier YAML")
    p_check.set_defaults(func=cmd_check)

    p_torque = sub.add_parser("torque", help="bilan de couple par axe (tache 1.8)")
    p_torque.add_argument("config", help="chemin du fichier YAML")
    p_torque.add_argument("--payload", type=float, default=None,
                          help="remplace la charge utile de la config, en kg")
    p_torque.set_defaults(func=cmd_torque)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
