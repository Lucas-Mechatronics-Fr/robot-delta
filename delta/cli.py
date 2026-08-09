"""
Ligne de commande.

Point d'entree unique du projet, pour eviter d'avoir dix scripts qui se
ressemblent. A ce stade, trois sous-commandes :

    delta check  configs/delta_v1.yaml
    delta torque configs/delta_v1.yaml [--payload 0.3]
    delta plan   configs/delta_v1.yaml [--waypoints "x,y,z ; x,y,z ; ..."]

Les autres (sim, run, home, jog) arriveront avec les modules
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


# Trajectoire de reference du projet : le pick-and-place utilise depuis
# la tache 1.5, et celui sur lequel la doc 08 attend un temps de cycle.
DEFAULT_WAYPOINTS = "-60,-60,-420 ; -60,-60,-480 ; 60,60,-480 ; 60,60,-420"


def _parse_waypoints(text: str) -> np.ndarray:
    """« x,y,z ; x,y,z ; ... » -> (N, 3)."""
    pts = []
    for k, chunk in enumerate(text.split(";")):
        chunk = chunk.strip()
        if not chunk:
            continue
        parts = chunk.replace(",", " ").split()
        if len(parts) != 3:
            raise ValueError(
                f"point {k + 1} : attendu « x,y,z », recu {chunk!r}"
            )
        pts.append([float(v) for v in parts])
    if len(pts) < 2:
        raise ValueError("il faut au moins deux points de passage")
    return np.asarray(pts, dtype=float)


def cmd_plan(args: argparse.Namespace) -> int:
    """Planifie une trajectoire et donne le temps de cycle (tache 1.7)."""
    try:
        cfg, der = load_config(args.config)
    except ConfigError as exc:
        print(f"\nCONFIGURATION INVALIDE\n{exc}\n", file=sys.stderr)
        return 1

    if cfg.kind != "delta":
        print("la planification ne s'applique qu'a une configuration delta", file=sys.stderr)
        return 1

    try:
        waypoints = _parse_waypoints(args.waypoints)
    except ValueError as exc:
        print(f"\n--waypoints invalide : {exc}\n", file=sys.stderr)
        return 1

    from .kinematics import DeltaKinematics
    from .motion import PlanningError, plan_waypoints

    kin = DeltaKinematics(cfg, der)
    stop_at = set(args.stop_at or [])

    try:
        result = plan_waypoints(kin, waypoints, cfg, der, stop_at=stop_at)
    except PlanningError as exc:
        print(f"\nPLANIFICATION IMPOSSIBLE\n  {exc}\n", file=sys.stderr)
        return 1

    traj, prof, lim, path = result.trajectory, result.profile, result.limits, result.path

    print(f"\nPlanification - {cfg.name}")
    print(_rule("hypotheses"))
    print(f"  vitesse articulaire max ............... {cfg.limits.joint_speed_max:.0f} deg/s"
          f"  (x{cfg.limits.safety_factor:.2f})")
    print(f"  acceleration articulaire max .......... {cfg.limits.joint_accel_max:.0f} deg/s2"
          f"  (x{cfg.limits.safety_factor:.2f})")
    print(f"  plafonds cartesiens ................... {cfg.limits.cartesian_speed_max:.0f} mm/s"
          f" | {cfg.limits.cartesian_accel_max:.0f} mm/s2")
    print(f"  tolerance d'arrondi des coins ......... {cfg.planner.corner_tolerance:.2f} mm")
    print(f"  periode d'echantillonnage ............. {cfg.planner.sample_period_ms:.1f} ms")
    print()
    print("  ATTENTION : joint_accel_max n'a JAMAIS ete mesuree (question Q2).")
    print("  2000 deg/s2 est une valeur d'attente. Tout temps de cycle ci-dessous")
    print("  est provisoire et devra etre recalcule apres la mesure au banc 1 axe.")

    print(_rule("chemin"))
    for i, p in enumerate(waypoints):
        mark = "  [arret impose]" if i in stop_at else ""
        print(f"  P{i + 1} ({p[0]:+7.1f} ; {p[1]:+7.1f} ; {p[2]:+7.1f}){mark}")
    print(f"  -> {path}")

    print(_rule("ce qui bride"))
    s_worst, sigma_worst, cause = lim.worst
    print(f"  point le plus bridant : s = {s_worst:.1f} mm sur {path.length:.1f}"
          f"   ->  {sigma_worst:.0f} mm/s")
    print(f"  cause : {lim.binding_label(cause, cfg)}")
    codes, counts = np.unique(lim.binding, return_counts=True)
    total = len(lim.binding)
    print("  repartition de la contrainte le long du chemin :")
    for code, count in sorted(zip(codes, counts), key=lambda kv: -kv[1]):
        print(f"    {100.0 * count / total:5.1f} %  {lim.binding_label(int(code), cfg)}")

    print(_rule("resultat"))
    print(f"  TEMPS DE CYCLE ........................ {prof.duration:.3f} s")
    print(f"  longueur parcourue .................... {path.length:.1f} mm")
    print(f"  vitesse de pointe ..................... {prof.peak_speed:.0f} mm/s")
    print(f"  vitesse moyenne ....................... {prof.mean_speed:.0f} mm/s")
    print(f"  echantillons produits ................. {traj.n_samples}")

    print(_rule("verification sur les echantillons"))
    peak_v = traj.peak_joint_speed_deg()
    peak_a = traj.peak_joint_accel_deg()
    v_lim = cfg.limits.joint_speed_max
    a_lim = cfg.limits.joint_accel_max
    print(f"  vitesse articulaire de pointe ......... {peak_v:.1f} deg/s"
          f"   ({100.0 * peak_v / v_lim:.0f} % de {v_lim:.0f})")
    print(f"  acceleration articulaire de pointe .... {peak_a:.0f} deg/s2"
          f"   ({100.0 * peak_a / a_lim:.0f} % de {a_lim:.0f})")
    if peak_v > v_lim:
        print("  ECHEC : la limite de vitesse articulaire est depassee.")
        return 1

    if args.csv:
        _write_csv(args.csv, traj)
        print(f"\n  trajectoire ecrite dans {args.csv}")

    print()
    return 0


def _write_csv(path: str, traj) -> None:
    """Exporte la trajectoire echantillonnee, pour tracer ou comparer."""
    header = "t_s,x_mm,y_mm,z_mm,theta1_deg,theta2_deg,theta3_deg,speed_mm_s"
    data = np.column_stack([
        traj.times,
        traj.points,
        np.rad2deg(traj.thetas),
        traj.speeds,
    ])
    np.savetxt(path, data, delimiter=",", header=header, comments="", fmt="%.6f")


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

    p_plan = sub.add_parser("plan", help="planifie une trajectoire (tache 1.7)")
    p_plan.add_argument("config", help="chemin du fichier YAML")
    p_plan.add_argument("--waypoints", default=DEFAULT_WAYPOINTS,
                        help="points de passage « x,y,z ; x,y,z ; ... » en mm "
                             "(defaut : le pick-and-place de reference)")
    p_plan.add_argument("--stop-at", type=int, nargs="*", default=None, metavar="I",
                        help="indices (0-based) des points ou imposer un arret franc "
                             "au lieu d'un arrondi")
    p_plan.add_argument("--csv", default=None,
                        help="ecrit la trajectoire echantillonnee dans ce fichier")
    p_plan.set_defaults(func=cmd_plan)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
