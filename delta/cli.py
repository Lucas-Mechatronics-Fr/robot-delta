"""
Ligne de commande.

Point d'entree unique du projet, pour eviter d'avoir dix scripts qui se
ressemblent :

    delta check  configs/delta_v1.yaml
    delta torque configs/delta_v1.yaml [--payload 0.3]
    delta plan   configs/delta_v1.yaml [--waypoints "x,y,z ; x,y,z ; ..."]
    delta sim    configs/delta_v1.yaml [--port 8000] [--no-browser]
    delta home   configs/delta_v1.yaml (--port COM5 | --fake) [--axis 1]
    delta jog    configs/delta_v1.yaml (--port COM5 | --fake) --axis 1 --steps 200
    delta run    configs/delta_v1.yaml (--port COM5 | --fake) [--speed 0.1] [--approach]

`home`/`jog`/`run` parlent le protocole de la doc 05 (`delta/robot/`).
Le firmware 3 axes n'existe pas encore (phase 7 du suivi de projet) :
`--fake` substitue `delta/robot/fake.py`, ce qui permet d'eprouver ces
trois sous-commandes des aujourd'hui, sans materiel -- exactement la
logique qui a justifie l'ecriture de `fake.py` a l'etape 4 de la doc 08.
`--port` reste cable pour le jour ou le firmware existe.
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
# REDEFINI le 2026-08-10 : la geometrie a ete figee (Q8, L1 200->120 et
# L2 400->300), et l'espace de travail est passe de Z [-500 ; -380] a
# Z [-315 ; -250]. Les anciens points (-420 / -480) sont desormais hors
# du volume declare (voir REFERENCE_WAYPOINTS dans tests/test_motion.py).
DEFAULT_WAYPOINTS = "-60,-60,-260 ; -60,-60,-305 ; 60,60,-305 ; 60,60,-260"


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


def _add_link_args(parser: argparse.ArgumentParser) -> None:
    """Options communes a home/jog/run : comment joindre le robot."""
    link = parser.add_mutually_exclusive_group(required=True)
    link.add_argument("--port", default=None,
                       help="port serie reel (ex. COM5) -- necessite le firmware 3 axes")
    link.add_argument("--fake", action="store_true",
                       help="parle a delta/robot/fake.py au lieu d'un port reel")


def _open_link(args: argparse.Namespace, cfg):
    """Construit le transport (reel ou simule) demande par --port/--fake."""
    if args.fake:
        from .robot import FakeRobot
        return FakeRobot.from_config(cfg)

    from .robot import SerialTransport, TransportError
    try:
        return SerialTransport.from_config(cfg, port=args.port)
    except TransportError as exc:
        print(f"\n{exc}\n", file=sys.stderr)
        raise


def cmd_home(args: argparse.Namespace) -> int:
    """Prise d'origine (protocole de la doc 05, HOME 0x20)."""
    try:
        cfg, _der = load_config(args.config)
    except ConfigError as exc:
        print(f"\nCONFIGURATION INVALIDE\n{exc}\n", file=sys.stderr)
        return 1

    from .robot import RobotClient, RobotError

    try:
        link = _open_link(args, cfg)
    except Exception:
        return 1

    client = RobotClient(link, cfg)
    try:
        info = client.connect()
        print(f"connecte : firmware {info.firmware_major}.{info.firmware_minor}, "
              f"{info.n_axes} axe(s), buffer {info.buffer_slots}")
        client.motors(True)

        if args.sequential:
            # Recommandation de la doc 05 pour la premiere mise en
            # service : un axe a la fois. Les trois bras sont lies par
            # le plateau ; si un axe atteint son origine pendant que les
            # deux autres sont loin, la geometrie peut forcer au-dela du
            # debattement des rotules.
            for i, axis in enumerate(cfg.axes):
                print(f"  prise d'origine {axis.name} ({i + 1}/{len(cfg.axes)})...")
                client.home(axis_mask=1 << i)
        else:
            mask = 0b111 if args.axis is None else (1 << (args.axis - 1))
            client.home(axis_mask=mask)

        status = client.get_status()
        print(f"\nOK - etat {status.state.name}, position {status.position} pas\n")
        return 0
    except RobotError as exc:
        print(f"\nECHEC DE LA PRISE D'ORIGINE\n  {exc}\n", file=sys.stderr)
        return 1
    finally:
        client.close()


def cmd_jog(args: argparse.Namespace) -> int:
    """Deplacement manuel d'un axe (protocole de la doc 05, JOG 0x22)."""
    try:
        cfg, der = load_config(args.config)
    except ConfigError as exc:
        print(f"\nCONFIGURATION INVALIDE\n{exc}\n", file=sys.stderr)
        return 1

    if not 1 <= args.axis <= len(cfg.axes):
        print(f"\n--axis {args.axis} : attendu entre 1 et {len(cfg.axes)}\n", file=sys.stderr)
        return 1

    # Par defaut, prudent : 10 % de la vitesse articulaire max. C'est un
    # mouvement manuel, pas un mouvement planifie -- aucune rampe
    # d'acceleration ne le protege.
    default_rate = max(1, round(0.1 * der.joint_speed_max_steps_s))
    rate = default_rate if args.rate is None else args.rate
    if not 0 < rate <= 0xFFFF:
        print(f"\n--rate {rate} hors domaine ]0 ; 65535]\n", file=sys.stderr)
        return 1

    from .motion import joint_step_limits, steps_to_deg
    from .robot import RobotClient, RobotError

    try:
        link = _open_link(args, cfg)
    except Exception:
        return 1

    i = args.axis - 1
    step_min, step_max = joint_step_limits(der)

    client = RobotClient(link, cfg)
    try:
        client.connect()
        client.motors(True)

        # Garde de butee. Elle vit ICI et pas dans le firmware : les
        # butees sont dans la config, et les recopier dans le croquis en
        # ferait une deuxieme source de verite -- exactement ce que la
        # doc 09 interdit. Le firmware reste un executant.
        #
        # Le jog est le seul mouvement qui ne passe PAS par le
        # planificateur : `plan`/`run` valident les butees en amont,
        # lui non. Sans cette garde, il est le seul chemin du projet
        # qui peut conduire un bras dans sa butee mecanique.
        status = client.get_status()
        target = status.position[i] + args.steps

        if not step_min[i] <= target <= step_max[i] and not args.force:
            axis_name = cfg.axes[i].name
            print(
                f"\nJOG REFUSE - {axis_name} sortirait de ses butees\n"
                f"  position actuelle : {status.position[i]:+d} pas "
                f"({steps_to_deg(status.position[i], i, der):+.2f} deg)\n"
                f"  cible demandee    : {target:+d} pas "
                f"({steps_to_deg(target, i, der):+.2f} deg)\n"
                f"  butees            : {step_min[i]:+d} a {step_max[i]:+d} pas "
                f"({cfg.axes[i].angle_min:+.1f} a {cfg.axes[i].angle_max:+.1f} deg)\n"
                f"\n  Cette garde ne vaut que ce que vaut le zero : elle compte"
                f"\n  les pas depuis l'origine declaree, pas depuis la butee"
                f"\n  reelle. Si le zero a ete pose au juge, elle peut laisser"
                f"\n  passer un mouvement qui touche quand meme.\n"
                f"\n  --force passe outre (necessaire pour se degager si le"
                f"\n  zero a ete pose hors butees).\n",
                file=sys.stderr,
            )
            return 1

        client.jog(i, args.steps, rate)

        # Attendre l'arret REEL avant de fermer le port. Le firmware
        # reste en IDLE pendant le mouvement : seul le drapeau le dit.
        # Sans cette attente on afficherait un etat pris en pleine
        # course, et on fermerait le port sur un axe encore en train de
        # tourner.
        import time as _time
        from .robot import FLAG_JOG_ACTIVE
        _fin = _time.monotonic() + 30.0
        while _time.monotonic() < _fin:
            status = client.get_status()
            if not status.flags & FLAG_JOG_ACTIVE:
                break
            _time.sleep(0.01)

        status = client.get_status()
        axis_name = cfg.axes[i].name
        print(f"\nOK - {axis_name} : {args.steps:+d} pas a {rate} pas/s"
              f"\n  position {status.position} pas, etat {status.state.name}"
              f"\n  {axis_name} a {steps_to_deg(status.position[i], i, der):+.2f} deg"
              f" (butees {cfg.axes[i].angle_min:+.1f} / {cfg.axes[i].angle_max:+.1f})\n")
        return 0
    except RobotError as exc:
        print(f"\nJOG REFUSE\n  {exc}\n", file=sys.stderr)
        return 1
    finally:
        client.close()


def cmd_setzero(args: argparse.Namespace) -> int:
    """Declare la position courante comme origine (doc 05, SET_POS 0x21).

    C'est le substitut de la prise d'origine tant qu'il n'y a pas de
    fins de course : on amene les bras sur un repere physique, a la
    main ou au jog, et on decrete que c'est la l'origine.

    La repetabilite vaut alors celle du repere et de l'oeil, pas celle
    d'un capteur -- c'est tout l'objet de Q9. A refaire apres CHAQUE
    coupure des moteurs : les relacher fait tomber le plateau, et la
    doc 05 ramene alors en BOOT parce que la position n'a plus de sens.

    Les moteurs ne sont volontairement PAS mis sous tension ici : poser
    le zero suppose le plus souvent qu'on vient de bouger les bras a la
    main, donc moteurs relaches.
    """
    try:
        cfg, _der = load_config(args.config)
    except ConfigError as exc:
        print(f"\nCONFIGURATION INVALIDE\n{exc}\n", file=sys.stderr)
        return 1

    n = len(cfg.axes)
    if args.steps is None:
        steps = [0] * n
    else:
        steps = [int(s) for s in args.steps.split(",")]
        if len(steps) != n:
            print(f"\n--steps attend {n} valeurs separees par des virgules, "
                  f"{len(steps)} fournie(s)\n", file=sys.stderr)
            return 1

    from .robot import RobotClient, RobotError

    try:
        link = _open_link(args, cfg)
    except Exception:
        return 1

    client = RobotClient(link, cfg)
    try:
        info = client.connect()
        print(f"connecte : firmware {info.firmware_major}.{info.firmware_minor}, "
              f"{info.n_axes} axe(s), buffer {info.buffer_slots}")
        client.set_position(tuple(steps))
        status = client.get_status()
        print(f"\nOK - origine posee, position {status.position} pas"
              f"\n  etat {status.state.name}\n")
        return 0
    except RobotError as exc:
        print(f"\nSET_POS REFUSE\n  {exc}\n", file=sys.stderr)
        return 1
    finally:
        client.close()


def cmd_run(args: argparse.Namespace) -> int:
    """Rejoue une trajectoire planifiee sur le robot (tache 8.4)."""
    try:
        cfg, der = load_config(args.config)
    except ConfigError as exc:
        print(f"\nCONFIGURATION INVALIDE\n{exc}\n", file=sys.stderr)
        return 1

    if cfg.kind != "delta":
        print("l'execution ne s'applique qu'a une configuration delta", file=sys.stderr)
        return 1

    try:
        waypoints = _parse_waypoints(args.waypoints)
    except ValueError as exc:
        print(f"\n--waypoints invalide : {exc}\n", file=sys.stderr)
        return 1

    from .kinematics import DeltaKinematics
    from .motion import PlanningError, approach_program, plan_waypoints, to_steps
    from .robot import RobotClient, RobotError, State

    kin = DeltaKinematics(cfg, der)
    stop_at = set(args.stop_at or [])
    try:
        result = plan_waypoints(kin, waypoints, cfg, der, stop_at=stop_at)
        prog = to_steps(result.trajectory, cfg, der, speed=args.speed)
    except PlanningError as exc:
        print(f"\nPLANIFICATION IMPOSSIBLE\n  {exc}\n", file=sys.stderr)
        return 1

    print(f"\nPlanifie : {result.profile.duration:.3f} s a l'echelle 1.0"
          f" ({prog.duration:.3f} s a --speed {args.speed:g}), "
          f"{len(prog.segments)} segment(s)")
    print(f"  depart {prog.start_steps} pas -> arrivee {prog.end_steps} pas")

    try:
        link = _open_link(args, cfg)
    except Exception:
        return 1

    client = RobotClient(link, cfg)
    try:
        info = client.connect()
        print(f"connecte : firmware {info.firmware_major}.{info.firmware_minor}, "
              f"{info.n_axes} axe(s), buffer {info.buffer_slots}\n")

        def on_progress(sent: int, total: int) -> None:
            if not args.quiet and (sent == total or sent % 20 == 0):
                print(f"  {sent}/{total} segments envoyes", end="\r")

        status = client.get_status()

        if status.state is not State.READY and args.zero_here:
            # Le chemin normal vers READY est la prise d'origine. Il
            # n'existe pas ici : pas de fins de course montees (Q9), et
            # `jog_console.py` explique pourquoi le zero pose dans une
            # AUTRE session ne survit pas -- ouvrir le port fait basculer
            # DTR, donc redemarre l'Uno, donc remet la position a zero.
            #
            # Ce drapeau assume la seule chose qui reste : declarer que
            # le robot est, PHYSIQUEMENT, sur son repere d'origine. Les
            # bras doivent donc y avoir ete amenes AVANT de lancer, et
            # `--approach` fera le reste du chemin jusqu'au depart de la
            # trajectoire.
            print("--zero-here : moteurs sous tension, position courante "
                  "declaree origine (0 pas sur les 3 axes)")
            client.motors(True)
            client.set_position(tuple([0] * len(cfg.axes)))
            status = client.get_status()

        if status.state is not State.READY:
            raise RobotError(
                f"robot en {status.state.name}, il faut etre en READY pour "
                "demarrer. Sans fins de course, le seul chemin est de poser "
                "l'origine : amene les bras sur leur repere physique "
                "(`python tools/jog_console.py`), puis relance avec "
                "--zero-here."
            )
        here = tuple(status.position[: len(prog.start_steps)])
        if here != prog.start_steps:
            if not args.approach:
                raise RobotError(
                    f"le robot est en {here} pas, le programme commence a "
                    f"{prog.start_steps} pas. Relance avec --approach pour l'y "
                    "amener (mouvement synchronise sur tous les axes), ou "
                    "utilise `delta jog` toi-meme."
                )
            approach = approach_program(here, prog.start_steps, cfg, der, speed=args.speed)

            # L'approche ne doit JAMAIS aller plus vite que la
            # trajectoire qu'elle prepare.
            #
            # Sans ce bridage, --speed est un mauvais bouton unique :
            # l'approche est un point-a-point articulaire, assez long
            # pour atteindre `joint_speed_max_steps_s`, alors que la
            # trajectoire reste bridee par ses contraintes cartesiennes.
            # A --speed 0.6, la trajectoire de reference plafonne a
            # 4 329 pas/s quand l'approche monte a 7 560 -- on se ferait
            # surprendre par le mouvement qui n'est meme pas celui qu'on
            # voulait essayer.
            #
            # Ce bridage n'est PAS une garde de securite, et il ne
            # faut pas le presenter comme telle : depuis le 2026-09-03
            # la machine assemblee tient 13 900 pas/s sur les trois axes
            # menes de front, donc `joint_speed_max` est demontre et
            # l'approche a le droit d'y aller.
            #
            # C'est une garde de PREVISIBILITE, pour la mise en service.
            # Quand on tape --speed 0.3 pour y aller prudemment, on
            # attend que rien de la seance ne tourne a plus de 30 % ;
            # que le tout premier mouvement parte a 1,7 fois la pointe
            # de la trajectoire qu'on voulait essayer va contre
            # l'intention du bouton. Le jour ou la mise en service sera
            # finie, ce bridage n'aura plus de raison d'etre.
            #
            # Il vit ici et pas dans `approach_program`, dont la
            # docstring interdit a juste titre de rabaisser son plafond
            # sans raison nouvelle : la raison est propre a `run`, la
            # fonction garde son contrat general.
            if prog.peak_rate > 0.0 and approach.peak_rate > prog.peak_rate:
                facteur = prog.peak_rate / approach.peak_rate
                approach = approach_program(
                    here, prog.start_steps, cfg, der,
                    speed=max(args.speed * facteur, 1e-3),
                )
                print(f"approche bridee a la cadence de la trajectoire "
                      f"({prog.peak_rate:,.0f} pas/s)")

            print(f"approche : {here} -> {prog.start_steps} pas "
                  f"({approach.n_segments} segment(s), {approach.duration:.3f} s, "
                  f"pointe {approach.peak_rate:,.0f} pas/s)")
            client.run(approach, on_progress=on_progress)
            print("  approche terminee\n")

        report = client.run(prog, on_progress=on_progress)

        print(f"\n\nOK - {report.segments_sent} segment(s) executes en "
              f"{report.wall_duration:.3f} s (annonce {report.planned_duration:.3f} s, "
              f"ecart {report.timing_error * 1000:+.0f} ms)")
        print(f"  occupation minimale du buffer : {100.0 * report.min_occupancy:.0f} %")
        if report.crc_errors:
            print(f"  ATTENTION : {report.crc_errors} erreur(s) de CRC")
        print()
        return 0
    except RobotError as exc:
        print(f"\n\nARRET\n  {exc}\n", file=sys.stderr)
        return 1
    finally:
        client.close()


def cmd_sim(args: argparse.Namespace) -> int:
    """Ouvre le viewer 3D dans le navigateur (etape 5 de la doc 08)."""
    try:
        cfg, der = load_config(args.config)
    except ConfigError as exc:
        print(f"\nCONFIGURATION INVALIDE\n{exc}\n", file=sys.stderr)
        return 1

    if cfg.kind != "delta":
        print("le viewer ne sait afficher qu'un delta", file=sys.stderr)
        return 1

    try:
        from .server.app import VENDOR_HINT, serve, vendor_missing
    except ImportError:
        print("\nfastapi/uvicorn manquants. Installe l'extra du viewer :"
              "\n    pip install -e .[viewer]\n", file=sys.stderr)
        return 1

    if vendor_missing():
        print(f"\n{VENDOR_HINT}\n", file=sys.stderr)
        return 1

    url = f"http://{args.host}:{args.port}"
    print(f"\nViewer - {cfg.name} (revision {cfg.revision})")
    print(f"  {url}   (Ctrl-C pour arreter)\n")

    if not args.no_browser:
        # Apres le demarrage du serveur, pas avant : sinon le navigateur
        # arrive sur une porte fermee. Un fil qui attend une seconde
        # suffit, et evite de compliquer le demarrage d'uvicorn.
        import threading
        import webbrowser

        threading.Timer(1.0, lambda: webbrowser.open(url)).start()

    try:
        serve(cfg, der, host=args.host, port=args.port)
    except KeyboardInterrupt:
        pass
    print("\nviewer arrete\n")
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

    p_home = sub.add_parser("home", help="prise d'origine sur le robot (doc 05)")
    p_home.add_argument("config", help="chemin du fichier YAML")
    _add_link_args(p_home)
    p_home.add_argument("--axis", type=int, default=None, metavar="N",
                        help="ne prendre l'origine que de l'axe N (1-based) ; "
                             "par defaut, les trois ensemble")
    p_home.add_argument("--sequential", action="store_true",
                        help="prise d'origine axe par axe (recommande la doc 05 "
                             "pour la premiere mise en service)")
    p_home.set_defaults(func=cmd_home)

    p_jog = sub.add_parser("jog", help="deplacement manuel d'un axe (doc 05)")
    p_jog.add_argument("config", help="chemin du fichier YAML")
    _add_link_args(p_jog)
    p_jog.add_argument("--axis", type=int, required=True, metavar="N",
                       help="axe a deplacer, 1-based")
    p_jog.add_argument("--steps", type=int, required=True,
                       help="increment signe, en pas")
    p_jog.add_argument("--rate", type=int, default=None, metavar="PAS_S",
                       help="cadence en pas/s (defaut : 10 %% de la vitesse max)")
    p_jog.add_argument("--force", action="store_true",
                       help="passe outre la garde de butee. Necessaire pour se "
                            "degager quand le zero a ete pose hors butees ; "
                            "dangereux partout ailleurs")
    p_jog.set_defaults(func=cmd_jog)

    p_setzero = sub.add_parser("setzero",
                               help="declare la position courante comme origine "
                                    "(doc 05, SET_POS) -- a defaut de fins de course")
    p_setzero.add_argument("config", help="chemin du fichier YAML")
    _add_link_args(p_setzero)
    p_setzero.add_argument("--steps", default=None, metavar="A,B,C",
                           help="position a declarer, en pas, un entier par axe "
                                "(defaut : 0,0,0)")
    p_setzero.set_defaults(func=cmd_setzero)

    p_run = sub.add_parser("run", help="rejoue une trajectoire sur le robot (tache 8.4)")
    p_run.add_argument("config", help="chemin du fichier YAML")
    _add_link_args(p_run)
    p_run.add_argument("--waypoints", default=DEFAULT_WAYPOINTS,
                       help="points de passage « x,y,z ; x,y,z ; ... » en mm "
                            "(defaut : le pick-and-place de reference)")
    p_run.add_argument("--stop-at", type=int, nargs="*", default=None, metavar="I",
                       help="indices (0-based) des points ou imposer un arret franc")
    p_run.add_argument("--speed", type=float, default=1.0, metavar="0..1",
                       help="multiplicateur global de vitesse (tache 9.1 : "
                            "monter progressivement de 0.1 a 1.0)")
    p_run.add_argument("--zero-here", action="store_true",
                       help="alimente les moteurs et declare la position "
                            "PHYSIQUE actuelle comme origine (0 pas), a defaut "
                            "de fins de course. Les bras doivent deja etre sur "
                            "leur repere : tout ce qui suit en depend, butees "
                            "comprises")
    p_run.add_argument("--approach", action="store_true",
                       help="si le robot n'est pas au point de depart, l'y amener "
                            "d'abord par un mouvement synchronise sur tous les axes "
                            "(plutot que refuser, ou bouger un axe a la fois avec jog)")
    p_run.add_argument("--quiet", action="store_true", help="pas de barre de progression")
    p_run.set_defaults(func=cmd_run)

    p_sim = sub.add_parser("sim", help="ouvre le viewer 3D dans le navigateur")
    p_sim.add_argument("config", help="chemin du fichier YAML")
    p_sim.add_argument("--port", type=int, default=8000, metavar="N",
                       help="port HTTP (defaut 8000)")
    p_sim.add_argument("--host", default="127.0.0.1",
                       help="interface d'ecoute (defaut 127.0.0.1, donc locale)")
    p_sim.add_argument("--no-browser", action="store_true",
                       help="ne pas ouvrir le navigateur automatiquement")
    p_sim.set_defaults(func=cmd_sim)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
