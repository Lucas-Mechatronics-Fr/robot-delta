"""
Mesure la robustesse du streaming serie. Point orange de la doc 06.

    python tools/bench_stream.py configs/delta_v1.yaml
    python tools/bench_stream.py configs/delta_v1.yaml --repeats 20 --charge

La question a laquelle ce script repond est la seule qui vaille avant de
brancher du materiel : **le buffer du firmware se vide-t-il, sur CE PC ?**

Le raisonnement de la doc 05 : 32 emplacements de 5 ms font 160 ms de
reserve. Windows n'est pas temps reel ; un antivirus qui se reveille,
une indexation de disque ou un ramasse-miettes peuvent bloquer un thread
bien plus longtemps que ca. Le calcul ne peut pas trancher -- seule une
mesure le peut, et elle est propre a cette machine (question Q11).

Le critere : si l'occupation minimale du buffer descend sous 50 %, il y
a un probleme a traiter AVANT d'y mettre du materiel. Sur du vrai
robot, un buffer vide veut dire une deceleration au milieu d'un
mouvement -- rattrapable, mais ca ne doit pas etre la norme.

Ce script est un OUTIL : rien dans delta/ ne l'importe. Il tourne contre
delta/robot/fake.py, donc sans aucun materiel. Ce qu'il mesure n'est pas
le firmware (qui est parfait, par construction) mais **la capacite de ce
PC a tenir la cadence** : c'est exactement la variable inconnue.
"""

from __future__ import annotations

import argparse
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from delta.cli import DEFAULT_WAYPOINTS, _parse_waypoints  # noqa: E402
from delta.config import ConfigError, load_config  # noqa: E402
from delta.kinematics import DeltaKinematics  # noqa: E402
from delta.motion import plan_waypoints, to_steps  # noqa: E402
from delta.robot import FakeRobot, RobotClient, RobotError  # noqa: E402

#: Seuil de la doc 05, en fraction du buffer.
SEUIL_OCCUPATION = 0.50


def une_passe(cfg, der, program, charge: bool = False):
    """Une execution complete contre le faux robot. Rend le RunReport."""
    robot = FakeRobot.from_config(cfg, der, homing_duration_s=0.01)
    client = RobotClient(robot, cfg)
    client.connect()
    client.motors(True)
    client.home()
    client.set_position(program.start_steps)

    parasite = _parasite(client) if charge else None
    return client.run(program, on_progress=parasite)


def _parasite(client):
    """Simule un PC occupe : une pause franche en plein mouvement.

    Ce n'est pas de la mauvaise foi. C'est exactement ce que produit un
    antivirus qui se reveille ou une pause du ramasse-miettes, et c'est
    la seule facon de savoir si la reserve de 160 ms tient. Un test qui
    ne mesure que le cas favorable ne mesure rien.
    """
    slots = client.cfg.io.buffer_slots

    def on_progress(sent: int, total: int) -> None:
        if sent == slots + total // 4:
            time.sleep(0.050)

    return on_progress


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("--waypoints", default=DEFAULT_WAYPOINTS)
    parser.add_argument("--repeats", type=int, default=10)
    parser.add_argument(
        "--charge",
        action="store_true",
        help="injecte une pause de 50 ms en plein mouvement",
    )
    args = parser.parse_args(argv)

    try:
        cfg, der = load_config(args.config)
    except ConfigError as exc:
        print(f"\nCONFIGURATION INVALIDE\n{exc}\n", file=sys.stderr)
        return 1

    kin = DeltaKinematics(cfg, der)
    traj = plan_waypoints(kin, _parse_waypoints(args.waypoints), cfg, der).trajectory
    program = to_steps(traj, cfg, der)

    print(f"\n{cfg.name}  (revision {cfg.revision})")
    print(f"  trajectoire     : {program.n_segments} segments, "
          f"{program.duration:.3f} s")
    print(f"  buffer firmware : {cfg.io.buffer_slots} emplacements "
          f"({cfg.io.buffer_slots * cfg.planner.sample_period_ms:.0f} ms de reserve)")
    print(f"  debit descendant: {program.byte_count() / program.duration:,.0f} o/s "
          f"sur {cfg.io.baudrate // 10:,} disponibles")
    print(f"  charge injectee : {'oui (pause de 50 ms)' if args.charge else 'non'}")
    print()

    occupations: list[float] = []
    ecarts: list[float] = []
    echecs = 0

    for i in range(args.repeats):
        try:
            report = une_passe(cfg, der, program, charge=args.charge)
        except RobotError as exc:
            echecs += 1
            print(f"  passe {i + 1:2d} : ECHEC -- {exc}")
            continue
        occupations.append(report.min_occupancy)
        ecarts.append(report.timing_error)
        print(
            f"  passe {i + 1:2d} : occupation min {report.min_occupancy:5.0%}  "
            f"({cfg.io.buffer_slots - report.max_free_slots:2d}/"
            f"{cfg.io.buffer_slots} emplacements)   "
            f"ecart d'horaire {report.timing_error * 1000:+6.1f} ms"
        )

    if not occupations:
        print("\nAucune passe n'a abouti.\n", file=sys.stderr)
        return 1

    pire = min(occupations)
    print()
    print(f"  occupation minimale sur {len(occupations)} passes : {pire:.0%}")
    print(f"  mediane                                : "
          f"{statistics.median(occupations):.0%}")
    print(f"  ecart d'horaire median                 : "
          f"{statistics.median(ecarts) * 1000:+.1f} ms")
    if echecs:
        print(f"  passes interrompues                    : {echecs}")
    print()

    if echecs:
        print("VERDICT : au moins une execution a ete interrompue. C'est le "
              "cas le plus grave -- sur du materiel, c'est un mouvement qui "
              "s'arrete au milieu.\n", file=sys.stderr)
        return 1
    if pire < SEUIL_OCCUPATION:
        print(f"VERDICT : le buffer descend a {pire:.0%}, sous le seuil de "
              f"{SEUIL_OCCUPATION:.0%} de la doc 05. A traiter avant d'y "
              "mettre du materiel : thread dedie au streaming, priorite de "
              "processus elevee, ou segments plus longs sur les portions a "
              "vitesse constante.\n", file=sys.stderr)
        return 1

    print(f"VERDICT : OK. Le buffer ne descend jamais sous {pire:.0%}.\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
