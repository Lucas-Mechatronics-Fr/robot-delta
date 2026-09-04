"""
Simulation de l'arithmetique ENTIERE de `Firmware/segment_3axes`.

POURQUOI CE SCRIPT EXISTE

Le croquis se COMPILE sur ce poste (l'IDE Arduino embarque un
`arduino-cli`, voir firmware/README.md) -- mais compiler ne dit rien de
ce qui casse vraiment dans un generateur de pas : l'arithmetique
entiere. Ce script la rejoue, a la virgule pres, avec les memes
largeurs d'entiers, sur des trajectoires reelles produites par
`motion/stepgen.py`.

Ce n'est pas un simulateur de moteur, et surtout PAS un simulateur
d'ordonnancement : il ne dit rien du decrochage, de l'inertie, ni du
temps que met vraiment une interruption a s'executer. Il repond a
quatre questions, et seulement a celles-la :

  1. Un segment depose-t-il EXACTEMENT les pas qu'il annonce ?
  2. La somme des intervalles vaut-elle EXACTEMENT sa duree ?
  3. Un intermediaire deborde-t-il un uint16 ou un uint32 quelque part ?
  4. Les axes non dominants sont-ils repartis regulierement, ou
     partent-ils en paquets ?

Les trois premieres sont des questions de justesse : une reponse fausse
donne une trajectoire fausse, silencieusement. La quatrieme est une
question de qualite : le Bresenham garantit le COMPTE des pas, pas leur
regularite, et un axe qui avance par a-coups s'entend.

Usage :
    python tools/sim_segment_firmware.py configs/delta_v1.yaml
    python tools/sim_segment_firmware.py configs/delta_v1.yaml --speed 0.3
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from delta.config import ConfigError, load_config          # noqa: E402
from delta.kinematics import DeltaKinematics               # noqa: E402
from delta.motion import (                                 # noqa: E402
    PlanningError,
    StepProgram,
    plan_waypoints,
    to_steps,
)

# --- Constantes recopiees du croquis ------------------------------
#
# Elles sont MIROIR. Si l'une d'elles change dans le .ino sans changer
# ici, ce script valide un firmware qui n'existe pas -- exactement le
# defaut que la garde de `jog_console.py` a deja rencontre.
BUFFER_SLOTS = 32
STOP_RATE_STEPS_S = 627
TIMER_MAX_US = 30_000
TIMER_FLOOR_US = 4
SEGMENT_DURATION_MIN_US = 1_000

UINT16_MAX = 0xFFFF
UINT32_MAX = 0xFFFF_FFFF

# Cout estime d'un passage dans l'interruption, en us. Prologue et
# epilogue d'une ISR en C sur AVR (sauvegarde des registres), plus le
# Bresenham sur trois axes, plus l'impulsion de 3 us. C'est une
# ESTIMATION, pas une mesure -- elle ne sert qu'a signaler les
# intervalles ou le budget devient inconfortable.
ISR_COST_US = 20


class Overflow(Exception):
    """Un intermediaire est sorti de la largeur declaree dans le .ino."""


def _u16(value: int, what: str) -> int:
    if not 0 <= value <= UINT16_MAX:
        raise Overflow(f"{what} = {value} ne tient pas dans un uint16")
    return value


def _u32(value: int, what: str) -> int:
    if not 0 <= value <= UINT32_MAX:
        raise Overflow(f"{what} = {value} ne tient pas dans un uint32")
    return value


@dataclass
class SegmentReport:
    index: int
    deltas: tuple[int, ...]
    duration_us: int
    steps_emitted: tuple[int, ...]
    elapsed_us: int
    ticks: int
    min_interval_us: int
    max_interval_us: int
    last_fast: bool
    worst_lag_steps: float


@dataclass
class SimReport:
    segments: list[SegmentReport] = field(default_factory=list)
    final_position: tuple[int, ...] = (0, 0, 0)
    total_us: int = 0
    timer_chunks: int = 0
    floored_intervals: int = 0
    isr_calls: int = 0        # passages dans l'interruption
    pulses: int = 0           # impulsions emises, tous axes confondus

    @property
    def min_interval_us(self) -> int:
        moving = [s.min_interval_us for s in self.segments if s.ticks]
        return min(moving) if moving else 0

    @property
    def worst_lag_steps(self) -> float:
        return max((s.worst_lag_steps for s in self.segments), default=0.0)


def simulate(program: StepProgram) -> SimReport:
    """Rejoue le generateur de pas du croquis, segment par segment.

    Chaque bloc correspond a une fonction du .ino ; les noms de
    variables sont les memes exprès, pour qu'une divergence se voie a
    la lecture cote a cote.
    """
    report = SimReport()
    position = list(program.start_steps)
    n_axes = len(position)
    clock_us = 0

    for index, seg in enumerate(program.segments):
        if seg.duration_us < SEGMENT_DURATION_MIN_US:
            raise Overflow(
                f"segment {index} : duree {seg.duration_us} us sous le "
                f"minimum de {SEGMENT_DURATION_MIN_US} us, le firmware "
                "repondrait NAK BAD_PARAM"
            )

        # --- loadNext() -------------------------------------------
        cur_abs = [abs(int(d)) for d in seg.deltas[:n_axes]]
        cur_dir = [1 if int(d) >= 0 else -1 for d in seg.deltas[:n_axes]]
        cur_n = max(cur_abs)
        for value in cur_abs:
            _u16(value, f"segment {index} : |d| (int16 dans la trame)")

        # lastFast : curN * 1e6 > STOP_RATE * dur, sans division.
        if cur_n > 4294:
            last_fast = True
        else:
            left = _u32(cur_n * 1_000_000, f"segment {index} : curN * 1e6")
            right = _u32(
                STOP_RATE_STEPS_S * seg.duration_us,
                f"segment {index} : STOP_RATE * dur",
            )
            last_fast = left > right

        emitted = [0] * n_axes
        intervals: list[int] = []
        worst_lag = 0.0

        if cur_n == 0:
            # --- segment d'attente : curIdleWait ------------------
            elapsed = _schedule(seg.duration_us, report)
            clock_us += elapsed
            report.segments.append(
                SegmentReport(
                    index=index,
                    deltas=tuple(int(d) for d in seg.deltas[:n_axes]),
                    duration_us=seg.duration_us,
                    steps_emitted=tuple(emitted),
                    elapsed_us=elapsed,
                    ticks=0,
                    min_interval_us=0,
                    max_interval_us=0,
                    last_fast=last_fast,
                    worst_lag_steps=0.0,
                )
            )
            continue

        cur_base = _u16(seg.duration_us // cur_n, f"segment {index} : curBase")
        cur_rem = _u16(seg.duration_us % cur_n, f"segment {index} : curRem")
        cur_terr = 0
        cur_err = [0] * n_axes

        elapsed = 0
        for tick in range(1, cur_n + 1):
            # --- nextInterval() : Bresenham sur le TEMPS ----------
            interval = cur_base
            cur_terr = _u16(cur_terr + cur_rem, f"segment {index} : curTErr")
            if cur_terr >= cur_n:
                cur_terr -= cur_n
                interval += 1
            intervals.append(interval)
            elapsed += _schedule(interval, report)

            # --- l'ISR elle-meme : Bresenham sur les AXES ---------
            report.isr_calls += 1
            for i in range(n_axes):
                cur_err[i] = _u16(
                    cur_err[i] + cur_abs[i], f"segment {index} : curErr[{i}]"
                )
                if cur_err[i] >= cur_n:
                    cur_err[i] -= cur_n
                    emitted[i] += 1
                    report.pulses += 1
                    position[i] += cur_dir[i]

            # Regularite : ou en serait l'axe i s'il etait reparti
            # parfaitement, contre ou il en est vraiment ?
            for i in range(n_axes):
                ideal = cur_abs[i] * tick / cur_n
                worst_lag = max(worst_lag, abs(emitted[i] - ideal))

        clock_us += elapsed
        report.segments.append(
            SegmentReport(
                index=index,
                deltas=tuple(int(d) for d in seg.deltas[:n_axes]),
                duration_us=seg.duration_us,
                steps_emitted=tuple(e * d for e, d in zip(emitted, cur_dir)),
                elapsed_us=elapsed,
                ticks=cur_n,
                min_interval_us=min(intervals),
                max_interval_us=max(intervals),
                last_fast=last_fast,
                worst_lag_steps=worst_lag,
            )
        )

    report.final_position = tuple(position)
    report.total_us = clock_us
    return report


def _schedule(us: int, report: SimReport) -> int:
    """armTimer() : decoupage des longues attentes, plancher des courtes.

    Rend la duree REELLEMENT attendue, qui peut differer de celle
    demandee quand le plancher joue -- c'est precisement le cas qu'on
    veut voir apparaitre dans le rapport plutot que de le decouvrir sur
    la machine.
    """
    remaining = us
    waited = 0
    while remaining > TIMER_MAX_US:
        remaining -= TIMER_MAX_US
        waited += TIMER_MAX_US
        report.timer_chunks += 1
    if remaining < TIMER_FLOOR_US:
        report.floored_intervals += 1
        remaining = TIMER_FLOOR_US
    _u16(remaining * 2 - 1, "OCR1A")
    return waited + remaining


# ------------------------------------------------------------------
#  Verifications
# ------------------------------------------------------------------
def check(
    program: StepProgram,
    report: SimReport,
    complete: bool = True,
) -> list[str]:
    """Rend la liste des anomalies. Vide = le firmware est juste.

    `complete` dit si le programme est une trajectoire ENTIERE,
    planifiee de l'arret a l'arret. Le controle du dernier segment
    n'a de sens que dans ce cas : sur un fragment choisi a la main,
    finir vite est normal et ne prouve rien.
    """
    problems: list[str] = []

    for seg, rep in zip(program.segments, report.segments):
        if rep.steps_emitted != tuple(int(d) for d in seg.deltas):
            problems.append(
                f"segment {rep.index} : {rep.steps_emitted} pas emis pour "
                f"{tuple(int(d) for d in seg.deltas)} demandes"
            )
        if rep.elapsed_us != rep.duration_us:
            problems.append(
                f"segment {rep.index} : {rep.elapsed_us} us ecoules pour "
                f"{rep.duration_us} us annonces"
            )

    if report.final_position != program.end_steps:
        problems.append(
            f"position finale {report.final_position} au lieu de "
            f"{program.end_steps}"
        )

    planned_us = sum(s.duration_us for s in program.segments)
    if report.total_us != planned_us:
        problems.append(
            f"duree totale {report.total_us} us au lieu de {planned_us} us"
        )

    # Le dernier segment doit lire « a l'arret », sinon toute
    # trajectoire complete finirait sur une fausse alerte d'assechement.
    if complete and report.segments and report.segments[-1].last_fast:
        last = report.segments[-1]
        rate = max(abs(d) for d in last.deltas) * 1e6 / last.duration_us
        problems.append(
            f"le dernier segment lit {rate:.0f} pas/s, au-dessus du seuil "
            f"de {STOP_RATE_STEPS_S} pas/s : le firmware conclurait a un "
            "assechement de buffer a la fin de CHAQUE trajectoire"
        )

    return problems


def selftest() -> int:
    """Segments choisis a la main, pour les chemins qu'une trajectoire
    reelle n'emprunte pas.

    Le pick-and-place de reference ne produit ni segment d'attente ni
    intervalle de plus de 30 ms : ces deux branches du croquis ne
    seraient donc jamais verifiees par une simulation de trajectoire.
    Ce sont pourtant celles ou une erreur se cache le mieux -- elles ne
    se declenchent qu'un jour, sur une trajectoire un peu differente.
    """
    from delta.motion import StepSegment

    cas: list[tuple[str, list[StepSegment]]] = [
        (
            "segment d'attente seul (aucun pas, 60 ms : deux echeances)",
            [StepSegment((0, 0, 0), 60_000)],
        ),
        (
            "attente maximale (65 535 us, la borne du uint16)",
            [StepSegment((0, 0, 0), 65_535)],
        ),
        (
            "un seul pas sur un seul axe",
            [StepSegment((1, 0, 0), 5_000)],
        ),
        (
            "trois axes premiers entre eux (Bresenham a plein regime)",
            [StepSegment((70, 31, 17), 5_000)],
        ),
        (
            "duree non divisible par le nombre de pas (report du reste)",
            [StepSegment((7, 0, 0), 5_003)],
        ),
        (
            "axes en sens opposes",
            [StepSegment((-40, 25, -3), 5_000)],
        ),
        (
            "duree minimale avec beaucoup de pas (intervalles courts)",
            [StepSegment((70, 70, 70), 1_000)],
        ),
        (
            "attente puis mouvement puis attente",
            [
                StepSegment((0, 0, 0), 40_000),
                StepSegment((12, -5, 3), 5_000),
                StepSegment((0, 0, 0), 12_000),
            ],
        ),
    ]

    echecs = 0
    for nom, segments in cas:
        total = [0, 0, 0]
        for seg in segments:
            for i, d in enumerate(seg.deltas):
                total[i] += d
        program = StepProgram(
            segments=segments,
            start_steps=(0, 0, 0),
            end_steps=tuple(total),
            config_revision="selftest",
        )
        try:
            report = simulate(program)
            problems = check(program, report, complete=False)
        except Overflow as exc:
            problems = [f"debordement : {exc}"]
            report = None

        if problems:
            echecs += 1
            print(f"  ECHEC  {nom}")
            for line in problems:
                print(f"           - {line}")
        else:
            detail = ""
            if report is not None:
                detail = (f"dt {report.min_interval_us} us, "
                          f"decoupes {report.timer_chunks}, "
                          f"plancher {report.floored_intervals}")
            print(f"  ok     {nom}    ({detail})")

    print()
    if echecs:
        print(f"{echecs} cas en echec.\n")
        return 1
    print(f"{len(cas)} cas, aucun echec.\n")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="sim_segment_firmware",
        description="rejoue l'arithmetique entiere de Firmware/segment_3axes",
    )
    parser.add_argument("config", nargs="?", help="chemin du fichier YAML")
    parser.add_argument(
        "--selftest", action="store_true",
        help="segments choisis a la main (attentes, restes de division, "
             "bornes des entiers) plutot qu'une trajectoire planifiee",
    )
    parser.add_argument(
        "--waypoints",
        default=None,
        help="points de passage « x,y,z ; ... » en mm (defaut : le "
             "pick-and-place de reference de la CLI)",
    )
    parser.add_argument(
        "--speed", type=float, default=1.0, metavar="0..1",
        help="multiplicateur global de vitesse, comme `delta run --speed`",
    )
    parser.add_argument(
        "--verbose", action="store_true",
        help="detail segment par segment",
    )
    args = parser.parse_args(argv)

    if args.selftest:
        print("\nCas limites du generateur de pas\n")
        return selftest()

    if not args.config:
        parser.error("il faut un fichier de configuration, ou --selftest")

    try:
        cfg, der = load_config(args.config)
    except ConfigError as exc:
        print(f"\nCONFIGURATION INVALIDE\n{exc}\n", file=sys.stderr)
        return 1

    from delta.cli import DEFAULT_WAYPOINTS, _parse_waypoints

    try:
        waypoints = _parse_waypoints(args.waypoints or DEFAULT_WAYPOINTS)
    except ValueError as exc:
        print(f"\n--waypoints invalide : {exc}\n", file=sys.stderr)
        return 1

    kin = DeltaKinematics(cfg, der)
    try:
        result = plan_waypoints(kin, waypoints, cfg, der)
        program = to_steps(result.trajectory, cfg, der, speed=args.speed)
    except PlanningError as exc:
        print(f"\nPLANIFICATION IMPOSSIBLE\n  {exc}\n", file=sys.stderr)
        return 1

    # --- la valeur miroir est-elle encore d'accord avec la config ? ---
    #
    # STOP_RATE_STEPS_S est recopie a la main dans le .ino : il ne peut
    # PAS suivre un reglage de `joint_speed_max` ou de `safety_factor`.
    # Le jour ou l'un des deux bouge, le firmware continue de trancher
    # « fin propre ou assechement ? » sur un seuil perime, sans que rien
    # ne le signale -- exactement le piege deja rencontre avec la garde
    # de `jog_console.py`, qui recopie la rampe du croquis.
    attendu = round(0.05 * der.joint_speed_max_steps_s)
    if attendu != STOP_RATE_STEPS_S:
        print("\n  *** SEUIL PERIME ***")
        print(f"  Firmware/segment_3axes  STOP_RATE_STEPS_S = {STOP_RATE_STEPS_S} pas/s")
        print(f"  cette config en demande                    {attendu} pas/s")
        print(f"  ({cfg.limits.joint_speed_max:g} deg/s x "
              f"{cfg.limits.safety_factor:g} x {der.steps_per_deg:.4f} pas/deg, "
              "dont 5 %)")
        print("  A corriger dans le .ino, dans ce script, dans fake.py et")
        print("  dans la doc 09 -- les quatre, jamais un seul.")

    print(f"\nTrajectoire : {program.n_segments} segment(s), "
          f"{program.duration:.3f} s a --speed {args.speed:g}")
    print(f"  {program.start_steps} -> {program.end_steps} pas\n")

    try:
        report = simulate(program)
    except Overflow as exc:
        print(f"DEBORDEMENT\n  {exc}\n", file=sys.stderr)
        return 1

    if args.verbose:
        print(f"  {'seg':>4}  {'pas (d1,d2,d3)':>20}  {'us':>7}  "
              f"{'ticks':>6}  {'dt min':>7}  {'dt max':>7}  {'retard':>7}")
        for rep in report.segments:
            deltas = ",".join(f"{d:+d}" for d in rep.deltas)
            print(f"  {rep.index:>4}  {deltas:>20}  {rep.duration_us:>7}  "
                  f"{rep.ticks:>6}  {rep.min_interval_us:>7}  "
                  f"{rep.max_interval_us:>7}  {rep.worst_lag_steps:>7.2f}")
        print()

    problems = check(program, report)

    print("Justesse")
    print(f"  pas deposes .................. {'exacts' if not problems else 'VOIR CI-DESSOUS'}")
    print(f"  position finale .............. {report.final_position}")
    print(f"  duree cumulee ................ {report.total_us / 1e6:.6f} s")

    # Cadence de pointe, a confronter a ce que la MACHINE a demontre.
    #
    # Au 2026-09-03, le delta assemble tient 13 900 pas/s sur les trois
    # axes menes de front (jog_3axes 0.6) : `joint_speed_max: 300` est
    # valide sur la machine reelle, plus seulement au banc 1 axe. Le
    # plafond de ~6 000 pas/s mesure les seances precedentes etait un
    # artefact d'ordonnancement du firmware, pas une limite physique --
    # ne pas le ressortir.
    dt_min = report.min_interval_us
    if dt_min:
        pointe = 1e6 / dt_min
        print("\nCadence de pointe (axe dominant)")
        print(f"  {pointe:,.0f} pas/s  =  {pointe / der.steps_per_deg:.0f} deg/s")
        print(f"  plafond de la config ......... "
              f"{der.joint_speed_max_steps_s:,.0f} pas/s "
              f"({cfg.limits.joint_speed_max * cfg.limits.safety_factor:.0f} deg/s)")

    print("\nBudget de l'interruption")
    print(f"  intervalle le plus court ..... {dt_min} us")
    if dt_min:
        charge = 100.0 * ISR_COST_US / dt_min
        print(f"  cout estime d'une ISR ........ {ISR_COST_US} us "
              f"({charge:.0f} % de l'intervalle le plus court)")
        print(f"  reste pour la liaison serie .. {dt_min - ISR_COST_US} us "
              "au pire")

    print(f"  attentes decoupees (>30 ms) .. {report.timer_chunks}")
    print(f"  intervalles au plancher (4 us) {report.floored_intervals}")

    # LA variable du diagnostic du 2026-09-03 : ce qui a fait sauter la
    # 0.5 du jog n'etait pas la cadence par axe mais le TOTAL
    # d'impulsions par seconde -- un axe seul a 12 545 pas/s etait
    # parfait, trois axes a la meme cadence sautaient. Seuil vers
    # 20 000 imp/s.
    #
    # Ici la comparaison n'est pas directe, et c'est tout l'interet de
    # l'architecture : le cout est paye par PASSAGE D'INTERRUPTION, pas
    # par impulsion. Les trois axes dus partent dans UNE ecriture de
    # PORTD, donc un tick a trois impulsions coute le meme prix qu'un
    # tick a une seule. C'est le taux d'ISR qu'il faut confronter au
    # budget, pas le taux d'impulsions.
    if report.total_us:
        secondes = report.total_us / 1e6
        isr_hz = report.isr_calls / secondes
        imp_hz = report.pulses / secondes
        print("\nCharge, au sens du diagnostic du 2026-09-03")
        print(f"  impulsions emises ............ {report.pulses:,} "
              f"({imp_hz:,.0f}/s en moyenne)")
        print(f"  passages d'interruption ...... {report.isr_calls:,} "
              f"({isr_hz:,.0f}/s en moyenne)")
        if dt_min:
            print(f"  taux d'ISR de POINTE ......... {1e6 / dt_min:,.0f}/s")
        print("  (une ISR emet jusqu'a 3 impulsions en une ecriture de")
        print("   PORTD : c'est le taux d'ISR qui coute, pas celui des")
        print("   impulsions -- l'inverse du jog de la 0.5)")

    print("\n  Ce que ce script ne verra JAMAIS : la GIGUE.")
    print("  Il rejoue l'arithmetique, pas l'ordonnancement reel. Une")
    print("  duree totale exacte ne prouve rien sur la regularite des")
    print("  intervalles -- c'est precisement ce qui a masque la panne")
    print("  du jog 0.5 pendant une seance entiere. Seul le materiel")
    print("  tranchera.")

    print("\nRegularite du Bresenham")
    print(f"  ecart max a la repartition ... {report.worst_lag_steps:.2f} pas")

    if problems:
        print("\nANOMALIES")
        for line in problems:
            print(f"  - {line}")
        print()
        return 1

    print("\nAucune anomalie. L'arithmetique du croquis est juste sur "
          "cette trajectoire.\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
