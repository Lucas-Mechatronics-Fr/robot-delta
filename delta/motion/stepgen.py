"""
Angles -> pas moteur, sans derive. Tache 8.2.

Conversion evidente en apparence, avec un piege classique.

CE QU'IL NE FAUT PAS FAIRE : convertir chaque INCREMENT d'angle en un
nombre entier de pas. L'erreur d'arrondi de chaque echantillon s'ajoute
a la precedente, et sur 10 000 echantillons la position derive de
plusieurs degres.

CE QU'IL FAUT FAIRE : calculer a chaque echantillon la position ABSOLUE
cible en pas, puis prendre la difference.

    target[k] = round(angle[k] * steps_per_rad)   # position absolue
    delta[k]  = target[k] - target[k-1]           # increment a envoyer

L'erreur reste alors bornee a un demi-pas EN PERMANENCE, quelle que soit
la longueur du programme. Elle ne s'accumule jamais, parce que chaque
cible est recalculee depuis l'angle absolu.

Convention du zero (tranchee le 2026-08-09) : LE PAS 0 CORRESPOND A
L'ANGLE `home_offset` de l'axe. C'est ce qui rend coherents le compteur
du firmware apres une prise d'origine et les positions calculees ici.

Ce module ne connait PAS le protocole serie : il produit des StepSegment,
pas des trames. La regle de dependance de la doc 01 est a sens unique --
`robot` peut lire `motion`, jamais l'inverse. C'est robot/client.py qui
traduit un StepSegment en trame SEGMENT.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..config.derived import Derived
from ..config.schema import RobotConfig
from .limits import PlanningError
from .trajectory import Trajectory

#: Bornes de `duration_us` dans la trame SEGMENT (doc 05).
DURATION_MIN_US = 1_000
DURATION_MAX_US = 65_535


@dataclass(frozen=True)
class StepSegment:
    """« Avance de d pas sur chaque axe, en duration_us microsecondes. »"""

    deltas: tuple[int, ...]
    duration_us: int

    @property
    def duration_s(self) -> float:
        return self.duration_us / 1e6

    @property
    def is_idle(self) -> bool:
        return not any(self.deltas)

    @property
    def peak_rate(self) -> float:
        """Cadence de l'axe le plus rapide, en pas/s."""
        return max(abs(d) for d in self.deltas) / self.duration_s


@dataclass(frozen=True)
class StepProgram:
    """Une trajectoire traduite en pas, prete a etre envoyee.

    On garde les positions de depart et d'arrivee en pas : c'est ce qui
    permet a client.py de verifier, AVANT d'envoyer quoi que ce soit,
    que le robot est bien la ou le programme le suppose. Envoyer des
    increments a une machine qui n'est pas au bon endroit, c'est
    reproduire la trajectoire ailleurs.
    """

    segments: list[StepSegment]
    start_steps: tuple[int, ...]
    end_steps: tuple[int, ...]
    config_revision: str = "?"

    @property
    def duration(self) -> float:
        return sum(s.duration_us for s in self.segments) / 1e6

    @property
    def n_segments(self) -> int:
        return len(self.segments)

    @property
    def total_steps(self) -> tuple[int, ...]:
        """Somme algebrique des increments. Doit valoir end - start."""
        acc = np.zeros(len(self.start_steps), dtype=np.int64)
        for seg in self.segments:
            acc += np.asarray(seg.deltas, dtype=np.int64)
        return tuple(int(v) for v in acc)

    @property
    def peak_rate(self) -> float:
        return max((s.peak_rate for s in self.segments), default=0.0)

    def byte_count(self, frame_overhead: int = 5) -> int:
        """Octets qui partiront sur le port serie (13 par segment)."""
        return self.n_segments * (8 + frame_overhead)


def joint_steps(thetas: np.ndarray, der: Derived) -> np.ndarray:
    """Angles absolus (rad) -> positions absolues en pas. (M, N) int64.

    Le seul endroit du projet ou `direction` et `home_offset`
    interviennent. En amont, tout est en angles physiques ; en aval, tout
    est en pas comptes depuis l'origine machine.
    """
    relative = np.asarray(thetas, dtype=float) - der.home_offset_rad
    return np.rint(relative * der.steps_per_rad * der.direction).astype(np.int64)


def to_steps(
    traj: Trajectory,
    cfg: RobotConfig,
    der: Derived,
    speed: float = 1.0,
) -> StepProgram:
    """Trajectory -> programme de pas.

    `speed` est le multiplicateur global de la doc 01 : il etire les
    durees sans toucher aux pas. Le chemin geometrique est donc
    rigoureusement identique, seul l'horaire change -- et comme vitesses
    et accelerations diminuent toutes les deux, c'est toujours sur.

    Contrepartie a assumer : sous `speed = 1.0`, la promesse « ce que tu
    vois est ce que le robot fait » ne tient plus sur la duree. C'est
    voulu, c'est le mode de premiere mise sous tension (tache 9.1).
    """
    if not 0.0 < speed <= 1.0:
        raise PlanningError(
            f"speed = {speed} : le multiplicateur doit etre dans ]0 ; 1]. "
            "Au-dela de 1, on executerait plus vite que ce que le "
            "planificateur a valide."
        )

    targets = joint_steps(traj.thetas, der)
    if len(targets) < 2:
        raise PlanningError("trajectoire d'un seul echantillon : rien a envoyer")

    deltas = np.diff(targets, axis=0)  # (M-1, N)
    durations_us = np.rint(np.diff(traj.times) * 1e6 / speed).astype(np.int64)

    segments = _pack(deltas, durations_us, cfg.planner.min_segment_steps)
    segments = _merge_short_tail(
        segments, int(cfg.planner.sample_period_ms * 1000 / speed)
    )

    program = StepProgram(
        segments=segments,
        start_steps=tuple(int(v) for v in targets[0]),
        end_steps=tuple(int(v) for v in targets[-1]),
        config_revision=traj.config_revision,
    )

    # Filet : la fusion et le decoupage ne doivent JAMAIS perdre ni
    # inventer un pas. C'est bon marche a verifier et ca attrape la
    # totalite des erreurs d'indice de cette fonction.
    expected = tuple(int(v) for v in (targets[-1] - targets[0]))
    if program.total_steps != expected:
        raise PlanningError(  # pragma: no cover - filet, jamais atteint
            f"incoherence interne du generateur de pas : {program.total_steps} "
            f"increments cumules pour {expected} attendus"
        )
    return program


def _pack(
    deltas: np.ndarray,
    durations_us: np.ndarray,
    min_steps: int,
) -> list[StepSegment]:
    """Assemble les increments en segments envoyables.

    Trois regles, dans cet ordre :

    1. **Accumulation des echantillons trop maigres.** Un echantillon
       qui ne bouge (presque) aucun axe ne merite pas une trame : 200
       paquets par seconde qui ne font rien, c'est de la bande passante
       et du CPU firmware pour rien. C'est le role de
       `min_segment_steps`.

       Mais l'immobilite accumulee part dans **sa propre trame**, pas
       fondue dans le mouvement suivant. La doc 03 prescrivait la fusion
       avec le suivant ; ca conserve la duree totale, mais ca ETALE le
       mouvement sur l'attente qui le precede -- « attends 64 ms puis
       bouge en 5 ms » devient « bouge lentement pendant 69 ms ». Le
       robot arrive au meme endroit au meme instant, mais pas par le
       meme horaire. Une trame supplementaire par temps d'arret est un
       prix negligeable pour garder l'horaire exact.

    2. **Duree minimale.** Le dernier echantillon de `sample_trajectory`
       tombe exactement sur la fin du mouvement : l'intervalle qui le
       precede peut ne durer que quelques microsecondes. Sous
       DURATION_MIN_US, on fusionne avec le voisin -- la, il n'y a pas
       le choix, le firmware refuserait la trame.

    3. **Duree maximale.** `duration_us` est un uint16 : au-dela de
       65 535 µs il faut decouper. Le cas arrive avec un `--speed` bas
       ou apres un temps d'arret un peu long.
    """
    out: list[StepSegment] = []
    pending = np.zeros(deltas.shape[1], dtype=np.int64)
    pending_us = 0

    for step, dt in zip(deltas, durations_us):
        moves = int(np.max(np.abs(step))) >= min_steps
        if moves and pending_us >= DURATION_MIN_US and not pending.any():
            out += _split(pending, pending_us)  # l'attente, telle quelle
            pending_us = 0

        pending = pending + step
        pending_us += int(dt)

        worth_sending = (
            int(np.max(np.abs(pending))) >= min_steps and pending_us >= DURATION_MIN_US
        )
        if worth_sending:
            out += _split(pending, pending_us)
            pending = np.zeros_like(pending)
            pending_us = 0

    if pending_us > 0:
        # Reliquat de fin. S'il est trop court pour vivre seul, il
        # rejoint le dernier segment emis -- ce qui preserve exactement
        # le compte des pas et la duree totale.
        if pending_us < DURATION_MIN_US and out:
            last = out[-1]
            merged = tuple(
                int(a + b) for a, b in zip(last.deltas, (int(v) for v in pending))
            )
            out[-1] = StepSegment(merged, last.duration_us + pending_us)
        else:
            out += _split(pending, max(pending_us, DURATION_MIN_US))

    return out


def _merge_short_tail(
    segments: list[StepSegment], sample_period_us: int
) -> list[StepSegment]:
    """Absorbe le dernier segment quand il est plus court que les autres.

    `sample_trajectory` ajoute un echantillon final tombant exactement
    sur la fin du mouvement : l'intervalle qui le precede dure ce qui
    reste, souvent une fraction de periode. Emis tel quel, il porte un
    pas ou deux sur une duree tres courte -- et ressemble donc a une
    cadence elevee alors que le robot est en train de s'arreter.

    Ce n'est pas cosmetique. Le firmware se sert de la cadence du dernier
    segment execute pour distinguer une fin de trajectoire propre d'un
    assechement de buffer (doc 05). Sur le pick-and-place de reference,
    ce residu de 1 488 µs faisait lire 672 pas/s a un robot a l'arret, et
    toute trajectoire complete se terminait donc par une fausse alerte.
    """
    if len(segments) < 2 or segments[-1].duration_us >= sample_period_us:
        return segments

    tail = segments[-1]
    prev = segments[-2]
    fused = np.asarray(prev.deltas, dtype=np.int64) + np.asarray(
        tail.deltas, dtype=np.int64
    )
    return segments[:-2] + _split(fused, prev.duration_us + tail.duration_us)


def _split(deltas: np.ndarray, duration_us: int) -> list[StepSegment]:
    """Decoupe un segment trop long en morceaux envoyables.

    Le decoupage reutilise la technique de la cible absolue : chaque
    morceau vise `round(total * j / n)`, ce qui garantit que la somme des
    morceaux vaut exactement le total, sans arrondi perdu en route.
    """
    n = max(1, math.ceil(duration_us / DURATION_MAX_US))
    if n == 1:
        return [StepSegment(tuple(int(v) for v in deltas), int(duration_us))]

    out: list[StepSegment] = []
    prev_steps = np.zeros_like(deltas)
    prev_us = 0
    for j in range(1, n + 1):
        cum_steps = np.rint(deltas * (j / n)).astype(np.int64)
        cum_us = int(round(duration_us * j / n))
        out.append(
            StepSegment(
                tuple(int(v) for v in (cum_steps - prev_steps)),
                cum_us - prev_us,
            )
        )
        prev_steps, prev_us = cum_steps, cum_us
    return out
