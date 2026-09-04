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
from .limits import LimitCurve, PlanningError
from .timing import plan_profile
from .trajectory import Trajectory

#: Bornes de `duration_us` dans la trame SEGMENT (doc 05).
DURATION_MIN_US = 1_000
DURATION_MAX_US = 65_535

#: Fraction de `joint_accel_max` utilisee par defaut pour un mouvement
#: d'approche. PAS 1.0, pour deux raisons :
#:
#: 1. `joint_accel_max` est la valeur mesuree juste SOUS le decrochage
#:    moteur en charge (doc 07, Q2 -- 9 000 deg/s2, banc 1 axe). Un
#:    mouvement de confort n'a aucune raison de la cotoyer comme le
#:    fait un essai de caracterisation : les trajectoires planifiees
#:    normalement (to_steps(), bridees par cartesian_accel_max) n'en
#:    consomment jamais plus de ~20 % sur le pick-and-place de
#:    reference.
#: 2. Consequence technique du point 1 : a pleine acceleration, la
#:    decroissance de vitesse en fin de mouvement va plus vite que
#:    `sample_period_ms`, donc le DERNIER segment garde une cadence
#:    moyenne trop elevee pour que le firmware distingue une fin de
#:    trajectoire propre d'un assechement de buffer (le meme piege que
#:    to_steps() a du corriger, doc 08 etape 4 -- sauf que la ici
#:    aucune fusion de segment ne peut compenser une rampe simplement
#:    trop courte).
APPROACH_ACCEL_FRACTION = 0.25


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

    def step_span(self) -> tuple[tuple[int, ...], tuple[int, ...]]:
        """Position en pas la plus BASSE et la plus HAUTE de chaque axe.

        Sur toute la trajectoire, pas seulement aux deux bouts : un
        chemin peut passer sous une butee et revenir, et les extremites
        n'en diraient rien.
        """
        pos = list(self.start_steps)
        bas = list(self.start_steps)
        haut = list(self.start_steps)
        for seg in self.segments:
            for i, d in enumerate(seg.deltas):
                pos[i] += d
                bas[i] = min(bas[i], pos[i])
                haut[i] = max(haut[i], pos[i])
        return tuple(bas), tuple(haut)


def joint_steps(thetas: np.ndarray, der: Derived) -> np.ndarray:
    """Angles absolus (rad) -> positions absolues en pas. (M, N) int64.

    Le seul endroit du projet ou `direction` et `home_offset`
    interviennent. En amont, tout est en angles physiques ; en aval, tout
    est en pas comptes depuis l'origine machine.
    """
    relative = np.asarray(thetas, dtype=float) - der.home_offset_rad
    return np.rint(relative * der.steps_per_rad * der.direction).astype(np.int64)


def joint_step_limits(der: Derived) -> tuple[np.ndarray, np.ndarray]:
    """Butees articulaires -> (pas_min, pas_max) absolus, par axe.

    Passe deliberement par `joint_steps` au lieu de refaire la
    conversion : les butees et les trajectoires DOIVENT compter les pas
    de la meme facon. Deux conversions separees finiraient par diverger,
    et la garde protegerait alors un repere pendant que le mouvement en
    suivrait un autre -- une panne qui ne se voit qu'en cassant quelque
    chose.

    `direction = -1` inverse le sens du comptage, donc echange les deux
    butees. D'ou le min/max explicite plutot qu'un ordre suppose.
    """
    bounds = joint_steps(
        np.vstack([der.angle_min_rad, der.angle_max_rad]), der
    )
    return bounds.min(axis=0), bounds.max(axis=0)


def check_step_limits(
    program: StepProgram, cfg: RobotConfig, der: Derived
) -> list[str]:
    """Verifie qu'un programme reste dans les butees. Rend les depassements.

    POURQUOI CETTE GARDE EXISTE ALORS QUE LE PLANIFICATEUR A DEJA
    VERIFIE LE VOLUME DE TRAVAIL

    Elle ne verifie pas la meme chose, et pas dans la meme unite. Le
    planificateur travaille en angles, sur les POINTS DE PASSAGE, avec
    la marge `workspace.angle_margin`. Ici on compte les PAS -- ceux-la
    memes que le firmware comptera -- sur TOUTE la trajectoire, arrondis
    de coins compris, et on les compare aux butees dures `angle_min` /
    `angle_max`.

    Trois choses passent le premier controle et pas celui-ci : un
    arrondi de coin qui deborde entre deux points pourtant valides, un
    reglage change en direct depuis le viewer (marge reduite, volume
    elargi), et une conversion en pas qui ne dirait pas la meme chose
    que la conversion en angles. C'est le dernier controle avant que des
    increments partent sur le port, et le seul qui parle la langue du
    firmware.

    Ce qu'elle ne peut PAS rattraper, et qu'il ne faut pas lui preter :
    un zero declare au mauvais endroit. Les pas d'un programme se
    comptent dans le repere de la configuration ; si l'operateur pose
    l'origine avec les bras ailleurs que sur leurs reperes, les memes
    nombres designent un autre endroit physique, et rien ici ne le voit.
    Seul l'oeil, au moment de poser le zero, protege de ca.

    Rend une liste de lignes lisibles, vide si tout passe. Une liste
    plutot qu'une exception : l'appelant decide s'il refuse (viewer,
    console) ou s'il force, et il affiche le detail tel quel.
    """
    bas, haut = program.step_span()
    step_min, step_max = joint_step_limits(der)
    lignes = []
    for i in range(len(bas)):
        if bas[i] < step_min[i] or haut[i] > step_max[i]:
            lignes.append(
                f"{cfg.axes[i].name} parcourt "
                f"{steps_to_deg(bas[i], i, der):+.2f} a "
                f"{steps_to_deg(haut[i], i, der):+.2f} deg "
                f"(butees {cfg.axes[i].angle_min:+.1f} / "
                f"{cfg.axes[i].angle_max:+.1f})"
            )
    return lignes


def steps_to_deg(steps: float, axis: int, der: Derived) -> float:
    """Position en pas -> angle physique en degres, pour l'affichage.

    Reciproque exacte de `joint_steps` sur un axe. Sert aux messages
    d'erreur : « 5 200 pas » ne dit rien, « 112 deg pour une butee a
    90 » se comprend sans calculer.
    """
    rad = (
        der.home_offset_rad[axis]
        + steps / (der.steps_per_rad * der.direction[axis])
    )
    return float(np.rad2deg(rad))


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


def approach_program(
    current_steps: tuple[int, ...],
    target_steps: tuple[int, ...],
    cfg: RobotConfig,
    der: Derived,
    speed: float = 1.0,
    accel_fraction: float = APPROACH_ACCEL_FRACTION,
) -> StepProgram:
    """Mouvement d'approche : amene les axes, ENSEMBLE, vers `target_steps`.

    C'est ce qu'il manque a `client.run()` (doc 08, etape 4) : il refuse
    de demarrer si le robot n'est pas exactement au point de depart du
    programme, et jog() ne bouge qu'un axe a la fois. Enchainer 3 jog
    independants deplacerait les bras l'un apres l'autre -- exactement
    le risque deja identifie pour le homing simultane (doc 05) : le
    plateau, lie aux trois bras, peut se retrouver force au-dela du
    debattement normal des rotules le temps que les axes en retard
    rattrapent les autres.

    A la difference de `to_steps()`, il n'y a ici ni chemin cartesien ni
    cinematique inverse : c'est un mouvement ARTICULAIRE point-a-point,
    une droite dans l'espace des pas parcourue par tous les axes en
    meme temps, chacun au prorata de la distance qu'il doit parcourir.
    Le profil de vitesse reutilise `plan_profile()` de `timing.py` --
    elle ne travaille que sur des tableaux (s, sigma_max, accel_max),
    sans rien savoir de la geometrie delta, donc elle vaut aussi bien
    pour cette droite en pas que pour un chemin cartesien.

    Decision assumee (2026-08-12) : la vitesse de croisiere n'est PAS
    bridee comme l'acceleration -- `joint_speed_max_steps_s` est deja
    la vitesse de FONCTIONNEMENT validee (tache 3.9, aucune perte de
    pas en usage soutenu a 50 RPM), pas une valeur mesuree au bord de
    la rupture comme `joint_accel_max`. Rien ne justifie de rouler plus
    lentement qu'ailleurs sur le robot pour ce mouvement precis. Ne pas
    reintroduire un plafond ici sans une raison nouvelle.
    """
    if not 0.0 < speed <= 1.0:
        raise PlanningError(
            f"speed = {speed} : le multiplicateur doit etre dans ]0 ; 1]. "
            "Au-dela de 1, on executerait plus vite que ce que le "
            "planificateur a valide."
        )
    if len(current_steps) != len(target_steps):
        raise PlanningError(
            f"{len(current_steps)} axe(s) en position courante, "
            f"{len(target_steps)} en cible : nombre d'axes incoherent"
        )
    if not 0.0 < accel_fraction <= 1.0:
        raise PlanningError(
            f"accel_fraction = {accel_fraction} : doit etre dans ]0 ; 1]"
        )

    current = np.asarray(current_steps, dtype=np.int64)
    target = np.asarray(target_steps, dtype=np.int64)
    delta = target - current
    distance = int(np.max(np.abs(delta)))

    if distance == 0:
        return StepProgram(
            segments=[], start_steps=current_steps, end_steps=target_steps,
            config_revision=cfg.revision,
        )

    n = int(np.clip(distance, 2, 1000))
    s = np.linspace(0.0, float(distance), n)
    n_axes = len(current_steps)
    limits = LimitCurve(
        s=s,
        sigma_max=np.full(n, der.joint_speed_max_steps_s),
        accel_max=np.full(n, der.joint_accel_max_steps_s2 * accel_fraction),
        binding=np.zeros(n, dtype=int),
        g=np.zeros((n, n_axes)),
    )
    profile = plan_profile(limits)
    if profile.duration <= 0.0:
        raise PlanningError("duree nulle : rien a envoyer")  # pragma: no cover

    dt = cfg.planner.sample_period_ms / 1000.0
    times = np.arange(0.0, profile.duration, dt)
    if len(times) == 0 or times[-1] < profile.duration - 1e-12:
        times = np.append(times, profile.duration)

    s_t = np.interp(times, profile.t, profile.s)
    # Meme technique qu'ailleurs dans ce module : cible ABSOLUE a chaque
    # echantillon, jamais d'increment ajoute a un increment -- l'erreur
    # d'arrondi reste bornee a un demi-pas, elle ne s'accumule pas.
    fraction = s_t / distance
    targets = current[None, :] + np.rint(fraction[:, None] * delta[None, :]).astype(np.int64)
    targets[-1] = target  # verrouille l'arrivee malgre l'arrondi

    deltas = np.diff(targets, axis=0)
    durations_us = np.rint(np.diff(times) * 1e6 / speed).astype(np.int64)

    segments = _pack(deltas, durations_us, cfg.planner.min_segment_steps)
    segments = _merge_short_tail(
        segments, int(cfg.planner.sample_period_ms * 1000 / speed)
    )

    program = StepProgram(
        segments=segments,
        start_steps=current_steps,
        end_steps=target_steps,
        config_revision=cfg.revision,
    )

    expected = tuple(int(v) for v in delta)
    if program.total_steps != expected:
        raise PlanningError(  # pragma: no cover - filet, jamais atteint
            f"incoherence interne du generateur d'approche : {program.total_steps} "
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
