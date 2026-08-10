"""
L'orchestrateur : connexion, prise d'origine, streaming, arret. Tache 8.3.

C'est le seul fichier du module qui sait *quoi* dire et *quand*. Il ne
sait pas encoder une trame (protocol.py) ni ouvrir un port
(transport.py), et il ignore totalement s'il parle a une carte Arduino
ou a delta/robot/fake.py -- c'est ce qui permet de l'eprouver
entierement sans materiel.

Le coeur est `run()`, qui met en oeuvre la fenetre a credit de la doc 05
et, surtout, decide quoi faire quand ca se passe mal. Trois principes,
tous les trois issus du fait qu'on travaille en BOUCLE OUVERTE :

  1. **Rien ne s'envoie sans verifier ou est le robot.** Un programme de
     pas n'est qu'une suite d'increments : execute depuis un autre point
     de depart, il reproduit fidelement la trajectoire... ailleurs.
  2. **Au moindre doute sur l'integrite du flux, on s'arrete.** Un
     segment perdu, c'est un morceau de trajectoire qui manque. Il n'y a
     pas de « on verra bien » possible : personne ne mesure la position.
  3. **On s'arrete en decelerant, jamais net.** Couper les impulsions a
     pleine vitesse fait perdre des pas sans qu'on sache combien -- la
     seule situation, en marche normale, ou la position devient
     reellement inconnue.
"""

from __future__ import annotations

import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field

from ..config.schema import RobotConfig
from ..motion.stepgen import StepProgram
from .protocol import (
    PROTOCOL_VERSION,
    Ack,
    Event,
    EventCode,
    FrameDecoder,
    Info,
    MsgType,
    Nak,
    NakCode,
    State,
    Status,
    StopMode,
    decode_payload,
    encode,
    pack_abort,
    pack_gripper,
    pack_home,
    pack_jog,
    pack_motors,
    pack_segment,
    pack_set_pos,
)


class RobotError(Exception):
    """Base de toutes les erreurs de pilotage."""


class HandshakeError(RobotError):
    """Le firmware d'en face n'est pas celui que la config decrit."""


class LinkTimeout(RobotError):
    """Le firmware ne repond plus."""


class CommandRejected(RobotError):
    """NAK : commande recue, comprise, refusee."""


class RobotFault(RobotError):
    """Le robot s'est arrete de lui-meme, ou on l'a arrete en urgence.

    Porte l'evenement d'origine quand il y en a un, pour que l'appelant
    puisse distinguer un fin de course d'un assechement de buffer sans
    analyser une chaine de caracteres.
    """

    def __init__(self, message: str, event: Event | None = None) -> None:
        super().__init__(message)
        self.event = event


#: Evenements qui mettent le robot en ALARM, en toutes circonstances.
FATAL_EVENTS = {EventCode.ENDSTOP, EventCode.SOFT_LIMIT, EventCode.WATCHDOG}

#: Evenements qui, PENDANT un mouvement, compromettent la trajectoire.
#:
#: L'assechement (0x03) laisse le robot sur le chemin, position connue :
#: rien n'est casse. Mais reprendre voudrait dire repartir d'un arret au
#: milieu d'un profil que le planificateur a calcule sans cet arret --
#: donc avec une rampe d'acceleration que `validate()` n'a jamais vue.
#: En v1 on abandonne proprement (decision du 2026-08-09).
#:
#: L'erreur de CRC (0x05) est plus severe qu'elle n'en a l'air : une
#: trame SEGMENT abimee n'entre pas dans le buffer, donc des pas
#: manquent, donc la suite du mouvement est fausse. La retransmettre ne
#: la remettrait pas au bon endroit dans une file FIFO deja avancee.
STREAM_FATAL_EVENTS = FATAL_EVENTS | {
    EventCode.BUFFER_UNDERRUN,
    EventCode.CRC_ERROR,
}

_NAK_REASONS = {
    NakCode.BAD_LENGTH: "longueur de charge utile incorrecte (desaccord de version ?)",
    NakCode.UNKNOWN_TYPE: "type de commande inconnu du firmware",
    NakCode.BUFFER_FULL: "buffer plein -- le comptage des credits du PC a derive",
    NakCode.BAD_STATE: "commande interdite dans l'etat courant",
    NakCode.BAD_PARAM: "valeur hors domaine",
}


@dataclass
class RunReport:
    """Ce qu'on a appris en executant un programme.

    `max_free_slots` est le chiffre que la doc 05 demande de surveiller,
    vu du PC : c'est l'occupation reelle du buffer telle que le firmware
    l'a annoncee, pas une estimation.
    """

    segments_sent: int = 0
    wall_duration: float = 0.0
    planned_duration: float = 0.0
    max_free_slots: int = 0
    buffer_slots: int = 0
    crc_errors: int = 0
    events: list[Event] = field(default_factory=list)

    @property
    def min_occupancy(self) -> float:
        """Le creux : la fois ou le buffer a ete le plus vide.

        C'est bien le MAXIMUM d'emplacements libres qu'il faut retenir --
        l'erreur naturelle est de garder le minimum, qui vaut zero des
        que le buffer a ete plein une fois, et qui annonce donc 100 %
        d'occupation quoi qu'il arrive.
        """
        if not self.buffer_slots:
            return 0.0
        return (self.buffer_slots - self.max_free_slots) / self.buffer_slots

    @property
    def timing_error(self) -> float:
        """Ecart entre la duree annoncee et la duree reellement mise."""
        return self.wall_duration - self.planned_duration


class RobotClient:
    """Le pilote. Duck-typing sur `link` : SerialTransport ou FakeRobot."""

    def __init__(
        self,
        link,
        cfg: RobotConfig,
        *,
        timeout_s: float | None = None,
        clock: Callable[[], float] = time.monotonic,
        poll_sleep: float = 0.0,
        keepalive_s: float = 0.100,
    ) -> None:
        self.link = link
        self.cfg = cfg
        self.timeout_s = timeout_s if timeout_s is not None else cfg.io.timeout_s
        self._clock = clock
        self._poll_sleep = poll_sleep
        self._keepalive_s = keepalive_s
        # Le chien de garde du firmware coupe a 250 ms de silence en
        # RUNNING ; on parle deux fois et demie plus souvent que ca.
        self._probe_s = cfg.planner.sample_period_ms / 1000.0
        # Periode de sonde quand le credit est epuise : un segment est
        # consomme tous les `sample_period_ms`, inutile de demander plus
        # souvent.

        self._dec = FrameDecoder()
        self._seq = 0
        self._outstanding: deque[int] = deque()
        self._segment_seqs: set[int] = set()
        self._in_flight = 0
        # Deux comptages differents, qu'il ne faut surtout pas
        # confondre : `_outstanding` suit TOUTES les trames en attente
        # d'acquittement (c'est ce qui detecte une perte), `_in_flight`
        # ne compte que les segments, seuls a occuper un emplacement de
        # buffer. Les melanger ferait croire au PC qu'un PING de sonde
        # consomme de la place, donc reduirait le credit a chaque sonde.
        self._ack_by_seq: dict[int, Ack] = {}
        self._nak_by_seq: dict[int, Nak] = {}

        self._state = State.BOOT
        self._free_slots = 0
        self._status: Status | None = None
        self._info: Info | None = None
        self._events: list[Event] = []
        self._pending_events: list[Event] = []
        # `_events` garde tout, pour le rapport. `_pending_events` ne
        # garde que ce qui n'a pas encore ete examine : sans ca, un
        # evenement fatal deja traite ferait relever une exception a
        # chaque attente ulterieure.
        self._logs: list[str] = []
        self._fault: Event | None = None
        self._lost_seqs: list[int] = []
        self._max_free_seen = 0
        self._track_occupancy = False
        self._last_tx = self._clock()

    # ----------------------------------------------------------------
    #  Etat observable
    # ----------------------------------------------------------------

    @property
    def state(self) -> State:
        return self._state

    @property
    def free_slots(self) -> int:
        return self._free_slots

    @property
    def info(self) -> Info | None:
        return self._info

    @property
    def events(self) -> list[Event]:
        return list(self._events)

    @property
    def logs(self) -> list[str]:
        return list(self._logs)

    # ----------------------------------------------------------------
    #  Connexion
    # ----------------------------------------------------------------

    def connect(self) -> Info:
        """Poignee de main. Refuse de continuer au moindre desaccord.

        Le point qui compte est la taille de buffer : une config
        declarant 64 emplacements face a un firmware qui n'en a que 16
        provoquerait un debordement SILENCIEUX -- des segments perdus,
        une trajectoire fausse, et aucun message d'erreur. C'est
        exactement le genre de panne qu'on ne diagnostique pas depuis
        les symptomes.
        """
        info = self.get_info()

        if info.protocol_version != PROTOCOL_VERSION:
            raise HandshakeError(
                f"version de protocole {info.protocol_version} cote firmware, "
                f"{PROTOCOL_VERSION} cote PC. Reflashe le firmware, ou reviens "
                "a la version correspondante du logiciel."
            )
        if info.n_axes != len(self.cfg.axes):
            raise HandshakeError(
                f"{info.n_axes} axe(s) annonce(s) par le firmware, "
                f"{len(self.cfg.axes)} declare(s) dans {self.cfg.name}."
            )
        if info.buffer_slots != self.cfg.io.buffer_slots:
            raise HandshakeError(
                f"le firmware annonce {info.buffer_slots} emplacements de buffer, "
                f"la config en declare {self.cfg.io.buffer_slots}. Corrige "
                "io.buffer_slots : une surestimation ferait deborder le buffer "
                "en silence, donc perdre des segments, donc fausser la "
                "trajectoire -- sans le moindre message d'erreur."
            )

        self._free_slots = info.buffer_slots
        return info

    def close(self) -> None:
        self.link.close()

    # ----------------------------------------------------------------
    #  Emission / reception
    # ----------------------------------------------------------------

    def _send(self, msg_type: MsgType, payload: bytes = b"", expect_ack: bool = True) -> int:
        """Envoie une commande. `expect_ack=False` pour GET_INFO et
        GET_STATUS, dont la reponse EST l'acquittement : les compter
        comme en attente les ferait passer pour perdues au premier ACK
        suivant."""
        seq = self._seq
        self._seq = (seq + 1) & 0xFF
        self.link.write(encode(int(msg_type), seq, payload))
        if expect_ack:
            self._outstanding.append(seq)
        if msg_type is MsgType.SEGMENT:
            self._segment_seqs.add(seq)
            self._in_flight += 1
        self._last_tx = self._clock()
        return seq

    def pump(self) -> None:
        """Lit tout ce qui est arrive et met l'etat a jour. Non bloquant."""
        data = self.link.read()
        if not data:
            return

        for frame in self._dec.feed(data):
            payload = decode_payload(frame)
            t = frame.msg_type

            if isinstance(payload, Ack):
                self._on_ack(payload)
            elif isinstance(payload, Nak):
                self._nak_by_seq[payload.seq] = payload
                self._drop_outstanding(payload.seq)
            elif isinstance(payload, Event):
                self._on_event(payload)
            elif isinstance(payload, Status):
                self._status = payload
                self._state = payload.state
                self._free_slots = payload.free_slots
            elif isinstance(payload, Info):
                self._info = payload
            elif t is MsgType.LOG and isinstance(payload, str):
                self._logs.append(payload)

    def _on_ack(self, ack: Ack) -> None:
        self._ack_by_seq[ack.seq] = ack
        self._state = ack.state
        self._free_slots = ack.free_slots
        # Le creux du buffer se mesure ICI, a chaque acquittement. Le
        # relever dans la boucle de streaming ne verrait que la valeur
        # du dernier ACK d'une rafale -- c'est-a-dire l'etat APRES
        # remplissage, jamais le creux qui l'a precede.
        #
        # Et seulement TANT QU'IL RESTE A ENVOYER : a la fin d'un
        # programme, le buffer se vide jusqu'a zero, c'est le
        # fonctionnement normal. Compter cette vidange ferait lire ~40 %
        # d'occupation sur une execution parfaite, et le chiffre ne
        # voudrait plus rien dire.
        if self._track_occupancy and ack.state is State.RUNNING:
            self._max_free_seen = max(self._max_free_seen, ack.free_slots)
        self._drop_outstanding(ack.seq)

    def _drop_outstanding(self, seq: int) -> None:
        """Retire un seq acquitte, et note ceux qui ont ete sautes.

        Les acquittements arrivent dans l'ordre d'emission. Un seq saute
        n'est donc pas « en retard » : la commande n'est jamais arrivee,
        ou sa reponse s'est perdue. Dans les deux cas, pendant un
        mouvement, c'est un segment manquant dans le buffer -- donc un
        morceau de trajectoire absent.
        """
        while self._outstanding:
            head = self._outstanding.popleft()
            if head in self._segment_seqs:
                self._segment_seqs.discard(head)
                self._in_flight -= 1
            if head == seq:
                return
            self._lost_seqs.append(head)

    def _on_event(self, event: Event) -> None:
        self._events.append(event)
        self._pending_events.append(event)
        # Les evenements portent des transitions d'etat que les ACK ne
        # verront pas : ils arrivent SANS qu'on ait rien demande. Sans
        # cette table, le PC croirait le robot encore en HOMING alors
        # qu'il est pret depuis longtemps.
        if event.code in FATAL_EVENTS:
            self._state = State.ALARM
            self._fault = event
        elif event.code is EventCode.BUFFER_UNDERRUN:
            self._state = State.HOLD
        elif event.code is EventCode.HOMED:
            self._state = State.READY

    # ----------------------------------------------------------------
    #  Attentes
    # ----------------------------------------------------------------

    def _wait(
        self,
        predicate: Callable[[], bool],
        what: str,
        timeout: float | None = None,
        fatal_events: set[EventCode] = FATAL_EVENTS,
    ) -> None:
        timeout = self.timeout_s if timeout is None else timeout
        deadline = self._clock() + timeout
        while True:
            self.pump()
            self._raise_if_fault(fatal_events)
            if predicate():
                return
            if self._clock() > deadline:
                raise LinkTimeout(
                    f"{what} : rien recu en {timeout:.1f} s. Le firmware "
                    "repond-il ? (etat connu du PC : "
                    f"{self._state.name})"
                )
            if self._poll_sleep:
                time.sleep(self._poll_sleep)

    def _raise_if_fault(self, codes: set[EventCode] = FATAL_EVENTS) -> None:
        """Leve si un evenement non encore examine fait partie de `codes`.

        Les evenements qui ne sont pas fatals DANS CE CONTEXTE restent en
        attente : un assechement de buffer n'est rien pour une commande
        isolee, mais interrompt un mouvement.
        """
        for i, event in enumerate(self._pending_events):
            if event.code in codes:
                del self._pending_events[i]
                self._fault = event
                raise RobotFault(_describe(event), event)

    def _command(
        self, msg_type: MsgType, payload: bytes = b"", timeout: float | None = None
    ) -> Ack:
        """Envoie et attend l'acquittement. Pour tout sauf le streaming."""
        seq = self._send(msg_type, payload)
        self._wait(
            lambda: seq in self._ack_by_seq or seq in self._nak_by_seq,
            f"acquittement de {msg_type.name}",
            timeout,
        )
        if seq in self._nak_by_seq:
            nak = self._nak_by_seq.pop(seq)
            raise CommandRejected(
                f"{msg_type.name} refuse : {_NAK_REASONS.get(nak.code, nak.code.name)} "
                f"(etat du robot : {self._state.name})"
            )
        return self._ack_by_seq.pop(seq)

    # ----------------------------------------------------------------
    #  Commandes
    # ----------------------------------------------------------------

    def ping(self) -> Ack:
        return self._command(MsgType.PING)

    def get_info(self) -> Info:
        self._info = None
        self._send(MsgType.GET_INFO, expect_ack=False)
        self._wait(lambda: self._info is not None, "reponse a GET_INFO")
        assert self._info is not None
        return self._info

    def get_status(self) -> Status:
        self._status = None
        self._send(MsgType.GET_STATUS, expect_ack=False)
        self._wait(lambda: self._status is not None, "reponse a GET_STATUS")
        assert self._status is not None
        return self._status

    def motors(self, on: bool) -> Ack:
        return self._command(MsgType.MOTORS, pack_motors(on))

    def gripper(self, on: bool) -> Ack:
        return self._command(MsgType.GRIPPER, pack_gripper(on))

    def jog(self, axis: int, steps: int, rate_steps_per_s: int) -> Ack:
        return self._command(MsgType.JOG, pack_jog(axis, steps, rate_steps_per_s))

    def set_position(self, steps: tuple[int, int, int]) -> Ack:
        return self._command(MsgType.SET_POS, pack_set_pos(*steps))

    def flush(self) -> Ack:
        return self._command(MsgType.FLUSH)

    def hold(self) -> Ack:
        return self._command(MsgType.HOLD)

    def resume(self) -> Ack:
        return self._command(MsgType.RESUME)

    def abort(self, mode: StopMode = StopMode.DECELERATE) -> Ack:
        """Arret. Par defaut en decelerant -- le seul qui garde la position.

        `StopMode.IMMEDIATE` existe pour les cas ou arreter vite prime
        sur savoir ou on est ; il met le robot en ALARM, dont on ne sort
        que par une prise d'origine.
        """
        return self._command(MsgType.ABORT, pack_abort(mode))

    def home(self, axis_mask: int = 0b111, timeout: float = 60.0) -> None:
        """Prise d'origine, et attente de sa fin.

        Recommandation de la doc 05 pour la premiere mise en service :
        referencer les axes UN PAR UN (`axis_mask` = 0b001, puis 0b010,
        puis 0b100). Les trois bras sont lies par le plateau ; si un axe
        atteint son origine alors que les deux autres sont loin, la
        geometrie peut etre contrainte au-dela du debattement des
        rotules. Le temps gagne ne vaut pas le risque d'arracher une
        rotule.
        """
        self._command(MsgType.HOME, pack_home(axis_mask))
        self._wait(
            lambda: self._state is State.READY,
            "fin de la prise d'origine",
            timeout=timeout,
        )

    # ----------------------------------------------------------------
    #  Le coeur : executer un programme
    # ----------------------------------------------------------------

    def run(
        self,
        program: StepProgram,
        on_progress: Callable[[int, int], None] | None = None,
    ) -> RunReport:
        """Envoie un programme de pas et attend la fin du mouvement.

        Fenetre a credit, comme specifie dans la doc 05 : on remplit tant
        que le firmware annonce de la place, sans jamais attendre un
        aller-retour entre deux segments. A 250 000 baud plus la latence
        USB de Windows (0,5 a 2 ms), le ping-pong viderait le buffer a
        chaque cycle.
        """
        self._check_before_run(program)
        self._pending_events.clear()
        self._max_free_seen = 0

        report = RunReport(
            planned_duration=program.duration,
            buffer_slots=self.cfg.io.buffer_slots,
        )
        segments = program.segments
        started = False
        sent = 0
        t0 = self._clock()

        try:
            while sent < len(segments) or self._outstanding or not started:
                # 1. remplir tant qu'il y a du credit
                while sent < len(segments) and self._credit() > 0:
                    seg = segments[sent]
                    self._send(MsgType.SEGMENT, pack_segment(*seg.deltas, seg.duration_us))
                    sent += 1
                    if sent == len(segments):
                        self._track_occupancy = False
                    if on_progress is not None:
                        on_progress(sent, len(segments))

                # 2. demarrer des que le buffer est amorce
                if not started and (sent == len(segments) or self._credit() <= 0):
                    self._wait(
                        lambda: not self._outstanding,
                        "acquittement des premiers segments",
                        fatal_events=STREAM_FATAL_EVENTS,
                    )
                    self._command(MsgType.START)
                    started = True
                    self._track_occupancy = sent < len(segments)
                    continue

                # 3. sonder quand le credit est epuise
                #
                # Le point que le pseudo-code de la doc 05 laisse dans
                # l'ombre : en regime etabli, le buffer est plein et tout
                # est acquitte. Plus rien n'est en vol, donc plus aucun
                # ACK n'arrive -- et `free_slots` ne vient QUE des ACK.
                # Sans sonde, le PC attendrait indefiniment une place
                # qui s'est liberee il y a longtemps. Un PING toutes les
                # `sample_period_ms` suffit : le buffer ne descend jamais
                # a plus d'un emplacement sous le plein.
                # La sonde se relance sur le TEMPS, pas sur « plus rien
                # en vol » : si une sonde se perd, attendre son
                # acquittement figerait le flux jusqu'a l'assechement --
                # avec en prime un diagnostic trompeur (« le PC n'a pas
                # suivi » alors qu'une trame s'etait perdue).
                if (
                    sent < len(segments)
                    and self._credit() <= 0
                    and self._clock() - self._last_tx >= self._probe_s
                ):
                    self._send(MsgType.PING)

                # 4. ecouter
                self.pump()
                self._raise_if_fault(STREAM_FATAL_EVENTS)
                self._check_lost_segments()

                if self._outstanding and self._clock() - t0 > self._stall_budget(program):
                    raise LinkTimeout(
                        f"{len(self._outstanding)} segment(s) sans acquittement "
                        "-- la liaison ne suit plus"
                    )

            # 4. le buffer se vide : on reste bavard, sinon le chien de
            #    garde du firmware coupe a 250 ms de silence.
            self._wait_until_done(program, report)

        except RobotFault:
            self._safe_stop()
            report.wall_duration = self._clock() - t0
            report.segments_sent = sent
            report.crc_errors = self._dec.crc_errors
            report.events = list(self._events)
            report.max_free_slots = self._max_free_seen
            raise

        report.wall_duration = self._clock() - t0
        report.segments_sent = sent
        report.crc_errors = self._dec.crc_errors
        report.events = list(self._events)
        report.max_free_slots = self._max_free_seen
        return report

    def _check_before_run(self, program: StepProgram) -> None:
        """Les trois verifications qui evitent d'executer n'importe quoi."""
        if program.config_revision != self.cfg.revision:
            raise RobotError(
                f"le programme a ete calcule pour la revision de config "
                f"'{program.config_revision}', la config chargee est en "
                f"'{self.cfg.revision}'. Recalcule la trajectoire : les pas "
                "dependent de la transmission et des butees."
            )

        status = self.get_status()
        if status.state is not State.READY:
            raise RobotError(
                f"robot en {status.state.name}, il faut etre en READY pour "
                "demarrer (une prise d'origine est-elle faite ?)"
            )

        here = status.position[: len(program.start_steps)]
        if tuple(here) != tuple(program.start_steps):
            ecart = [a - b for a, b in zip(here, program.start_steps)]
            raise RobotError(
                f"le robot est en {tuple(here)} pas, le programme commence a "
                f"{tuple(program.start_steps)} (ecart {ecart}). Un programme "
                "n'est qu'une suite d'increments : execute d'ailleurs, il "
                "reproduit la trajectoire ailleurs. Amene le robot au point "
                "de depart avant de lancer."
            )

    def _credit(self) -> int:
        """Emplacements que le PC croit libres.

        `free_slots` vient du dernier ACK, `_in_flight` compte les
        SEGMENTS envoyes depuis (et eux seuls : un PING n'occupe pas de
        place). Le firmware annonce la place REELLE dans chaque ACK, ce
        qui recale l'estimation en permanence -- y compris apres une
        trame perdue.
        """
        return self._free_slots - self._in_flight

    def _stall_budget(self, program: StepProgram) -> float:
        """Au-dela, on considere que la liaison est morte."""
        return program.duration + max(5.0, 4.0 * self.timeout_s)

    def _check_lost_segments(self) -> None:
        if not self._lost_seqs:
            return
        seqs = list(self._lost_seqs)
        self._lost_seqs.clear()
        raise RobotFault(
            f"segment(s) sans acquittement : seq {seqs}. Une trame n'est pas "
            "arrivee, ou son ACK s'est perdu -- dans les deux cas des pas "
            "manquent dans le buffer, donc la suite de la trajectoire serait "
            "fausse. On s'arrete en decelerant ; la position reste connue."
        )

    def _wait_until_done(self, program: StepProgram, report: RunReport) -> None:
        deadline = self._clock() + program.duration + max(5.0, 4.0 * self.timeout_s)
        while self._state is not State.READY:
            self.pump()
            self._raise_if_fault(STREAM_FATAL_EVENTS)

            if self._clock() - self._last_tx > self._keepalive_s:
                self._send(MsgType.PING)

            if self._clock() > deadline:
                raise LinkTimeout(
                    "le robot n'a jamais annonce la fin du mouvement "
                    f"(etat : {self._state.name})"
                )
            if self._poll_sleep:
                time.sleep(self._poll_sleep)

    def _safe_stop(self) -> None:
        """Tentative d'arret propre apres une panne. Ne leve jamais.

        On est deja dans un chemin d'erreur : echouer ici masquerait la
        vraie cause. Si le robot est en ALARM il a deja decelere seul,
        et l'ABORT sera refuse -- c'est sans importance.
        """
        try:
            self._send(MsgType.ABORT, pack_abort(StopMode.DECELERATE))
            self.pump()
        except Exception:  # pragma: no cover - dernier recours
            pass


def _describe(event: Event) -> str:
    """Message lisible pour un evenement, avec la conduite a tenir."""
    if event.code is EventCode.ENDSTOP:
        return (
            f"fin de course de l'axe {event.data} atteint : passage en ALARM. "
            "La position n'est plus certaine, il faut refaire une prise "
            "d'origine avant tout mouvement."
        )
    if event.code is EventCode.SOFT_LIMIT:
        return (
            f"limite logicielle d'angle franchie sur l'axe {event.data}. "
            "Le chemin sort du debattement declare dans la config."
        )
    if event.code is EventCode.BUFFER_UNDERRUN:
        return (
            "buffer asseche en cours de mouvement : le PC n'a pas alimente "
            "assez vite. Le robot a decelere sur le chemin, aucun pas n'est "
            "perdu et la position reste connue -- mais l'horaire n'est plus "
            "celui qui a ete planifie, donc on abandonne. Relance, et regarde "
            "l'occupation minimale du buffer avec tools/bench_stream.py."
        )
    if event.code is EventCode.CRC_ERROR:
        return (
            f"{event.data} trame(s) abimee(s) recue(s) par le firmware. "
            "Une trame SEGMENT perdue, ce sont des pas qui manquent dans le "
            "buffer : la suite du mouvement serait fausse."
        )
    if event.code is EventCode.WATCHDOG:
        return (
            "chien de garde du firmware declenche : plus aucune trame recue "
            "pendant 250 ms alors que le robot bougeait."
        )
    return f"evenement {event.code.name} (donnee {event.data})"
