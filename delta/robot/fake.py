"""
Un firmware simule, au niveau de l'octet.

Il expose la meme interface qu'un port serie (`write`, `read`,
`in_waiting`), decode les trames pour de vrai, tient un buffer de
segments qui se vide en temps reel, et respecte la machine d'etat de la
doc 05. Du point de vue de robot/client.py, il n'y a aucune difference
avec du materiel -- sauf qu'on peut lui demander de tomber en panne.

A quoi ca sert, concretement : ecrire et valider tout le controle de
flux, la machine d'etat et la gestion d'erreur AVANT que le firmware
3 axes n'existe (phase 7 non commencee), et rejouer a volonte des pannes
qu'on ne saurait pas provoquer sur commande avec du vrai materiel -- un
CRC faux, une trame perdue, un fin de course, un assechement de buffer.

Le temps vient d'une horloge injectable. En production c'est
`time.monotonic` ; dans les tests c'est `ManualClock`, ce qui rend
reproductibles a la microseconde des scenarios qui, sur une vraie
liaison, dependraient de l'ordonnanceur Windows.

CE QU'IL N'EST PAS : un simulateur de moteur pas-a-pas. Il ne modelise
ni l'inertie, ni le decrochage, ni la resonance. Il modelise le
PROTOCOLE et le CONTROLE DE FLUX. Un segment qui demande une cadence
impossible sera « execute » sans broncher ; c'est au planificateur, en
amont, de ne pas le produire, et c'est deja verifie par motion.validate().
"""

from __future__ import annotations

import struct
import time
from collections import deque
from collections.abc import Callable

from ..config.derived import Derived, derive
from ..config.schema import RobotConfig
from .protocol import (
    PAYLOAD_LEN,
    PROTOCOL_VERSION,
    SEGMENT_DURATION_MIN_US,
    Ack,
    Event,
    EventCode,
    Frame,
    FrameDecoder,
    Info,
    MsgType,
    Nak,
    NakCode,
    Segment,
    State,
    Status,
    StopMode,
    encode,
)


class ManualClock:
    """Horloge pilotee a la main, pour des tests deterministes."""

    def __init__(self, start: float = 0.0) -> None:
        self.t = start

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> float:
        self.t += dt
        return self.t


class FakeRobot:
    """Le firmware, simule. Interface d'un port serie non bloquant."""

    def __init__(
        self,
        buffer_slots: int = 32,
        n_axes: int = 3,
        clock: Callable[[], float] = time.monotonic,
        firmware_version: tuple[int, int] = (0, 1),
        protocol_version: int = PROTOCOL_VERSION,
        watchdog_s: float = 0.250,
        homing_duration_s: float = 2.0,
        stop_rate_steps_per_s: float = 200.0,
    ) -> None:
        self.buffer_slots = buffer_slots
        self.n_axes = n_axes
        self.watchdog_s = watchdog_s
        self.homing_duration_s = homing_duration_s
        self._stop_rate = stop_rate_steps_per_s
        # Seuil qui separe « fin de trajectoire propre » de « buffer
        # asseche en plein mouvement ». Voir _on_buffer_empty(). La
        # valeur pertinente depend de la machine : `from_config` la
        # calcule a 5 % de la vitesse articulaire maximale. Les 200 pas/s
        # par defaut ne servent qu'aux faux robots construits a la main.

        self._info = Info(
            protocol_version=protocol_version,
            firmware_major=firmware_version[0],
            firmware_minor=firmware_version[1],
            n_axes=n_axes,
            buffer_slots=buffer_slots,
        )

        self._clock = clock
        now = clock()
        self._last_sync = now
        self._last_rx = now

        self._state = State.BOOT
        self._motors_on = False
        self._gripper_on = False
        self._position = [0] * n_axes
        self._flags = 0

        self._rx = FrameDecoder()
        self._tx = bytearray()
        self._tx_seq = 0
        self._crc_reported = 0

        self._buffer: deque[Segment] = deque()
        self._current: Segment | None = None
        self._cur_elapsed = 0.0
        self._cur_applied = [0] * n_axes
        self._last_done: Segment | None = None
        self._seg_index = 0
        self._homing_left = 0.0

        # --- injection de pannes
        self._corrupt_tx = 0
        self._drop_tx = 0
        self._drop_rx = 0

        # --- diagnostic (ce que bench_stream.py regardera)
        self.segments_executed = 0
        self.underruns = 0
        self.naks_sent = 0
        self.watchdog_trips = 0
        self.min_buffer_used = buffer_slots
        self.is_open = True

    @classmethod
    def from_config(
        cls, cfg: RobotConfig, der: Derived | None = None, **kwargs
    ) -> FakeRobot:
        """Le faux robot decrit par une config : meme buffer, memes axes.

        Passer par la config plutot que par des constantes est ce qui
        fait que la poignee de main a un sens -- un test qui declare 32
        emplacements des deux cotes ne verifie rien.

        Le seuil d'arret est fixe a 5 % de la vitesse articulaire max
        (~630 pas/s sur delta_v1, soit 14 deg/s en sortie). En dessous,
        s'arreter net ne coute rien et ne se distingue pas d'une fin de
        rampe planifiee ; au-dessus, un buffer vide est forcement un PC
        qui n'a pas suivi -- un mouvement en regime tourne a 12 000 pas/s,
        vingt fois plus haut.
        """
        der = der if der is not None else derive(cfg)
        kwargs.setdefault("stop_rate_steps_per_s", 0.05 * der.joint_speed_max_steps_s)
        return cls(buffer_slots=cfg.io.buffer_slots, n_axes=len(cfg.axes), **kwargs)

    # ----------------------------------------------------------------
    #  Interface « port serie »
    # ----------------------------------------------------------------

    def write(self, data: bytes) -> int:
        """Octets PC -> firmware. Non bloquant, traite tout de suite."""
        self._sync()
        self._last_rx = self._clock()

        frames = self._rx.feed(data)

        # Une erreur de CRC en reception est un evenement, pas un NAK :
        # la trame etant abimee, son SEQ n'est pas fiable et on ne saurait
        # pas quoi mettre dedans.
        if self._rx.crc_errors > self._crc_reported:
            n = self._rx.crc_errors - self._crc_reported
            self._crc_reported = self._rx.crc_errors
            self._emit(EventCode.CRC_ERROR, min(n, 255))

        for frame in frames:
            if self._drop_rx > 0:
                self._drop_rx -= 1  # trame perdue sur le fil : silence total
                continue
            self._handle(frame)

        self._note_occupancy()
        return len(data)

    def read(self, size: int = -1) -> bytes:
        """Octets firmware -> PC. Rend ce qui est disponible, sans bloquer."""
        self._sync()
        if size < 0 or size >= len(self._tx):
            out = bytes(self._tx)
            self._tx.clear()
        else:
            out = bytes(self._tx[:size])
            del self._tx[:size]
        return out

    @property
    def in_waiting(self) -> int:
        """Octets disponibles en lecture.

        Fait avancer la simulation : consulter le port, c'est laisser le
        temps passer. C'est voulu -- une boucle qui ne fait que tester
        `in_waiting` doit voir le buffer se vider.
        """
        self._sync()
        return len(self._tx)

    def reset_input_buffer(self) -> None:
        self._rx.reset()

    def reset_output_buffer(self) -> None:
        self._tx.clear()

    def close(self) -> None:
        self.is_open = False

    # ----------------------------------------------------------------
    #  Injection de pannes
    # ----------------------------------------------------------------

    def corrupt_next_tx(self, n: int = 1) -> None:
        """Abime le CRC des n prochaines trames emises.

        Le client doit les jeter et se resynchroniser sur la suivante,
        sans perdre le fil du comptage des ACK.
        """
        self._corrupt_tx += n

    def drop_next_tx(self, n: int = 1) -> None:
        """Perd les n prochaines trames emises (ACK jamais arrive).

        Le cas vicieux du controle de flux : le PC croit un emplacement
        occupe alors qu'il est libre. Le `free_slots` de l'ACK suivant
        doit recaler l'estimation toute seule.
        """
        self._drop_tx += n

    def drop_next_rx(self, n: int = 1) -> None:
        """Perd les n prochaines trames recues (segment jamais arrive)."""
        self._drop_rx += n

    def trigger_endstop(self, axis: int) -> None:
        """Fin de course touche : ALARM immediat, buffer jete (doc 05)."""
        self._sync()
        self._fault(EventCode.ENDSTOP, axis)

    def trigger_soft_limit(self, axis: int) -> None:
        """Limite logicielle d'angle franchie : meme traitement."""
        self._sync()
        self._fault(EventCode.SOFT_LIMIT, axis)

    def emit_log(self, text: str) -> None:
        """Canal texte de diagnostic, que le PC se contente d'afficher."""
        self._send(MsgType.LOG, text.encode("ascii", errors="replace")[:64])

    # ----------------------------------------------------------------
    #  Etat observable (pour les tests et bench_stream)
    # ----------------------------------------------------------------

    @property
    def state(self) -> State:
        self._sync()
        return self._state

    @property
    def position(self) -> tuple[int, ...]:
        self._sync()
        return tuple(self._position)

    @property
    def free_slots(self) -> int:
        return self.buffer_slots - len(self._buffer)

    @property
    def gripper_on(self) -> bool:
        return self._gripper_on

    @property
    def motors_on(self) -> bool:
        return self._motors_on

    @property
    def min_occupancy(self) -> float:
        """Occupation minimale du buffer, en fraction. Le chiffre a
        surveiller : sous 0,5 il y a un probleme a traiter avant d'y
        mettre du materiel (doc 05)."""
        return self.min_buffer_used / self.buffer_slots

    # ----------------------------------------------------------------
    #  Ecoulement du temps
    # ----------------------------------------------------------------

    def _sync(self) -> None:
        now = self._clock()
        dt = max(0.0, now - self._last_sync)
        self._last_sync = now

        if self._state is State.HOMING:
            self._homing_left -= dt
            if self._homing_left <= 0.0:
                self._position = [0] * self.n_axes
                self._state = State.READY
                self._emit(EventCode.HOMED, 0b111)
        elif self._state is State.RUNNING:
            self._run(dt)

        # Chien de garde : seulement en RUNNING (doc 05). A l'arret, un
        # PC silencieux n'est pas un danger.
        if self._state is State.RUNNING and now - self._last_rx > self.watchdog_s:
            self.watchdog_trips += 1
            self._fault(EventCode.WATCHDOG, 0)

        self._note_occupancy()

    def _run(self, dt: float) -> None:
        """Consomme dt secondes de buffer."""
        budget = dt
        while budget > 1e-12:
            if self._current is None:
                if not self._buffer:
                    self._on_buffer_empty()
                    return
                self._current = self._buffer.popleft()
                self._cur_elapsed = 0.0
                self._cur_applied = [0] * self.n_axes
                self._seg_index = (self._seg_index + 1) & 0xFFFF

            duration = self._current.duration_s
            slice_s = min(budget, duration - self._cur_elapsed)
            self._cur_elapsed += slice_s
            budget -= slice_s

            self._apply(self._cur_elapsed / duration)

            if self._cur_elapsed >= duration - 1e-12:
                self._last_done = self._current
                self._current = None
                self.segments_executed += 1

    def _apply(self, fraction: float) -> None:
        """Avance les axes jusqu'a `fraction` du segment courant.

        On passe par un cumul (`_cur_applied`) plutot que par un increment
        par appel : c'est le meme principe que le generateur de pas, et ca
        garantit qu'un segment de 7 pas depose exactement 7 pas, quel que
        soit le decoupage temporel des appels a _sync().
        """
        assert self._current is not None
        f = min(1.0, fraction)
        for i, delta in enumerate(self._current.deltas[: self.n_axes]):
            target = int(round(delta * f))
            self._position[i] += target - self._cur_applied[i]
            self._cur_applied[i] = target

    def _on_buffer_empty(self) -> None:
        """Buffer vide en RUNNING : fin propre, ou assechement ?

        Le firmware ne peut pas trancher par un drapeau -- la trame
        SEGMENT n'en porte pas. Il tranche par la vitesse, comme le font
        les firmwares de CNC : le planificateur termine toujours a
        l'arret, donc les derniers segments d'une trajectoire complete ne
        portent presque plus de pas. Un buffer qui se vide alors que le
        dernier segment tournait encore vite, en revanche, ne peut etre
        qu'un PC qui n'a pas suivi.

        Dans les deux cas le robot reste SUR le chemin geometrique : le
        Bresenham conserve le rapport entre les trois axes, ralentir ne
        fait que prendre du retard sur l'horaire. Aucun pas n'est perdu.
        """
        still_moving = (
            self._last_done is not None and self._last_done.peak_rate > self._stop_rate
        )
        if still_moving:
            self.underruns += 1
            self._state = State.HOLD
            self._emit(EventCode.BUFFER_UNDERRUN, 0)
        else:
            self._state = State.READY

    def _fault(self, code: EventCode, data: int) -> None:
        """Anomalie : on jette tout et on passe en ALARM.

        ALARM ne se quitte que par une prise d'origine. C'est strict a
        dessein : en boucle ouverte, des qu'un evenement anormal survient,
        la position reelle n'est plus connue avec certitude.
        """
        self._buffer.clear()
        self._current = None
        self._state = State.ALARM
        self._emit(code, data)

    def _note_occupancy(self) -> None:
        if self._state is State.RUNNING:
            self.min_buffer_used = min(self.min_buffer_used, len(self._buffer))

    # ----------------------------------------------------------------
    #  Emission
    # ----------------------------------------------------------------

    def _send(self, msg_type: MsgType, payload: bytes = b"") -> None:
        seq = self._tx_seq
        self._tx_seq = (seq + 1) & 0xFF

        # Une trame perdue consomme quand meme son SEQ : c'est justement
        # ce trou dans la numerotation qui permet au PC de s'en rendre
        # compte.
        if self._drop_tx > 0:
            self._drop_tx -= 1
            return

        data = encode(int(msg_type), seq, payload)
        if self._corrupt_tx > 0:
            self._corrupt_tx -= 1
            data = data[:-1] + bytes([data[-1] ^ 0xFF])
        self._tx.extend(data)

    def _ack(self, seq: int) -> None:
        self._send(MsgType.ACK, Ack(seq, self.free_slots, self._state).pack())

    def _nak(self, seq: int, code: NakCode) -> None:
        self.naks_sent += 1
        self._send(MsgType.NAK, Nak(seq, code).pack())

    def _emit(self, code: EventCode, data: int) -> None:
        self._send(MsgType.EVENT, Event(code, data).pack())

    def _send_status(self) -> None:
        pos = tuple(self._position) + (0,) * (3 - self.n_axes)
        self._send(
            MsgType.STATUS,
            Status(
                state=self._state,
                flags=self._flags,
                position=pos[:3],
                free_slots=self.free_slots,
                current_seg=self._seg_index,
            ).pack(),
        )

    # ----------------------------------------------------------------
    #  Traitement des commandes
    # ----------------------------------------------------------------

    def _handle(self, frame: Frame) -> None:
        t = frame.msg_type
        if t is None or t.is_response:
            self._nak(frame.seq, NakCode.UNKNOWN_TYPE)
            return

        expected = PAYLOAD_LEN[t]
        if expected is not None and len(frame.payload) != expected:
            self._nak(frame.seq, NakCode.BAD_LENGTH)
            return

        seq, data = frame.seq, frame.payload

        if t is MsgType.PING:
            self._ack(seq)
        elif t is MsgType.GET_INFO:
            self._send(MsgType.INFO, self._info.pack())
        elif t is MsgType.GET_STATUS:
            self._send_status()
        elif t is MsgType.SEGMENT:
            self._do_segment(seq, data)
        elif t is MsgType.START:
            self._do_start(seq)
        elif t is MsgType.ABORT:
            self._do_abort(seq, data[0])
        elif t is MsgType.HOLD:
            self._do_hold(seq)
        elif t is MsgType.RESUME:
            self._do_resume(seq)
        elif t is MsgType.FLUSH:
            self._do_flush(seq)
        elif t is MsgType.HOME:
            self._do_home(seq, data[0])
        elif t is MsgType.SET_POS:
            self._do_set_pos(seq, data)
        elif t is MsgType.JOG:
            self._do_jog(seq, data)
        elif t is MsgType.MOTORS:
            self._do_motors(seq, bool(data[0]))
        elif t is MsgType.GRIPPER:
            self._gripper_on = bool(data[0])
            self._ack(seq)

    def _do_segment(self, seq: int, data: bytes) -> None:
        if self._state not in (State.READY, State.RUNNING, State.HOLD):
            self._nak(seq, NakCode.BAD_STATE)
            return
        segment = Segment.unpack(data)  # longueur deja verifiee par _handle
        if segment.duration_us < SEGMENT_DURATION_MIN_US:
            self._nak(seq, NakCode.BAD_PARAM)
            return
        if len(self._buffer) >= self.buffer_slots:
            # Le refus est explicite : un debordement silencieux
            # perdrait des segments, donc deformerait la trajectoire,
            # sans que personne ne le sache.
            self._nak(seq, NakCode.BUFFER_FULL)
            return
        self._buffer.append(segment)
        self._ack(seq)

    def _do_start(self, seq: int) -> None:
        if self._state is not State.READY or not self._buffer:
            self._nak(seq, NakCode.BAD_STATE)
            return
        self._state = State.RUNNING
        self._last_done = None
        self._ack(seq)

    def _do_abort(self, seq: int, mode: int) -> None:
        if self._state not in (State.RUNNING, State.HOLD):
            self._nak(seq, NakCode.BAD_STATE)
            return
        self._buffer.clear()
        self._current = None
        if mode == int(StopMode.IMMEDIATE):
            # Couper les impulsions net a pleine vitesse : l'inertie du
            # rotor depasse le couple de maintien, des pas sont perdus
            # sans qu'on sache combien. La position devient inconnue,
            # donc ALARM.
            self._state = State.ALARM
        else:
            self._state = State.READY
        self._ack(seq)

    def _do_hold(self, seq: int) -> None:
        if self._state is not State.RUNNING:
            self._nak(seq, NakCode.BAD_STATE)
            return
        self._state = State.HOLD
        self._ack(seq)

    def _do_resume(self, seq: int) -> None:
        if self._state is not State.HOLD:
            self._nak(seq, NakCode.BAD_STATE)
            return
        self._state = State.RUNNING
        self._ack(seq)

    def _do_flush(self, seq: int) -> None:
        if self._state is State.RUNNING:
            self._nak(seq, NakCode.BAD_STATE)
            return
        self._buffer.clear()
        self._current = None
        self._ack(seq)

    def _do_home(self, seq: int, mask: int) -> None:
        if not 0 < mask <= 0b111:
            self._nak(seq, NakCode.BAD_PARAM)
            return
        if self._state not in (State.IDLE, State.READY, State.ALARM):
            self._nak(seq, NakCode.BAD_STATE)
            return
        if not self._motors_on:
            self._nak(seq, NakCode.BAD_STATE)
            return
        self._buffer.clear()
        self._current = None
        self._state = State.HOMING
        self._homing_left = self.homing_duration_s
        self._ack(seq)

    def _do_set_pos(self, seq: int, data: bytes) -> None:
        """Declare la position courante. C'est aussi une prise d'origine.

        SET_POS mene en READY quand les moteurs sont alimentes -- y
        compris depuis ALARM. Ce n'est pas un raccourci de confort :
        sans fins de course montees (Q9), HOME n'existe sur aucun
        firmware, donc READY serait inatteignable et START toujours
        refuse. Aucune trajectoire ne pourrait tourner.

        Ce que ALARM exige, c'est un re-referencement ; declarer la
        position EST le re-referencement disponible. Ce qu'on y perd
        est reel et assume : la repetabilite devient celle du repere
        physique et de l'oeil, pas celle d'un capteur.

        Aligne sur `Firmware/segment_3axes` (decision 1 de son en-tete).
        """
        if self._state is State.RUNNING:
            self._nak(seq, NakCode.BAD_STATE)
            return
        self._position = list(struct.unpack("<iii", data))[: self.n_axes]
        self._buffer.clear()
        self._current = None
        if self._motors_on:
            self._state = State.READY
        self._ack(seq)

    def _do_jog(self, seq: int, data: bytes) -> None:
        axis, steps, rate = struct.unpack("<BiH", data)
        if axis >= self.n_axes or rate == 0:
            self._nak(seq, NakCode.BAD_PARAM)
            return
        if self._state not in (State.IDLE, State.READY) or not self._motors_on:
            self._nak(seq, NakCode.BAD_STATE)
            return
        # Le jog est modelise comme instantane : ce qui est teste ici,
        # c'est le protocole et le refus dans les mauvais etats, pas la
        # duree du deplacement.
        self._position[axis] += steps
        self._ack(seq)

    def _do_motors(self, seq: int, on: bool) -> None:
        if self._state is State.RUNNING:
            self._nak(seq, NakCode.BAD_STATE)
            return
        self._motors_on = on
        if on:
            if self._state is State.BOOT:
                self._state = State.IDLE
        else:
            # Moteurs relaches : le plateau tombe, la position n'a plus
            # de sens. Retour a la case depart.
            self._buffer.clear()
            self._current = None
            self._state = State.BOOT
        self._ack(seq)
