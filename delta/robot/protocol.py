"""
Encodage et decodage des trames PC <-> firmware. Tache 8.1.

Ce module ne touche AUCUN port serie, ne lit pas l'horloge, n'a aucun
etat global. Il transforme des objets en octets et des octets en objets,
point. C'est ce qui le rend testable en une milliseconde -- et c'est ce
qui permet a fake.py d'exister sans materiel (doc 01).

Format, tel que specifie dans documentations/architecture/05 :

     +------+------+------+------+-----------------+------+
     | SYNC | TYPE | SEQ  | LEN  |    PAYLOAD      | CRC8 |
     | 0xA5 | 1 o  | 1 o  | 1 o  |   LEN octets    | 1 o  |
     +------+------+------+------+-----------------+------+
       CRC-8 (polynome 0x07, init 0x00) sur TYPE+SEQ+LEN+PAYLOAD

Pas d'echappement d'octets : 0xA5 peut apparaitre dans les donnees. Le
recepteur lit LEN octets et verifie le CRC ; si le CRC echoue il se
resynchronise en cherchant le prochain 0xA5. C'est le role de
FrameDecoder, et c'est le seul endroit du projet qui a le droit de
supposer quoi que ce soit sur un flux d'octets casse.

BOUTISME : petit-boutiste partout. La doc 05 donne les offsets sans
preciser l'ordre des octets ; petit-boutiste est le natif de l'AVR, donc
le firmware pourra faire un memcpy direct dans ses structures sans
inversion, et Python n'a qu'a ecrire '<' dans ses formats struct.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum

SYNC = 0xA5
PROTOCOL_VERSION = 1

HEADER_SIZE = 4  # SYNC + TYPE + SEQ + LEN
CRC_SIZE = 1
MAX_PAYLOAD = 64
# LEN est un octet, donc 255 serait la borne naturelle. On plafonne plus
# bas : aucune trame definie ne depasse 18 octets (LOG mis a part, qu'on
# tronque), et une borne basse fait resynchroniser BEAUCOUP plus vite un
# decodeur tombe sur un faux 0xA5 -- il rejette l'en-tete au lieu
# d'attendre 255 octets qui n'arriveront jamais.

SEGMENT_DURATION_MIN_US = 1_000
SEGMENT_DURATION_MAX_US = 65_535

#: Bits du champ `flags` de STATUS.
#:
#: La doc 05 declare `drapeaux` sur 2 octets sans en enumerer un seul.
#: Le premier bit defini repond a un besoin concret : un JOG en cours
#: n'est PAS un etat de la machine d'etat (on reste en IDLE), donc rien
#: ne permettait au PC de savoir que l'axe bougeait encore. Il envoyait
#: le jog suivant trop tot et se faisait refuser par un BAD_STATE dont
#: le message -- « commande interdite dans l'etat courant (IDLE) » --
#: designait justement l'etat qui allait bien.
FLAG_JOG_ACTIVE = 0x0001


class ProtocolError(Exception):
    """Trame impossible a construire ou a interpreter."""


class MsgType(IntEnum):
    """Un seul espace de types : commandes < 0x80, reponses >= 0x80."""

    # --- PC -> firmware
    PING = 0x01
    GET_INFO = 0x02
    SEGMENT = 0x10
    START = 0x11
    ABORT = 0x12
    HOLD = 0x13
    RESUME = 0x14
    FLUSH = 0x15
    HOME = 0x20
    SET_POS = 0x21
    JOG = 0x22
    MOTORS = 0x30
    GET_STATUS = 0x31
    GRIPPER = 0x32

    # --- firmware -> PC
    ACK = 0x80
    NAK = 0x81
    STATUS = 0x82
    EVENT = 0x83
    INFO = 0x84
    LOG = 0x85

    @property
    def is_response(self) -> bool:
        return self.value >= 0x80


class State(IntEnum):
    """La machine d'etat de la doc 05. Le firmware la renvoie dans chaque
    ACK ; toute divergence avec celle du PC est une erreur."""

    BOOT = 0
    IDLE = 1
    HOMING = 2
    READY = 3
    RUNNING = 4
    HOLD = 5
    ALARM = 6


class EventCode(IntEnum):
    ENDSTOP = 0x01  # donnee = numero d'axe
    SOFT_LIMIT = 0x02  # donnee = numero d'axe
    BUFFER_UNDERRUN = 0x03  # donnee = 0, les details sont dans STATUS
    HOMED = 0x04  # donnee = masque d'axes reference
    CRC_ERROR = 0x05  # donnee = nb d'erreurs depuis le dernier EVENT
    WATCHDOG = 0x06  # donnee = 0


class NakCode(IntEnum):
    """Pourquoi une commande bien formee a ete refusee.

    Ces codes ne sont pas dans la doc 05 (qui declare le champ sans
    l'enumerer) ; ils sont definis ici et propages dans la doc.
    """

    BAD_LENGTH = 0x01  # LEN ne correspond pas au type
    UNKNOWN_TYPE = 0x02  # TYPE inconnu du firmware
    BUFFER_FULL = 0x03  # SEGMENT recu alors qu'aucun emplacement n'est libre
    BAD_STATE = 0x04  # commande interdite dans l'etat courant
    BAD_PARAM = 0x05  # valeur hors domaine (duration_us, axe, ...)


class StopMode(IntEnum):
    """Charge utile d'ABORT."""

    DECELERATE = 0  # decelere puis s'arrete sur le chemin
    IMMEDIATE = 1  # coupe net -- des pas SERONT perdus, la position devient
    # inconnue, d'ou le passage en ALARM (doc 05)


#: Longueur de charge utile attendue par type. None = variable.
PAYLOAD_LEN: dict[MsgType, int | None] = {
    MsgType.PING: 0,
    MsgType.GET_INFO: 0,
    MsgType.SEGMENT: 8,
    MsgType.START: 0,
    MsgType.ABORT: 1,
    MsgType.HOLD: 0,
    MsgType.RESUME: 0,
    MsgType.FLUSH: 0,
    MsgType.HOME: 1,
    MsgType.SET_POS: 12,
    MsgType.JOG: 7,
    MsgType.MOTORS: 1,
    MsgType.GET_STATUS: 0,
    MsgType.GRIPPER: 1,
    MsgType.ACK: 3,
    MsgType.NAK: 2,
    MsgType.STATUS: 18,
    MsgType.EVENT: 2,
    MsgType.INFO: 5,
    MsgType.LOG: None,
}


# --------------------------------------------------------------------
#  CRC-8, polynome 0x07, init 0x00, sans reflexion ni xor final
# --------------------------------------------------------------------


def _make_crc_table() -> tuple[int, ...]:
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        table.append(c)
    return tuple(table)


_CRC_TABLE = _make_crc_table()


def crc8(data: bytes) -> int:
    """CRC-8/SMBUS. Meme table que celle a mettre dans le firmware."""
    crc = 0x00
    for b in data:
        crc = _CRC_TABLE[crc ^ b]
    return crc


# --------------------------------------------------------------------
#  Trame
# --------------------------------------------------------------------


@dataclass(frozen=True)
class Frame:
    """Une trame decodee, CRC deja verifie."""

    type: int
    seq: int
    payload: bytes = b""

    @property
    def msg_type(self) -> MsgType | None:
        """Le type enumere, ou None si le pair a envoye un type inconnu.

        On ne leve pas : un type inconnu est une situation normale entre
        deux versions, et c'est au client de repondre NAK/UNKNOWN_TYPE.
        """
        try:
            return MsgType(self.type)
        except ValueError:
            return None

    def to_bytes(self) -> bytes:
        return encode(self.type, self.seq, self.payload)

    def __repr__(self) -> str:  # pragma: no cover - confort de debogage
        t = self.msg_type
        name = t.name if t is not None else f"0x{self.type:02X}"
        return f"Frame({name}, seq={self.seq}, payload={self.payload.hex(' ')})"


def encode(msg_type: int, seq: int, payload: bytes = b"") -> bytes:
    """Objet -> octets. Verifie ce que le firmware ne pourra plus verifier."""
    if not 0 <= msg_type <= 0xFF:
        raise ProtocolError(f"type hors domaine : {msg_type}")
    if not 0 <= seq <= 0xFF:
        raise ProtocolError(f"seq hors domaine : {seq} (0..255)")
    if len(payload) > MAX_PAYLOAD:
        raise ProtocolError(
            f"charge utile de {len(payload)} octets > {MAX_PAYLOAD} : "
            "au-dela, le decodeur d'en face ne saurait plus se resynchroniser"
            " raisonnablement"
        )

    expected = PAYLOAD_LEN.get(MsgType(msg_type)) if msg_type in _KNOWN else None
    if expected is not None and len(payload) != expected:
        raise ProtocolError(
            f"{MsgType(msg_type).name} attend {expected} octets de charge utile, "
            f"{len(payload)} fourni(s)"
        )

    body = bytes([msg_type, seq, len(payload)]) + payload
    return bytes([SYNC]) + body + bytes([crc8(body)])


_KNOWN = {int(t) for t in MsgType}


# --------------------------------------------------------------------
#  Decodeur incremental
# --------------------------------------------------------------------


class FrameDecoder:
    """Octets -> trames, sur un flux qui peut etre coupe ou abime.

    Nourri par morceaux quelconques (`feed`), il rend les trames
    completes et valides. Une trame dont le CRC echoue est jetee, et la
    recherche repart a l'octet SUIVANT le 0xA5 fautif -- surtout pas au
    debut de la trame, sinon un faux 0xA5 en charge utile ferait boucler
    le decodeur sur lui-meme.

    Les compteurs ne sont pas du decor : ils sont ce que
    tools/bench_stream.py regarde, et ce qui distingue « la liaison est
    bruitee » de « le firmware repond n'importe quoi ».
    """

    def __init__(self, max_payload: int = MAX_PAYLOAD) -> None:
        self._buf = bytearray()
        self._max_payload = max_payload
        self.crc_errors = 0
        self.skipped_bytes = 0
        self.frames_decoded = 0

    def feed(self, data: bytes) -> list[Frame]:
        """Ajoute des octets et rend toutes les trames desormais completes."""
        self._buf.extend(data)
        frames: list[Frame] = []

        while True:
            start = self._buf.find(SYNC)
            if start < 0:
                # Rien d'exploitable : on ne garde pas des octets qui ne
                # pourront jamais commencer une trame.
                self.skipped_bytes += len(self._buf)
                self._buf.clear()
                break
            if start > 0:
                self.skipped_bytes += start
                del self._buf[:start]

            if len(self._buf) < HEADER_SIZE:
                break  # en-tete incomplet, on attend la suite

            msg_type = self._buf[1]
            seq = self._buf[2]
            length = self._buf[3]

            if length > self._max_payload:
                # Ce 0xA5 n'etait pas un debut de trame.
                self._resync()
                continue

            total = HEADER_SIZE + length + CRC_SIZE
            if len(self._buf) < total:
                break  # trame incomplete, on attend la suite

            body = bytes(self._buf[1 : total - CRC_SIZE])
            if crc8(body) != self._buf[total - CRC_SIZE]:
                self.crc_errors += 1
                self._resync()
                continue

            frames.append(Frame(msg_type, seq, bytes(body[3:])))
            self.frames_decoded += 1
            del self._buf[:total]

        return frames

    def _resync(self) -> None:
        """Jette l'octet de synchro courant et repart au 0xA5 suivant."""
        self.skipped_bytes += 1
        del self._buf[:1]

    @property
    def pending(self) -> int:
        """Octets gardes en attente d'une trame complete."""
        return len(self._buf)

    def reset(self) -> None:
        self._buf.clear()


# --------------------------------------------------------------------
#  Charges utiles
# --------------------------------------------------------------------


@dataclass(frozen=True)
class Segment:
    """La seule trame qui circule en volume : 200 par seconde.

    « Execute d_axis1/2/3 pas, repartis uniformement, en duration_us
    microsecondes. » Le firmware interpole par un Bresenham 3D sur un
    timer unique ; il n'y a AUCUNE notion de vitesse ni de rampe dans ce
    message -- elles sont deja dans la suite des durees.
    """

    deltas: tuple[int, int, int]
    duration_us: int

    _FMT = "<hhhH"

    def pack(self) -> bytes:
        if len(self.deltas) != 3:
            raise ProtocolError(f"3 axes attendus, {len(self.deltas)} fourni(s)")
        for i, d in enumerate(self.deltas, start=1):
            if not -32_768 <= d <= 32_767:
                raise ProtocolError(
                    f"axe {i} : {d} pas ne tient pas dans un int16. Avec "
                    "sample_period_ms = 5 et la vitesse max, un segment fait au "
                    "plus ~70 pas : une telle valeur signale une erreur en amont."
                )
        if not SEGMENT_DURATION_MIN_US <= self.duration_us <= SEGMENT_DURATION_MAX_US:
            raise ProtocolError(
                f"duration_us = {self.duration_us} hors domaine "
                f"[{SEGMENT_DURATION_MIN_US} ; {SEGMENT_DURATION_MAX_US}]"
            )
        return struct.pack(self._FMT, *self.deltas, self.duration_us)

    @classmethod
    def unpack(cls, payload: bytes) -> Segment:
        d1, d2, d3, dur = struct.unpack(cls._FMT, payload)
        return cls(deltas=(d1, d2, d3), duration_us=dur)

    @property
    def duration_s(self) -> float:
        return self.duration_us / 1e6

    @property
    def peak_rate(self) -> float:
        """Cadence de l'axe le plus rapide, en pas/s.

        Sert au firmware simule a distinguer une fin de trajectoire (le
        planificateur termine a l'arret, donc les derniers segments ne
        portent presque plus de pas) d'un assechement de buffer en pleine
        vitesse. Voir fake.py.
        """
        return max(abs(d) for d in self.deltas) / self.duration_s


@dataclass(frozen=True)
class Ack:
    """Reponse a toute commande acceptee. 3 octets."""

    seq: int
    free_slots: int
    state: State

    _FMT = "<BBB"

    def pack(self) -> bytes:
        return struct.pack(self._FMT, self.seq, self.free_slots, int(self.state))

    @classmethod
    def unpack(cls, payload: bytes) -> Ack:
        seq, free, state = struct.unpack(cls._FMT, payload)
        return cls(seq=seq, free_slots=free, state=State(state))


@dataclass(frozen=True)
class Nak:
    """Commande bien formee mais refusee. 2 octets."""

    seq: int
    code: NakCode

    _FMT = "<BB"

    def pack(self) -> bytes:
        return struct.pack(self._FMT, self.seq, int(self.code))

    @classmethod
    def unpack(cls, payload: bytes) -> Nak:
        seq, code = struct.unpack(cls._FMT, payload)
        return cls(seq=seq, code=NakCode(code))


@dataclass(frozen=True)
class Status:
    """Etat complet. 18 octets.

    Decoupage : etat (1) + drapeaux (2) + 3 x int32 de position (12) +
    emplacements libres (1) + segment courant (2). La doc 05 annonce le
    total sans detailler les largeurs de `drapeaux` et `seg_courant` ;
    ce sont les deux seules qui peuvent absorber les 2 octets manquants.
    """

    state: State
    flags: int
    position: tuple[int, int, int]  # pas, depuis l'origine
    free_slots: int
    current_seg: int

    _FMT = "<BHiiiBH"

    def pack(self) -> bytes:
        return struct.pack(
            self._FMT,
            int(self.state),
            self.flags,
            *self.position,
            self.free_slots,
            self.current_seg,
        )

    @classmethod
    def unpack(cls, payload: bytes) -> Status:
        state, flags, p1, p2, p3, free, seg = struct.unpack(cls._FMT, payload)
        return cls(
            state=State(state),
            flags=flags,
            position=(p1, p2, p3),
            free_slots=free,
            current_seg=seg,
        )


@dataclass(frozen=True)
class Event:
    """Quelque chose est arrive sans que le PC l'ait demande. 2 octets."""

    code: EventCode
    data: int = 0

    _FMT = "<BB"

    def pack(self) -> bytes:
        return struct.pack(self._FMT, int(self.code), self.data)

    @classmethod
    def unpack(cls, payload: bytes) -> Event:
        code, data = struct.unpack(cls._FMT, payload)
        return cls(code=EventCode(code), data=data)


@dataclass(frozen=True)
class Info:
    """Reponse a GET_INFO. 5 octets.

    C'est ce que la poignee de main compare a la config (doc 05) :
    `buffer_slots` en desaccord provoquerait un debordement silencieux du
    buffer, donc des segments perdus, donc une trajectoire fausse -- sans
    le moindre message d'erreur. D'ou la verification a l'ouverture.
    """

    protocol_version: int
    firmware_major: int
    firmware_minor: int
    n_axes: int
    buffer_slots: int

    _FMT = "<BBBBB"

    def pack(self) -> bytes:
        return struct.pack(
            self._FMT,
            self.protocol_version,
            self.firmware_major,
            self.firmware_minor,
            self.n_axes,
            self.buffer_slots,
        )

    @classmethod
    def unpack(cls, payload: bytes) -> Info:
        proto, major, minor, axes, slots = struct.unpack(cls._FMT, payload)
        return cls(proto, major, minor, axes, slots)

    @property
    def firmware_version(self) -> str:
        return f"{self.firmware_major}.{self.firmware_minor}"


_PAYLOAD_CLASSES = {
    MsgType.SEGMENT: Segment,
    MsgType.ACK: Ack,
    MsgType.NAK: Nak,
    MsgType.STATUS: Status,
    MsgType.EVENT: Event,
    MsgType.INFO: Info,
}


def decode_payload(frame: Frame) -> object | None:
    """Charge utile typee, ou None si le type n'en porte pas de structuree.

    Leve ProtocolError si la longueur ne correspond pas au type : une
    trame de la bonne famille mais de la mauvaise taille est un desaccord
    de version, pas un parasite (le CRC est deja passe).
    """
    t = frame.msg_type
    if t is None:
        return None

    expected = PAYLOAD_LEN[t]
    if expected is not None and len(frame.payload) != expected:
        raise ProtocolError(
            f"{t.name} : {len(frame.payload)} octets recus, {expected} attendus "
            "-- versions de protocole probablement differentes"
        )

    if t is MsgType.LOG:
        return frame.payload.decode("ascii", errors="replace")

    cls = _PAYLOAD_CLASSES.get(t)
    return cls.unpack(frame.payload) if cls is not None else None


# --------------------------------------------------------------------
#  Constructeurs de charges utiles simples
# --------------------------------------------------------------------


def pack_segment(d1: int, d2: int, d3: int, duration_us: int) -> bytes:
    return Segment((d1, d2, d3), duration_us).pack()


def pack_abort(mode: StopMode = StopMode.DECELERATE) -> bytes:
    return bytes([int(mode)])


def pack_home(axis_mask: int = 0b111) -> bytes:
    if not 0 < axis_mask <= 0b111:
        raise ProtocolError(f"masque d'axes invalide : 0b{axis_mask:b}")
    return bytes([axis_mask])


def pack_motors(on: bool) -> bytes:
    return bytes([1 if on else 0])


def pack_gripper(on: bool) -> bytes:
    """Electro-aimant tout-ou-rien sur D12 (Q5). Aucune notion de force."""
    return bytes([1 if on else 0])


def pack_set_pos(p1: int, p2: int, p3: int) -> bytes:
    return struct.pack("<iii", p1, p2, p3)


def pack_jog(axis: int, steps: int, rate_steps_per_s: int) -> bytes:
    if not 0 <= axis <= 2:
        raise ProtocolError(f"axe {axis} : attendu 0, 1 ou 2")
    if not 0 < rate_steps_per_s <= 0xFFFF:
        raise ProtocolError(f"cadence {rate_steps_per_s} hors domaine [1 ; 65535]")
    return struct.pack("<BiH", axis, steps, rate_steps_per_s)
