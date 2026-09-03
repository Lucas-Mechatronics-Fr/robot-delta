"""
Tests du firmware simule (etape 4).

Le firmware 3 axes n'existe pas (phase 7 non commencee). Ces tests sont
donc, pour l'instant, la SEULE definition executable du comportement
attendu de la machine : la machine d'etat de la doc 05, le controle de
flux a fenetre de credit, et les quatre pannes qu'on ne sait pas
provoquer sur commande avec du vrai materiel (CRC faux, trame perdue,
fin de course, assechement de buffer).

Quand le firmware arrivera, ces memes scenarios devront passer contre
lui. C'est ce qui evite de deboguer SIMULTANEMENT un firmware neuf et un
client neuf -- l'exercice que la doc 08 recommande explicitement d'eviter.

Le temps est une ManualClock : aucun sleep, aucune tolerance, et un
assechement de buffer se rejoue a l'identique a chaque execution.
"""

from __future__ import annotations

from pathlib import Path as FsPath

import pytest

from delta.config import load_config
from delta.robot import (
    SYNC,
    Ack,
    Event,
    EventCode,
    FakeRobot,
    FrameDecoder,
    Info,
    ManualClock,
    MsgType,
    Nak,
    NakCode,
    State,
    Status,
    crc8,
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

CONFIG = FsPath(__file__).resolve().parents[1] / "configs" / "delta_v1.yaml"


class Pc:
    """Le cote PC, reduit au strict necessaire pour ces tests.

    Ce n'est PAS l'ebauche de robot/client.py : pas de fenetre de credit,
    pas de machine d'etat, pas de reprise. Juste de quoi parler au faux
    robot au niveau de l'octet, pour que ce qui est teste ici soit le
    firmware simule et rien d'autre.
    """

    def __init__(self, robot: FakeRobot) -> None:
        self.robot = robot
        self.dec = FrameDecoder()
        self.seq = 0

    def send(self, msg_type: int, payload: bytes = b"") -> int:
        seq = self.seq
        self.seq = (seq + 1) & 0xFF
        self.robot.write(encode(int(msg_type), seq, payload))
        return seq

    def recv(self) -> list:
        """Les charges utiles typees recues depuis le dernier appel."""
        return [decode_payload(f) for f in self.dec.feed(self.robot.read())]

    def ask(self, msg_type: int, payload: bytes = b"") -> list:
        self.send(msg_type, payload)
        return self.recv()

    def one(self, msg_type: int, payload: bytes = b""):
        (reply,) = self.ask(msg_type, payload)
        return reply


@pytest.fixture
def clock() -> ManualClock:
    return ManualClock()


@pytest.fixture
def robot(clock: ManualClock) -> FakeRobot:
    return FakeRobot(buffer_slots=8, clock=clock)


@pytest.fixture
def pc(robot: FakeRobot) -> Pc:
    return Pc(robot)


def bring_to_ready(pc: Pc, clock: ManualClock) -> None:
    """BOOT -> IDLE -> HOMING -> READY, comme le fera client.py."""
    pc.ask(MsgType.MOTORS, pack_motors(True))
    pc.ask(MsgType.HOME, pack_home())
    clock.advance(pc.robot.homing_duration_s)
    pc.recv()


def keep_alive(pc: Pc, clock: ManualClock, duration: float, step: float = 0.05) -> list:
    """Fait passer le temps comme un vrai client : par petits pas, sans
    jamais laisser la liaison muette plus de 250 ms (chien de garde)."""
    end = clock.t + duration
    replies = []
    while clock.t < end - 1e-12:
        clock.advance(min(step, end - clock.t))
        replies += pc.ask(MsgType.PING)
    return replies


def events(replies: list) -> list[EventCode]:
    return [r.code for r in replies if isinstance(r, Event)]


def acks(replies: list) -> list[Ack]:
    return [r for r in replies if isinstance(r, Ack)]


# ------------------------------------------------- Poignee de main


def test_get_info_annonce_ce_que_la_config_declare(clock):
    """Le point 4 de la poignee de main de la doc 05 : une config
    declarant 64 emplacements face a un firmware qui n'en a que 16
    provoquerait un debordement silencieux du buffer. Encore faut-il que
    le faux robot dise la verite sur lui-meme."""
    cfg, _der = load_config(CONFIG)
    robot = FakeRobot.from_config(cfg, clock=clock)
    info = Pc(robot).one(MsgType.GET_INFO)

    assert isinstance(info, Info)
    assert info.buffer_slots == cfg.io.buffer_slots
    assert info.n_axes == len(cfg.axes)


def test_ping_repond_ack_avec_l_etat(pc):
    ack = pc.one(MsgType.PING)
    assert isinstance(ack, Ack)
    assert ack.state is State.BOOT


def test_type_inconnu_donne_nak(pc):
    nak = pc.one(0x7F)
    assert isinstance(nak, Nak)
    assert nak.code is NakCode.UNKNOWN_TYPE


def test_longueur_incoherente_donne_nak(robot):
    """Trame valide (CRC bon) mais charge utile de la mauvaise taille.

    Impossible a construire avec encode(), qui refuse justement ca : on
    l'assemble a la main, comme le ferait un firmware d'une autre
    version.
    """
    pc = Pc(robot)
    body = bytes([int(MsgType.SEGMENT), 0, 4]) + b"\x00" * 4
    robot.write(bytes([SYNC]) + body + bytes([crc8(body)]))
    nak = pc.recv()[0]
    assert isinstance(nak, Nak)
    assert nak.code is NakCode.BAD_LENGTH


# --------------------------------------------------- Machine d'etat


def test_sequence_de_mise_en_route(pc, clock, robot):
    assert robot.state is State.BOOT

    ack = pc.one(MsgType.MOTORS, pack_motors(True))
    assert ack.state is State.IDLE

    ack = pc.one(MsgType.HOME, pack_home())
    assert ack.state is State.HOMING

    clock.advance(robot.homing_duration_s / 2)
    assert robot.state is State.HOMING

    clock.advance(robot.homing_duration_s / 2)
    assert robot.state is State.READY
    assert events(pc.recv()) == [EventCode.HOMED]


def test_home_refuse_moteurs_coupes(pc):
    nak = pc.one(MsgType.HOME, pack_home())
    assert isinstance(nak, Nak)
    assert nak.code is NakCode.BAD_STATE


def test_segment_refuse_avant_prise_d_origine(pc):
    """Bufferiser des pas alors que la position d'origine est inconnue,
    c'est preparer un mouvement qu'on ne sait pas situer."""
    pc.ask(MsgType.MOTORS, pack_motors(True))
    nak = pc.one(MsgType.SEGMENT, pack_segment(1, 1, 1, 5000))
    assert isinstance(nak, Nak)
    assert nak.code is NakCode.BAD_STATE


def test_start_refuse_sur_buffer_vide(pc, clock):
    bring_to_ready(pc, clock)
    nak = pc.one(MsgType.START)
    assert isinstance(nak, Nak)
    assert nak.code is NakCode.BAD_STATE


def test_moteurs_coupes_ramenent_en_boot(pc, clock, robot):
    """Relacher les moteurs fait tomber le plateau : la position n'a plus
    de sens, il faut re-referencer."""
    bring_to_ready(pc, clock)
    ack = pc.one(MsgType.MOTORS, pack_motors(False))
    assert ack.state is State.BOOT


def test_hold_puis_resume(pc, clock, robot):
    bring_to_ready(pc, clock)
    for _ in range(6):
        pc.ask(MsgType.SEGMENT, pack_segment(20, 0, 0, 5000))
    pc.ask(MsgType.START)

    keep_alive(pc, clock, 0.005)
    assert pc.one(MsgType.HOLD).state is State.HOLD

    fige = robot.position
    keep_alive(pc, clock, 0.020)
    assert robot.position == fige  # rien ne bouge pendant un HOLD

    assert pc.one(MsgType.RESUME).state is State.RUNNING
    keep_alive(pc, clock, 0.030)
    assert robot.position[0] == 120


def test_resume_refuse_hors_hold(pc, clock):
    bring_to_ready(pc, clock)
    nak = pc.one(MsgType.RESUME)
    assert isinstance(nak, Nak)
    assert nak.code is NakCode.BAD_STATE


# ------------------------------------------------- Controle de flux


def test_ack_annonce_les_emplacements_libres(pc, clock, robot):
    """C'est ce champ, et lui seul, qui recale l'estimation du PC --
    y compris apres une trame perdue."""
    bring_to_ready(pc, clock)
    libres = []
    for _ in range(3):
        libres.append(pc.one(MsgType.SEGMENT, pack_segment(1, 0, 0, 5000)).free_slots)
    assert libres == [robot.buffer_slots - 1, robot.buffer_slots - 2, robot.buffer_slots - 3]


def test_buffer_plein_donne_nak_pas_un_silence(pc, clock, robot):
    """Un debordement silencieux perdrait des segments, donc deformerait
    la trajectoire, sans le moindre message d'erreur. Le refus est
    explicite."""
    bring_to_ready(pc, clock)
    for _ in range(robot.buffer_slots):
        assert isinstance(pc.one(MsgType.SEGMENT, pack_segment(1, 0, 0, 5000)), Ack)

    nak = pc.one(MsgType.SEGMENT, pack_segment(1, 0, 0, 5000))
    assert isinstance(nak, Nak)
    assert nak.code is NakCode.BUFFER_FULL
    assert robot.free_slots == 0


def test_duration_hors_domaine_donne_nak(pc, clock):
    bring_to_ready(pc, clock)
    # 999 us : sous la borne de la doc 05. Encode a la main, puisque
    # Segment.pack() refuserait de le construire.
    import struct

    pc.send(MsgType.SEGMENT, struct.pack("<hhhH", 1, 0, 0, 999))
    nak = pc.recv()[0]
    assert isinstance(nak, Nak)
    assert nak.code is NakCode.BAD_PARAM


# ---------------------------------------------------- Execution


def test_les_pas_arrivent_tous_et_exactement(pc, clock, robot):
    """Un segment de N pas depose exactement N pas, quel que soit le
    decoupage temporel des appels. Meme exigence que le generateur de
    pas : pas de derive par arrondi."""
    bring_to_ready(pc, clock)
    for _ in range(3):
        pc.ask(MsgType.SEGMENT, pack_segment(10, 20, -30, 5000))
    pc.ask(MsgType.SEGMENT, pack_segment(1, 1, 1, 10_000))  # fin de rampe
    pc.ask(MsgType.START)

    keep_alive(pc, clock, 0.050, step=0.003)

    assert robot.position == (31, 61, -89)
    assert robot.segments_executed == 4


def test_fin_de_trajectoire_propre_repasse_en_ready(pc, clock, robot):
    """Le planificateur termine toujours a l'arret : les derniers
    segments ne portent presque plus de pas. Le firmware s'en sert pour
    distinguer une fin normale d'un assechement."""
    bring_to_ready(pc, clock)
    pc.ask(MsgType.SEGMENT, pack_segment(50, 0, 0, 5000))
    pc.ask(MsgType.SEGMENT, pack_segment(1, 0, 0, 20_000))  # 50 pas/s : a l'arret
    pc.ask(MsgType.START)

    replies = keep_alive(pc, clock, 0.060)

    assert robot.state is State.READY
    assert EventCode.BUFFER_UNDERRUN not in events(replies)
    assert robot.underruns == 0


def test_status_dit_la_verite_en_plein_segment(pc, clock, robot):
    """Le PC doit pouvoir situer le robot A L'INTERIEUR d'un segment :
    c'est ce qui permet de reprendre apres un assechement en renvoyant
    le RESTE du segment interrompu, et pas le segment entier."""
    bring_to_ready(pc, clock)
    pc.ask(MsgType.SEGMENT, pack_segment(100, 0, 0, 10_000))
    pc.ask(MsgType.SEGMENT, pack_segment(1, 0, 0, 20_000))
    pc.ask(MsgType.START)

    clock.advance(0.005)  # moitie du premier segment
    status = pc.one(MsgType.GET_STATUS)

    assert isinstance(status, Status)
    assert status.state is State.RUNNING
    assert status.position == (50, 0, 0)
    assert status.current_seg == 1


# ------------------------------------------------ Pannes injectees


def test_assechement_du_buffer(pc, clock, robot):
    """Le vrai risque du choix « le PC calcule tout » : Windows n'est pas
    temps reel, et 160 ms de reserve finiront par ne pas suffire.

    Le robot decelere, passe en HOLD, et signale. Il ne quitte PAS le
    chemin geometrique -- il prend du retard sur l'horaire, ce qui est
    rattrapable ; c'est toute la difference avec un arret brutal.
    """
    bring_to_ready(pc, clock)
    for _ in range(3):
        pc.ask(MsgType.SEGMENT, pack_segment(60, 0, 0, 5000))  # 12 000 pas/s
    pc.ask(MsgType.START)

    replies = keep_alive(pc, clock, 0.100)

    assert robot.state is State.HOLD
    assert EventCode.BUFFER_UNDERRUN in events(replies)
    assert robot.underruns == 1
    assert robot.position == (180, 0, 0)  # aucun pas perdu


def test_chien_de_garde(pc, clock, robot):
    """PC plante, cable USB debranche, port ferme sans prevenir : le
    firmware ne doit pas continuer a vider son buffer sans personne a
    l'autre bout."""
    bring_to_ready(pc, clock)
    for _ in range(6):
        pc.ask(MsgType.SEGMENT, pack_segment(10, 0, 0, 65_000))
    pc.ask(MsgType.START)

    clock.advance(0.300)  # silence radio, au-dela des 250 ms

    assert robot.state is State.ALARM
    assert EventCode.WATCHDOG in events(pc.recv())
    assert robot.watchdog_trips == 1


def test_fin_de_course_passe_en_alarm(pc, clock, robot):
    bring_to_ready(pc, clock)
    for _ in range(4):
        pc.ask(MsgType.SEGMENT, pack_segment(10, 0, 0, 5000))
    pc.ask(MsgType.START)
    keep_alive(pc, clock, 0.005)

    robot.trigger_endstop(axis=1)
    replies = pc.recv()

    assert robot.state is State.ALARM
    assert EventCode.ENDSTOP in events(replies)
    assert robot.free_slots == robot.buffer_slots  # buffer jete


def test_alarm_ne_sort_que_par_home(pc, clock, robot):
    """Strict a dessein : en boucle ouverte, reprendre sans re-referencer
    c'est travailler avec une position supposee."""
    bring_to_ready(pc, clock)
    robot.trigger_endstop(axis=0)
    pc.recv()

    assert isinstance(pc.one(MsgType.SEGMENT, pack_segment(1, 0, 0, 5000)), Nak)
    assert isinstance(pc.one(MsgType.START), Nak)

    ack = pc.one(MsgType.HOME, pack_home())
    assert isinstance(ack, Ack)
    assert ack.state is State.HOMING


def test_abort_immediat_rend_la_position_inconnue(pc, clock, robot):
    """Couper les impulsions net a pleine vitesse : l'inertie du rotor
    depasse le couple de maintien et des pas sont perdus, sans qu'on
    sache combien. D'ou ALARM -- alors qu'un ABORT decelere rend la
    main en READY."""
    bring_to_ready(pc, clock)
    for _ in range(4):
        pc.ask(MsgType.SEGMENT, pack_segment(60, 0, 0, 5000))
    pc.ask(MsgType.START)
    keep_alive(pc, clock, 0.005)

    assert pc.one(MsgType.ABORT, pack_abort(1)).state is State.ALARM


def test_abort_decelere_rend_la_main(pc, clock, robot):
    bring_to_ready(pc, clock)
    for _ in range(4):
        pc.ask(MsgType.SEGMENT, pack_segment(60, 0, 0, 5000))
    pc.ask(MsgType.START)
    keep_alive(pc, clock, 0.005)

    assert pc.one(MsgType.ABORT, pack_abort(0)).state is State.READY
    assert robot.free_slots == robot.buffer_slots


def test_crc_faux_en_reception_est_signale(pc, robot):
    """Le firmware ne peut pas repondre NAK : le SEQ de la trame abimee
    n'est pas fiable. Il emet un EVENT."""
    trame = bytearray(encode(int(MsgType.PING), 0))
    trame[-1] ^= 0xFF
    robot.write(bytes(trame))

    replies = pc.recv()
    assert events(replies) == [EventCode.CRC_ERROR]
    assert not acks(replies)


def test_ack_abime_en_emission_ne_bloque_pas_la_suite(pc, robot):
    """Une reponse abimee sur le fil : le PC la jette et se
    resynchronise sur la suivante, sans perdre le fil."""
    robot.corrupt_next_tx(1)
    assert pc.ask(MsgType.PING) == []
    assert pc.dec.crc_errors == 1

    assert isinstance(pc.one(MsgType.PING), Ack)


def test_ack_perdu_est_rattrape_par_free_slots(pc, clock, robot):
    """Le cas vicieux du controle de flux. Le PC croit un emplacement
    occupe alors qu'il est libre ; c'est le `free_slots` de l'ACK
    SUIVANT qui recale l'estimation, sans retransmission ni negociation.
    """
    bring_to_ready(pc, clock)

    robot.drop_next_tx(1)
    assert pc.ask(MsgType.SEGMENT, pack_segment(1, 0, 0, 5000)) == []

    ack = pc.one(MsgType.SEGMENT, pack_segment(1, 0, 0, 5000))
    assert ack.free_slots == robot.buffer_slots - 2  # les DEUX ont bien ete recus


def test_segment_perdu_sur_le_fil_reste_muet(pc, clock, robot):
    """Perdu a l'aller, cette fois : aucune reponse du tout, et le
    segment n'est jamais entre dans le buffer."""
    bring_to_ready(pc, clock)

    robot.drop_next_rx(1)
    assert pc.ask(MsgType.SEGMENT, pack_segment(1, 0, 0, 5000)) == []
    assert robot.free_slots == robot.buffer_slots


# ----------------------------------------------------- Divers


def test_gripper(pc, clock, robot):
    """Electro-aimant tout-ou-rien sur D12 (Q5) : aucune notion de force,
    aucune broche PWM, donc aucun conflit avec le Timer1."""
    bring_to_ready(pc, clock)
    pc.ask(MsgType.GRIPPER, pack_gripper(True))
    assert robot.gripper_on is True
    pc.ask(MsgType.GRIPPER, pack_gripper(False))
    assert robot.gripper_on is False


def test_jog_deplace_un_axe(pc, clock, robot):
    bring_to_ready(pc, clock)
    pc.ask(MsgType.JOG, pack_jog(1, -400, 500))
    assert robot.position == (0, -400, 0)


def test_jog_refuse_en_mouvement(pc, clock, robot):
    bring_to_ready(pc, clock)
    for _ in range(4):
        pc.ask(MsgType.SEGMENT, pack_segment(10, 0, 0, 5000))
    pc.ask(MsgType.START)
    keep_alive(pc, clock, 0.005)

    nak = pc.one(MsgType.JOG, pack_jog(0, 100, 500))
    assert isinstance(nak, Nak)
    assert nak.code is NakCode.BAD_STATE


def test_occupation_minimale_du_buffer_est_mesuree(pc, clock, robot):
    """Le chiffre que bench_stream.py ira chercher : sous 50 %, il y a un
    probleme a traiter avant d'y mettre du materiel (doc 05).

    L'horloge etant manuelle, la valeur est ARITHMETIQUE, pas
    statistique : 8 emplacements remplis, plus un seul segment envoye
    ensuite, et 20 ms de marche a 5 ms par segment -- il en reste
    exactement 4, soit 50 %. Les bornes seules (`0 <= x <= 1`) ne
    disaient rien : elles etaient vraies avant meme le START.
    """
    bring_to_ready(pc, clock)
    for _ in range(robot.buffer_slots):
        pc.ask(MsgType.SEGMENT, pack_segment(5, 0, 0, 5000))
    pc.ask(MsgType.START)

    keep_alive(pc, clock, 0.020, step=0.005)

    assert robot.segments_executed == 4
    assert robot.min_occupancy == pytest.approx(0.5)


# ------------------------------------------------------------------
#  SET_POS comme prise d'origine (decision du 2026-09-03, doc 05)
# ------------------------------------------------------------------


def test_set_pos_mene_en_ready(pc, robot):
    """Declarer la position EST une prise d'origine.

    Sans ce chemin, READY serait inatteignable sur le materiel : la
    machine d'etat de la doc 05 n'y menait que par HOMING, et les fins
    de course de Q9 ne sont pas montees -- aucun firmware n'implemente
    HOME. START serait donc toujours refuse et aucune trajectoire ne
    pourrait tourner.

    Ce test fige la decision cote PC ; `Firmware/segment_3axes` la tient
    de son cote.
    """
    pc.ask(MsgType.MOTORS, pack_motors(True))
    assert robot.state is State.IDLE

    ack = pc.one(MsgType.SET_POS, pack_set_pos(100, -200, 300))
    assert ack.state is State.READY
    assert robot.position == (100, -200, 300)


def test_set_pos_sans_moteurs_ne_mene_pas_en_ready(pc, robot):
    """Moteurs relaches, le plateau est tombe : declarer une position
    n'y change rien. On reste en BOOT, et c'est MOTORS on qui decidera."""
    ack = pc.one(MsgType.SET_POS, pack_set_pos(0, 0, 0))
    assert ack.state is State.BOOT


def test_set_pos_est_la_seule_autre_sortie_d_alarm(pc, clock, robot):
    """ALARM ne se quitte que par un re-referencement -- HOME, ou a
    defaut SET_POS. Rien d'autre ne doit en sortir."""
    bring_to_ready(pc, clock)
    robot.trigger_endstop(0)
    pc.recv()
    assert robot.state is State.ALARM

    assert pc.one(MsgType.START).code is NakCode.BAD_STATE

    ack = pc.one(MsgType.SET_POS, pack_set_pos(0, 0, 0))
    assert ack.state is State.READY
