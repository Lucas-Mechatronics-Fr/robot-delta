"""
Tests du protocole (etape 4, tache 8.1).

Trois familles, par ordre de valeur :

  1. LE CRC CONTRE UN VECTEUR CONNU. C'est le seul test dont le
     resultat ne vient pas de notre propre code : si crc8("123456789")
     ne vaut pas 0xF4, notre CRC n'est pas celui que le firmware
     calculera, et rien d'autre ne le dira.
  2. LA RESYNCHRONISATION. Le decodeur est le seul module autorise a
     supposer qu'un flux d'octets est casse. On lui donne des flux
     casses de toutes les facons connues -- octet perdu, CRC abime,
     0xA5 dans la charge utile, trame coupee en deux -- et on verifie
     qu'il ne perd jamais plus que la trame fautive.
  3. L'ALLER-RETOUR des charges utiles, y compris sur les bornes des
     entiers signes. Un int16 mal signe donnerait un mouvement dans le
     mauvais sens, ce qui, sur une machine qui bouge, se voit surtout a
     l'oreille.

Ce que ces tests ne font PAS : verifier que le firmware repond juste --
c'est le role de test_fake.py.
"""

from __future__ import annotations

import pytest

from delta.robot import (
    MAX_PAYLOAD,
    SYNC,
    Ack,
    Event,
    EventCode,
    Frame,
    FrameDecoder,
    Info,
    MsgType,
    Nak,
    NakCode,
    ProtocolError,
    Segment,
    State,
    Status,
    crc8,
    decode_payload,
    encode,
    pack_jog,
    pack_segment,
)


# ---------------------------------------------------------------- CRC


def test_crc8_vecteur_de_reference():
    """CRC-8 polynome 0x07, init 0x00 : le vecteur canonique."""
    assert crc8(b"123456789") == 0xF4


def test_crc8_vide():
    assert crc8(b"") == 0x00


def test_crc8_detecte_un_bit_inverse():
    base = bytes([MsgType.SEGMENT, 7, 8]) + pack_segment(10, -20, 30, 5000)
    for i in range(len(base)):
        for bit in (0x01, 0x80):
            abime = bytearray(base)
            abime[i] ^= bit
            assert crc8(bytes(abime)) != crc8(base)


# ------------------------------------------------------------ Encodage


def test_trame_segment_fait_13_octets():
    """Le chiffre de dimensionnement de la doc 05 : 200 x 13 = 2 600 o/s."""
    raw = encode(MsgType.SEGMENT, 0, pack_segment(1, 2, 3, 5000))
    assert len(raw) == 13
    assert raw[0] == SYNC


def test_trame_ack_fait_8_octets():
    """La doc 05 annonce 7 : elle oublie l'octet LEN. Corrige en meme
    temps que ce test (200 x 8 = 1 600 o/s amont, toujours negligeable)."""
    raw = encode(MsgType.ACK, 0, Ack(3, 31, State.RUNNING).pack())
    assert len(raw) == 8


def test_encode_refuse_une_longueur_incoherente():
    with pytest.raises(ProtocolError, match="attend 8 octets"):
        encode(MsgType.SEGMENT, 0, b"\x00" * 4)


def test_encode_refuse_un_seq_hors_domaine():
    with pytest.raises(ProtocolError, match="seq"):
        encode(MsgType.PING, 256)


def test_encode_refuse_une_charge_utile_trop_longue():
    with pytest.raises(ProtocolError, match="resynchroniser"):
        encode(MsgType.LOG, 0, b"x" * (MAX_PAYLOAD + 1))


# ------------------------------------------------------------ Decodage


def test_aller_retour_simple():
    raw = encode(MsgType.PING, 42)
    (frame,) = FrameDecoder().feed(raw)
    assert frame == Frame(MsgType.PING, 42, b"")


def test_flux_decoupe_octet_par_octet():
    """Le cas reel : un read() serie rend ce qu'il veut, quand il veut."""
    raw = encode(MsgType.SEGMENT, 9, pack_segment(-1, 2, -3, 5000))
    dec = FrameDecoder()
    frames = []
    for b in raw:
        frames += dec.feed(bytes([b]))
    assert len(frames) == 1
    assert frames[0].seq == 9
    assert dec.pending == 0


def test_octet_0xa5_dans_la_charge_utile():
    """Pas d'echappement d'octets : 0xA5 doit pouvoir passer tel quel.

    C'est la contrepartie assumee du choix « LEN connu + CRC » de la
    doc 05, et le premier endroit ou un decodeur naif se casse.
    """
    payload = Segment((0xA5A5 - 65536, -0x5A5B, 0), 0xA5A5).pack()
    assert bytes([SYNC]) in payload
    raw = encode(MsgType.SEGMENT, 0xA5, payload)
    (frame,) = FrameDecoder().feed(raw)
    assert Segment.unpack(frame.payload).duration_us == 0xA5A5


def test_resynchronisation_apres_crc_faux():
    bonne = encode(MsgType.PING, 1)
    abimee = bytearray(encode(MsgType.SEGMENT, 2, pack_segment(5, 5, 5, 5000)))
    abimee[-1] ^= 0xFF

    dec = FrameDecoder()
    frames = dec.feed(bytes(abimee) + bonne)

    assert [f.msg_type for f in frames] == [MsgType.PING]
    assert dec.crc_errors == 1


def test_resynchronisation_apres_octets_parasites():
    raw = b"\x00\xff\x17" + encode(MsgType.PING, 3)
    dec = FrameDecoder()
    (frame,) = dec.feed(raw)
    assert frame.seq == 3
    assert dec.skipped_bytes == 3
    assert dec.crc_errors == 0


def test_une_trame_tronquee_ne_mange_pas_les_suivantes():
    """Le cas qui coute cher a deboguer : une trame coupee en plein vol.

    Son LEN annonce plus d'octets qu'il n'en reste, donc le decodeur va
    lire dans les trames d'apres pour completer -- et echouer au CRC. Ce
    qui est teste ici, c'est qu'il REND ensuite ces octets : la
    resynchronisation repart d'un seul octet apres le 0xA5 fautif, pas
    de la fin de la fausse trame. Sinon une seule perturbation en ferait
    disparaitre trois d'un coup.
    """
    tronquee = encode(
        MsgType.STATUS, 1, Status(State.RUNNING, 0, (1, 2, 3), 30, 7).pack()
    )[:10]
    suite = b"".join(encode(MsgType.PING, seq) for seq in (2, 3, 4, 5))

    dec = FrameDecoder()
    frames = dec.feed(tronquee + suite)

    assert [f.seq for f in frames] == [2, 3, 4, 5]
    assert dec.crc_errors == 1


def test_len_aberrant_declenche_une_resynchronisation():
    """Un faux 0xA5 annoncant 200 octets ne doit pas figer le decodeur."""
    dec = FrameDecoder()
    frames = dec.feed(bytes([SYNC, 0x10, 0x00, 200]) + encode(MsgType.PING, 4))
    assert [f.seq for f in frames] == [4]


def test_type_inconnu_reste_decodable():
    """Un type que ce PC ne connait pas n'est pas une erreur de trame :
    c'est un desaccord de version, et il doit remonter tel quel pour
    qu'on puisse dire lequel."""
    raw = encode(0x7F, 5, b"")
    (frame,) = FrameDecoder().feed(raw)
    assert frame.msg_type is None
    assert frame.type == 0x7F
    assert decode_payload(frame) is None


# ----------------------------------------------------- Charges utiles


@pytest.mark.parametrize(
    "deltas, duration",
    [
        ((0, 0, 0), 1_000),
        ((70, -70, 1), 5_000),
        ((32_767, -32_768, 0), 65_535),
    ],
)
def test_segment_aller_retour(deltas, duration):
    seg = Segment(deltas, duration)
    assert Segment.unpack(seg.pack()) == seg


@pytest.mark.parametrize(
    "deltas, duration, motif",
    [
        ((40_000, 0, 0), 5_000, "int16"),
        ((0, 0, 0), 999, "hors domaine"),
        ((0, 0, 0), 70_000, "hors domaine"),
    ],
)
def test_segment_refuse_les_valeurs_impossibles(deltas, duration, motif):
    with pytest.raises(ProtocolError, match=motif):
        Segment(deltas, duration).pack()


def test_peak_rate():
    """La cadence de l'axe le plus rapide : 70 pas en 5 ms = 14 000 pas/s,
    l'ordre de grandeur annonce dans la doc 06."""
    assert Segment((70, -10, 0), 5_000).peak_rate == pytest.approx(14_000.0)


def test_status_fait_bien_18_octets():
    """La doc 05 annonce 18 sans detailler les largeurs. Ce test fige le
    decoupage retenu : etat(1) + drapeaux(2) + 3xint32(12) + libres(1)
    + seg(2)."""
    status = Status(State.HOLD, 0x00FF, (-1, 0, 123_456), 12, 4_000)
    assert len(status.pack()) == 18
    assert Status.unpack(status.pack()) == status


@pytest.mark.parametrize(
    "obj",
    [
        Ack(200, 31, State.RUNNING),
        Nak(7, NakCode.BUFFER_FULL),
        Event(EventCode.ENDSTOP, 2),
        Info(1, 0, 1, 3, 32),
    ],
)
def test_aller_retour_des_reponses(obj):
    assert type(obj).unpack(obj.pack()) == obj


def test_decode_payload_type_la_charge_utile():
    raw = encode(MsgType.ACK, 1, Ack(3, 31, State.RUNNING).pack())
    (frame,) = FrameDecoder().feed(raw)
    ack = decode_payload(frame)
    assert isinstance(ack, Ack)
    assert ack.free_slots == 31
    assert ack.state is State.RUNNING


def test_decode_payload_signale_un_desaccord_de_version():
    """Bonne famille, mauvaise taille : le CRC est passe, donc ce n'est
    pas un parasite -- c'est un firmware qui ne parle pas la meme
    version. Le message doit le dire."""
    frame = Frame(MsgType.ACK, 0, b"\x01\x02")
    with pytest.raises(ProtocolError, match="version"):
        decode_payload(frame)


def test_pack_jog_refuse_un_axe_inexistant():
    with pytest.raises(ProtocolError, match="axe 3"):
        pack_jog(3, 100, 500)
