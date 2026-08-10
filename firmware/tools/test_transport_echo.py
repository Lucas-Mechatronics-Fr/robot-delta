"""
Valide delta/robot/transport.py contre du VRAI materiel.

    python firmware/tools/test_transport_echo.py --port COM5

Prerequis firmware : firmware/_archive/echo_test_baudrate/echo_test_baudrate.ino
flashe sur la carte (le meme sketch que celui qui a tranche Q4).

Ce que ce test couvre, et que le faux robot ne peut pas couvrir :

  - l'ouverture du port et le reset DTR de l'Uno (les 2 s d'attente sans
    lesquelles la poignee de main echoue pour une raison qui n'a rien a
    voir avec le protocole) ;
  - le debit reel de 250 000 bauds a travers le pont CH340 ;
  - le fait que `read()` ne bloque JAMAIS -- propriete sur laquelle
    repose tout le controle de flux, et qu'un `Serial(timeout=...)` mal
    utilise casserait silencieusement ;
  - la traversee de vraies trames encodees par protocol.py, y compris
    avec l'octet de synchro 0xA5 dans la charge utile.

Ce qu'il ne couvre PAS : le protocole lui-meme. Le sketch d'echo ne
comprend rien, il renvoie les octets. Le firmware 3 axes n'existe pas
(phase 7). C'est exactement pour ca que fake.py existe.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from delta.robot import (  # noqa: E402
    FrameDecoder,
    MsgType,
    SerialTransport,
    TransportError,
    encode,
    pack_segment,
)


def attendre(transport: SerialTransport, n: int, timeout: float = 2.0) -> bytes:
    """Accumule n octets, sans jamais laisser read() bloquer."""
    recu = bytearray()
    fin = time.monotonic() + timeout
    while len(recu) < n and time.monotonic() < fin:
        recu += transport.read()
    return bytes(recu)


def test_read_ne_bloque_pas(transport: SerialTransport) -> bool:
    """Rien a lire doit rendre b'' tout de suite, pas attendre timeout_s."""
    t0 = time.monotonic()
    data = transport.read()
    dt = time.monotonic() - t0
    ok = data == b"" and dt < 0.05
    print(f"  read() a vide            : {dt * 1000:6.2f} ms  "
          f"{'OK' if ok else 'ECHEC (il a bloque)'}")
    return ok


def test_aller_retour_de_trames(transport: SerialTransport, n: int = 200) -> bool:
    """n trames SEGMENT encodees, renvoyees en echo, redecodees."""
    decodeur = FrameDecoder()
    attendus = []
    brut = bytearray()

    for i in range(n):
        # Des valeurs qui font apparaitre 0xA5 dans la charge utile :
        # c'est le cas que le format « pas d'echappement » doit encaisser.
        payload = pack_segment(-23131, i % 70, -(i % 70), 5000 + (i % 60))
        brut += encode(int(MsgType.SEGMENT), i % 256, payload)
        attendus.append((i % 256, payload))

    t0 = time.monotonic()
    transport.write(bytes(brut))
    recu = attendre(transport, len(brut), timeout=5.0)
    dt = time.monotonic() - t0

    trames = decodeur.feed(recu)
    obtenus = [(f.seq, f.payload) for f in trames]

    ok = obtenus == attendus and decodeur.crc_errors == 0
    print(f"  {n} trames ({len(brut)} o)   : {dt * 1000:6.1f} ms  "
          f"({len(brut) / dt:,.0f} o/s)  "
          f"{len(trames)}/{n} decodees, {decodeur.crc_errors} erreur(s) CRC  "
          f"{'OK' if ok else 'ECHEC'}")
    return ok


def test_volume(transport: SerialTransport, total: int = 100_000) -> bool:
    """Le meme volume que le test de Q4, mais a travers transport.py."""
    envoyes = 0
    erreurs = 0
    t0 = time.monotonic()

    while envoyes < total:
        bloc = os.urandom(min(256, total - envoyes))
        transport.write(bloc)
        echo = attendre(transport, len(bloc), timeout=2.0)
        if len(echo) != len(bloc):
            erreurs += len(bloc) - len(echo)
        else:
            erreurs += sum(1 for a, b in zip(bloc, echo) if a != b)
        envoyes += len(bloc)

    dt = time.monotonic() - t0
    print(f"  {envoyes:,} octets       : {dt:6.2f} s   "
          f"({envoyes / dt:,.0f} o/s)  {erreurs} erreur(s)  "
          f"{'OK' if erreurs == 0 else 'ECHEC'}")
    return erreurs == 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--baud", type=int, default=250_000)
    parser.add_argument("--bytes", type=int, default=100_000)
    args = parser.parse_args(argv)

    print(f"\nSerialTransport sur {args.port} @ {args.baud} bauds")
    print("  (firmware attendu : echo_test_baudrate.ino)\n")

    try:
        transport = SerialTransport(args.port, args.baud, timeout_s=1.0)
    except TransportError as exc:
        print(f"{exc}\n", file=sys.stderr)
        return 1

    try:
        resultats = [
            test_read_ne_bloque_pas(transport),
            test_aller_retour_de_trames(transport),
            test_volume(transport, args.bytes),
        ]
    finally:
        transport.close()

    print()
    if all(resultats):
        print("OK : transport.py valide contre du materiel reel.\n")
        return 0
    print("ECHEC : au moins un test n'est pas passe.\n", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
