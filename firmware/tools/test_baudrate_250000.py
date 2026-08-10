"""
Valide le debit serie face a un clone Arduino (question Q4 de
documentations/architecture/07-questions-ouvertes.md).

Envoie un grand nombre d'octets aleatoires vers le firmware
echo_test_baudrate.ino (qui les renvoie en echo, octet par octet) et
compte les erreurs. Zero erreur -> le debit teste est valide.

Prerequis : pip install pyserial
Prerequis firmware : flasher firmware/_archive/echo_test_baudrate/echo_test_baudrate.ino
(le debit du sketch est fixe dans son code - reflasher avec un autre
BAUD pour tester le repli a 115200).

Usage :
    python test_baudrate_250000.py [--port COM5] [--baud 250000] [--bytes 100000]
"""
import argparse
import os
import sys
import time

import serial
import serial.tools.list_ports


def find_port():
    for p in serial.tools.list_ports.comports():
        desc = (p.description or "").lower()
        if "arduino" in desc or "ch340" in desc or "usb serial" in desc or "usb-serial" in desc:
            return p.device
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=None, help="Port serie (ex: COM5). Auto-detecte si omis.")
    parser.add_argument("--baud", type=int, default=250000)
    parser.add_argument("--bytes", type=int, default=100_000, help="Nombre total d'octets a envoyer")
    parser.add_argument("--chunk", type=int, default=256, help="Taille des blocs envoyes/lus")
    args = parser.parse_args()

    port = args.port or find_port()
    if port is None:
        print("Port serie introuvable. Precise-le avec --port COMx (voir Gestionnaire de peripheriques Windows).")
        sys.exit(1)

    print(f"Connexion sur {port} @ {args.baud} bauds...")
    ser = serial.Serial(port, args.baud, timeout=2)
    time.sleep(2)  # laisser le temps a l'Arduino de reset apres l'ouverture du port
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    sent_total = 0
    errors = 0
    t0 = time.monotonic()

    while sent_total < args.bytes:
        chunk = os.urandom(min(args.chunk, args.bytes - sent_total))
        ser.write(chunk)
        ser.flush()

        echoed = ser.read(len(chunk))
        if len(echoed) != len(chunk):
            print(f"  timeout : {len(echoed)}/{len(chunk)} octets recus (offset {sent_total})")
            errors += len(chunk) - len(echoed)
        else:
            mismatches = sum(1 for a, b in zip(chunk, echoed) if a != b)
            if mismatches:
                print(f"  {mismatches} octet(s) different(s) a l'offset {sent_total}")
            errors += mismatches

        sent_total += len(chunk)

    elapsed = time.monotonic() - t0
    ser.close()

    print(f"\n{sent_total} octets envoyes en {elapsed:.1f}s ({sent_total / elapsed:.0f} o/s effectifs)")
    if errors == 0:
        print(f"OK : zero erreur a {args.baud} bauds.")
        sys.exit(0)
    else:
        print(f"ECHEC : {errors} octet(s) errone(s) ou perdu(s) sur {sent_total} a {args.baud} bauds.")
        sys.exit(1)


if __name__ == "__main__":
    main()
