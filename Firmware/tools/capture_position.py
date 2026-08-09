"""
Capture 10s de la position encodeur AS5147U (firmware stream_position_as5147u)
et genere un graphe position(t) en PNG.

Prerequis : pip install pyserial matplotlib

Usage :
    python capture_position.py [--port COM5] [--duration 10] [--baud 115200] [--out capture.png]

Si --port est omis, tente une detection automatique du port Arduino.
"""
import argparse
import sys
import time

import serial
import serial.tools.list_ports
import matplotlib.pyplot as plt


def find_port():
    for p in serial.tools.list_ports.comports():
        desc = (p.description or "").lower()
        if "arduino" in desc or "ch340" in desc or "usb serial" in desc or "usb-serial" in desc:
            return p.device
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=None, help="Port serie (ex: COM5). Auto-detecte si omis.")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=10.0, help="Duree d'enregistrement en secondes")
    parser.add_argument("--out", default="position_capture.png", help="Fichier image de sortie")
    args = parser.parse_args()

    port = args.port or find_port()
    if port is None:
        print("Port serie introuvable. Precise-le avec --port COMx (voir Gestionnaire de peripheriques Windows).")
        sys.exit(1)

    print(f"Connexion sur {port} @ {args.baud} bauds...")
    ser = serial.Serial(port, args.baud, timeout=1)
    time.sleep(2)  # laisser le temps a l'Arduino de reset apres l'ouverture du port

    ser.reset_input_buffer()
    ser.write(b"r")  # remet la position a zero avant l'enregistrement

    times = []
    positions = []

    print(f"Enregistrement de {args.duration:.0f}s en cours - tourne l'arbre maintenant...")
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.duration:
        line = ser.readline().decode(errors="ignore").strip()
        if not line.startswith("Position:"):
            continue
        try:
            pos = float(line.split(":", 1)[1])
        except ValueError:
            continue
        times.append(time.monotonic() - t0)
        positions.append(pos)

    ser.close()
    print(f"{len(positions)} echantillons captures.")

    if not positions:
        print("Aucune donnee recue - verifie le cablage (A->A4/SDA, B->A5/SCL, VCC->5V, GND->GND, via tete I2C du shield) et que le firmware tourne.")
        sys.exit(1)

    plt.figure(figsize=(10, 5))
    plt.plot(times, positions, linewidth=1.2)
    plt.xlabel("Temps (s)")
    plt.ylabel("Position (deg)")
    plt.title("Position encodeur AS5147U - capture 10s")
    plt.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig(args.out, dpi=150)
    print(f"Graphe sauvegarde : {args.out}")
    plt.show()


if __name__ == "__main__":
    main()
