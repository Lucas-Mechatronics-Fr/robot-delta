"""
Lance un essai du banc 1 axe et enregistre ce qui en sort.

Le banc parle en CSV sur le port serie ; le recopier a la main depuis le
moniteur de l'IDE est le meilleur moyen de perdre un palier ou de melanger
deux series de masses. Ce script envoie la sequence, journalise tout, et
range le CSV a part.

Prerequis : pip install pyserial

Essais disponibles (--test) :
    sens     commande 'u' : 10 deg lents, verifier a l'oeil que le bras MONTE
    couple   commande 'c' : point 3.10, couple utilisable a l'arbre
    accel    commande 'B' : point 3.11 / question Q2, balayage d'acceleration
    vitesse  commande 'b' : point 3.9, balayage de vitesse max (a vide)

Exemples :
    python run_bench_test.py --test sens
    python run_bench_test.py --test couple  --masse 1200 --rayon 100
    python run_bench_test.py --test accel   --masse 1200 --rayon 100

AVANT DE LANCER (essais couple et accel) :
    bras a l'HORIZONTALE, masse FIXEE, sens verifie avec --test sens.
    Le script pose le zero encodeur ('r') au lancement : ce zero EST
    l'horizontale, et tout le depouillement en depend.
"""

import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

import serial
import serial.tools.list_ports

# commande a envoyer, phrase qui marque la fin, duree d'attente raisonnable
TESTS = {
    "sens": ("u", ">> S'il est descendu", 60.0),
    "va-et-vient": ("o", ">> Va-et-vient termine", 300.0),
    "couple": ("c", ">> Essai de couple termine", 300.0),
    "accel": ("B", ">> Balayage termine", 900.0),
    "vitesse": ("b", ">> Balayage termine", 900.0),
}

# Ces essais mettent en mouvement un bras charge : on ne les declenche pas
# sans que quelqu'un ait confirme que la mise en place est faite.
NEEDS_SETUP = {"couple", "accel", "va-et-vient"}


def open_port(port, baud, reset=False):
    """Ouvre le port SANS reinitialiser la carte, sauf demande explicite.

    Pourquoi ca compte. Ouvrir un port serie asserte DTR, ce qui tire RST sur
    un Arduino : la carte redemarre. Avec une masse sur le bras, le bras TOMBE
    pendant ce redemarrage -- puis `setup()` reactive le driver et la sequence
    d'essai pose son zero sur la position d'arrivee, en bas. L'essai balaye
    alors autour d'un point ou cos(theta) est petit, mesure un couple bien
    inferieur a celui qu'on croit appliquer, et conclut « tenu » sans avoir
    rien demande. Deux mesures ont ete perdues comme ca le 2026-08-09.

    Consequence voulue du reset supprime : la carte GARDE son etat entre deux
    appels du script -- compteurs encodeur, zero, driver actif. Le bras reste
    tenu, et le zero pose une fois reste valable pour toute la seance.
    """
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 1
    # Sans garde-fou en ecriture, un pont USB-serie qui se fige bloque le
    # script indefiniment au milieu d'un essai. Vu le 2026-08-09 : le CH340
    # est tombe en cours de seance (Windows refusait ensuite de configurer le
    # port jusqu'au rebranchement), et le symptome a ete un write() suspendu.
    ser.write_timeout = 5
    ser.dtr = reset  # doit etre fixe AVANT open() pour eviter l'impulsion
    ser.rts = reset
    ser.open()
    time.sleep(2.0 if reset else 0.2)
    return ser


def find_port():
    for p in serial.tools.list_ports.comports():
        desc = (p.description or "").lower()
        if "arduino" in desc or "ch340" in desc or "usb serial" in desc or "usb-serial" in desc:
            return p.device
    return None


def send(ser, text, pause=0.3):
    ser.write(text.encode())
    ser.flush()
    time.sleep(pause)


def monitor(port, baud, duration, out_path, jump_deg=3.0, period=0.25):
    """Suit la position en continu pendant qu'on charge le bras a la main.

    Sert au couple de MAINTIEN (bras a l'arret, masse croissante jusqu'a la
    chute). Une seule session, obligatoirement : ouvrir le port reinitialise
    la carte et donc le zero encodeur, donc des lectures separees ne
    peuvent pas se comparer entre elles.

    Ce que ca capte et qu'un simple constat de chute ne donne pas : la
    deflexion progressive du bras a mesure que le couple monte (le rotor
    recule dans son cran, la courroie s'etire, le bras flechit), puis le
    saut franc du decrochage.
    """
    samples = []
    t_jump = None
    prev = 0.0
    # Le compteur encodeur attrape parfois un ou deux comptes a l'init : on
    # rapporte tout au premier echantillon, pour que la colonne se lise
    # directement comme une deflexion depuis l'etat non charge.
    enc0 = None

    print(f"Surveillance pendant {duration:.0f} s. Charge le bras maintenant.")
    print("Le zero est la position actuelle. Ctrl-C pour arreter plus tot.\n")

    with open_port(port, baud) as ser:
        ser.reset_input_buffer()
        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < duration:
                ser.reset_input_buffer()
                ser.write(b"p")
                ser.flush()
                line = ""
                deadline = time.monotonic() + 1.0
                while time.monotonic() < deadline:
                    line = ser.readline().decode(errors="ignore").strip()
                    if "Position encodeur" in line:
                        break
                if "Position encodeur" not in line:
                    continue
                try:
                    enc = float(line.split("Position encodeur :")[1].split("deg")[0])
                except (IndexError, ValueError):
                    continue

                if enc0 is None:
                    enc0 = enc
                enc -= enc0

                t = time.monotonic() - t0
                samples.append((t, enc))
                marker = ""
                if abs(enc - prev) > jump_deg:
                    marker = "   <<< SAUT"
                    if t_jump is None:
                        t_jump = t
                print(f"  t={t:6.1f} s   encodeur = {enc:+8.2f} deg{marker}")
                prev = enc
                time.sleep(period)
        except KeyboardInterrupt:
            print("\n[!] Arret demande.")

    if samples:
        lines = ["t_s;encodeur_deg"] + [f"{t:.2f};{e:.3f}" for t, e in samples]
        Path(out_path).write_text("\n".join(lines) + "\n", encoding="utf-8")
        print(f"\n{len(samples)} echantillons -> {out_path}")
        avant = [e for t, e in samples if t_jump is None or t < t_jump]
        if avant:
            print(f"Deflexion max avant decrochage : {max(abs(e) for e in avant):.2f} deg")
        if t_jump is not None:
            print(f"Decrochage detecte a t = {t_jump:.1f} s")
        else:
            print("Aucun decrochage detecte : l'axe a tenu toute la seance.")


def send_and_exit(port, baud, text, listen=2.5):
    """Envoie quelques caracteres, montre la reponse, et rend le port.

    Utile entre deux manipulations a la main ('d' pour liberer le bras, 'p'
    pour lire la position). A savoir : OUVRIR le port reinitialise la carte
    (DTR), donc le driver est systematiquement REACTIVE au debut de chaque
    appel, avant que la commande ne parte. Consequence pratique : rouvrir le
    port suffit a reprendre la main sur un bras laisse libre par 'd'.
    """
    with open_port(port, baud) as ser:
        ser.reset_input_buffer()
        send(ser, text, pause=0.0)
        t0 = time.monotonic()
        while time.monotonic() - t0 < listen:
            line = ser.readline().decode(errors="ignore").rstrip("\r\n")
            if line:
                print(line)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--test", choices=sorted(TESTS))
    parser.add_argument(
        "--send",
        default=None,
        help="Envoie ces caracteres tels quels, affiche la reponse, et sort "
        "(ex: --send d pour liberer le driver, --send p pour lire la position)",
    )
    parser.add_argument(
        "--monitor",
        type=float,
        default=None,
        metavar="SECONDES",
        help="Suit la position en continu pendant qu'on charge le bras a la "
        "main (couple de maintien). Ex: --monitor 240",
    )
    parser.add_argument("--port", default=None, help="Port serie (ex: COM5). Auto-detecte si omis.")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--masse", type=int, default=None, help="Masse posee sur le bras, en g")
    parser.add_argument("--rayon", type=int, default=None, help="Rayon d'accrochage, en mm")
    parser.add_argument(
        "--vitesse",
        type=int,
        default=None,
        metavar="RPM",
        help="Vitesse max en RPM de sortie (ex: --vitesse 25). Sans cette "
        "option, la vitesse courante de la carte est conservee.",
    )
    parser.add_argument(
        "--accel",
        type=int,
        default=None,
        metavar="DEG_S2",
        help="Acceleration en deg/s2 de sortie (ex: --accel 200). Meme unite "
        "que joint_accel_max dans la config du robot.",
    )
    parser.add_argument("--out-dir", default="documentations/notes/data", help="Dossier de sortie")
    parser.add_argument("--no-zero", action="store_true", help="Ne pas envoyer 'r' (garder le zero existant)")
    parser.add_argument("--yes", action="store_true", help="Ne pas demander confirmation")
    parser.add_argument(
        "--idle-timeout",
        type=float,
        default=45.0,
        help="Abandon si le banc ne dit plus rien pendant ce temps (s)",
    )
    args = parser.parse_args()

    modes = [args.test is not None, args.send is not None, args.monitor is not None]
    if sum(modes) != 1:
        parser.error("choisir exactement un mode : --test, --send ou --monitor")

    port = args.port or find_port()
    if port is None:
        print("Port serie introuvable. Precise-le avec --port COMx.")
        sys.exit(1)

    if args.send is not None:
        send_and_exit(port, args.baud, args.send)
        return

    if args.monitor is not None:
        out_dir = Path(args.out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        monitor(port, args.baud, args.monitor, out_dir / f"banc-maintien-{stamp}.csv")
        return

    cmd, terminator, total_timeout = TESTS[args.test]

    if args.test in NEEDS_SETUP and not args.yes:
        print("\n  Bras a l'horizontale ?  Masse fixee (pas seulement posee) ?")
        print("  Sens verifie (--test sens) ?  Mains degagees ?")
        if input("  Taper 'go' pour lancer : ").strip().lower() != "go":
            print("Annule.")
            sys.exit(0)

    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    tag = f"{args.test}"
    if args.masse is not None:
        tag += f"-{args.masse}g"
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    log_path = out_dir / f"banc-{tag}-{stamp}.log"
    csv_path = out_dir / f"banc-{tag}-{stamp}.csv"

    print(f"Connexion sur {port} @ {args.baud} bauds (sans reset de la carte)...")
    try:
        ser = open_port(port, args.baud)
    except serial.SerialException as exc:
        print(f"Impossible d'ouvrir {port} : {exc}")
        print("Le moniteur serie de l'IDE Arduino le tient peut-etre encore ouvert.")
        sys.exit(1)

    lines = []
    try:
        ser.reset_input_buffer()

        if args.masse is not None:
            send(ser, f"m{args.masse}\n")
        if args.rayon is not None:
            send(ser, f"l{args.rayon}\n")
        if args.vitesse is not None:
            send(ser, f"v{args.vitesse}\n")
        if args.accel is not None:
            send(ser, f"A{args.accel}\n")
        if not args.no_zero and args.test in NEEDS_SETUP:
            send(ser, "r")

        ser.reset_input_buffer()
        print(f"Envoi de la commande '{cmd}'. Ctrl-C pour interrompre (le banc s'arrete aussi avec 's').\n")
        send(ser, cmd, pause=0.0)

        t0 = time.monotonic()
        last_rx = t0
        while True:
            raw = ser.readline()
            now = time.monotonic()
            if raw:
                last_rx = now
                line = raw.decode(errors="ignore").rstrip("\r\n")
                print(line)
                lines.append(line)
                if terminator in line:
                    break
            if now - last_rx > args.idle_timeout:
                print(f"\n[!] Silence de {args.idle_timeout:.0f} s : abandon.")
                break
            if now - t0 > total_timeout:
                print(f"\n[!] Duree maximale de {total_timeout:.0f} s atteinte : abandon.")
                break
    except KeyboardInterrupt:
        print("\n[!] Interruption clavier - envoi de 's' pour arreter le banc.")
        send(ser, "s")
    except serial.SerialException as exc:
        print(f"\n[!] Liaison serie perdue en cours d'essai : {exc}")
        print("[!] Le pont USB-serie s'est probablement fige. Debrancher et")
        print("[!] rebrancher le cable USB. ATTENTION : la carte redemarre au")
        print("[!] rebranchement, donc le bras charge TOMBE.")
        print("[!] Les lignes deja recues sont conservees ci-dessous.")
    finally:
        ser.close()

    log_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    # Le CSV, ce sont les lignes a point-virgule : l'en-tete et les paliers.
    # Les lignes '#' portent les conditions de manip, on les garde en tete du
    # fichier pour qu'il reste interpretable seul dans six mois.
    csv_lines = [ln for ln in lines if ";" in ln or ln.startswith("#")]
    if csv_lines:
        csv_path.write_text("\n".join(csv_lines) + "\n", encoding="utf-8")
        print(f"\nCSV  : {csv_path}")
    print(f"Log  : {log_path}")

    if any("DECROCHE" in ln for ln in lines):
        print("\n>> Au moins un palier a DECROCHE.")
        print(">> Inspecter le trait de feutre courroie/poulies AVANT de relancer :")
        print("   trait decale = courroie, trait intact = moteur.")


if __name__ == "__main__":
    main()
