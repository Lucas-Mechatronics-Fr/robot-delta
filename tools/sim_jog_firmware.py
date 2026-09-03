"""
Miroir Python du generateur de pas de `Firmware/jog_3axes/jog_3axes.ino`.

POURQUOI CE FICHIER EXISTE

`arduino-cli` n'est pas installe sur ce poste : aucune modification du
croquis n'est compilee avant d'etre proposee. Mais ce n'est pas la
syntaxe qui casse un generateur de pas, c'est l'arithmetique entiere --
que le compilateur ne verrait pas davantage. On la rejoue donc ici, avec
les memes largeurs d'entiers, AVANT d'ecrire la moindre ligne de C.

CE QU'IL MESURE, ET POURQUOI PAS LA DUREE

La console mesure deja la duree totale d'un mouvement. Elle est aveugle
a la panne du 2026-09-03, et il faut comprendre pourquoi avant de lire
la suite.

Dans `serviceJog()`, l'echeance suivante vaut `m.nextStepUs += m.c` :
elle est calculee depuis l'echeance PREVUE, jamais depuis l'instant
reel. Un retard ne s'accumule donc jamais -- un pas servi en retard est
suivi d'un pas servi immediatement. La duree totale retombe exactement
sur le nominal pendant que les intervalles sont irreguliers.

C'est l'irregularite qui desynchronise un pas-a-pas, pas l'horaire
moyen. Ce fichier mesure donc la GIGUE : de combien un pas peut arriver
en retard sur son echeance, et ce que ca represente par rapport a
l'intervalle nominal.

MESURE QUI A MOTIVE CE TRAVAIL (delta assemble, 2026-09-03)

    1 axe  a 12 545 pas/s  ->  12 545 impulsions/s  ->  PARFAIT
    3 axes a 12 545 pas/s  ->  37 600 impulsions/s  ->  saute
    3 axes a  6 000 pas/s  ->  18 000 impulsions/s  ->  propre

Meme cadence par axe, meme regime moteur, meme courant : seul le total
change. Le seuil observe tombe vers 20 000 impulsions/s.

Usage :
    python tools/sim_jog_firmware.py
    python tools/sim_jog_firmware.py --sensibilite
"""

from __future__ import annotations

import argparse
import math

# --- Parametres du firmware ---------------------------------------

JOG_RAMP_DIV = 5          # la rampe vaut course / 5 (croquis 0.4+)
U32 = 0xFFFFFFFF

# --- Couts estimes d'un ATmega328P a 16 MHz, en microsecondes ------
#
# CE SONT DES ESTIMATIONS, PAS DES MESURES. Elles ne sont pas le
# fondement de la conclusion : `--sensibilite` balaie le cout par pas
# et montre a partir d'ou la gigue devient nuisible. On a deja paye une
# fois le prix d'avoir cru une estimation de cout CPU qui collait
# parfaitement aux observations et qui etait fausse.

C_MICROS = 3.5            # un appel a micros()
C_TOUR = 2.0              # entree de loop() + les 3 tests d'activite
C_SERIE = 1.5             # pumpSerial() quand rien n'arrive

C_PULSE_ANCIEN = 11.0     # 2 x digitalWrite (~4 us) + delayMicroseconds(3)
C_PULSE_GROUPE = 2.5      # lecture-modification-ecriture PORTD, 3 axes
                          # a la fois, quel que soit leur nombre

C_NEXT_32 = 17.0          # divmod 32 bits (~15 us) + arithmetique
C_NEXT_16 = 4.0           # divmod 16 bits (~3,5 us) + le test de garde


# ==================================================================
#  L'arithmetique de rampe : original 32 bits, et le chemin rapide
# ==================================================================

def init_move(total: int, rate: int) -> dict:
    """Miroir exact de `handleJog` : etat initial d'un JogMove."""
    ramp = total // JOG_RAMP_DIV
    cmin = (1000000 + rate - 1) // rate          # arrondi SUPERIEUR
    if ramp == 0:
        c = cmin
    else:
        # Troncature, comme le cast en uint32 du croquis.
        c = int(0.676 * 2000000.0 * math.sqrt(ramp) / rate)
    if c < cmin:
        c = cmin
    return {"total": total, "remaining": total, "c": c, "cmin": cmin,
            "rest": 0, "ramp": ramp, "n": 0}


def next_delay_32(m: dict) -> None:
    """Miroir exact de `nextDelay` tel qu'il est ecrit aujourd'hui."""
    if m["ramp"] == 0:
        return
    done = m["total"] - m["remaining"]
    if done <= m["ramp"] and m["c"] > m["cmin"]:
        m["n"] += 1
        num = (2 * m["c"] + m["rest"]) & U32
        den = 4 * m["n"] + 1
        m["c"] = (m["c"] - num // den) & U32
        m["rest"] = num % den
        if m["c"] < m["cmin"]:
            m["c"] = m["cmin"]
            m["rest"] = 0
    elif m["remaining"] <= m["ramp"]:
        num = (2 * m["c"] + m["rest"]) & U32
        den = 4 * m["remaining"] - 1
        m["c"] = (m["c"] + num // den) & U32
        m["rest"] = num % den
    else:
        m["c"] = m["cmin"]
        m["rest"] = 0


#: Seuil du chemin rapide. `c < SEUIL_16` et `den < SEUIL_16`
#: garantissent `num = 2c + rest < 3 x SEUIL_16 = 49152`, donc aucun
#: debordement d'uint16 dans la division.
#:
#: Le 16 bits INCONDITIONNEL serait faux : `c0` vaut
#: 0,676 x 2e6 x sqrt(rampe) / cadence, soit 191 000 us pour une course
#: de 4 000 pas a 200 pas/s -- la cadence par defaut de la console.
#: C'est exactement le genre de piege que ce fichier existe pour
#: attraper.
SEUIL_16 = 16384


def next_delay_rapide(m: dict) -> bool:
    """Version proposee. Rend True si le chemin 16 bits a ete pris.

    Le resultat doit etre IDENTIQUE a `next_delay_32` dans tous les
    cas : le chemin rapide ne change que la largeur des entiers, jamais
    la suite de delais. `verifie_arithmetique` le demontre.
    """
    if m["ramp"] == 0:
        return False
    done = m["total"] - m["remaining"]
    if done <= m["ramp"] and m["c"] > m["cmin"]:
        m["n"] += 1
        den = 4 * m["n"] + 1
        rapide = m["c"] < SEUIL_16 and den < SEUIL_16
        num = 2 * m["c"] + m["rest"]
        assert not rapide or num <= 0xFFFF, "debordement du chemin 16 bits"
        m["c"] -= num // den
        m["rest"] = num % den
        if m["c"] < m["cmin"]:
            m["c"] = m["cmin"]
            m["rest"] = 0
        return rapide
    if m["remaining"] <= m["ramp"]:
        den = 4 * m["remaining"] - 1
        rapide = m["c"] < SEUIL_16 and den < SEUIL_16
        num = 2 * m["c"] + m["rest"]
        assert not rapide or num <= 0xFFFF, "debordement du chemin 16 bits"
        m["c"] += num // den
        m["rest"] = num % den
        return rapide
    m["c"] = m["cmin"]
    m["rest"] = 0
    return True


# ==================================================================
#  Verification : les deux versions produisent la MEME suite
# ==================================================================

def verifie_arithmetique() -> tuple[int, int, int]:
    """Rejoue les deux versions cote a cote sur un large balayage.

    Rend (cas, pas compares, pas passes par le chemin 16 bits).
    Leve AssertionError a la premiere divergence.
    """
    cas = pas = rapides = 0
    courses = (1, 2, 5, 17, 100, 312, 885, 1560, 1984, 4000, 20000)
    cadences = (1, 50, 200, 1000, 6000, 9000, 12545, 13939, 40000, 65535)
    for total in courses:
        for rate in cadences:
            cas += 1
            a, b = init_move(total, rate), init_move(total, rate)
            assert a == b
            while a["remaining"] > 0:
                a["remaining"] -= 1
                b["remaining"] -= 1
                if a["remaining"] == 0:
                    break
                next_delay_32(a)
                if next_delay_rapide(b):
                    rapides += 1
                pas += 1
                assert a["c"] == b["c"] and a["rest"] == b["rest"], (
                    "divergence a total=%d rate=%d reste=%d : "
                    "32 bits c=%d rest=%d, rapide c=%d rest=%d"
                    % (total, rate, a["remaining"],
                       a["c"], a["rest"], b["c"], b["rest"]))
    return cas, pas, rapides


# ==================================================================
#  Simulation de la boucle : la gigue
# ==================================================================

def simule(n_axes: int, rate: int, total: int, groupe: bool,
           cout_next: float, cout_pulse: float) -> dict:
    """Rejoue `loop()` et mesure le retard des pas sur leur echeance.

    `groupe=False` reproduit le croquis actuel : les axes dus sont
    servis l'un APRES l'autre, chacun payant son impulsion et son
    calcul de delai avant que le suivant soit servi. Le dernier de la
    file encaisse le cumul.

    `groupe=True` reproduit la correction : une seule ecriture de port
    envoie les impulsions des axes dus AU MEME INSTANT. Les calculs de
    delai suivent, mais ils ne retardent plus l'impulsion -- elle est
    deja partie.
    """
    axes = [init_move(total, rate) for _ in range(n_axes)]
    for m in axes:
        m["next"] = 0.0
    t = 0.0
    retard_max = 0.0
    retards = []
    while any(m["remaining"] > 0 for m in axes):
        t += C_TOUR + C_MICROS + C_SERIE
        now = t
        dus = [m for m in axes if m["remaining"] > 0 and now >= m["next"]]
        if not dus:
            # Rien a faire : on saute a la prochaine echeance, comme le
            # ferait la boucle en tournant a vide.
            prochaine = min(m["next"] for m in axes if m["remaining"] > 0)
            if prochaine > t:
                t = prochaine
            continue

        if groupe:
            t += cout_pulse                    # une impulsion pour tous
            for m in dus:
                r = t - m["next"]
                retard_max = max(retard_max, r)
                retards.append(r)
                m["remaining"] -= 1
                if m["remaining"] > 0:
                    next_delay_rapide(m)
                    m["next"] += m["c"]
                t += cout_next
        else:
            for m in dus:
                t += cout_pulse                # chacun la sienne
                r = t - m["next"]
                retard_max = max(retard_max, r)
                retards.append(r)
                m["remaining"] -= 1
                if m["remaining"] > 0:
                    next_delay_32(m)
                    m["next"] += m["c"]
                t += cout_next

    nominal = 1000000.0 / rate
    return {"retard_max": retard_max,
            "retard_moyen": sum(retards) / len(retards) if retards else 0.0,
            "nominal": nominal,
            "part": retard_max / nominal,
            "duree": t / 1e6}


# ==================================================================

def table(cout_next_a, cout_pulse_a, cout_next_b, cout_pulse_b, total=1560):
    print("  %-7s %-9s | %-22s | %-22s" % ("axes", "cadence",
                                           "ACTUEL (en file)",
                                           "CORRIGE (groupe)"))
    print("  %-7s %-9s | %10s %11s | %10s %11s"
          % ("", "imp/s", "gigue", "de l'interv.", "gigue", "de l'interv."))
    print("  " + "-" * 72)
    for n_axes in (1, 2, 3):
        for rate in (6000, 9000, 12545):
            a = simule(n_axes, rate, total, False, cout_next_a, cout_pulse_a)
            b = simule(n_axes, rate, total, True, cout_next_b, cout_pulse_b)
            print("  %-7d %-9d | %8.1f us %10.0f %% | %8.1f us %10.0f %%"
                  % (n_axes, n_axes * rate,
                     a["retard_max"], 100 * a["part"],
                     b["retard_max"], 100 * b["part"]))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--sensibilite", action="store_true",
                    help="balaie le cout par pas au lieu de le supposer")
    args = ap.parse_args()

    print()
    print("=== 1. L'arithmetique corrigee est-elle la MEME ? ===")
    print()
    cas, pas, rapides = verifie_arithmetique()
    print("  %d combinaisons (course x cadence), %d pas rejoues" % (cas, pas))
    print("  suites de delais identiques : OUI")
    print("  pas passes par le chemin 16 bits : %d sur %d (%.0f %%)"
          % (rapides, pas, 100.0 * rapides / pas))
    print("  aucun debordement d'uint16 detecte (assertions actives)")
    print()

    print("=== 2. La gigue, sur la descente de reference (1 560 pas) ===")
    print()
    table(C_NEXT_32, C_PULSE_ANCIEN, C_NEXT_16, C_PULSE_GROUPE)
    print()
    print("  Lecture : la gigue est le retard MAXIMAL d'un pas sur son")
    print("  echeance ; le pourcentage la rapporte a l'intervalle nominal.")
    print("  Un pas-a-pas decroche quand cette part devient grande, meme")
    print("  si la duree totale reste exacte -- la boucle rattrape.")
    print()

    if args.sensibilite:
        print("=== 3. Et si mes couts estimes sont faux ? ===")
        print()
        print("  Gigue a 3 axes, selon le cout reel d'un pas (en file) :")
        print()
        print("  %-14s %12s %12s %12s"
              % ("cout/pas", "6 000", "9 000", "12 545"))
        for cout in (5, 10, 15, 20, 26, 35, 50):
            ligne = "  %-14s" % ("%d us" % cout)
            for rate in (6000, 9000, 12545):
                r = simule(3, rate, 1560, False, cout * 0.6, cout * 0.4)
                ligne += " %11.0f %%" % (100 * r["part"])
            print(ligne)
        print()
        print("  La conclusion ne depend pas du chiffre exact : des que le")
        print("  cout par pas approche le tiers de l'intervalle nominal, la")
        print("  gigue a 3 axes depasse l'intervalle lui-meme.")
        print()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
