"""
Console de jog interactive -- mise en service, axe par axe.

POURQUOI CE SCRIPT EXISTE, ET PAS JUSTE `delta jog` EN BOUCLE

Ouvrir le port serie fait basculer DTR, donc redemarre l'Uno
(transport.py, BOOT_DELAY_S). Chaque invocation de `delta jog` paie
donc deux secondes de reset -- mais surtout, elle REMET LE FIRMWARE A
ZERO : position (0,0,0) et etat BOOT.

Tant qu'on declare une origine nulle, ca ne se voit pas. Des qu'on
declare une origine NON nulle -- typiquement « ce bras est contre sa
butee basse, donc a -20 deg » -- le reset suivant fait oublier
l'offset au firmware, qui se croit a 0 deg alors que le bras est a
-20 deg. La garde de butee raisonne alors sur un repere faux et
autorise 110 deg de course reelle. C'est exactement le mouvement
qu'elle est censee refuser.

D'ou cette console : UNE ouverture de port, UNE session. Le zero pose
au debut reste valable pour tous les jogs qui suivent.

C'est aussi pour cette raison que `traj` vit ici et pas seulement dans
`delta run` : lancer une trajectoire depuis un autre processus rouvre le
port, donc redemarre la carte, donc relache les moteurs AVANT qu'on ait
declare l'origine. Verifie le 2026-09-03 : ouvrir sans armer DTR ne
l'evite pas, la carte repond `BOOT` dans les deux cas.

Usage :
    python tools/jog_console.py configs/delta_v1.yaml --port COM5
    python tools/jog_console.py configs/delta_v1.yaml --fake
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections import namedtuple
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from delta.config import ConfigError, load_config          # noqa: E402
from delta.kinematics import DeltaKinematics, check_point  # noqa: E402
from delta.motion import (                                 # noqa: E402
    joint_step_limits,
    joint_steps,
    steps_to_deg,
)

AIDE = """
  1 2 3        choisir l'axe courant
  + / -        deplacer de <incr> pas dans un sens ou l'autre
  <entier>     deplacer de ce nombre de pas (signe)
  g x,y,z      aller a cette position cartesienne (mm) -- voir plus bas
  h            revenir au zero (0 pas sur les 3 axes)
  traj [v]     rejouer la trajectoire de reference (defaut v=0.2)
               -- demande SEGMENT/START, donc segment_3axes 0.7
  p <n>        regler l'increment (pas)
  v <n>        regler la cadence (pas/s)
  t <n>        regler la tranche du goto (pas, defaut 100)
  z            declarer la position COURANTE comme origine (0 deg)
  Z <deg>      declarer la position courante comme <deg> degres
  s            afficher l'etat
  f            basculer le forcage des butees (dangereux)
  ?            cette aide
  q            quitter (moteurs relaches)

  `g` decoupe le trajet en tranches et lance les trois axes ENSEMBLE
  a chaque tranche, a des cadences proportionnelles a leurs courses :
  ils partent et arrivent en meme temps. Le chemin suit donc la droite
  articulaire -- mais seulement aux extremites de chaque tranche, car
  chaque axe garde sa propre rampe. Un trajet cartesien maitrise
  demande SEGMENT/START (phase 7), pas ce firmware.

  `h` n'est PAS une prise d'origine : sans fin de course, on ne
  retrouve pas le zero, on y revient en comptant des pas. Sa cible
  etant articulaire (0 pas), elle ne passe ni par la cinematique
  inverse ni par le volume de travail -- le zero est justement
  hors de ce volume, 46 mm au-dessus de son plafond.

  Chaque mouvement affiche sa duree REELLE contre la duree que la
  rampe du firmware impose. Un ecart que la latence de mesure
  n'explique pas signe une boucle `loop()` saturee : l'Uno n'arrive
  plus a sortir les impulsions a l'heure. Une alimentation qui
  s'affaisse, elle, perd des pas SANS allonger la duree -- c'est ce
  qui distingue les deux pannes.

  `t` regle la taille des tranches : plus grand = plus fluide (moins
  d'arrets), plus petit = plus proche de la droite. La VERIFICATION
  des poses, elle, ne depend pas de ce reglage.
"""


#: Borne basse de cadence servant UNIQUEMENT au repli de duree, quand
#: le firmware ne sait pas signaler la fin d'un jog (avant la 0.2).
#: Depuis la 0.5 la rampe demarre plus haut que ca -- entre 300 et 500
#: pas/s selon la course -- donc la borne est large, ce qui est
#: exactement ce qu'on veut d'un garde-fou de secours.
JOG_START_RATE = 120

#: Finesse de validation de la droite articulaire, en pas de l'axe le
#: plus charge. Sans rapport avec la taille des tranches d'execution.
PAS_VALIDATION = 25

#: Diviseur de rampe du firmware (`JOG_RAMP_DIV`, depuis la 0.4) : la
#: rampe vaut la course / 5. Doit rester aligne sur jog_3axes.ino --
#: c'est ce rapport qui fixe l'acceleration, donc la validite de tout
#: ce qui suit. Un firmware 0.3 rampait sur 300 pas fixes : le calcul
#: ci-dessous serait alors faux, d'ou l'avertissement de version.
JOG_RAMP_DIV = 5

#: Periode de sondage de `FLAG_JOG_ACTIVE` pendant un mouvement.
#:
#: Elle borne la precision de la mesure de duree : on apprend l'arret
#: au plus tard un sondage apres qu'il a eu lieu. La descendre
#: rendrait la mesure plus fine MAIS fausserait ce qu'elle mesure --
#: chaque GET_STATUS occupe la meme boucle `loop()` que la generation
#: de pas, or c'est justement la saturation de cette boucle qu'on
#: cherche a mettre en evidence. Sonder deux fois plus vite, c'est
#: charger le suspect pendant l'interrogatoire.
JOG_SONDAGE_S = 0.01


def _accel_rampe(rate, tranche):
    """Acceleration imposee par la rampe du firmware, en pas/s2.

    Depuis le firmware 0.5 la rampe est a acceleration CONSTANTE, et
    sa longueur vaut le cinquieme de la course. L'acceleration en
    decoule entierement : a = cadence^2 / (2 . rampe). Pic et moyenne
    se confondent, ce qui n'etait pas le cas des rampes lineaires en
    nombre de pas des versions 0.3 et 0.4 -- la 0.4 montait au double
    de sa moyenne en fin de rampe, et cette formule-ci la sous-estimait
    donc d'un facteur deux.

    La tranche joue lineairement et en sens inverse de la cadence :
    elle EST la course de l'axe le plus charge, donc une tranche deux
    fois plus grande donne une rampe deux fois plus longue, donc une
    acceleration deux fois moindre.

    La tranche joue en sens inverse, et lineairement : elle EST la
    course de l'axe le plus charge, donc une tranche deux fois plus
    grande donne une rampe deux fois plus longue, donc une
    acceleration deux fois moindre. Grandes tranches et hautes
    cadences vont ensemble ; c'est le petit `t` qui est brutal.
    """
    ramp = max(1, tranche // JOG_RAMP_DIV)
    return rate ** 2 / (2.0 * ramp)


def _tranche_min(rate, accel_max):
    """Plus petite tranche qui garde la rampe sous `accel_max`.

    Le detour par la LONGUEUR de rampe n'est pas cosmetique : le
    firmware calcule `course / 5` en division ENTIERE. Resoudre
    directement en `tranche` donne une valeur qui, une fois tronquee,
    raccourcit la rampe et repasse au-dessus de la limite. On arrondit
    donc la rampe au pas superieur, puis on multiplie.
    """
    ramp = math.ceil(rate ** 2 / (2.0 * accel_max))
    return JOG_RAMP_DIV * ramp


def _cadence_max(tranche, accel_max):
    """Cadence la plus haute qu'une tranche de cette taille supporte."""
    ramp = max(1, tranche // JOG_RAMP_DIV)
    return math.sqrt(2.0 * ramp * accel_max)


def _diagnostic_cadence(der, rate, tranche, course=None):
    """Les lignes decrivant ce qu'impose le couple (cadence, tranche)."""
    a = _accel_rampe(rate, tranche)
    a_max = der.joint_accel_max_steps_s2
    lignes = [
        f"  cadence  {rate} pas/s ({rate / der.steps_per_deg:.0f} deg/s), "
        f"acceleration {a:.0f} pas/s2 ({a / der.steps_per_deg:.0f} deg/s2) "
        f"pour un maximum mesure de {a_max / der.steps_per_deg:.0f}"
    ]
    if a > a_max:
        t_min = _tranche_min(rate, a_max)
        if course is None:
            conseil = f"monte la tranche a t {t_min} ou baisse la cadence"
        elif course >= t_min:
            # Une tranche unique suffit. Conseiller `t_min` serait un
            # piege : le decoupage repartit la course en parts EGALES,
            # donc t_min redonnerait deux tranches plus petites que
            # t_min. La seule valeur sure est la course entiere.
            conseil = f"monte la tranche a t {course} (le trajet d'une traite)"
        else:
            conseil = (f"la course de {course} pas est trop courte pour cette "
                       f"cadence -- baisse a v {_cadence_max(course, a_max):.0f}")
        lignes.append("  *** RAMPE TROP RAIDE *** " + conseil)
    return lignes


#: Duree reelle d'un mouvement contre la duree calculee.
#:
#: `envoi` : temps passe a emettre les commandes JOG (hors mouvement
#: du dernier axe). `reel` : de la derniere commande emise a l'arret
#: constate. `calc` : ce que le firmware DEVRAIT mettre. `sur` : faux
#: quand `FLAG_JOG_ACTIVE` n'a jamais ete vu leve, auquel cas `reel`
#: ne veut rien dire.
Mesure = namedtuple("Mesure", "envoi reel calc sur")


def _duree_theorique(pas, rate, div=JOG_RAMP_DIV):
    """Duree qu'un jog de `pas` pas a `rate` pas/s DOIT prendre, en s.

    C'est une SIMULATION de l'arithmetique entiere du firmware, pas une
    formule fermee. Le detour est delibere : la rampe d'Austin du
    croquis 0.5 est une recurrence a division entiere avec report du
    reste, et toute forme analytique en est une approximation. Or ce
    qu'on veut mesurer ici -- l'ecart entre le temps prevu et le temps
    passe -- se compte en pourcents. Une approximation a 2 % de la
    duree noierait le signal qu'on cherche.

    Rejouer la recurrence pas a pas coute quelques centaines de
    microsecondes pour un mouvement de 1 560 pas, et ne peut pas
    diverger du firmware tant que les deux suites sont les memes.

    Validation : rend 0,1794 s pour 1 560 pas a 12 000 pas/s, la ou
    l'en-tete du croquis annonce 0,181 s pour ce meme trajet.

    ATTENTION -- MIROIR. Cette fonction reproduit `handleJog` et
    `nextDelay` de `Firmware/jog_3axes/jog_3axes.ino`. Toute
    modification de la rampe du croquis la rend fausse EN SILENCE :
    elle continuera de rendre un nombre credible. Voir le meme
    avertissement sur `_accel_rampe`.
    """
    total = abs(int(pas))
    if total <= 1 or rate <= 0:
        return 0.0

    ramp = total // div
    cmin = (1000000 + rate - 1) // rate          # arrondi SUPERIEUR
    n = 0
    rest = 0
    if ramp == 0:
        c = cmin
    else:
        # Troncature, comme le cast en uint32 du croquis.
        c = int(0.676 * 2000000.0 * math.sqrt(ramp) / rate)
    if c < cmin:
        c = cmin

    remaining = total
    t_us = 0
    while True:
        remaining -= 1                            # apres pulse()
        if remaining == 0:
            return t_us / 1e6
        if ramp != 0:
            done = total - remaining
            if done <= ramp and c > cmin:
                n += 1
                num = 2 * c + rest
                den = 4 * n + 1
                c -= num // den
                rest = num % den
                if c < cmin:
                    c = cmin
                    rest = 0
            elif remaining <= ramp:
                num = 2 * c + rest
                den = 4 * remaining - 1
                c += num // den
                rest = num % den
            else:
                c = cmin
                rest = 0
        t_us += c


def _lignes_mesure(m, tranches=1):
    """Le verdict duree reelle / duree calculee, en lignes a imprimer.

    Le seuil n'est pas un pourcentage arbitraire : on ne signale que
    ce que la LATENCE DE MESURE ne peut pas expliquer. Chaque tranche
    coute au plus un sondage de retard, donc un exces superieur au
    double de ce budget ne vient pas de l'instrument.

    C'est ce qui separe les deux pannes possibles : une boucle saturee
    ETIRE le mouvement, une alimentation qui s'affaisse perd des pas a
    duree nominale. Le meme symptome -- des pas manquants -- mais deux
    signatures opposees sur la duree.
    """
    if m is None or m.calc <= 0:
        return []
    if not m.sur:
        # Vrai en permanence sur le robot simule, qui termine le jog
        # dans la commande : il n'y a la aucune duree a mesurer. Sur
        # le vrai robot, c'est un mouvement fini avant le 1er sondage.
        return ["  duree    non mesurable (jog termine avant le 1er sondage)"]

    budget = tranches * JOG_SONDAGE_S
    lignes = [
        f"  duree    {m.reel * 1000:7.0f} ms mesurees contre "
        f"{m.calc * 1000:7.0f} ms calculees "
        f"({100.0 * (m.reel / m.calc - 1.0):+.0f} %)",
        f"           envoi {m.envoi * 1000:.0f} ms, "
        f"latence de mesure <= {budget * 1000:.0f} ms",
    ]
    if m.reel - m.calc > 2 * budget:
        lignes.append(
            "           *** PLUS LONG QUE CALCULE, ET PAS A CAUSE DE LA MESURE ***")
        lignes.append(
            "           signature d'une boucle loop() saturee : l'Uno n'arrive")
        lignes.append(
            "           plus a sortir les impulsions a l'heure.")
    return lignes


def _plancher(pas, rate):
    """Duree qu'un jog de `pas` pas ne peut PAS avoir finie avant.

    La rampe du firmware ne descend jamais sous `JOG_START_RATE`, donc
    aucun jog ne va plus vite que |pas| / 120. Borne large et sure :
    elle ne sert que quand le drapeau fait defaut.
    """
    if not pas or not rate:
        return 0.0
    return abs(pas) / min(rate, JOG_START_RATE) + 0.05


def _attendre_arret(client, plancher=0.0, timeout_s=30.0):
    """Rend la main quand l'axe a REELLEMENT fini de bouger.

    Simple relais vers `RobotClient.wait_jog_done`, qui porte le
    raisonnement complet. L'attente a demenage le 2026-09-04 : le
    panneau robot du viewer (`delta/server/pilot.py`) en a besoin mot
    pour mot, et deux copies d'une attente aussi subtile -- drapeau,
    repli sur une duree plancher, distinction entre les deux -- auraient
    fini par diverger sur la seule machine qui puisse les departager.

    Rend `(etat, vu_actif)`, inchange : sans `vu_actif`, on est sorti
    sur le plancher de duree, et le temps ecoule ne mesure que ce
    plancher. Toute mesure batie dessus serait un chiffre invente.
    """
    return client.wait_jog_done(
        min_duration_s=plancher, timeout_s=timeout_s, poll_s=JOG_SONDAGE_S
    )


def _pas_vers_xyz(kin, der, pas):
    """Positions en pas -> position (x, y, z) de l'effecteur, en mm.

    Passe par `steps_to_deg` au lieu de refaire la conversion : c'est la
    reciproque exacte de `joint_steps`, et deux conversions separees
    finiraient par diverger -- l'affichage designerait alors un point
    que le mouvement ne vise pas.

    Renvoie des NaN quand les trois angles ne correspondent a aucune
    pose physique. Ce n'est pas un cas theorique : sur un delta les
    bras sont couples par le plateau, et un triplet d'angles chacun
    dans ses butees peut n'avoir aucune solution de trilateration.
    """
    rad = np.deg2rad([steps_to_deg(pas[i], i, der) for i in range(3)])
    return kin.forward(rad)


def _fmt_xyz(p):
    if p is None or not np.all(np.isfinite(p)):
        return "(pose impossible)"
    return f"({p[0]:+7.1f} ; {p[1]:+7.1f} ; {p[2]:+7.1f}) mm"


def _jog_groupe(client, deltas, rate, groupe=True):
    """Avance les trois axes d'une tranche, ensemble si le firmware sait.

    Les cadences sont PROPORTIONNELLES aux courses : l'axe qui a le
    plus de chemin recoit `rate`, les autres moins, et les trois
    arrivent au meme instant. C'est ce qui fait de la tranche une
    portion de la droite articulaire, et non trois arcs mis bout a
    bout.

    La proportionnalite n'est pas parfaite -- chaque axe suit sa propre
    rampe, et `rate` est un entier -- donc la droite n'est tenue qu'au
    depart et a l'arrivee de chaque tranche. Ce qu'il faudrait pour la
    tenir vraiment, c'est un axe maitre et une interpolation de
    Bresenham cote firmware, c'est-a-dire SEGMENT/START.

    `groupe=False` retombe sur l'envoi sequentiel, pour les firmwares
    anterieurs a 0.3 qui refusent un 2e jog tant que le 1er court.

    Rend une `Mesure` : le temps reellement passe contre celui que la
    rampe du firmware impose. C'est l'instrument qui separe une boucle
    saturee -- le mouvement s'etire -- d'une alimentation qui
    s'affaisse -- des pas manquent, mais la duree reste nominale.
    """
    course = max(abs(d) for d in deltas)
    if course == 0:
        return None

    if not groupe:
        envoi = reel = calc = 0.0
        sur = True
        for i, d in enumerate(deltas):
            if not d:
                continue
            t0 = time.monotonic()
            client.jog(i, d, rate)
            t1 = time.monotonic()
            _, vu = _attendre_arret(client, _plancher(d, rate))
            envoi += t1 - t0
            reel += time.monotonic() - t1
            calc += _duree_theorique(d, rate)
            sur = sur and vu
        return Mesure(envoi, reel, calc, sur)

    # Les axes partent en decale : le temps d'emettre trois commandes.
    # On mesure donc depuis la DERNIERE emise -- seule fenetre dont on
    # sache qu'elle couvre un mouvement entier, puisque les axes lances
    # avant ont commence plus tot et fini plus tot. Compter depuis la
    # premiere commande gonflerait la duree du decalage d'emission et
    # ferait crier la garde pour une saturation imaginaire.
    plancher = 0.0
    calc = 0.0
    t0 = time.monotonic()
    for i, d in enumerate(deltas):
        if not d:
            continue
        cadence = max(1, min(0xFFFF, int(round(rate * abs(d) / course))))
        client.jog(i, d, cadence)
        plancher = max(plancher, _plancher(d, cadence))
        calc = max(calc, _duree_theorique(d, cadence))
    t1 = time.monotonic()
    _, vu = _attendre_arret(client, plancher)
    return Mesure(t1 - t0, time.monotonic() - t1, calc, vu)


def _rejoindre(client, cfg, der, kin, cible_pas, rate, tranche,
               groupe, force, step_min, step_max, axis):
    """Amene les trois axes a une position articulaire donnee.

    Commun a `g` (cible calculee par cinematique inverse) et a `h` (le
    zero, qui est une position en PAS et n'a jamais eu besoin d'inverse
    ni de volume de travail). Tout ce qui suit le choix de la cible est
    identique : plan, validation, resume, confirmation, execution.

    Renvoie True si le mouvement a ete lance.
    """
    st = client.get_status()
    depart = list(st.position[:3])
    if list(cible_pas) == depart:
        print("  deja sur place")
        return False

    hors = [i for i in range(3)
            if not step_min[i] <= cible_pas[i] <= step_max[i]]
    if hors and not force:
        for i in hors:
            print(f"  REFUSE : {cfg.axes[i].name} irait a "
                  f"{steps_to_deg(cible_pas[i], i, der):+.2f} deg, "
                  f"butees {cfg.axes[i].angle_min:+.1f} / "
                  f"{cfg.axes[i].angle_max:+.1f}")
        return False

    tranches, poses, faute = _plan_goto(cfg, der, kin, depart, cible_pas, tranche)
    if faute is not None and not force:
        print(f"  REFUSE : {faute}")
        return False

    print(f"  depart   {_fmt_xyz(_pas_vers_xyz(kin, der, depart))}")
    print(f"  arrivee  {_fmt_xyz(_pas_vers_xyz(kin, der, cible_pas))}")
    for i in range(3):
        ecart = cible_pas[i] - depart[i]
        print(f"    {cfg.axes[i].name} {ecart:+7d} pas "
              f"({ecart / der.steps_per_deg:+7.2f} deg)")

    # Le chemin n'etant pas maitrise, le seul garde-fou honnete est de
    # MONTRER jusqu'ou il sort du volume declare, et de laisser
    # trancher. Bloquer serait pire : une interpolation articulaire
    # entre deux points du cylindre en sort presque toujours un peu.
    ws = cfg.workspace
    if ws is not None and poses:
        pts = np.array([q for q in poses if np.all(np.isfinite(q))])
        if len(pts):
            r_max = float(np.max(np.hypot(pts[:, 0], pts[:, 1])))
            z_lo, z_hi = float(np.min(pts[:, 2])), float(np.max(pts[:, 2]))
            deborde = (r_max > ws.radius or z_lo < ws.z_min or z_hi > ws.z_max)
            print(f"  chemin   R max {r_max:.1f} (limite {ws.radius:.0f}), "
                  f"Z de {z_lo:.1f} a {z_hi:.1f} "
                  f"(limite {ws.z_min:.0f} a {ws.z_max:.0f})"
                  f"{'   *** SORT DU VOLUME DECLARE ***' if deborde else ''}")

    mode = ("3 axes menes de front" if groupe
            else "axes l'un apres l'autre -- firmware < 0.3")
    # La tranche REELLE, pas la nominale. Le decoupage repartit la
    # course en `n` parts egales : demander t=960 sur 1560 pas donne
    # deux tranches de 780, donc une rampe plus courte -- et une
    # acceleration plus forte -- que ce que `t` laisse croire. Juger
    # sur le nominal reviendrait a valider un mouvement qui n'est pas
    # celui qu'on va executer.
    reelle = max((max(abs(d) for d in tr) for tr in tranches), default=0)
    print(f"  {len(tranches)} tranche(s) de {reelle} pas "
          f"(demande : {tranche}), a {rate} pas/s, {mode}"
          + ("   [FORCE]" if force else ""))
    for _l in _diagnostic_cadence(der, rate, reelle, course=max(
            abs(cible_pas[i] - depart[i]) for i in range(3))):
        print(_l)
    try:
        if input("  envoyer ? [o/N] ").strip().lower() not in ("o", "y"):
            print("  annule")
            return False
    except (EOFError, KeyboardInterrupt):
        print("\n  annule")
        return False

    # Cumul sur les tranches : envoi, reel, calcul, fiabilite, nombre.
    # Une seule tranche suffit a diagnostiquer, mais un goto decoupe en
    # 16 tranches accumule 16 latences de sondage -- d'ou le compteur,
    # qui sert a dimensionner le budget d'erreur, pas a faire joli.
    cumul = [0.0, 0.0, 0.0, True, 0]
    try:
        for k, deltas in enumerate(tranches, 1):
            m = _jog_groupe(client, deltas, rate, groupe)
            if m is not None:
                cumul[0] += m.envoi
                cumul[1] += m.reel
                cumul[2] += m.calc
                cumul[3] = cumul[3] and m.sur
                cumul[4] += 1
            print(f"    {k}/{len(tranches)}", end="\r")
    except KeyboardInterrupt:
        # Le firmware a deja engage la position a l'acceptation :
        # s'arreter ici laisse un etat coherent, simplement pas a
        # l'arrivee.
        print("\n  INTERROMPU en cours de route")
    print()
    if cumul[4]:
        for _l in _lignes_mesure(Mesure(*cumul[:4]), tranches=cumul[4]):
            print(_l)
    print(" ", _etat(client, cfg, der, axis, kin))
    return True


def _etat(client, cfg, der, axis, kin=None):
    """Une ligne par axe : pas, degres, et l'axe courant marque."""
    st = client.get_status()
    bits = []
    for i, a in enumerate(cfg.axes):
        marque = ">" if i == axis else " "
        bits.append(
            f"{marque}{a.name} {st.position[i]:+7d} pas "
            f"{steps_to_deg(st.position[i], i, der):+7.2f} deg"
        )
    ligne = "  ".join(bits) + f"   [{st.state.name}]"
    if kin is not None:
        ligne += "\n   effecteur " + _fmt_xyz(_pas_vers_xyz(kin, der, st.position))
    return ligne


def _plan_goto(cfg, der, kin, depart, cible_pas, tranche):
    """Decoupe un mouvement articulaire en tranches et VALIDE chaque pose.

    Pourquoi des tranches, et pas trois jogs pleine course a la suite :
    le firmware de mise en service ne bouge qu'un axe a la fois, mais
    les trois bras d'un delta sont couples par le plateau. Amener un
    bras a l'arrivee pendant que les deux autres sont restes au depart,
    c'est demander une pose qui peut n'exister pour aucune position du
    plateau. Le mecanisme se coince, et les moteurs continuent de
    compter des pas -- on perd le zero sans le voir.

    En avancant les axes chacun leur tour par petits paquets, on longe
    l'interpolation articulaire, dont on sait que les deux extremites
    sont valides. On ne s'y tient pas exactement (les axes sont
    toujours decales d'une tranche), d'ou la verification par
    cinematique directe de CHAQUE pose intermediaire reellement
    traversee, avant d'envoyer le premier pas.

    Renvoie (tranches, poses, faute) ou `tranches` est la liste des
    triplets d'increments a envoyer, un triplet par tranche.
    """
    ecarts = [int(cible_pas[i] - depart[i]) for i in range(3)]
    course = max(abs(e) for e in ecarts)

    # 1. VALIDATION, sur un echantillonnage fin et INDEPENDANT de la
    #    taille des tranches. La securite ne doit pas dependre d'un
    #    reglage de confort : augmenter `t` pour un mouvement plus
    #    fluide ne doit pas, au passage, relacher le controle.
    n_val = max(1, -(-course // PAS_VALIDATION))
    poses, faute = [], None
    for k in range(1, n_val + 1):
        etape = [depart[i] + int(round(ecarts[i] * k / n_val)) for i in range(3)]
        pose = _pas_vers_xyz(kin, der, etape)
        poses.append(pose)
        if not np.all(np.isfinite(pose)):
            faute = (
                f"pose impossible a {100 * k // n_val} % du trajet "
                + ", ".join(f"{cfg.axes[i].name} {steps_to_deg(etape[i], i, der):+.1f}"
                            for i in range(3))
                + " deg : le plateau ne peut pas suivre. Approche en deux temps."
            )
            break

    # 2. DECOUPAGE D'EXECUTION. Chaque tranche fait avancer les trois
    #    axes ensemble ; `tranche` borne la course de l'axe le plus
    #    charge, les autres suivent au prorata.
    n = max(1, -(-course // max(1, tranche)))
    tranches, courant = [], list(depart)
    for k in range(1, n + 1):
        vise = [depart[i] + int(round(ecarts[i] * k / n)) for i in range(3)]
        tranches.append([vise[i] - courant[i] for i in range(3)])
        courant = vise
    return tranches, poses, faute


def _trajectoire(client, cfg, der, kin, vitesse, force):
    """Planifie et rejoue une trajectoire, SANS relacher le port.

    POURQUOI CETTE COMMANDE EXISTE ICI PLUTOT QUE DANS `delta run`

    `delta run --zero-here` est un processus a lui seul : il ouvre le
    port, donc fait basculer DTR, donc redemarre l'Uno, donc relache les
    moteurs -- et les bras tombent AVANT qu'on ait declare l'origine. Le
    zero est alors pose sur une position affaissee, et tout ce qui suit
    raisonne dans un repere faux.

    Verifie sur cette carte le 2026-09-03 : ouvrir sans armer DTR
    (`dtr = False` pose avant `open()`) ne l'evite pas, la carte repond
    `BOOT` dans les deux cas. Ce n'est donc pas contournable en logiciel.

    Ici le port est deja ouvert depuis le debut de la session : le zero
    pose avec `z` est encore valable, et c'est la seule facon d'enchainer
    « je pose l'origine » et « je lance » sans reset entre les deux.
    """
    from delta.cli import DEFAULT_WAYPOINTS, _parse_waypoints
    from delta.motion import (
        PlanningError,
        approach_program,
        check_step_limits,
        plan_waypoints,
        to_steps,
    )
    from delta.robot import RobotError, State

    try:
        waypoints = _parse_waypoints(DEFAULT_WAYPOINTS)
        resultat = plan_waypoints(kin, waypoints, cfg, der)
        prog = to_steps(resultat.trajectory, cfg, der, speed=vitesse)
    except PlanningError as exc:
        print(f"  PLANIFICATION IMPOSSIBLE : {exc}")
        return

    st = client.get_status()
    if st.state is not State.READY:
        print(f"  robot en {st.state.name}, il faut etre en READY.")
        print("  Pose l'origine avec `z` (les bras sur leur repere), ou")
        print("  `Z <deg>` si le repere n'est pas a zero degre.")
        return

    ici = tuple(st.position[: len(prog.start_steps)])

    # Les butees, sur TOUTE la trajectoire et pas seulement aux bouts,
    # en PAS et non en angles (voir `check_step_limits`). Meme garde et
    # meme code que le panneau robot du viewer -- une garde en double
    # finit par ne plus proteger la meme chose des deux cotes.
    hors = check_step_limits(prog, cfg, der)
    if hors and not force:
        print("  REFUSE : la trajectoire sort des butees")
        for ligne in hors:
            print(f"    {ligne}")
        print("  Le zero declare n'est probablement pas celui que la config")
        print("  suppose. `f` force, si tu sais ce que tu fais.")
        return

    approche = None
    if ici != prog.start_steps:
        approche = approach_program(ici, prog.start_steps, cfg, der, speed=vitesse)
        # Meme garde de previsibilite que `delta run` : l'approche est un
        # point-a-point assez long pour atteindre le plafond articulaire,
        # alors que la trajectoire reste bridee par ses contraintes
        # cartesiennes. Demander une vitesse 0.2 et voir le PREMIER
        # mouvement partir a 1,7 fois la pointe de la trajectoire va
        # contre l'intention du bouton.
        if prog.peak_rate > 0.0 and approche.peak_rate > prog.peak_rate:
            f = prog.peak_rate / approche.peak_rate
            approche = approach_program(ici, prog.start_steps, cfg, der,
                                        speed=max(vitesse * f, 1e-3))

    print(f"\n  trajectoire : {prog.n_segments} segments, {prog.duration:.3f} s "
          f"a la vitesse {vitesse:g}")
    print(f"    pointe {prog.peak_rate:,.0f} pas/s "
          f"({prog.peak_rate / der.steps_per_deg:.0f} deg/s)")
    print(f"    depart {prog.start_steps} -> arrivee {prog.end_steps} pas")
    if approche is not None:
        print(f"  approche    : {ici} -> {prog.start_steps} pas, "
              f"{approche.duration:.3f} s, pointe {approche.peak_rate:,.0f} pas/s")
        deb = [abs(a - b) / der.steps_per_deg
               for a, b in zip(ici, prog.start_steps)]
        print("    debattement " + ", ".join(f"{d:.1f}" for d in deb) + " deg")
    else:
        print("  approche    : inutile, le robot est deja au depart")

    try:
        reponse = input("\n  lancer ? [o/N] ").strip().lower()
    except (EOFError, KeyboardInterrupt):
        print()
        return
    if reponse not in ("o", "oui", "y"):
        print("  annule")
        return

    try:
        if approche is not None:
            client.run(approche)
            print("  approche terminee")
        rapport = client.run(prog)
        st = client.get_status()
        conforme = tuple(st.position) == tuple(prog.end_steps)
        print(f"\n  OK - {rapport.segments_sent} segments en "
              f"{rapport.wall_duration:.3f} s "
              f"(annonce {rapport.planned_duration:.3f}, "
              f"ecart {rapport.timing_error * 1000:+.0f} ms)")
        print(f"  buffer mini {100 * rapport.min_occupancy:.0f} %, "
              f"CRC {rapport.crc_errors}, etat {st.state.name}")
        print(f"  position {st.position} pas "
              f"({'conforme' if conforme else 'ECART'})")
        print("  Position COMMANDEE : en boucle ouverte, seul le retour au")
        print("  repere (`h`) dira si les moteurs ont vraiment suivi.")
    except RobotError as exc:
        print(f"\n  ARRET : {exc}")


def main(argv=None):
    ap = argparse.ArgumentParser(description="console de jog interactive")
    ap.add_argument("config", help="chemin du fichier YAML")
    lien = ap.add_mutually_exclusive_group(required=True)
    lien.add_argument("--port", default=None, help="port serie reel (ex. COM5)")
    lien.add_argument("--fake", action="store_true", help="robot simule")
    ap.add_argument("--steps", type=int, default=100,
                    help="increment initial en pas (defaut 100)")
    ap.add_argument("--rate", type=int, default=200,
                    help="cadence initiale en pas/s (defaut 200, volontairement lent)")
    ap.add_argument("--tranche", type=int, default=100,
                    help="pas maximum par jog pendant un goto (defaut 100, "
                         "soit environ 2 deg)")
    args = ap.parse_args(argv)

    try:
        cfg, der = load_config(args.config)
    except ConfigError as exc:
        print(f"\nCONFIGURATION INVALIDE\n{exc}\n", file=sys.stderr)
        return 1

    from delta.robot import FakeRobot, RobotClient, RobotError, SerialTransport

    if args.fake:
        link = FakeRobot.from_config(cfg)
    else:
        link = SerialTransport.from_config(cfg, port=args.port)

    step_min, step_max = joint_step_limits(der)
    kin = DeltaKinematics(cfg, der) if cfg.kind == "delta" else None
    axis, incr, rate, force = 0, args.steps, args.rate, False
    tranche = args.tranche

    client = RobotClient(link, cfg)
    try:
        info = client.connect()
        print(f"connecte : firmware {info.firmware_major}.{info.firmware_minor}, "
              f"{info.n_axes} axe(s), buffer {info.buffer_slots}")
        # Le seul moyen de distinguer un firmware qui repond « aucun jog
        # en cours » d'un firmware qui ne sait pas repondre : sa version.
        # Le dire ICI, au calme, plutot que de le laisser se manifester
        # au 2e jog d'un goto sous la forme d'un BAD_STATE.
        # Pas sur le robot simule : il termine le jog dans la commande
        # elle-meme, donc `drapeaux = 0` y est la reponse VRAIE, pas une
        # absence de reponse. La version n'y veut rien dire.
        fw = (info.firmware_major, info.firmware_minor)
        # Le robot simule termine chaque jog dans la commande elle-meme :
        # `drapeaux = 0` y est la reponse VRAIE, et rien n'y empeche
        # d'enchainer trois axes. Sa version ne dit rien de tout cela.
        groupe = args.fake or fw >= (0, 3)
        if not args.fake and fw < (0, 6):
            print("  ATTENTION : firmware anterieur a 0.6. Il sert les trois")
            print("  axes l'un APRES l'autre dans loop(), donc les impulsions")
            print("  d'un mouvement a 3 axes se decalent entre elles. Au-dela")
            print("  d'environ 20 000 impulsions/s cumulees le moteur perd des")
            print("  pas -- et la DUREE reste nominale, donc la mesure")
            print("  ci-dessous ne le verra pas. Reflashe Firmware/jog_3axes/.")
        if not args.fake and fw < (0, 5):
            print("  ATTENTION : firmware anterieur a 0.5. Sa rampe monte")
            print("  lineairement en nombre de pas, donc son acceleration")
            print("  reelle vaut le DOUBLE de celle affichee ci-dessous.")
        if not args.fake and fw < (0, 4):
            print("  ATTENTION : firmware anterieur a 0.4. Sa rampe fait 300")
            print("  pas quelle que soit la course, donc le diagnostic")
            print("  d'acceleration affiche plus bas ne s'applique PAS a lui,")
            print("  et les axes derivent davantage de la droite articulaire.")
        if not args.fake and fw < (0, 3):
            print("  ATTENTION : firmware anterieur a 0.3, il refuse un 2e jog")
            print("  tant que le 1er court. Les axes bougeront l'un APRES")
            print("  l'autre. Reflashe Firmware/jog_3axes/ pour les mener de")
            print("  front.")
        if not args.fake and fw < (0, 2):
            print("  ATTENTION : ce firmware est anterieur a 0.2, il ne")
            print("  signale pas la fin d'un jog (FLAG_JOG_ACTIVE). La")
            print("  console se rabat sur une temporisation calculee :")
            print("  plus lent, et faux si la rampe du firmware change.")
            print("  Reflashe Firmware/jog_3axes/.")
        client.motors(True)
        print(AIDE)
        print("  butees :", ", ".join(
            f"{a.name} {step_min[i]:+d}..{step_max[i]:+d} pas"
            for i, a in enumerate(cfg.axes)))
        print(" ", _etat(client, cfg, der, axis, kin))

        while True:
            try:
                invite = (f"\n[{cfg.axes[axis].name} incr={incr} v={rate}"
                          f"{' FORCE' if force else ''}] > ")
                brut = input(invite).strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not brut:
                continue

            tete, _, reste = brut.partition(" ")
            reste = reste.strip()

            if tete == "q":
                break

            if tete == "?":
                print(AIDE)
                continue

            if tete in ("1", "2", "3") and int(tete) <= len(cfg.axes):
                axis = int(tete) - 1
                print(" ", _etat(client, cfg, der, axis, kin))
                continue

            if tete == "s":
                print(" ", _etat(client, cfg, der, axis, kin))
                continue

            if tete == "f":
                force = not force
                etiquette = "ACTIF -- plus rien ne borne la course" if force else "inactif"
                print(f"  forcage des butees : {etiquette}")
                continue

            if tete == "p":
                try:
                    incr = abs(int(reste))
                except ValueError:
                    print("  usage : p <entier>")
                continue

            if tete == "t":
                try:
                    tranche = max(1, int(reste))
                except ValueError:
                    print("  usage : t <entier>")
                    continue
                for _l in _diagnostic_cadence(der, rate, tranche):
                    print(_l)
                continue

            if tete == "v":
                try:
                    v = int(reste)
                    if not 0 < v <= 0xFFFF:
                        raise ValueError
                except ValueError:
                    print("  usage : v <entier dans ]0 ; 65535]>")
                    continue
                # La vitesse max n'est pas une preference : c'est une
                # mesure au banc (tache 3.9). Au-dela, le moteur decroche
                # et la position comptee cesse d'etre la position reelle
                # -- panne silencieuse, la pire de toutes ici. Si le banc
                # dit maintenant mieux, c'est la CONFIG qu'il faut
                # corriger, pas cette garde qu'il faut contourner.
                if v > der.joint_speed_max_steps_s:
                    print(f"  REFUSE : {v} pas/s depasse la vitesse utile "
                          f"{der.joint_speed_max_steps_s:.0f} pas/s "
                          f"({v / der.steps_per_deg:.0f} deg/s pour un maximum "
                          f"de {der.joint_speed_max_steps_s / der.steps_per_deg:.0f})")
                    continue
                rate = v
                for _l in _diagnostic_cadence(der, rate, tranche):
                    print(_l)
                continue

            if tete in ("z", "Z"):
                # Poser l'origine. Le cas qui compte est `Z -20` : bras
                # amene doucement contre sa butee basse, on declare
                # l'angle vrai. C'est le homing du pauvre, et il ne
                # survit pas a un reset de la carte -- d'ou l'interet
                # de ne pas quitter cette session.
                deg = 0.0
                if tete == "Z":
                    try:
                        deg = float(reste)
                    except ValueError:
                        print("  usage : Z <degres>")
                        continue

                st = client.get_status()
                cible = list(st.position)
                # Meme convention que joint_steps : le pas 0 est a
                # home_offset, et `direction` porte le sens de cablage.
                cible[axis] = int(round(
                    (deg - math.degrees(der.home_offset_rad[axis]))
                    * der.steps_per_deg * der.direction[axis]
                ))
                client.set_position(tuple(cible))
                print(f"  {cfg.axes[axis].name} : origine posee a {deg:+.2f} deg "
                      f"({cible[axis]:+d} pas)")
                print(" ", _etat(client, cfg, der, axis, kin))
                continue

            if tete == "g":
                if kin is None:
                    print("  goto : cette configuration n'est pas un delta")
                    continue
                try:
                    coords = [float(v) for v in reste.replace(",", " ").split()]
                    if len(coords) != 3:
                        raise ValueError
                except ValueError:
                    print("  usage : g <x>,<y>,<z>   en mm")
                    continue
                cible_xyz = np.array(coords)

                # Premier filtre : le point existe-t-il seulement, et
                # tient-il dans les butees avec la marge de la config ?
                # Le message de `check_point` dit lequel des deux a
                # manque, ce qu'un simple « refuse » ne dirait pas.
                rapport = check_point(kin, cible_xyz)
                if not rapport.reachable and not force:
                    print(f"  REFUSE : {rapport.reason}")
                    continue

                # `check_point` ne regarde QUE la geometrie et les
                # butees : un point peut lui convenir tout en etant
                # hors du cylindre declare (z = -400 est atteignable a
                # 87 deg, et pourtant sous le fond du volume utile).
                # Le volume, lui, dit ou on a decide qu'on travaille.
                ws = cfg.workspace
                if ws is not None and not force:
                    r = float(np.hypot(cible_xyz[0], cible_xyz[1]))
                    if r > ws.radius or not ws.z_min <= cible_xyz[2] <= ws.z_max:
                        print(f"  REFUSE : cible hors du volume declare "
                              f"(R {r:.1f} pour {ws.radius:.0f}, "
                              f"Z {cible_xyz[2]:.1f} pour "
                              f"{ws.z_min:.0f}..{ws.z_max:.0f})")
                        continue

                cible_pas = [int(v) for v in joint_steps(kin.inverse(cible_xyz), der)]
                _rejoindre(client, cfg, der, kin, cible_pas, rate, tranche,
                           groupe, force, step_min, step_max, axis)
                continue

            if tete == "h":
                # Retour au zero. Ce N'EST PAS une prise d'origine : il
                # n'y a pas de fin de course, on ne RETROUVE pas le
                # zero, on y revient en comptant des pas. Si des pas ont
                # ete perdus en route, on revient a cote sans le savoir.
                #
                # La cible est articulaire -- 0 pas sur chaque axe --
                # donc ni cinematique inverse, ni controle du cylindre
                # de travail. C'est volontaire : le volume declare dit
                # ou l'on TRAVAILLE, pas ou l'on se gare, et le zero
                # (bras a l'horizontale, effecteur 46 mm au-dessus du
                # plafond du volume) en est justement dehors. Le faire
                # passer par `g` le ferait refuser a chaque fois.
                #
                # Ce qui reste verifie, et qui compte vraiment : les
                # butees, et la validite de chaque pose traversee.
                if kin is None:
                    print("  h : cette configuration n'est pas un delta")
                    continue
                print("  retour au zero (0 pas sur les 3 axes)")
                _rejoindre(client, cfg, der, kin, [0, 0, 0], rate, tranche,
                           groupe, force, step_min, step_max, axis)
                continue

            if tete == "traj":
                if kin is None:
                    print("  traj : cette configuration n'est pas un delta")
                    continue
                if not args.fake and fw < (0, 7):
                    print("  traj : ce firmware ne connait pas SEGMENT/START.")
                    print("  Flashe Firmware/segment_3axes (0.7 ou plus) --")
                    print("  jog_3axes les refuse par un NAK, c'est voulu.")
                    continue
                try:
                    vitesse = float(reste) if reste else 0.2
                except ValueError:
                    print("  usage : traj [vitesse 0..1]")
                    continue
                if not 0.0 < vitesse <= 1.0:
                    print("  la vitesse doit etre dans ]0 ; 1]")
                    continue
                _trajectoire(client, cfg, der, kin, vitesse, force)
                continue

            if tete == "+":
                delta_pas = incr
            elif tete == "-":
                delta_pas = -incr
            else:
                try:
                    delta_pas = int(tete)
                except ValueError:
                    print("  commande inconnue ; ? pour l'aide")
                    continue

            st = client.get_status()
            cible_pas = st.position[axis] + delta_pas
            if not step_min[axis] <= cible_pas <= step_max[axis] and not force:
                print(f"  REFUSE : {cfg.axes[axis].name} irait a "
                      f"{steps_to_deg(cible_pas, axis, der):+.2f} deg, "
                      f"butees {cfg.axes[axis].angle_min:+.1f} / "
                      f"{cfg.axes[axis].angle_max:+.1f}")
                print("  (f pour forcer, si le zero a ete pose hors butees)")
                continue

            # Le jog manuel donne la mesure de duree la PLUS PROPRE du
            # script : un seul axe, une seule commande, donc ni decalage
            # d'emission ni decoupage en tranches. C'est lui qui etalonne
            # le modele ; le `g` a trois axes se compare a cet etalon.
            t0 = time.monotonic()
            client.jog(axis, delta_pas, rate)
            t1 = time.monotonic()
            # ne rend la main qu'a l'arret reel
            _, vu = _attendre_arret(client, _plancher(delta_pas, rate))
            for _l in _lignes_mesure(Mesure(t1 - t0, time.monotonic() - t1,
                                            _duree_theorique(delta_pas, rate),
                                            vu)):
                print(_l)
            print(" ", _etat(client, cfg, der, axis, kin))

    except RobotError as exc:
        print(f"\nERREUR\n  {exc}\n", file=sys.stderr)
        return 1
    finally:
        try:
            # Relacher : sur un delta le plateau tombe, mais laisser les
            # bobines alimentees sans surveillance les fait chauffer.
            client.motors(False)
        except Exception:
            pass
        client.close()
        print("moteurs relaches, port ferme.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
