"""
Tests du pilote du viewer (tache 14.6).

Ce que ces tests protegent tient en trois phrases.

  1. **LA SEQUENCE DE MISE EN SERVICE.** Sans fins de course, le seul
     chemin vers READY est connecter -> moteurs -> jog -> declarer
     l'origine. Chaque marche est un bouton du panneau, et sauter la
     precedente doit se voir tout de suite, pas au moment ou le bras
     part.
  2. **L'ARRET PENDANT LE MOUVEMENT.** `run()` bloque plusieurs
     secondes ; c'est exactement le moment ou l'on veut pouvoir
     l'interrompre. Un arret qui ferait la queue derriere le mouvement
     qu'il vise serait un bouton de decoration.
  3. **LE FIL NE DOIT JAMAIS MOURIR EN SILENCE.** Une commande refusee
     est un message d'erreur ; elle ne doit ni tuer le fil, ni lacher
     le port -- perdre le port, c'est perdre l'origine posee a la main.

Tout se joue contre `FakeRobot`. Une divergence connue est rappelee la
ou elle compte : le faux robot ne modelise pas `lastFast`, donc un
arret en pleine vitesse le laisse en READY quand la vraie carte passe
en ALARM.
"""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np
import pytest

from delta.config import load_config
from delta.kinematics import DeltaKinematics
from delta.motion import plan_waypoints, to_steps
from delta.server.pilot import Pilot

CONFIG = Path(__file__).parent.parent / "configs" / "delta_v1.yaml"

REFERENCE = np.array([
    [-60.0, -60.0, -260.0],
    [-60.0, -60.0, -305.0],
    [60.0, 60.0, -305.0],
    [60.0, 60.0, -260.0],
])


@pytest.fixture(scope="module")
def setup():
    cfg, der = load_config(CONFIG)
    return cfg, der, DeltaKinematics(cfg, der)


@pytest.fixture()
def pilot(setup):
    cfg, der, _kin = setup
    p = Pilot(cfg, der)
    yield p
    p.close()


@pytest.fixture()
def pret(pilot):
    """Un pilote branche, moteurs sous tension, origine posee."""
    pilot.submit("connect", fake=True)
    pilot.submit("motors", on=True)
    pilot.submit("zero", deg=0.0)
    _attendre(pilot, lambda: pilot.state_message()["can_run"])
    pilot.drain()
    return pilot


def _attendre(pilot, condition, timeout_s: float = 10.0) -> None:
    fin = time.monotonic() + timeout_s
    while time.monotonic() < fin:
        if condition():
            return
        time.sleep(0.02)
    raise AssertionError(
        f"le pilote n'a pas atteint l'etat attendu ; il est en "
        f"{pilot.state_message()}"
    )


def _messages(pilot, kind: str) -> list[dict]:
    return [m for m in pilot.drain() if m["type"] == kind]


def _programme(setup, speed: float = 1.0):
    cfg, der, kin = setup
    resultat = plan_waypoints(kin, REFERENCE, cfg, der)
    return to_steps(resultat.trajectory, cfg, der, speed=speed)


# ---------------------------------------------------------------- sequence


def test_un_pilote_neuf_ne_parle_a_personne(pilot):
    """Ouvrir le viewer ne doit toucher aucun port. Connecter est un clic."""
    etat = pilot.state_message()
    assert etat["connected"] is False
    assert etat["can_run"] is False
    assert pilot.drain() == []


def test_connexion_annonce_le_firmware(pilot):
    pilot.submit("connect", fake=True)
    _attendre(pilot, lambda: pilot.connected)
    etat = pilot.state_message()
    assert etat["connected"] is True
    assert etat["firmware"] is not None
    # Moteurs relaches apres une connexion : la carte vient de
    # redemarrer, et le panneau ne doit pas laisser croire l'inverse.
    assert etat["motors"] is False


def test_une_deuxieme_connexion_ne_reouvre_pas_le_port(pilot):
    """Rouvrir le port redemarrerait l'Uno, donc effacerait l'origine."""
    pilot.submit("connect", fake=True)
    _attendre(pilot, lambda: pilot.connected)
    premier = pilot._client

    pilot.drain()
    pilot.submit("connect", fake=True)
    _attendre(pilot, lambda: any(
        "deja connecte" in m.get("message", "") for m in _messages(pilot, "notice")
    ))
    assert pilot._client is premier


def test_sans_origine_posee_rien_ne_peut_partir(pilot, setup):
    """READY ne s'obtient pas en le demandant : il s'obtient en posant le zero."""
    pilot.submit("connect", fake=True)
    pilot.submit("motors", on=True)
    _attendre(pilot, lambda: pilot.connected)
    pilot.drain()

    pilot.submit("run", program=_programme(setup), speed=1.0)
    _attendre(pilot, lambda: _erreurs(pilot))


_derniers = {}


def _erreurs(pilot) -> list[str]:
    """Accumule les notices d'erreur vues, sondage apres sondage."""
    vues = _derniers.setdefault(id(pilot), [])
    vues += [m["message"] for m in _messages(pilot, "notice")
             if m["level"] == "error"]
    return vues


def test_declarer_l_origine_amene_en_READY(pret):
    etat = pret.state_message()
    assert etat["state"] == "READY"
    assert etat["can_run"] is True
    assert etat["position"] == [0, 0, 0]
    assert etat["degrees"] == [0.0, 0.0, 0.0]


def test_l_origine_peut_etre_posee_a_un_angle_non_nul(pilot):
    """Le cas qui compte : « ce bras est contre sa butee basse, a -20 deg »."""
    pilot.submit("connect", fake=True)
    pilot.submit("motors", on=True)
    pilot.submit("zero", deg=-20.0)
    # A un centieme pres : un pas vaut 1/46,5 de degre, et l'origine se
    # pose forcement sur un nombre ENTIER de pas. Exiger -20,00 exact
    # serait exiger du firmware une resolution qu'il n'a pas.
    _attendre(pilot, lambda: pilot.state_message()["degrees"]
              == pytest.approx([-20.0] * 3, abs=0.02))
    # Le zero declare deplace le repere, pas le bras : la position en
    # pas devient celle qui CORRESPOND a -20 deg.
    assert pilot.state_message()["position"][0] < 0


def test_jog_bouge_l_axe_demande_et_lui_seul(pret):
    pret.submit("jog", axis=1, steps=250, rate=800)
    # Attendre la FIN du jog, pas seulement la premiere position vue :
    # `wait_jog_done` sonde l'etat pendant le mouvement, et un test qui
    # regarderait la position sans regarder `busy` conclurait sur une
    # lecture prise au milieu.
    _attendre(pret, lambda: pret.busy == ""
              and pret.state_message()["position"] == [0, 250, 0])


def test_jog_sur_un_axe_inexistant_est_refuse_sans_lacher_le_port(pret):
    pret.submit("jog", axis=7, steps=100, rate=800)
    _attendre(pret, lambda: any(
        "axe 8" in m["message"] for m in _messages(pret, "notice")
    ))
    # Le port reste ouvert : le perdre couterait l'origine posee.
    assert pret.connected


def test_commande_inconnue_ne_tue_pas_le_fil(pret):
    pret.submit("cabriole")
    _attendre(pret, lambda: any(
        "inconnue" in m["message"] for m in _messages(pret, "notice")
    ))
    pret.submit("jog", axis=0, steps=50, rate=800)
    _attendre(pret, lambda: pret.state_message()["position"] == [50, 0, 0])


# ---------------------------------------------------------------- execution


def test_une_trajectoire_complete_arrive_a_bon_port(pret, setup):
    prog = _programme(setup, speed=1.0)
    pret.submit("run", program=prog, speed=1.0)

    rapport = _attendre_rapport(pret, "trajectoire")
    assert rapport["aborted"] is False
    assert rapport["segments"] == prog.n_segments
    assert rapport["end_state"] == "READY"
    assert rapport["conforme"] is True
    assert rapport["position"] == list(prog.end_steps)


def test_l_approche_precede_la_trajectoire_et_le_dit(pret, setup):
    """Le robot est au zero, la trajectoire commence ailleurs."""
    prog = _programme(setup, speed=1.0)
    pret.submit("run", program=prog, speed=1.0)

    vues = []
    _attendre_rapport(pret, "trajectoire", collecte=vues)
    approches = [m for m in vues
                 if m["type"] == "robot_progress" and m["phase"] == "approche"]
    assert approches, "aucun avancement d'approche n'a ete signale"
    dit = [m for m in vues if m["type"] == "notice" and "approche" in m["message"]]
    assert dit


def test_l_approche_ne_va_jamais_plus_vite_que_la_trajectoire(pret, setup):
    """Garde de PREVISIBILITE : demander 0,2 doit valoir pour tout le trajet.

    L'approche est un point-a-point articulaire, assez long pour
    atteindre le plafond `joint_speed_max`, alors que la trajectoire
    reste bridee par ses contraintes cartesiennes. Sans ce bridage, le
    tout PREMIER mouvement part plus vite que celui qu'on voulait
    essayer.
    """
    prog = _programme(setup, speed=0.2)
    pret.submit("run", program=prog, speed=0.2)

    vues = []
    _attendre_rapport(pret, "trajectoire", collecte=vues)
    annonce = [m["message"] for m in vues
               if m["type"] == "notice" and m["message"].startswith("approche :")]
    assert annonce, "l'approche n'a pas annonce sa pointe"
    pointe = float(annonce[0].split("pointe")[1].replace(",", "").split()[0])
    assert pointe <= prog.peak_rate + 1


def test_l_arret_interrompt_le_mouvement_en_cours(pret, setup):
    """Le bouton rouge, pendant que `run()` bloque.

    C'est tout l'interet du fil dedie : la demande d'arret ne fait pas
    la queue derriere le mouvement qu'elle vise.
    """
    prog = _programme(setup, speed=1.0)
    pret.submit("run", program=prog, speed=1.0)
    _attendre(pret, lambda: pret.busy != "")

    time.sleep(0.4)
    pret.submit("abort")

    rapport = _attendre_rapport(pret, None)
    assert rapport["aborted"] is True
    assert rapport["conforme"] is not True
    # Le faux robot ne modelise pas `lastFast` : il revient en READY la
    # ou la vraie carte passerait en ALARM au-dela de 627 pas/s
    # (`segment_3axes.ino`, `finishRun`). Ce test fige donc la
    # MECANIQUE de l'arret, pas son cout en position.
    assert rapport["end_state"] in ("READY", "ALARM")


def test_apres_un_arret_le_pilote_reste_utilisable(pret, setup):
    pret.submit("run", program=_programme(setup, speed=1.0), speed=1.0)
    _attendre(pret, lambda: pret.busy != "")
    pret.submit("abort")
    _attendre_rapport(pret, None)

    _attendre(pret, lambda: pret.busy == "")
    assert pret.connected
    depart = pret.state_message()["position"][0]
    pret.submit("jog", axis=0, steps=40, rate=800)
    _attendre(pret, lambda: pret.busy == ""
              and pret.state_message()["position"][0] == depart + 40)


def test_fermer_relache_les_moteurs(setup):
    """Relacher AVANT de fermer : couper le 12 V sur des bobines
    alimentees a deja coute trois drivers au banc."""
    cfg, der, _kin = setup
    p = Pilot(cfg, der)
    p.submit("connect", fake=True)
    p.submit("motors", on=True)
    _attendre(p, lambda: p.state_message()["motors"] is True)
    faux = p._link

    p.close()
    assert p.connected is False
    assert faux.motors_on is False


def _attendre_rapport(pilot, phase, timeout_s: float = 30.0, collecte=None):
    """Attend un `robot_report`, en gardant tout ce qui passe avant."""
    fin = time.monotonic() + timeout_s
    while time.monotonic() < fin:
        for m in pilot.drain():
            if collecte is not None:
                collecte.append(m)
            if m["type"] == "robot_report" and (phase is None or m["phase"] == phase):
                return m
        time.sleep(0.02)
    raise AssertionError(f"aucun rapport « {phase} » en {timeout_s:.0f} s")


# ---------------------------------------------------------------- auditeurs


def test_chaque_auditeur_recoit_TOUT(pilot):
    """Deux onglets ne se partagent pas les messages, ils les reçoivent tous.

    Le défaut trouvé en faisant tourner l'application le 2026-09-04 :
    avec une file unique, chaque message partait chez UN SEUL auditeur,
    au hasard de qui la vidait le premier. Un onglet ratait le
    `robot_report` et restait sur une barre d'avancement sans fin -- et
    le fil du pilote a d'abord été soupçonné à tort.
    """
    a = pilot.subscribe()
    b = pilot.subscribe()

    pilot.emit_notice("info", "un")
    pilot.emit_notice("info", "deux")

    recu_a = [m["message"] for m in pilot.drain(a)]
    recu_b = [m["message"] for m in pilot.drain(b)]
    assert recu_a == ["un", "deux"]
    assert recu_b == ["un", "deux"]


def test_un_auditeur_parti_ne_recoit_plus_rien(pilot):
    """Sinon la file d'un onglet fermé enflerait indéfiniment."""
    a = pilot.subscribe()
    pilot.unsubscribe(a)
    pilot.emit_notice("info", "après le départ")
    assert pilot.drain(a) == []


def test_un_auditeur_qui_ne_vide_plus_ne_fait_pas_enfler_la_memoire(pilot):
    """Un onglet figé ne doit ni ralentir le fil, ni manger le serveur."""
    from delta.server.pilot import SUB_MAXLEN

    a = pilot.subscribe()
    for i in range(SUB_MAXLEN + 50):
        pilot.emit_notice("info", str(i))

    recu = pilot.drain(a)
    assert len(recu) == SUB_MAXLEN
    # Ce sont les PLUS VIEUX qu'on perd : sur un flux d'état, le dernier
    # message est celui qui compte.
    assert recu[-1]["message"] == str(SUB_MAXLEN + 49)


# ---------------------------------------------------------------- suivi


def _suivre(pilot, setup, speed=1.0):
    """Lance la trajectoire de référence et récolte tout ce qui passe."""
    prog = _programme(setup, speed=speed)
    pilot.submit("run", program=prog, speed=speed)
    vues = []
    _attendre_rapport(pilot, "trajectoire", collecte=vues)
    return prog, vues


def test_l_ecran_recoit_le_chemin_de_l_APPROCHE(pret, setup):
    """L'approche n'est pas affichée : sans son chemin, le robot dessiné
    sauterait d'un bond au départ pendant que le vrai bras y va en une
    seconde."""
    _, vues = _suivre(pret, setup)
    motions = [m for m in vues if m["type"] == "robot_motion"]
    approche = [m for m in motions if m["phase"] == "approche"]
    assert approche, "aucun chemin d'approche envoyé"

    ech = approche[0]["samples"]
    assert ech is not None
    n = len(ech["times"])
    assert n > 2
    assert len(ech["points"]) == n and len(ech["thetas_deg"]) == n
    # Le temps couvre la durée annoncée, et il est croissant.
    assert ech["times"][0] == 0.0
    assert ech["times"][-1] == pytest.approx(approche[0]["duration"], abs=1e-3)
    assert all(b >= a for a, b in zip(ech["times"], ech["times"][1:]))


def test_la_trajectoire_n_est_PAS_renvoyee_a_l_ecran(pret, setup):
    """Le fond du sujet : elle est déjà affichée.

    La renvoyer ouvrirait un second chemin entre le plan et l'écran,
    donc la possibilité qu'ils divergent. Le viewer rejoue ce qu'il
    montre ; le serveur ne donne que le tempo.
    """
    prog, vues = _suivre(pret, setup, speed=0.5)
    traj = [m for m in vues
            if m["type"] == "robot_motion" and m["phase"] == "trajectoire"]
    assert len(traj) == 1
    assert traj[0]["samples"] is None
    assert traj[0]["speed"] == 0.5
    assert traj[0]["duration"] == pytest.approx(prog.duration, abs=1e-3)


def test_la_tete_de_lecture_avance_et_reste_dans_la_trajectoire(pret, setup):
    """Ce que l'écran affiche doit rester DANS le mouvement en cours.

    Le temps est rendu dans la base de temps de la trajectoire affichée
    (échelle 1), pas dans celle du programme : c'est ce qui permet au
    viewer de rejouer l'objet qu'il a déjà, sans conversion de son côté.
    """
    cfg, der, kin = setup
    affichee = plan_waypoints(kin, REFERENCE, cfg, der).trajectory.times[-1]

    _, vues = _suivre(pret, setup, speed=0.5)
    tetes = [m for m in vues if m["type"] == "robot_playhead"
             and m["phase"] == "trajectoire"]
    assert len(tetes) > 5, "la tête de lecture n'a pratiquement rien émis"

    ts = [m["t"] for m in tetes]
    assert ts[0] == pytest.approx(0.0, abs=0.05)
    assert all(b >= a for a, b in zip(ts, ts[1:])), "elle doit être croissante"
    # Elle peut dépasser un peu : la machine met toujours un rien de plus
    # que l'annonce. Le viewer borne à la durée affichée (`seek`).
    assert ts[-1] <= affichee * 1.15


def test_chaque_phase_annonce_sa_fin(pret, setup):
    """Sans quoi l'écran resterait figé sur la dernière pose reçue."""
    _, vues = _suivre(pret, setup)
    fins = [m["phase"] for m in vues if m["type"] == "robot_motion_end"]
    assert "approche" in fins and "trajectoire" in fins


def test_la_tete_de_lecture_repart_de_zero_a_chaque_phase(pret, setup):
    """L'approche et la trajectoire ont chacune leur base de temps."""
    _, vues = _suivre(pret, setup)
    par_phase = {}
    for m in vues:
        if m["type"] == "robot_playhead":
            par_phase.setdefault(m["phase"], []).append(m["t"])
    assert set(par_phase) == {"approche", "trajectoire"}
    for phase, ts in par_phase.items():
        assert ts[0] == pytest.approx(0.0, abs=0.05), phase
