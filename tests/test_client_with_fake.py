"""
Tests du client contre le firmware simule (etape 4, tache 8.3).

C'est la verification que la doc 08 demande pour cette etape : « une
trajectoire complete exécutée contre fake.py, avec injection d'erreurs
de CRC, de trames perdues et d'un vidage de buffer -- le client doit
reagir correctement a chaque fois ».

Ces tests tournent en TEMPS REEL (l'horloge du faux robot est
`time.monotonic`), contrairement a test_fake.py qui utilise une horloge
manuelle. C'est volontaire : ce qu'on eprouve ici, c'est la boucle de
streaming elle-meme -- sa capacite a garder le buffer plein pendant que
le firmware le vide. Avec une horloge pilotee a la main, cette propriete
serait vraie par construction et le test ne prouverait rien.

Les programmes sont donc courts (~200 ms). Un seul test rejoue le
pick-and-place de reference en entier, parce que c'est le seul qui
mesure vraiment l'ecart entre la duree annoncee et la duree tenue.
"""

from __future__ import annotations

import time
from pathlib import Path as FsPath

import numpy as np
import pytest

from delta.config import load_config
from delta.kinematics import DeltaKinematics
from delta.motion import StepProgram, StepSegment, plan_waypoints, to_steps
from delta.robot import (
    EventCode,
    FakeRobot,
    HandshakeError,
    LinkTimeout,
    RobotClient,
    RobotError,
    RobotFault,
    State,
)

CONFIG = FsPath(__file__).resolve().parents[1] / "configs" / "delta_v1.yaml"

# Transposes dans le volume issu du gel de la geometrie (Q8, 2026-08-10) :
# Z [-315 ; -250] au lieu de Z [-500 ; -380].
WAYPOINTS = np.array(
    [
        [80.0, 0.0, -300.0],
        [80.0, 0.0, -265.0],
        [-80.0, 0.0, -265.0],
        [-80.0, 0.0, -300.0],
    ]
)


@pytest.fixture(scope="module")
def setup():
    cfg, der = load_config(CONFIG)
    return cfg, der, DeltaKinematics(cfg, der)


@pytest.fixture
def robot(setup):
    cfg, _der, _kin = setup
    return FakeRobot.from_config(cfg, homing_duration_s=0.02)


@pytest.fixture
def client(setup, robot):
    cfg, _der, _kin = setup
    return RobotClient(robot, cfg)


def ready(client: RobotClient) -> RobotClient:
    """BOOT -> IDLE -> HOMING -> READY."""
    client.connect()
    client.motors(True)
    client.home()
    return client


def _en_vol(injecter, cfg):
    """Declenche une panne UNE FOIS le mouvement lance.

    Le remplissage initial du buffer se fait a l'arret : une trame
    perdue pendant cette phase serait rattrapee sans consequence. Ce
    qu'on veut eprouver, c'est la perte pendant que le robot bouge.
    """
    seuil = cfg.io.buffer_slots + 5

    def callback(sent: int, total: int) -> None:
        if sent == seuil:
            injecter(1)

    return callback


def program(cfg, n: int = 40, steps: int = 5, duration_us: int = 5_000) -> StepProgram:
    """Un programme synthetique court, termine par une fin de rampe.

    Le dernier segment est volontairement lent : c'est ce qui signale au
    firmware une fin de trajectoire propre plutot qu'un assechement (le
    critere de la doc 05).
    """
    segments = [StepSegment((steps, 0, 0), duration_us) for _ in range(n)]
    segments.append(StepSegment((1, 0, 0), 20_000))
    return StepProgram(
        segments=segments,
        start_steps=(0, 0, 0),
        end_steps=(n * steps + 1, 0, 0),
        config_revision=cfg.revision,
    )


# ------------------------------------------------- Poignee de main


def test_poignee_de_main(client, setup):
    cfg, _der, _kin = setup
    info = client.connect()

    assert info.buffer_slots == cfg.io.buffer_slots
    assert info.n_axes == len(cfg.axes)


def test_buffer_annonce_different_refuse_la_connexion(setup):
    """Le piege que la doc 05 signale : une config declarant plus
    d'emplacements que le firmware n'en a ferait deborder le buffer en
    SILENCE -- des segments perdus, une trajectoire fausse, et aucun
    message d'erreur. On refuse de demarrer plutot que de le decouvrir
    en regardant le robot."""
    cfg, _der = load_config(CONFIG)
    menteur = FakeRobot.from_config(cfg)
    menteur.buffer_slots = 16
    menteur._info = menteur._info.__class__(
        protocol_version=menteur._info.protocol_version,
        firmware_major=0,
        firmware_minor=1,
        n_axes=3,
        buffer_slots=16,
    )

    with pytest.raises(HandshakeError, match="emplacements"):
        RobotClient(menteur, cfg).connect()


def test_version_de_protocole_differente_refuse_la_connexion(setup):
    cfg, _der, _kin = setup
    robot = FakeRobot.from_config(cfg, protocol_version=99)

    with pytest.raises(HandshakeError, match="version de protocole"):
        RobotClient(robot, cfg).connect()


def test_sequence_de_mise_en_route(client, robot):
    ready(client)
    assert client.state is State.READY
    assert robot.motors_on is True


# ----------------------------------------------------- Execution


def test_run_depose_tous_les_pas(client, robot, setup):
    cfg, _der, _kin = setup
    prog = program(cfg)
    ready(client)

    report = client.run(prog)

    assert robot.position == prog.end_steps
    assert report.segments_sent == prog.n_segments
    assert client.state is State.READY


def test_run_tient_l_horaire_annonce(client, robot, setup):
    """La promesse « ce que tu vois est ce que le robot fait », mesuree.

    La tolerance est volontairement large (80 ms) : elle couvre la
    poignee de main, le remplissage initial et la latence de la boucle.
    Ce qui est teste, c'est qu'on ne derive pas d'un facteur -- pas la
    milliseconde.
    """
    cfg, _der, _kin = setup
    prog = program(cfg)
    ready(client)

    report = client.run(prog)

    assert report.planned_duration == pytest.approx(0.220, abs=1e-6)
    assert abs(report.timing_error) < 0.080


def test_le_buffer_reste_bien_rempli(client, setup):
    """Le chiffre que la doc 05 demande de surveiller : sous 50 %
    d'occupation minimale, il y a un probleme a traiter avant d'y mettre
    du materiel."""
    cfg, _der, _kin = setup
    ready(client)

    report = client.run(program(cfg, n=60))

    assert report.min_occupancy > 0.5


def test_trajectoire_de_reference_complete(client, robot, setup):
    """Le pick-and-place de la doc 08, du plan aux pas, bout en bout.

    C'est la verification demandee par l'etape 4 : la meme Trajectory
    qui serait rejouee a l'ecran, convertie en pas et « executee ».
    """
    cfg, der, kin = setup
    traj = plan_waypoints(kin, WAYPOINTS, cfg, der).trajectory
    prog = to_steps(traj, cfg, der)

    ready(client)
    client.set_position(prog.start_steps)  # le robot est au point de depart

    report = client.run(prog)

    assert robot.position == prog.end_steps
    assert report.crc_errors == 0
    assert abs(report.timing_error) < 0.150
    assert report.min_occupancy > 0.5


# -------------------------------------------------- Refus en amont


def test_refuse_une_revision_de_config_differente(client, setup):
    """Calculer une trajectoire, modifier la config, executer l'ancienne
    trajectoire avec les nouveaux reglages : scenario realiste et
    desagreable, puisque les pas dependent de la transmission."""
    cfg, _der, _kin = setup
    prog = program(cfg)
    perime = StepProgram(
        segments=prog.segments,
        start_steps=prog.start_steps,
        end_steps=prog.end_steps,
        config_revision="0.0-perimee",
    )
    ready(client)

    with pytest.raises(RobotError, match="revision"):
        client.run(perime)


def test_refuse_si_le_robot_n_est_pas_au_depart(client, setup):
    """Un programme de pas n'est qu'une suite d'increments : execute
    depuis un autre point, il reproduit fidelement la trajectoire...
    ailleurs. En boucle ouverte, personne ne le remarquerait avant de
    voir le robot."""
    cfg, _der, _kin = setup
    ready(client)
    client.set_position((1_000, 0, 0))

    with pytest.raises(RobotError, match="point de depart"):
        client.run(program(cfg))


def test_refuse_de_demarrer_hors_ready(client, setup):
    cfg, _der, _kin = setup
    client.connect()
    client.motors(True)  # IDLE : pas de prise d'origine

    with pytest.raises(RobotError, match="READY"):
        client.run(program(cfg))


# ------------------------------------------------ Pannes en vol


def test_fin_de_course_interrompt_le_mouvement(client, robot, setup):
    cfg, _der, _kin = setup
    ready(client)

    def au_dixieme(sent, total):
        if sent == total // 10:
            robot.trigger_endstop(axis=1)

    with pytest.raises(RobotFault, match="fin de course") as exc:
        client.run(program(cfg, n=80), on_progress=au_dixieme)

    assert exc.value.event.code is EventCode.ENDSTOP
    assert exc.value.event.data == 1
    assert robot.state is State.ALARM


def test_segment_perdu_interrompt_le_mouvement(client, robot, setup):
    """Une trame SEGMENT qui n'arrive pas, ce sont des pas qui manquent
    dans le buffer : la suite du mouvement serait fausse.

    On ne sait PAS distinguer « le segment n'est jamais arrive » de
    « son acquittement s'est perdu au retour » -- dans le second cas la
    trajectoire serait intacte. Les deux sont traites comme fatals :
    en boucle ouverte, deviner n'est pas une option.
    """
    cfg, _der, _kin = setup
    ready(client)

    with pytest.raises(RobotFault, match="sans acquittement"):
        client.run(program(cfg, n=80), on_progress=_en_vol(robot.drop_next_rx, cfg))


def test_ack_abime_est_traite_comme_une_perte(client, robot, setup):
    """Meme raisonnement vu de l'autre sens : un ACK dont le CRC est
    faux est jete par le decodeur, donc indiscernable d'un ACK jamais
    emis."""
    cfg, _der, _kin = setup
    ready(client)

    with pytest.raises(RobotFault, match="sans acquittement"):
        client.run(program(cfg, n=80), on_progress=_en_vol(robot.corrupt_next_tx, cfg))


def test_assechement_du_buffer_interrompt_proprement(client, robot, setup):
    """Un PC qui ne suit pas. Le robot decelere sur le chemin, aucun pas
    n'est perdu -- mais l'horaire planifie est rompu, donc on abandonne
    (decision v1 du 2026-08-09).
    """
    cfg, _der, _kin = setup
    ready(client)

    def bloque_le_pc(sent, total):
        if sent == cfg.io.buffer_slots + 5:
            time.sleep(0.35)  # bien au-dela des 160 ms de reserve

    with pytest.raises(RobotFault, match="asseche") as exc:
        client.run(program(cfg, n=120), on_progress=bloque_le_pc)

    assert exc.value.event.code is EventCode.BUFFER_UNDERRUN
    assert robot.underruns == 1


def test_le_chien_de_garde_ne_se_declenche_jamais_en_marche_normale(
    client, robot, setup
):
    """Pendant la vidange finale du buffer, le PC n'a plus de segment a
    envoyer -- mais le firmware coupe a 250 ms de silence. Le client
    doit continuer a parler."""
    cfg, _der, _kin = setup
    ready(client)

    # Des segments longs : la vidange finale dure bien plus de 250 ms.
    segments = [StepSegment((5, 0, 0), 60_000) for _ in range(10)]
    segments.append(StepSegment((1, 0, 0), 20_000))
    prog = StepProgram(segments, (0, 0, 0), (51, 0, 0), cfg.revision)

    report = client.run(prog)

    assert robot.watchdog_trips == 0
    assert EventCode.WATCHDOG not in [e.code for e in report.events]
    assert robot.position == (51, 0, 0)


def test_liaison_muette_finit_en_timeout(setup):
    """Un port qui n'est plus la : le client doit renoncer avec un
    message, pas boucler indefiniment."""
    cfg, _der, _kin = setup

    class Muet:
        def write(self, data):
            return len(data)

        def read(self, size=-1):
            return b""

        def close(self):
            pass

    with pytest.raises(LinkTimeout, match="GET_INFO"):
        RobotClient(Muet(), cfg, timeout_s=0.05).connect()
