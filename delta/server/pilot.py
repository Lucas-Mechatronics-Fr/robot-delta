"""
Le pilote du robot vu depuis le navigateur : un fil, un port, une file.

POURQUOI CE FICHIER EXISTE

`delta run` ouvre le port, execute, ferme. Ce cycle est impossible
depuis le viewer, et pas pour une raison de confort : **ouvrir le port
serie fait basculer DTR, donc redemarre l'Uno, donc relache les
moteurs** (transport.py, BOOT_DELAY_S). Comme il n'y a pas de fins de
course (Q9), le seul chemin vers READY est de declarer l'origine a la
main -- et un reset l'efface. Un bouton « envoyer » qui ouvrirait le
port a chaque clic reposerait donc son zero sur des bras affaisses.
Verifie sur cette carte le 2026-09-03 : `dtr = False` pose avant
`open()` n'y change rien, elle repond `BOOT` dans les deux cas.

D'ou la regle : **le port s'ouvre une fois, et reste ouvert.** Le
pilote vit sur `app.state`, pas sur la session WebSocket -- recharger
l'onglet ne doit pas couter l'origine posee. C'est la meme discipline
que `tools/jog_console.py`, dont ce fichier est la version pilotable a
la souris ; la console reste le chemin sans navigateur.

POURQUOI UN FIL DEDIE

`RobotClient` est bloquant : `run()` ne rend la main qu'a la fin du
mouvement, soit plusieurs secondes. Trois consequences, et une seule
reponse a toutes les trois :

  - la boucle WebSocket ne doit pas se figer pendant ce temps ;
  - le bouton ARRET doit pouvoir se faire entendre PENDANT ;
  - personne d'autre ne doit ecrire sur le port pendant qu'on le lit.

Un seul fil possede le client, consomme une file de commandes, et
depose ce qu'il a a dire dans une file sortante que le serveur vide. Le
seul chemin qui court-circuite la file est l'arret -- un drapeau, lu
par le rappel `control` de `run()`. Une commande qui ferait la queue
derriere le mouvement qu'elle veut arreter ne serait pas un arret.
"""

from __future__ import annotations

import queue
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Any

import numpy as np

from ..config.derived import Derived
from ..config.schema import RobotConfig
from ..motion import StepProgram, approach_program, steps_to_deg
from ..robot import (
    FakeRobot,
    RobotClient,
    RobotError,
    SerialTransport,
    State,
    TransportError,
)

#: Cadence d'emission de `robot_state` quand rien ne bouge. La doc 04
#: annonce 10 Hz ; c'est assez pour suivre un jog a l'oeil et assez peu
#: pour que le GET_STATUS ne charge pas la boucle `loop()` de l'Uno.
STATUS_PERIOD_S = 0.1

#: Attente maximale d'une commande avant de refaire un tour de boucle.
#: Borne aussi la reactivite de l'arret du fil a la fermeture.
IDLE_POLL_S = 0.05

#: Borne basse de cadence servant au repli de duree d'un jog, quand le
#: firmware ne sait pas signaler la fin (avant la 0.2). Meme valeur et
#: meme raison que `JOG_START_RATE` dans `tools/jog_console.py`.
JOG_START_RATE = 120

#: Messages gardes au plus par auditeur. Voir `Pilot.subscribe`.
SUB_MAXLEN = 2000

#: Cadence des messages de tete de lecture pendant un mouvement.
#:
#: 15 Hz : le viewer ne les affiche pas tels quels, il s'en sert pour
#: recaler sa propre horloge et interpole entre deux (voir
#: `viewer/src/playback.js`). Monter plus haut n'ajouterait aucune
#: fluidite, seulement du trafic pendant la seule periode ou le fil a
#: mieux a faire : alimenter le buffer.
PLAYHEAD_PERIOD_S = 1 / 15


@dataclass
class Job:
    """Une commande a executer sur le fil du pilote."""

    kind: str
    params: dict[str, Any]


class Pilot:
    """Le lien avec le robot. Un seul fil le touche, du debut a la fin.

    Utilisable sans navigateur : `submit()` depose, `drain()` releve.
    C'est ce qui permet de l'eprouver entierement contre `FakeRobot`,
    sans socket et sans boucle asynchrone -- meme discipline que
    `messages.py`.
    """

    def __init__(self, cfg: RobotConfig, der: Derived) -> None:
        self.cfg = cfg
        self.der = der
        self._jobs: queue.Queue[Job] = queue.Queue()
        # Une file par auditeur : un onglet, un script, un test. Voir
        # `subscribe` pour ce que coutait la file unique.
        self._subs: list[deque] = []
        self._default: deque | None = None
        self._lock = threading.Lock()
        self._abort = threading.Event()
        self._closing = threading.Event()
        self._client: RobotClient | None = None
        self._link = None
        self._descr = ""          # ce a quoi on est branche, pour l'affichage
        self._busy = ""           # ce que le fil est en train de faire
        # STATUS ne porte pas l'etat des moteurs (le firmware n'expose
        # que FLAG_JOG_ACTIVE). On garde donc ce que le PC a DEMANDE, et
        # le panneau le dit ainsi. Faux apres une connexion : la carte
        # vient de redemarrer, ses moteurs sont relaches.
        self._motors = False
        self._last_status = 0.0
        self._thread = threading.Thread(
            target=self._loop, name="delta-pilot", daemon=True
        )
        self._thread.start()

    # ------------------------------------------------------------------
    # Cote appelant (la boucle WebSocket)
    # ------------------------------------------------------------------

    @property
    def connected(self) -> bool:
        return self._client is not None

    @property
    def busy(self) -> str:
        return self._busy

    def submit(self, kind: str, **params) -> None:
        """Depose une commande. Ne bloque jamais, ne parle pas au robot.

        L'arret ne passe PAS par la file : il leve un drapeau que le
        mouvement en cours lit a chaque tour. Une demande d'arret qui
        attendrait la fin du mouvement qu'elle vise serait un bouton de
        decoration.
        """
        if kind == "abort":
            self._abort.set()
            self.emit_notice(
                "warn",
                "arret demande" if self._busy else
                "arret demande, mais rien n'est en cours",
            )
            return
        self._jobs.put(Job(kind, params))

    def subscribe(self) -> deque:
        """Ouvre une file pour UN auditeur, et rend de quoi la vider.

        POURQUOI CHACUN SA FILE

        Le pilote est partagé -- un seul port série, donc un seul pilote
        pour le processus -- mais ses messages ne se partagent pas : une
        file unique que plusieurs auditeurs videraient distribuerait
        chaque message a UN SEUL d'entre eux, au hasard de qui passe le
        premier. Deux onglets ouverts, et chacun ne voit qu'une moitie de
        l'etat ; celui qui rate le `robot_report` reste sur une barre
        d'avancement qui ne finit jamais.

        Trouve en faisant tourner l'application le 2026-09-04 : un script
        de pilotage branche a cote d'un onglet deja ouvert n'a plus rien
        recu, et le fil du pilote a d'abord ete soupconne a tort.

        `maxlen` plutot qu'une file sans borne : un auditeur qui ne vide
        plus (onglet fige, socket morte pas encore detectee) ne doit
        jamais faire enfler la memoire du serveur ni ralentir le fil qui
        parle au robot. On perd les messages les plus vieux, ce qui est
        le bon compromis pour un flux d'etat -- et 2 000 messages font
        plus de trois minutes a 10 Hz.
        """
        sub: deque = deque(maxlen=SUB_MAXLEN)
        with self._lock:
            self._subs.append(sub)
        return sub

    def unsubscribe(self, sub: deque) -> None:
        with self._lock:
            if sub in self._subs:
                self._subs.remove(sub)

    def drain(self, sub: deque | None = None) -> list[dict]:
        """Releve ce qui a ete depose depuis le dernier passage.

        Sans argument : un abonne implicite, pour les tests et les
        scripts qui n'ont qu'un auditeur.
        """
        if sub is None:
            if self._default is None:
                self._default = self.subscribe()
            sub = self._default
        out = []
        with self._lock:
            while sub:
                out.append(sub.popleft())
        return out

    def emit(self, message: dict) -> None:
        """Depose pour TOUS les auditeurs. Ne bloque jamais."""
        with self._lock:
            for sub in self._subs:
                sub.append(message)

    def emit_notice(self, level: str, message: str) -> None:
        self.emit({"type": "notice", "level": level, "message": message})

    def close(self) -> None:
        """Arrete le fil et relache proprement. Idempotent."""
        self._closing.set()
        self._abort.set()
        self._thread.join(timeout=5.0)
        self._shutdown_link()

    # ------------------------------------------------------------------
    # Le fil
    # ------------------------------------------------------------------

    def _loop(self) -> None:
        while not self._closing.is_set():
            try:
                job = self._jobs.get(timeout=IDLE_POLL_S)
            except queue.Empty:
                self._tick()
                continue
            self._run_job(job)

    def _tick(self) -> None:
        """Rien a faire : on tient l'affichage a jour, et rien de plus."""
        if self._client is None:
            return
        now = time.monotonic()
        if now - self._last_status < STATUS_PERIOD_S:
            return
        self._last_status = now
        try:
            self._client.get_status()
        except RobotError as exc:
            self._fail(f"liaison perdue : {exc}")
            return
        self.emit(self.state_message())

    def _run_job(self, job: Job) -> None:
        handler = getattr(self, f"_do_{job.kind}", None)
        if handler is None:
            self.emit_notice("error", f"commande robot inconnue : {job.kind!r}")
            return
        try:
            handler(**job.params)
        except TransportError as exc:
            self._fail(str(exc))
        except RobotError as exc:
            # Une commande refusee n'est pas une liaison morte : on le
            # dit, on garde le port, l'operateur corrige et recommence.
            self._busy = ""
            self.emit_notice("error", str(exc))
            self.emit(self.state_message())
        except Exception as exc:  # pragma: no cover - filet de securite
            self._fail(f"{type(exc).__name__} : {exc}")

    def _fail(self, message: str) -> None:
        """Panne de liaison : on lache le port et on le dit."""
        self._busy = ""
        self._shutdown_link()
        self.emit_notice("error", message)
        self.emit(self.state_message())

    def _shutdown_link(self) -> None:
        client, self._client = self._client, None
        self._link = None
        self._descr = ""
        self._motors = False
        if client is None:
            return
        try:
            # Relacher AVANT de fermer : un port qui se ferme laisse les
            # moteurs sous tension, et couper le 12 V sur des bobines
            # alimentees a deja coute trois drivers au banc.
            client.motors(False)
        except Exception:
            pass
        try:
            client.close()
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Les commandes
    # ------------------------------------------------------------------

    def _do_list_ports(self) -> None:
        self.emit({"type": "robot_ports", "ports": list_serial_ports()})

    def _do_connect(self, port: str | None = None, fake: bool = False) -> None:
        if self._client is not None:
            self.emit_notice("warn", f"deja connecte a {self._descr}")
            return

        if fake:
            link = FakeRobot.from_config(self.cfg, self.der)
            descr = "faux robot (delta/robot/fake.py)"
        else:
            if not port:
                self.emit_notice("error", "aucun port choisi")
                return
            self._busy = "connexion"
            self.emit(self.state_message())
            # Deux secondes de reset de l'Uno passent ici. Le viewer
            # affiche « connexion » pendant ce temps, sinon le clic a
            # l'air sans effet et on reclique.
            link = SerialTransport.from_config(self.cfg, port=port)
            descr = f"{port} a {self.cfg.io.baudrate} bauds"

        client = RobotClient(link, self.cfg, poll_sleep=0.001)
        try:
            info = client.connect()
        except RobotError:
            client.close()
            self._busy = ""
            raise

        self._link = link
        self._client = client
        self._descr = descr
        self._busy = ""
        self._motors = False
        self.emit_notice(
            "info",
            f"connecte a {descr} : firmware {info.firmware_major}."
            f"{info.firmware_minor}, {info.n_axes} axe(s), "
            f"buffer {info.buffer_slots}",
        )
        self._refresh()

    def _do_disconnect(self) -> None:
        if self._client is None:
            return
        descr = self._descr
        self._shutdown_link()
        self.emit_notice(
            "info",
            f"{descr} relache. Les moteurs sont coupes : les bras vont "
            "descendre, et l'origine posee est perdue au prochain "
            "branchement (la carte redemarre a l'ouverture du port).",
        )
        self.emit(self.state_message())

    def _do_motors(self, on: bool) -> None:
        client = self._require()
        client.motors(bool(on))
        self._motors = bool(on)
        self.emit_notice(
            "info",
            "moteurs sous tension" if on else
            "moteurs relaches -- les bras ne se tiennent plus",
        )
        self._refresh()

    def _do_jog(self, axis: int, steps: int, rate: int) -> None:
        client = self._require()
        axis, steps, rate = int(axis), int(steps), int(rate)
        if not 0 <= axis < len(self.cfg.axes):
            raise RobotError(f"axe {axis + 1} inconnu")
        if steps == 0:
            return

        self._busy = "jog"
        self.emit(self.state_message())
        client.jog(axis, steps, rate)
        # Le plancher de duree couvre le cas d'un firmware qui ne sait
        # pas lever FLAG_JOG_ACTIVE ; voir `wait_jog_done`.
        plancher = abs(steps) / min(rate, JOG_START_RATE) + 0.05
        client.wait_jog_done(min_duration_s=plancher)
        self._busy = ""
        self._refresh()

    def _do_zero(self, deg: float = 0.0) -> None:
        """Declare la position COURANTE des trois axes comme origine.

        C'est le homing du pauvre, et le seul qu'on ait : sans fins de
        course, personne ne peut retrouver le zero tout seul. Il ne
        survit pas a un reset de la carte -- d'ou tout le soin pris a ne
        pas rouvrir le port.
        """
        client = self._require()
        deg = float(deg)
        # Meme convention que `joint_steps` : le pas 0 est a
        # `home_offset`, et `direction` porte le sens de cablage.
        cible = tuple(
            int(round(
                (deg - float(np.rad2deg(self.der.home_offset_rad[i])))
                * self.der.steps_per_deg * self.der.direction[i]
            ))
            for i in range(len(self.cfg.axes))
        )
        client.set_position(cible)
        self.emit_notice(
            "info",
            f"origine posee : les trois axes sont declares a {deg:+.2f} deg "
            f"({cible} pas). Valable tant que ce port reste ouvert.",
        )
        self._refresh()

    def _do_run(
        self,
        program: StepProgram,
        speed: float = 1.0,
        label: str = "trajectoire",
    ) -> None:
        """Approche puis trajectoire, sans jamais relacher le port.

        Le programme arrive tout fait : c'est Python qui a planifie, et
        c'est la MEME `Trajectory` que le viewer rejoue a l'ecran. Le
        pilote ne recalcule rien de la trajectoire, sinon la promesse
        « ce que tu vois est ce que le robot fait » ne tiendrait plus
        qu'a une coincidence.

        L'APPROCHE, ELLE, SE CALCULE ICI ET PAS AILLEURS

        Elle depend de la position COURANTE, et la position courante ne
        vaut que sur ce fil. La calculer au moment du clic reviendrait a
        la batir sur la position qu'avait le robot avant les commandes
        encore en file -- un jog, une pose d'origine -- et a l'envoyer
        rejoindre un point de depart calcule depuis un ailleurs. Le
        client refuserait (`_check_before_run` compare pas a pas), mais
        le refus arriverait apres coup et sans expliquer pourquoi.
        """
        client = self._require()
        self._abort.clear()

        # Le pouls du mouvement. `control` est appele a chaque tour des
        # DEUX boucles de `run()` -- celle qui remplit le buffer et celle
        # qui attend la fin -- ce qui en fait le seul endroit d'ou l'on
        # puisse parler pendant qu'un mouvement bloque le fil.
        #
        # L'horloge est ancree sur le passage REEL en RUNNING, pas sur
        # l'appel a `run()`. Entre les deux il y a la verification d'etat
        # et le premier remplissage du buffer -- 203 segments a 13 octets
        # font 2,6 ko, soit ~105 ms a 250 000 bauds. Partir de l'appel
        # mettrait l'ecran une dixieme de seconde en avance sur la
        # machine, soit plus que l'ecart qu'on cherche a respecter.
        pouls = {"depart": None, "dernier": 0.0}

        def control() -> str | None:
            if client.state is State.RUNNING:
                maintenant = time.monotonic()
                if pouls["depart"] is None:
                    pouls["depart"] = maintenant
                if maintenant - pouls["dernier"] >= PLAYHEAD_PERIOD_S:
                    pouls["dernier"] = maintenant
                    self.emit({
                        "type": "robot_playhead",
                        "phase": self._busy,
                        "t": round((maintenant - pouls["depart"]) * echelle, 4),
                    })
            return "abort" if self._abort.is_set() else None

        echelle = 1.0          # remis a `speed` avant la trajectoire
        status = client.get_status()
        here = tuple(status.position[: len(program.start_steps)])
        approach = None
        if here != tuple(program.start_steps):
            approach = approach_program(
                here, program.start_steps, self.cfg, self.der, speed=speed
            )
            # Garde de PREVISIBILITE, pas de securite. L'approche est un
            # point-a-point articulaire, assez long pour atteindre le
            # plafond `joint_speed_max`, alors que la trajectoire reste
            # bridee par ses contraintes cartesiennes. Demander 0,2 au
            # curseur et voir le PREMIER mouvement partir a 1,7 fois la
            # pointe de la trajectoire qu'on voulait essayer va contre
            # l'intention du bouton. La machine, elle, tient cette
            # vitesse -- demontre le 2026-09-03. Meme garde que
            # `delta run` et `tools/jog_console.py`.
            if program.peak_rate > 0.0 and approach.peak_rate > program.peak_rate:
                facteur = program.peak_rate / approach.peak_rate
                approach = approach_program(
                    here, program.start_steps, self.cfg, self.der,
                    speed=max(speed * facteur, 1e-3),
                )
            self.emit_notice(
                "info",
                f"approche : {here} -> {program.start_steps} pas, "
                f"{approach.duration:.2f} s, pointe "
                f"{approach.peak_rate:,.0f} pas/s",
            )

        if approach is not None:
            self._busy = "approche"
            echelle = 1.0
            pouls["depart"], pouls["dernier"] = None, 0.0
            # L'approche n'est pas a l'ecran : le viewer n'en connait ni
            # le chemin ni la duree. On les lui donne, sinon le robot
            # dessine sauterait d'un bond jusqu'au depart de la
            # trajectoire pendant que le vrai bras, lui, y va lentement.
            self.emit(self._motion_message("approche", approach))
            self.emit(self.state_message())
            rapport = client.run(
                approach,
                on_progress=self._progress("approche", approach.n_segments),
                control=control,
            )
            self.emit({"type": "robot_motion_end", "phase": "approche"})
            if rapport.aborted:
                self._after_run(rapport, "approche")
                return
            self.emit_notice(
                "info",
                f"approche terminee en {rapport.wall_duration:.2f} s, "
                "le robot est au point de depart",
            )

        self._busy = label
        echelle = speed
        pouls["depart"], pouls["dernier"] = None, 0.0
        # Pas d'echantillons ici, et c'est le fond du sujet : la
        # trajectoire est DEJA a l'ecran. La renvoyer ouvrirait un
        # second chemin entre le plan et l'affichage, donc la
        # possibilite qu'ils divergent. Le viewer rejoue ce qu'il
        # montre ; on ne lui donne que le tempo.
        self.emit({
            "type": "robot_motion",
            "phase": label,
            "duration": round(program.duration, 4),
            "speed": speed,
            "samples": None,
        })
        self.emit(self.state_message())
        rapport = client.run(
            program,
            on_progress=self._progress(label, program.n_segments),
            control=control,
        )
        self.emit({"type": "robot_motion_end", "phase": label})
        self._after_run(rapport, label, expected=program.end_steps)

    def _motion_message(self, phase: str, program: StepProgram) -> dict:
        """Le chemin d'un programme de pas, echantillonne pour l'ecran.

        Sert a l'approche, que le viewer ne peut pas connaitre autrement.
        On repasse par `steps_to_deg` puis par la cinematique directe :
        ce sont les PAS reellement envoyes qu'on redessine, pas une
        interpolation entre deux poses -- l'approche suit la droite
        articulaire, qui n'est pas une droite dans l'espace.
        """
        from ..kinematics import DeltaKinematics

        kin = DeltaKinematics(self.cfg, self.der)
        n = len(program.start_steps)
        pos = list(program.start_steps)
        t = 0.0
        # Un echantillon toutes les ~20 ms : l'oeil n'en demande pas
        # plus, et le viewer interpole entre deux.
        pas_min = max(1, int(round(0.020 / max(program.duration / max(program.n_segments, 1), 1e-6))))

        brut: list[tuple[float, list[int]]] = [(0.0, list(pos))]
        for i, seg in enumerate(program.segments):
            for k, d in enumerate(seg.deltas):
                pos[k] += d
            t += seg.duration_us / 1e6
            if (i + 1) % pas_min == 0 or i == len(program.segments) - 1:
                brut.append((t, list(pos)))

        temps, points, thetas = [], [], []
        for instant, etapes in brut:
            deg = [steps_to_deg(etapes[k], k, self.der) for k in range(n)]
            xyz = kin.forward(np.deg2rad(deg))
            temps.append(round(instant, 5))
            points.append([round(float(v), 3) for v in xyz])
            thetas.append([round(float(v), 4) for v in deg])

        return {
            "type": "robot_motion",
            "phase": phase,
            "duration": round(program.duration, 4),
            "speed": 1.0,
            "samples": {"times": temps, "points": points, "thetas_deg": thetas},
        }

    def _progress(self, phase: str, total: int):
        # Un message par tranche de 5 % : a 205 segments, envoyer les 205
        # sature la WebSocket pour une barre que l'oeil ne lit pas.
        pas = max(1, total // 20)

        def on_progress(sent: int, _total: int) -> None:
            if sent == total or sent % pas == 0:
                self.emit({
                    "type": "robot_progress",
                    "phase": phase,
                    "sent": sent,
                    "total": total,
                })

        return on_progress

    def _after_run(self, rapport, phase: str, expected=None) -> None:
        self._busy = ""
        client = self._require()
        status = client.get_status()
        conforme = (
            expected is not None
            and tuple(status.position[: len(expected)]) == tuple(expected)
        )
        self.emit({
            "type": "robot_report",
            "phase": phase,
            "aborted": bool(rapport.aborted),
            "segments": rapport.segments_sent,
            "wall_duration": round(rapport.wall_duration, 3),
            "planned_duration": round(rapport.planned_duration, 3),
            "timing_error_ms": round(rapport.timing_error * 1000.0, 0),
            "min_occupancy": round(rapport.min_occupancy, 3),
            "crc_errors": rapport.crc_errors,
            "end_state": status.state.name,
            "position": list(status.position),
            "expected": list(expected) if expected is not None else None,
            "conforme": conforme,
        })
        if rapport.aborted and status.state is State.ALARM:
            self.emit_notice(
                "error",
                "arret a vitesse non nulle : le firmware est en ALARM et la "
                "position n'est plus certaine. Repose l'origine avant tout "
                "autre mouvement.",
            )
        self.emit(self.state_message())

    def _require(self) -> RobotClient:
        if self._client is None:
            raise RobotError("aucun robot connecte")
        return self._client

    def _refresh(self) -> None:
        """Redemande la position, puis publie l'etat.

        Sans ce GET_STATUS explicite, `state_message()` s'appuierait sur
        le dernier STATUS recu -- qui peut ne pas exister du tout juste
        apres la connexion, et qui date d'avant la commande apres un
        `zero` ou un `motors`. Le panneau afficherait alors, pendant un
        dixieme de seconde, une position qui n'est plus vraie. Sur une
        machine ou tout se compte depuis un zero pose a la main, c'est
        exactement l'affichage qu'il ne faut pas.
        """
        client = self._require()
        client.get_status()
        self._last_status = time.monotonic()
        self.emit(self.state_message())

    # ------------------------------------------------------------------
    # Ce que le viewer affiche
    # ------------------------------------------------------------------

    def state_message(self) -> dict:
        """L'etat complet du lien, en une fois.

        Un seul message plutot que des mises a jour partielles : le
        panneau se redessine d'un bloc, et un onglet recharge retrouve
        tout sans avoir a rejouer un historique.
        """
        client = self._client
        if client is None:
            return {
                "type": "robot_state",
                "connected": False,
                "busy": self._busy,
                "descr": "",
                "state": "—",
                "motors": False,
                "position": [],
                "degrees": [],
                "firmware": None,
                "can_run": False,
            }

        status = client.last_status
        position = list(status.position) if status is not None else []
        degrees = [
            round(steps_to_deg(p, i, self.der), 2)
            for i, p in enumerate(position[: len(self.cfg.axes)])
        ]
        info = client.info
        return {
            "type": "robot_state",
            "connected": True,
            "busy": self._busy,
            "descr": self._descr,
            "state": client.state.name,
            "motors": self._motors,
            "position": position,
            "degrees": degrees,
            "free_slots": client.free_slots,
            "firmware": (
                f"{info.firmware_major}.{info.firmware_minor}"
                if info is not None else None
            ),
            "can_run": client.state is State.READY and not self._busy,
        }


def list_serial_ports() -> list[dict]:
    """Les ports serie visibles, avec de quoi reconnaitre l'Uno.

    Rend une liste vide plutot que de lever si pyserial est absent : le
    viewer sert aussi a simuler, et exiger pyserial pour AFFICHER une
    liste vide serait une dependance imposee pour rien.
    """
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return [
        {"device": p.device, "label": f"{p.device} — {p.description}"}
        for p in list_ports.comports()
    ]
