"""
Le vocabulaire echange entre le serveur et le viewer, et la session qui
le parle.

Tout ce qui est vrai est ici ; app.py n'est qu'un tuyau. C'est
volontaire : une session se teste en appelant `handle()` avec un
dictionnaire et en regardant ce qui sort, sans navigateur, sans socket
et sans boucle asynchrone. Les seuls defauts que l'ajout d'un vrai
serveur peut introduire sont alors des defauts de transport.

La regle structurante (doc d'architecture 04) :

    le viewer n'envoie jamais de trajectoire, seulement des intentions.
    C'est Python qui planifie, toujours.

Messages sortants : config, workspace, assets, trajectory, plan_error,
notice.  Messages entrants : set_waypoints, set_param, request_plan,
robot_cmd.

Unites, identiques a celles de la configuration : mm, degres, secondes.
La cinematique interne travaille en radians ; la conversion se fait ici,
au bord, pour que le JavaScript n'ait jamais a y penser.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from pydantic import ValidationError

from ..config.derived import Derived, derive
from ..config.schema import RobotConfig
from ..kinematics import DeltaKinematics, check_point, reach_envelope
from ..motion import PlanningError, plan_waypoints

# Le pick-and-place de reference du projet (tache 1.5, redefini le
# 2026-08-10 apres le gel de la geometrie). Meme liste que le defaut de
# `delta plan`, pour qu'ouvrir le viewer et lancer la CLI montrent la
# meme chose.
DEFAULT_WAYPOINTS: list[tuple[float, float, float]] = [
    (-60.0, -60.0, -260.0),
    (-60.0, -60.0, -305.0),
    (60.0, 60.0, -305.0),
    (60.0, 60.0, -260.0),
]

# Parametres modifiables en direct depuis le viewer. Liste blanche
# explicite : « set_param » ne doit pas devenir une porte d'entree vers
# n'importe quel champ de la configuration. Chaque valeur repasse par la
# validation pydantic complete, donc une geometrie incoherente est
# refusee ici exactement comme elle le serait dans le YAML.
EDITABLE_PARAMS = {
    "limits.joint_speed_max",
    "limits.joint_accel_max",
    "limits.cartesian_speed_max",
    "limits.cartesian_accel_max",
    "limits.safety_factor",
    "planner.sample_period_ms",
    "planner.corner_tolerance",
    "geometry.base_radius",
    "geometry.effector_radius",
    "geometry.upper_arm",
    "geometry.forearm",
    "workspace.radius",
    "workspace.z_min",
    "workspace.z_max",
    "workspace.angle_margin",
}


@dataclass
class Waypoint:
    x: float
    y: float
    z: float
    stop: bool = False

    def as_dict(self) -> dict[str, Any]:
        return {"x": self.x, "y": self.y, "z": self.z, "stop": self.stop}


def _round(a: np.ndarray, n: int) -> list:
    """Arrondit avant serialisation.

    Ce n'est pas de la coquetterie : la trajectoire de reference fait 205
    echantillons x 8 nombres, et le JSON d'un float64 brut occupe 17
    caracteres pour une precision dont l'ecran n'a aucun usage. Au
    micron pres, c'est trois fois plus court.
    """
    return np.round(np.asarray(a, dtype=float), n).tolist()


class Session:
    """L'etat d'un onglet ouvert : une configuration, une liste de points.

    Un navigateur, une session (doc 04) -- pas de mode multi-utilisateur.
    """

    def __init__(
        self,
        cfg: RobotConfig,
        der: Derived | None = None,
        waypoints: list[Waypoint] | None = None,
    ) -> None:
        if cfg.kind != "delta":
            raise ValueError(
                f"le viewer ne sait afficher qu'un delta, pas kind={cfg.kind!r}"
            )
        self.cfg = cfg
        self.der = der if der is not None else derive(cfg)
        self.kin = DeltaKinematics(self.cfg, self.der)
        self.waypoints: list[Waypoint] = waypoints or [
            Waypoint(*p) for p in DEFAULT_WAYPOINTS
        ]

    # ------------------------------------------------------------------
    # Sortant
    # ------------------------------------------------------------------
    def hello(self) -> list[dict]:
        """Ce qui part a la connexion : de quoi tout dessiner."""
        return [
            self.config_message(),
            self.workspace_message(),
            self.assets_message(),
            self.plan_message(),
        ]

    def config_message(self) -> dict:
        cfg, der = self.cfg, self.der
        g = cfg.geometry
        assert g is not None  # garanti par kind == "delta"
        ws = cfg.workspace
        assert ws is not None
        return {
            "type": "config",
            "name": cfg.name,
            "revision": cfg.revision,
            "geometry": {
                "base_radius": g.base_radius,
                "effector_radius": g.effector_radius,
                "upper_arm": g.upper_arm,
                "forearm": g.forearm,
                "arm_angles": list(g.arm_angles),
            },
            "axes": [
                {
                    "name": a.name,
                    "arm_angle": a.arm_angle,
                    "angle_min": a.angle_min,
                    "angle_max": a.angle_max,
                }
                for a in cfg.axes
            ],
            "limits": {
                "joint_speed_max": cfg.limits.joint_speed_max,
                "joint_accel_max": cfg.limits.joint_accel_max,
                "cartesian_speed_max": cfg.limits.cartesian_speed_max,
                "cartesian_accel_max": cfg.limits.cartesian_accel_max,
                "safety_factor": cfg.limits.safety_factor,
            },
            "planner": {
                "sample_period_ms": cfg.planner.sample_period_ms,
                "corner_tolerance": cfg.planner.corner_tolerance,
            },
            "workspace": {
                "radius": ws.radius,
                "z_min": ws.z_min,
                "z_max": ws.z_max,
                "angle_margin": ws.angle_margin,
            },
            "derived": der.summary_rows(),
            "editable_params": sorted(EDITABLE_PARAMS),
            "waypoints": [w.as_dict() for w in self.waypoints],
        }

    def workspace_message(self) -> dict:
        """Le cylindre declare, et l'enveloppe reellement atteignable.

        Les deux, pas l'un ou l'autre : l'ecart entre le tube autorise et
        le bord physique est l'information qui manque le plus quand on
        place un point a la main.
        """
        z, radius = reach_envelope(self.kin)
        n_theta = radius.shape[1]
        theta = np.linspace(0.0, 360.0, n_theta, endpoint=False)
        # NaN n'existe pas en JSON : les hauteurs inatteignables partent a
        # null, et le viewer saute la ligne.
        rows = [[None if not np.isfinite(r) else round(float(r), 2) for r in row]
                for row in radius]
        return {
            "type": "workspace",
            "cylinder": self.config_message()["workspace"],
            "envelope": {"z": _round(z, 2), "theta_deg": _round(theta, 3), "radius": rows},
        }

    def assets_message(self) -> dict:
        """Les modeles CAO -- absents aujourd'hui, et ce n'est pas un probleme.

        Le viewer dessine le robot en mode procedural (segments et
        cylindres) tant que `assets.enabled` est faux. C'est la regle
        d'or de la doc 04 : le modele 3D est decoratif, il ne participe a
        aucun calcul, donc son absence n'empeche jamais de travailler.
        """
        a = self.cfg.assets
        return {
            "type": "assets",
            "enabled": bool(a.enabled),
            "path": a.path,
            "anchors": a.anchors,
        }

    def plan_message(self) -> dict:
        """Replanifie, et rend soit la trajectoire, soit l'erreur lisible."""
        pts = np.array([[w.x, w.y, w.z] for w in self.waypoints], dtype=float)
        if len(pts) < 2:
            return {
                "type": "plan_error",
                "message": "il faut au moins deux points de passage",
                "index": None,
            }

        # Un point hors domaine est l'erreur la plus frequente, et le
        # planificateur la signalerait de facon moins precise (il parle
        # d'un echantillon, pas d'un point saisi). On la prend en amont
        # pour pouvoir designer LE point fautif dans le panneau.
        for i, w in enumerate(self.waypoints):
            report = check_point(self.kin, np.array([w.x, w.y, w.z]))
            if not report.reachable:
                return {
                    "type": "plan_error",
                    "message": f"point {i + 1} : {report.reason}",
                    "index": i,
                }

        stop_at = {i for i, w in enumerate(self.waypoints) if w.stop}
        try:
            result = plan_waypoints(self.kin, pts, self.cfg, self.der, stop_at=stop_at)
        except PlanningError as exc:
            return {"type": "plan_error", "message": str(exc), "index": None}

        return self._trajectory_message(result)

    def _trajectory_message(self, result) -> dict:
        traj, prof, lim, path = (
            result.trajectory,
            result.profile,
            result.limits,
            result.path,
        )
        cfg = self.cfg

        codes, counts = np.unique(lim.binding, return_counts=True)
        total = int(len(lim.binding))
        share = sorted(
            (
                {
                    "label": lim.binding_label(int(c), cfg),
                    "percent": round(100.0 * int(n) / total, 1),
                }
                for c, n in zip(codes, counts)
            ),
            key=lambda d: -d["percent"],
        )
        s_worst, sigma_worst, cause = lim.worst

        return {
            "type": "trajectory",
            "revision": traj.config_revision,
            "duration": round(prof.duration, 4),
            "n_samples": traj.n_samples,
            "sample_period": traj.sample_period,
            "times": _round(traj.times, 5),
            "points": _round(traj.points, 3),
            "thetas_deg": _round(np.rad2deg(traj.thetas), 4),
            "speeds": _round(traj.speeds, 2),
            "joint_speeds_deg": _round(np.rad2deg(traj.joint_speeds()), 3),
            "path": {
                "length": round(path.length, 2),
                "waypoints": [w.as_dict() for w in self.waypoints],
            },
            "limits": {
                "s": _round(lim.s, 2),
                "sigma_max": _round(lim.sigma_max, 2),
                "binding": [int(b) for b in lim.binding],
            },
            "binding": {
                "share": share,
                "worst": {
                    "s": round(s_worst, 2),
                    "sigma": round(sigma_worst, 1),
                    "label": lim.binding_label(int(cause), cfg),
                },
            },
            "peak": {
                "cartesian_speed": round(float(prof.peak_speed), 1),
                "mean_speed": round(float(prof.mean_speed), 1),
                "joint_speed_deg": round(traj.peak_joint_speed_deg(), 1),
                "joint_accel_deg": round(traj.peak_joint_accel_deg(), 0),
                "joint_speed_percent": round(
                    100.0 * traj.peak_joint_speed_deg() / cfg.limits.joint_speed_max, 1
                ),
                "joint_accel_percent": round(
                    100.0 * traj.peak_joint_accel_deg() / cfg.limits.joint_accel_max, 1
                ),
            },
        }

    # ------------------------------------------------------------------
    # Entrant
    # ------------------------------------------------------------------
    def handle(self, msg: dict) -> list[dict]:
        """Un message du viewer -> ce qu'il faut lui renvoyer."""
        kind = msg.get("type")

        if kind == "set_waypoints":
            return self._set_waypoints(msg.get("waypoints", []))

        if kind == "request_plan":
            return [self.plan_message()]

        if kind == "set_param":
            return self._set_param(msg.get("path"), msg.get("value"))

        if kind == "robot_cmd":
            # Cable volontairement en refus explicite plutot qu'en
            # silence : le pilotage depuis le viewer suppose le firmware
            # 3 axes (phase 7), qui n'existe pas. Dire pourquoi, et par
            # ou passer en attendant, vaut mieux qu'un bouton mort.
            return [{
                "type": "notice",
                "level": "warn",
                "message": (
                    f"commande robot « {msg.get('command')} » non cablee : le viewer "
                    "ne pilote pas encore (etape 7 du plan de migration, bloquee par "
                    "le firmware 3 axes). En attendant : delta run --fake, ou "
                    "delta run --port COM5 quand le firmware existera."
                ),
            }]

        return [{
            "type": "notice",
            "level": "error",
            "message": f"message inconnu : {kind!r}",
        }]

    def _set_waypoints(self, raw: list) -> list[dict]:
        try:
            parsed = [
                Waypoint(
                    x=float(w["x"]),
                    y=float(w["y"]),
                    z=float(w["z"]),
                    stop=bool(w.get("stop", False)),
                )
                for w in raw
            ]
        except (KeyError, TypeError, ValueError) as exc:
            return [{
                "type": "plan_error",
                "message": f"liste de points illisible : {exc}",
                "index": None,
            }]

        if len(parsed) < 2:
            return [{
                "type": "plan_error",
                "message": "il faut au moins deux points de passage",
                "index": None,
            }]

        # Les points sont acceptes meme s'ils sont mauvais : c'est le
        # plan qui refuse, en disant lequel. Rejeter la saisie ferait
        # perdre le point que l'utilisateur est en train de corriger.
        self.waypoints = parsed
        return [self.plan_message()]

    def _set_param(self, path: str | None, value: Any) -> list[dict]:
        if path not in EDITABLE_PARAMS:
            return [{
                "type": "notice",
                "level": "error",
                "message": f"parametre non modifiable en direct : {path!r}",
            }]
        try:
            number = float(value)
        except (TypeError, ValueError):
            return [{
                "type": "notice",
                "level": "error",
                "message": f"{path} : valeur numerique attendue, recu {value!r}",
            }]

        section, field = path.split(".", 1)
        data = self.cfg.model_dump()
        previous = data[section][field]
        data[section][field] = number

        # Le tour par model_validate n'est pas un detour : c'est ce qui
        # fait passer une valeur saisie a la souris par EXACTEMENT les
        # memes controles que le YAML (forearm > upper_arm, z_min <
        # z_max, safety_factor <= 1...). Sans lui, le viewer serait une
        # deuxieme porte d'entree, moins severe que la premiere.
        try:
            cfg = RobotConfig.model_validate(data)
        except ValidationError as exc:
            first = exc.errors()[0]
            return [{
                "type": "notice",
                "level": "error",
                "message": f"{path} = {number:g} refuse : {first['msg']}",
            }]

        geometry_changed = section in ("geometry", "workspace")
        self.cfg = cfg
        self.der = derive(cfg)
        self.kin = DeltaKinematics(self.cfg, self.der)

        out: list[dict] = [{
            "type": "notice",
            "level": "info",
            "message": f"{path} : {previous:g} -> {number:g}",
        }, self.config_message()]
        if geometry_changed:
            # L'enveloppe atteignable ne depend que de la geometrie et
            # des butees : inutile de la recalculer quand on touche une
            # vitesse.
            out.append(self.workspace_message())
        out.append(self.plan_message())
        return out
