"""
Tests du serveur du viewer (doc 08, etape 5).

Deux niveaux, volontairement separes :

  - la SESSION (`delta/server/messages.py`) se teste sans reseau : on
    lui passe un dictionnaire, on regarde ce qui sort. C'est la que vit
    toute la logique, donc c'est la que sont les tests qui comptent.
  - le SERVEUR (`delta/server/app.py`) n'est qu'un tuyau : on verifie
    qu'il sert les fichiers et qu'un aller-retour WebSocket passe, rien
    de plus.

Le test qui porte la promesse du projet est
`test_duree_annoncee_egale_la_somme_des_echantillons` : ce que le viewer
rejoue a l'horloge murale est la meme duree que celle annoncee par
`delta plan`, donc celle que le robot mettra.
"""

from __future__ import annotations

import time
from pathlib import Path

import pytest

from delta.config import load_config
from delta.config.derived import derive
from delta.config.schema import RobotConfig
from delta.server import Session, Waypoint

CONFIG = Path(__file__).parent.parent / "configs" / "delta_v1.yaml"

# Le pick-and-place de reference (tache 1.5, redefini apres Q8).
REFERENCE = [
    Waypoint(-60.0, -60.0, -260.0),
    Waypoint(-60.0, -60.0, -305.0),
    Waypoint(60.0, 60.0, -305.0),
    Waypoint(60.0, 60.0, -260.0),
]


@pytest.fixture(scope="module")
def cfg_der():
    return load_config(CONFIG)


@pytest.fixture()
def session(cfg_der):
    cfg, der = cfg_der
    return Session(cfg, der)


def _by_type(messages: list[dict]) -> dict[str, dict]:
    return {m["type"]: m for m in messages}


def _attendre(pilot, condition, timeout_s: float = 5.0) -> None:
    """Attend que le fil du pilote ait fait ce qu'on lui a demande.

    `submit()` depose et rend la main tout de suite -- c'est ce qui
    permet a la WebSocket de rester vivante pendant un mouvement. Un
    test qui verifierait la suite sans attendre lirait donc l'etat
    d'avant sa propre commande.
    """
    fin = time.monotonic() + timeout_s
    while time.monotonic() < fin:
        if condition():
            return
        time.sleep(0.02)
    raise AssertionError("le pilote n'a pas atteint l'etat attendu a temps")


@pytest.fixture()
def pilot(cfg_der):
    from delta.server.pilot import Pilot

    cfg, der = cfg_der
    p = Pilot(cfg, der)
    yield p
    p.close()


@pytest.fixture()
def piloted(cfg_der, pilot):
    """Une session avec un pilote, mais aucun robot au bout."""
    cfg, der = cfg_der
    session = Session(cfg, der, pilot=pilot)
    session.hello()          # ce que fait toute vraie connexion : ca planifie
    return session


@pytest.fixture()
def piloted_connecte(piloted):
    """Une session branchee sur un faux robot, moteurs on, origine posee."""
    p = piloted.pilot
    p.submit("connect", fake=True)
    p.submit("motors", on=True)
    p.submit("zero", deg=0.0)
    _attendre(p, lambda: p.state_message()["can_run"])
    return piloted


# ---------------------------------------------------------------- connexion


def test_hello_envoie_de_quoi_tout_dessiner(session):
    msgs = _by_type(session.hello())
    assert set(msgs) == {"config", "workspace", "assets", "trajectory"}


def test_config_porte_la_geometrie_et_les_butees(session, cfg_der):
    cfg, _ = cfg_der
    msg = session.config_message()
    assert msg["geometry"]["upper_arm"] == cfg.geometry.upper_arm
    assert msg["geometry"]["forearm"] == cfg.geometry.forearm
    assert [a["name"] for a in msg["axes"]] == [a.name for a in cfg.axes]
    assert msg["axes"][0]["angle_min"] == cfg.axes[0].angle_min


def test_assets_desactives_ne_bloquent_rien(session):
    """Le mode procedural est le cas normal : la CAO n'existe pas (phase 4)."""
    msg = session.assets_message()
    assert msg["enabled"] is False
    # ... et la trajectoire est produite quand meme.
    assert session.plan_message()["type"] == "trajectory"


def test_enveloppe_atteignable_deborde_le_cylindre_declare(session):
    """Le cylindre autorise doit etre inscrit dans l'atteignable.

    C'est la meme verification que `delta check`, vue par le viewer :
    si l'enveloppe passait SOUS le rayon declare a une hauteur du
    volume, on afficherait un tube qu'on ne peut pas parcourir.
    """
    msg = session.workspace_message()
    env = msg["envelope"]
    cyl = msg["cylinder"]

    inside = [
        (z, row) for z, row in zip(env["z"], env["radius"])
        if cyl["z_min"] <= z <= cyl["z_max"]
    ]
    assert inside, "aucune hauteur d'enveloppe dans le volume declare"
    for z, row in inside:
        assert all(r is not None for r in row), f"trou dans l'enveloppe a z = {z}"
        assert min(row) >= cyl["radius"], (
            f"a z = {z}, l'enveloppe s'arrete a {min(row):.1f} mm alors que le "
            f"cylindre declare va jusqu'a {cyl['radius']:.1f} mm"
        )


# ---------------------------------------------------------------- planification


def test_trajectoire_de_reference(session):
    """Les chiffres de la doc 08 : 1,019 s, bride a 97 % par le cartesien."""
    msg = session.plan_message()
    assert msg["type"] == "trajectory"
    assert msg["duration"] == pytest.approx(1.019, abs=0.01)
    assert msg["n_samples"] == 205

    top = msg["binding"]["share"][0]
    assert "cartesien" in top["label"]
    assert top["percent"] > 95.0

    assert msg["peak"]["joint_speed_percent"] < 100.0
    assert msg["peak"]["joint_accel_percent"] < 100.0


def test_duree_annoncee_egale_la_somme_des_echantillons(session):
    """« Si l'animation dure 1,019 s a l'ecran, le robot met 1,019 s. »

    Le viewer rejoue a l'horloge murale en interpolant entre les
    echantillons de `times` : la duree vue est donc, exactement, le
    dernier horodatage. Si celui-ci s'ecartait de la duree annoncee, la
    promesse centrale du projet serait fausse d'autant.
    """
    msg = session.plan_message()
    assert msg["times"][0] == 0.0
    assert msg["times"][-1] == pytest.approx(msg["duration"], abs=1e-4)
    assert all(b > a for a, b in zip(msg["times"], msg["times"][1:]))


def test_toutes_les_series_ont_la_longueur_de_times(session):
    msg = session.plan_message()
    n = len(msg["times"])
    assert len(msg["points"]) == n
    assert len(msg["thetas_deg"]) == n
    assert len(msg["speeds"]) == n
    assert len(msg["joint_speeds_deg"]) == n
    assert len(msg["limits"]["s"]) == len(msg["limits"]["binding"])


def test_pas_de_nan_dans_ce_qui_part_au_navigateur(session):
    """NaN n'existe pas en JSON : il sortirait en `NaN` nu, illisible."""
    import json
    import math

    def walk(node):
        if isinstance(node, float):
            assert math.isfinite(node), "valeur non finie serialisee"
        elif isinstance(node, dict):
            for v in node.values():
                walk(v)
        elif isinstance(node, list):
            for v in node:
                walk(v)

    for msg in session.hello():
        walk(msg)
        json.dumps(msg)  # doit passer sans allow_nan


# ---------------------------------------------------------------- points


def test_set_waypoints_replanifie(session):
    out = session.handle({
        "type": "set_waypoints",
        "waypoints": [
            {"x": -40, "y": 0, "z": -270},
            {"x": 40, "y": 0, "z": -270},
        ],
    })
    assert len(out) == 1
    assert out[0]["type"] == "trajectory"
    assert len(session.waypoints) == 2
    # Un aller simple de 80 mm, plus court que le cycle de reference.
    assert out[0]["path"]["length"] == pytest.approx(80.0, abs=0.5)


def test_point_hors_domaine_designe_le_point_fautif(session):
    """Le viewer doit pouvoir colorer LA ligne fautive, pas afficher un
    message vague sur un echantillon intermediaire."""
    out = session.handle({
        "type": "set_waypoints",
        "waypoints": [
            {"x": 0, "y": 0, "z": -270},
            {"x": 400, "y": 0, "z": -270},
        ],
    })
    assert out[0]["type"] == "plan_error"
    assert out[0]["index"] == 1
    assert "point 2" in out[0]["message"]


def test_un_seul_point_est_refuse(session):
    out = session.handle({"type": "set_waypoints", "waypoints": [{"x": 0, "y": 0, "z": -270}]})
    assert out[0]["type"] == "plan_error"
    assert "deux points" in out[0]["message"]


def test_liste_illisible_ne_casse_pas_la_session(session):
    out = session.handle({"type": "set_waypoints", "waypoints": [{"x": 0}, {"x": 1}]})
    assert out[0]["type"] == "plan_error"
    # La session garde ses points precedents et reste utilisable.
    assert session.plan_message()["type"] == "trajectory"


def test_arret_impose_allonge_le_cycle(session):
    """Un arret franc coute du temps : c'est tout l'interet de l'option."""
    libre = session.handle({
        "type": "set_waypoints",
        "waypoints": [
            {"x": -60, "y": -60, "z": -280},
            {"x": 0, "y": 0, "z": -280},
            {"x": 60, "y": -60, "z": -280},
        ],
    })[0]["duration"]

    arret = session.handle({
        "type": "set_waypoints",
        "waypoints": [
            {"x": -60, "y": -60, "z": -280},
            {"x": 0, "y": 0, "z": -280, "stop": True},
            {"x": 60, "y": -60, "z": -280},
        ],
    })[0]["duration"]

    assert arret > libre


# ---------------------------------------------------------------- reglages


def test_set_param_relache_le_plafond_et_accelere_le_cycle(session):
    """Le levier immediat sur la cadence est un reglage, pas du materiel :
    le cycle est bride a 97 % par cartesian_speed_max (doc 08)."""
    avant = session.plan_message()["duration"]
    out = _by_type(session.handle({
        "type": "set_param", "path": "limits.cartesian_speed_max", "value": 800.0,
    }))
    assert out["notice"]["level"] == "info"
    assert out["trajectory"]["duration"] < avant
    assert session.cfg.limits.cartesian_speed_max == 800.0


def test_set_param_refuse_une_geometrie_incoherente(session):
    """La saisie du viewer repasse par la validation pydantic complete :
    forearm <= upper_arm est refuse ici comme il le serait dans le YAML."""
    out = session.handle({
        "type": "set_param", "path": "geometry.forearm", "value": 50.0,
    })
    assert out[0]["type"] == "notice"
    assert out[0]["level"] == "error"
    assert session.cfg.geometry.forearm == 300.0  # inchange


def test_set_param_hors_liste_blanche_est_refuse(session):
    out = session.handle({"type": "set_param", "path": "io.baudrate", "value": 9600})
    assert out[0]["level"] == "error"
    assert session.cfg.io.baudrate == 250000


def test_changer_la_geometrie_renvoie_une_nouvelle_enveloppe(session):
    out = _by_type(session.handle({
        "type": "set_param", "path": "geometry.upper_arm", "value": 130.0,
    }))
    assert "workspace" in out
    assert out["config"]["geometry"]["upper_arm"] == 130.0


def test_changer_une_vitesse_ne_recalcule_pas_l_enveloppe(session):
    """L'enveloppe ne depend que de la geometrie et des butees."""
    out = _by_type(session.handle({
        "type": "set_param", "path": "limits.cartesian_speed_max", "value": 400.0,
    }))
    assert "workspace" not in out


# ---------------------------------------------------------------- robot


def test_commande_robot_sans_pilote_le_dit(session):
    """Une session construite sans pilote refuse, elle ne fait pas semblant."""
    out = session.handle({"type": "robot_cmd", "command": "connect"})
    assert out[0]["type"] == "notice"
    assert out[0]["level"] == "error"
    assert "aucun pilote" in out[0]["message"]


def test_commande_robot_inconnue_est_refusee(piloted):
    out = piloted.handle({"type": "robot_cmd", "command": "danse"})
    assert out[0]["level"] == "error"


def test_lancer_sans_trajectoire_valide_est_refuse(piloted):
    """Le bouton « envoyer » ne doit rien pouvoir envoyer qui ne soit affiche."""
    piloted.handle({"type": "set_waypoints", "waypoints": [
        {"x": 0, "y": 0, "z": -260},
        {"x": 0, "y": 0, "z": -900},          # hors du volume : plan_error
    ]})
    out = piloted.handle({"type": "robot_cmd", "command": "run", "speed": 0.2})
    assert out[0]["level"] == "error"
    assert "aucune trajectoire valide" in out[0]["message"]


def test_lancer_sans_robot_connecte_est_refuse(piloted):
    out = piloted.handle({"type": "robot_cmd", "command": "run", "speed": 0.2})
    assert out[0]["level"] == "error"
    assert "connecte" in out[0]["message"]


@pytest.mark.parametrize("speed", [0.0, -0.5, 1.5])
def test_vitesse_hors_domaine_est_refusee(piloted, speed):
    out = piloted.handle({"type": "robot_cmd", "command": "run", "speed": speed})
    assert out[0]["level"] == "error"


def test_geometrie_verrouillee_quand_le_robot_est_branche(piloted_connecte):
    """Le zero pose a la main se rapporte a des reperes PHYSIQUES.

    Deplacer la geometrie pendant qu'une machine est branchee change la
    trajectoire sous les pieds de l'operateur. Les limites, elles,
    restent reglables : elles ne deplacent aucun repere.
    """
    out = piloted_connecte.handle({
        "type": "set_param", "path": "geometry.upper_arm", "value": 130.0,
    })
    assert out[0]["level"] == "error"
    assert "robot branche" in out[0]["message"]

    ok = _by_type(piloted_connecte.handle({
        "type": "set_param", "path": "limits.cartesian_speed_max", "value": 400.0,
    }))
    assert ok["notice"]["level"] == "info"


def _butees_serrees(session, angle_max: float = 30.0):
    """Resserre une butee APRES la planification.

    C'est la seule facon honnete de mettre la garde en defaut sur ce
    robot : resserrer AVANT ferait refuser les points de passage par le
    planificateur, et on ne testerait plus la garde mais le controle
    d'atteignabilite. La situation reproduite est reelle -- `set_param`
    remplace `self.der` sous un plan deja affiche -- et c'est
    exactement le trou que ce dernier controle bouche.
    """
    data = session.cfg.model_dump()
    data["axes"][0]["angle_max"] = angle_max
    session.cfg = RobotConfig.model_validate(data)
    session.der = derive(session.cfg)


def test_trajectoire_hors_butees_est_refusee(piloted_connecte):
    """Dernier controle avant que des increments partent sur le port."""
    _butees_serrees(piloted_connecte)
    out = piloted_connecte.handle({"type": "robot_cmd", "command": "run",
                                   "speed": 0.2})
    assert out[0]["level"] == "error"
    assert "butees" in out[0]["message"]
    assert piloted_connecte.cfg.axes[0].name in out[0]["message"]


def test_forcer_passe_outre_la_garde_de_butees(piloted_connecte):
    """`force` existe pour le jour ou l'operateur en sait plus que la config."""
    _butees_serrees(piloted_connecte)
    out = piloted_connecte.handle({
        "type": "robot_cmd", "command": "run", "speed": 0.2, "force": True,
    })
    assert out[0]["level"] == "info"


def test_lancer_envoie_la_trajectoire_AFFICHEE(piloted_connecte):
    """La promesse du projet, jusqu'a l'axe moteur.

    On change les points de passage, puis on lance sans rien redemander.
    Le programme qui part doit etre celui du DERNIER plan renvoye a
    l'ecran -- pas une replanification faite au moment du clic, qui
    pourrait, elle, differer sans que personne ne le voie.
    """
    plan = _by_type(piloted_connecte.handle({
        "type": "set_waypoints", "waypoints": [
            {"x": -40, "y": 0, "z": -270},
            {"x": 40, "y": 0, "z": -270},
        ],
    }))["trajectory"]

    out = piloted_connecte.handle({"type": "robot_cmd", "command": "run",
                                   "speed": 1.0})
    assert out[0]["level"] == "info"
    # La duree annoncee au lancement est celle du plan affiche.
    assert f"{plan['duration']:.2f} s" in out[0]["message"]
