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

from pathlib import Path

import pytest

from delta.config import load_config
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


def test_commande_robot_repond_explicitement_qu_elle_n_est_pas_cablee(session):
    """Un bouton mort coute plus cher qu'un refus qui explique pourquoi."""
    out = session.handle({"type": "robot_cmd", "command": "home"})
    assert out[0]["type"] == "notice"
    assert out[0]["level"] == "warn"
    assert "firmware" in out[0]["message"]


def test_message_inconnu_est_signale(session):
    out = session.handle({"type": "n_importe_quoi"})
    assert out[0]["level"] == "error"


def test_session_refuse_une_config_de_banc(cfg_der):
    cfg, der = load_config(Path(__file__).parent.parent / "configs" / "delta_bench_1axis.yaml")
    with pytest.raises(ValueError, match="delta"):
        Session(cfg, der)


# ---------------------------------------------------------------- transport


@pytest.fixture()
def client(cfg_der):
    fastapi_testclient = pytest.importorskip(
        "fastapi.testclient", reason="fastapi absent (pip install -e .[viewer])"
    )
    pytest.importorskip("httpx", reason="httpx absent (pip install -e .[dev])")
    from delta.server.app import create_app

    cfg, der = cfg_der
    return fastapi_testclient.TestClient(create_app(cfg, der))


def test_page_et_sources_sont_servies(client):
    page = client.get("/")
    assert page.status_code == 200
    assert "importmap" in page.text
    assert client.get("/src/main.js").status_code == 200
    # Pas de cache sur les sources : un module JS garde en cache pendant
    # la mise au point fait chercher un bug deja corrige.
    assert "no-store" in client.get("/src/main.js").headers["cache-control"]


def test_chemin_hors_du_viewer_est_refuse(client):
    assert client.get("/src/../../pyproject.toml").status_code in (404, 403)


def test_aller_retour_websocket(client):
    with client.websocket_connect("/ws") as ws:
        types = [ws.receive_json()["type"] for _ in range(4)]
        assert types == ["config", "workspace", "assets", "trajectory"]

        ws.send_json({"type": "set_waypoints", "waypoints": [
            {"x": -40, "y": 0, "z": -270},
            {"x": 40, "y": 0, "z": -270},
        ]})
        reply = ws.receive_json()
        assert reply["type"] == "trajectory"
        assert reply["path"]["length"] == pytest.approx(80.0, abs=0.5)
