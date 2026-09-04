"""
Le serveur : des fichiers statiques et une WebSocket. Rien d'autre.

Il ne calcule pas -- il fait passer. Toute la logique est dans
messages.py, qui se teste sans reseau (voir tests/test_server.py). Ce
fichier ne contient donc que ce qui ne peut PAS etre teste autrement :
le routage, la boucle de socket, et le service des fichiers du viewer.

Une seule commande pour tout lancer :

    delta sim configs/delta_v1.yaml
"""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from ..config.derived import Derived, derive
from ..config.schema import RobotConfig
from .messages import Session
from .pilot import Pilot

# viewer/ est a la racine du depot, a cote de delta/.
VIEWER_DIR = Path(__file__).resolve().parent.parent.parent / "viewer"
#: Periode de relevage de la file du pilote. 20 Hz : deux fois la
#: cadence d'emission de `robot_state`, donc le panneau ne retarde
#: jamais de plus d'une demi-periode.
PUSH_PERIOD_S = 0.05

VENDOR_HINT = (
    "Three.js n'est pas depose localement. Lance :\n"
    "    python tools/fetch_three.py\n"
    "(le viewer ne charge rien depuis un CDN : il doit marcher dans un "
    "atelier sans internet, doc d'architecture 04)"
)


def vendor_missing(viewer_dir: Path = VIEWER_DIR) -> bool:
    return not (viewer_dir / "vendor" / "three" / "three.module.js").exists()


def create_app(
    cfg: RobotConfig,
    der: Derived | None = None,
    viewer_dir: Path = VIEWER_DIR,
) -> FastAPI:
    viewer_dir = Path(viewer_dir)
    if not (viewer_dir / "index.html").exists():
        raise FileNotFoundError(f"viewer introuvable : {viewer_dir / 'index.html'}")

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        yield
        # Ctrl-C sur le serveur doit relacher les moteurs, pas laisser
        # trois bobines alimentees derriere soi.
        app.state.pilot.close()

    app = FastAPI(
        title="Delta - viewer", docs_url=None, redoc_url=None, lifespan=lifespan
    )
    app.state.cfg = cfg
    app.state.der = der
    app.state.viewer_dir = viewer_dir
    # UN pilote pour le processus, pas un par onglet. Il possede le port
    # serie, et refermer le port redemarre l'Uno donc efface l'origine
    # posee a la main : recharger la page ne doit pas couter la mise en
    # service (voir pilot.py). Il ne parle a rien tant que personne n'a
    # clique sur « connecter ».
    app.state.pilot = Pilot(cfg, der if der is not None else derive(cfg))

    @app.get("/")
    def index() -> FileResponse:
        return FileResponse(viewer_dir / "index.html", headers=_no_store())

    @app.get("/src/{path:path}")
    def source(path: str) -> FileResponse:
        # Pas de cache sur les sources du viewer : pendant la mise au
        # point, un module JS garde en cache est une demi-heure perdue a
        # chercher un bug deja corrige.
        target = (viewer_dir / "src" / path).resolve()
        if not target.is_file() or viewer_dir / "src" not in target.parents:
            raise HTTPException(status_code=404, detail=path)
        return FileResponse(target, headers=_no_store())

    app.mount(
        "/vendor",
        StaticFiles(directory=viewer_dir / "vendor", check_dir=False),
        name="vendor",
    )

    @app.websocket("/ws")
    async def ws(socket: WebSocket) -> None:
        await socket.accept()
        pilot = app.state.pilot
        session = Session(app.state.cfg, app.state.der, pilot=pilot)
        # Une file par onglet. Le pilote est partage -- il n'y a qu'un
        # port serie -- mais ses messages ne se partagent pas : une file
        # unique videe par plusieurs onglets en donnerait un a chacun, au
        # hasard (voir `Pilot.subscribe`).
        abonnement = pilot.subscribe()
        try:
            # La planification initiale dure ~100 ms : hors du fil
            # d'evenements, sinon la poignee de main WebSocket attend.
            for message in await asyncio.to_thread(session.hello):
                await socket.send_json(message)

            # Deux taches, et il en faut deux. La reception seule ne
            # suffirait pas : le pilote parle sans qu'on lui demande rien
            # -- position pendant un jog, avancement pendant une
            # trajectoire, rapport a la fin -- et un mouvement dure
            # plusieurs secondes pendant lesquelles aucun message
            # n'arrive du navigateur. Une boucle unique en
            # question/reponse ne pourrait rien afficher de tout ca.
            await _first_to_finish(
                _receive_loop(socket, session),
                _push_loop(socket, pilot, abonnement),
            )
        except (WebSocketDisconnect, RuntimeError):
            # RuntimeError : la tache de poussee a tente d'ecrire sur une
            # socket que le navigateur venait de fermer. Ce n'est pas une
            # panne, c'est un onglet qu'on referme.
            return
        finally:
            # Sinon la file d'un onglet ferme continuerait a se remplir.
            pilot.unsubscribe(abonnement)

    return app


async def _receive_loop(socket: WebSocket, session: Session) -> None:
    while True:
        incoming = await socket.receive_json()
        for message in await asyncio.to_thread(session.handle, incoming):
            await socket.send_json(message)


async def _push_loop(socket: WebSocket, pilot: Pilot, sub) -> None:
    """Vide la file de CET onglet vers le navigateur.

    Sondage plutot qu'attente bloquante : la file est en memoire, la
    relever coute quelques microsecondes, et un `get()` bloquant
    occuperait un fil d'executeur en permanence pour un gain nul.
    """
    while True:
        for message in pilot.drain(sub):
            await socket.send_json(message)
        await asyncio.sleep(PUSH_PERIOD_S)


async def _first_to_finish(*coros) -> None:
    """Lance les taches, rend la main des que l'une s'arrete, annule l'autre."""
    tasks = [asyncio.create_task(c) for c in coros]
    try:
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for task in done:
            task.result()  # fait remonter WebSocketDisconnect
    finally:
        for task in tasks:
            task.cancel()


def _no_store() -> dict[str, str]:
    return {"Cache-Control": "no-store, max-age=0"}


def serve(
    cfg: RobotConfig,
    der: Derived | None = None,
    host: str = "127.0.0.1",
    port: int = 8000,
    viewer_dir: Path = VIEWER_DIR,
) -> None:
    """Lance le serveur. Bloquant jusqu'a Ctrl-C."""
    import uvicorn

    app = create_app(cfg, der, viewer_dir=viewer_dir)
    uvicorn.run(app, host=host, port=port, log_level="warning")
