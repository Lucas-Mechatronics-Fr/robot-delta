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
from pathlib import Path

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from ..config.derived import Derived
from ..config.schema import RobotConfig
from .messages import Session

# viewer/ est a la racine du depot, a cote de delta/.
VIEWER_DIR = Path(__file__).resolve().parent.parent.parent / "viewer"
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

    app = FastAPI(title="Delta - viewer", docs_url=None, redoc_url=None)
    app.state.cfg = cfg
    app.state.der = der
    app.state.viewer_dir = viewer_dir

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
        session = Session(app.state.cfg, app.state.der)
        try:
            # La planification initiale dure ~100 ms : hors du fil
            # d'evenements, sinon la poignee de main WebSocket attend.
            for message in await asyncio.to_thread(session.hello):
                await socket.send_json(message)

            while True:
                incoming = await socket.receive_json()
                for message in await asyncio.to_thread(session.handle, incoming):
                    await socket.send_json(message)
        except WebSocketDisconnect:
            return

    return app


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
