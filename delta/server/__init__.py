"""
Serveur du viewer : HTTP pour les fichiers, WebSocket pour le dialogue.

Le decoupage tient en une phrase : `messages.py` sait tout, `app.py` ne
sait rien. C'est ce qui permet de tester le vocabulaire echange avec le
navigateur sans jamais ouvrir de socket.

fastapi et uvicorn ne sont pas des dependances de base du projet -- ils
ne servent qu'ici. Ils s'installent avec l'extra dedie :

    pip install -e .[viewer]
"""

from .messages import DEFAULT_WAYPOINTS, Session, Waypoint

__all__ = ["DEFAULT_WAYPOINTS", "Session", "Waypoint"]

# app.py n'est PAS importe ici : il tire fastapi, qui est optionnel.
# `from delta.server import Session` doit rester possible sans l'extra
# installe (c'est ce dont les tests ont besoin).
