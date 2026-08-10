"""Injecte state.json dans kanban.html.

state.json est la source de vérité. kanban.html doit embarquer les données en dur :
ouvert en file://, il ne peut pas les charger par fetch (bloqué par CORS).

Usage : python project-tracker/sync.py
"""
import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).parent
STATE = HERE / "state.json"
PAGE = HERE / "kanban.html"

BEGIN = "/* === DATA:BEGIN"
END = "/* === DATA:END === */"
BLOCK = re.compile(
    r"/\* === DATA:BEGIN.*?=== \*/.*?/\* === DATA:END === \*/",
    re.DOTALL,
)


def main() -> int:
    data = json.loads(STATE.read_text(encoding="utf-8"))
    html = PAGE.read_text(encoding="utf-8")

    if not BLOCK.search(html):
        print(f"erreur : marqueurs {BEGIN} ... {END} introuvables dans kanban.html")
        return 1

    payload = json.dumps(data, ensure_ascii=False, indent=2)
    # </script> dans une chaîne fermerait la balise du document.
    payload = payload.replace("</", "<\\/")

    block = (
        "/* === DATA:BEGIN — généré depuis state.json par sync.py, "
        "ne pas éditer à la main === */\n"
        f"  const DATA = {payload};\n"
        "  /* === DATA:END === */"
    )
    PAGE.write_text(BLOCK.sub(lambda _: block, html, count=1), encoding="utf-8")

    tasks = sum(len(p["tasks"]) for p in data["phases"])
    done = sum(1 for p in data["phases"] for t in p["tasks"] if t["status"] == "done")
    print(
        f"kanban.html synchronisé : {len(data['phases'])} phases, "
        f"{tasks} tâches, {done} terminées ({round(100 * done / tasks)} %)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
