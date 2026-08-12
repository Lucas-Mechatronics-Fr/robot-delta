"""
Depose Three.js en local, dans viewer/vendor/three/.

Pourquoi ne pas charger depuis un CDN : le viewer doit fonctionner dans
un atelier sans internet (doc d'architecture 04). La dependance est donc
telechargee UNE fois, ici, et jamais a l'execution.

Pourquoi ne pas la versionner dans git : ce n'est pas du code du projet,
c'est 1,3 Mo qui n'evoluent qu'a la main. `viewer/vendor/` est dans le
.gitignore ; ce script est la procedure pour la reconstituer.

Usage :
    python tools/fetch_three.py            # depose la version epinglee
    python tools/fetch_three.py --force    # re-telecharge meme si present
"""

from __future__ import annotations

import argparse
import sys
import urllib.error
import urllib.request
from pathlib import Path

# Version epinglee. La relever est un acte volontaire : Three.js casse
# regulierement des details d'API entre versions mineures.
VERSION = "0.169.0"

BASE = "https://unpkg.com/three@{version}/"
FILES = {
    "three.module.js": "build/three.module.js",
    "OrbitControls.js": "examples/jsm/controls/OrbitControls.js",
}

DEST = Path(__file__).resolve().parent.parent / "viewer" / "vendor" / "three"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Depose Three.js dans viewer/vendor/three/")
    parser.add_argument("--version", default=VERSION, help=f"version npm (defaut {VERSION})")
    parser.add_argument("--force", action="store_true", help="re-telecharge meme si deja present")
    args = parser.parse_args(argv)

    DEST.mkdir(parents=True, exist_ok=True)
    base = BASE.format(version=args.version)

    total = 0
    for name, remote in FILES.items():
        target = DEST / name
        if target.exists() and not args.force:
            print(f"  deja present : {name} ({target.stat().st_size:,} octets)")
            total += target.stat().st_size
            continue
        url = base + remote
        print(f"  telechargement : {url}")
        try:
            with urllib.request.urlopen(url, timeout=60) as resp:
                data = resp.read()
        except (urllib.error.URLError, TimeoutError) as exc:
            print(f"\nECHEC sur {url}\n  {exc}\n", file=sys.stderr)
            print("Sans reseau, recopie viewer/vendor/three/ depuis une autre machine :",
                  file=sys.stderr)
            print(f"  {', '.join(FILES)}", file=sys.stderr)
            return 1
        target.write_bytes(data)
        total += len(data)
        print(f"    -> {target.relative_to(DEST.parent.parent.parent)} ({len(data):,} octets)")

    # OrbitControls importe « three » par son nom : c'est l'importmap de
    # viewer/index.html qui resout ce nom vers three.module.js. Rien a
    # reecrire ici, mais c'est la raison pour laquelle les deux fichiers
    # doivent rester cote a cote.
    print(f"\nThree.js {args.version} depose dans {DEST} ({total:,} octets au total).")
    print("Lance maintenant :  delta sim configs/delta_v1.yaml")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
