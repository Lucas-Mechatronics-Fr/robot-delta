"""
Les deux verifications qui portent sur le JavaScript du viewer.

Elles tournent sous node, pas dans un navigateur : ce qui est teste ici
est du calcul pur (cinematique, interpolation temporelle), pas du rendu.
Le rendu se juge a l'oeil ; ces deux-la ne le peuvent pas.

  1. **Parite Python / JavaScript.** Le viewer embarque une copie de la
     cinematique inverse pour valider un point a la frappe. Deux copies
     d'une meme formule finissent toujours par diverger -- c'est deja
     arrive dans ce projet. La copie n'a le droit d'exister que sous ce
     test.
  2. **Lecture a l'horloge murale.** L'animation doit durer le temps
     annonce par le planificateur, pas un nombre d'images.

Sans node installe, les deux sont sautes : ce sont des verifications
utiles, pas des conditions de fonctionnement du logiciel PC.
"""

from __future__ import annotations

import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).parent.parent

pytestmark = pytest.mark.skipif(
    shutil.which("node") is None, reason="node absent : verifications JS sautees"
)


def test_parite_cinematique_python_javascript():
    """tools/check_js_parity.py, en tant que test.

    Code de retour 2 = verification impossible (node absent, fichier
    manquant) ; on ne le confond pas avec 1 = divergence reelle.
    """
    proc = subprocess.run(
        [sys.executable, str(ROOT / "tools" / "check_js_parity.py")],
        capture_output=True, text=True, timeout=300,
    )
    if proc.returncode == 2:
        pytest.skip(f"parite non verifiable : {proc.stderr.strip()}")
    assert proc.returncode == 0, proc.stdout + proc.stderr


def _run_node(script: str) -> None:
    proc = subprocess.run(
        ["node", str(ROOT / "viewer" / "test" / script)],
        capture_output=True, text=True, timeout=180,
    )
    assert proc.returncode == 0, proc.stdout + proc.stderr


def test_lecture_a_l_horloge_murale():
    _run_node("playback.test.mjs")


def test_geometrie_de_la_scene():
    """Le robot est-il dessine la ou la cinematique le place ?

    Depend de Three.js, donc de `python tools/fetch_three.py`. Absent,
    on saute : c'est une dependance deposee, pas versionnee.
    """
    if not (ROOT / "viewer" / "vendor" / "three" / "three.module.js").exists():
        pytest.skip("Three.js absent : lance python tools/fetch_three.py")
    _run_node("scene.test.mjs")
