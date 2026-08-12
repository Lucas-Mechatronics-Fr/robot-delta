"""
Le port JS de la cinematique dit-il la meme chose que Python ?

Le viewer embarque une copie de la cinematique inverse
(`viewer/src/kinematics-preview.js`) pour valider un point a la frappe
sans aller-retour reseau. Deux copies d'une meme formule finissent
TOUJOURS par diverger -- c'est deja arrive dans ce projet, entre
`simulation/delta_robot_simulation.py` et le port JS de la page
interactive. La copie n'a donc le droit d'exister que sous surveillance :
ce script compare les deux sur une grille de points et echoue si elles
s'ecartent.

Ce qui est compare, sur chaque point :
  - l'angle des trois axes, en degres ;
  - le verdict d'atteignabilite (y compris la marge angulaire).

Usage :
    python tools/check_js_parity.py [configs/delta_v1.yaml]

Codes de retour :
    0 = les deux implementations concordent
    1 = elles divergent (le detail est affiche)
    2 = verification impossible (node absent, fichier manquant)
"""

from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
PREVIEW = ROOT / "viewer" / "src" / "kinematics-preview.js"

# Tolerance en degres. Les deux implementations font les memes
# operations en double precision, dans le meme ordre : l'ecart attendu
# est de l'ordre de 1e-13 deg. Un seuil a 1e-9 laisse de la place a une
# reecriture algebriquement equivalente, mais aucune a un vrai bug.
TOL_DEG = 1e-9

HARNESS = """
import {{ DeltaPreview }} from {module!r};

const geometry = {geometry};
const axes = {axes};
const margin = {margin};
const points = {points};

const kin = new DeltaPreview(geometry, axes, margin);
const thetas = [];
const reachable = [];
for (const p of points) {{
  const r = kin.check(p);
  thetas.push(r.thetasDeg);
  reachable.push(r.reachable);
}}
process.stdout.write(JSON.stringify({{ thetas, reachable }}));
"""


def js_results(cfg, points: np.ndarray) -> dict:
    """Evalue la cinematique JS sous node, sur les memes points."""
    g = cfg.geometry
    geometry = json.dumps({
        "base_radius": g.base_radius,
        "effector_radius": g.effector_radius,
        "upper_arm": g.upper_arm,
        "forearm": g.forearm,
        "arm_angles": list(g.arm_angles),
    })
    axes = json.dumps([
        {"name": a.name, "angle_min": a.angle_min, "angle_max": a.angle_max}
        for a in cfg.axes
    ])
    margin = cfg.workspace.angle_margin if cfg.workspace else 0.0

    script = HARNESS.format(
        module=PREVIEW.as_uri(),
        geometry=geometry,
        axes=axes,
        margin=margin,
        points=json.dumps(points.tolist()),
    )

    with tempfile.TemporaryDirectory() as tmp:
        harness = Path(tmp) / "parity.mjs"
        harness.write_text(script, encoding="utf-8")
        proc = subprocess.run(
            ["node", str(harness)], capture_output=True, text=True, timeout=120
        )
    if proc.returncode != 0:
        raise RuntimeError(f"node a echoue :\n{proc.stderr.strip()}")
    return json.loads(proc.stdout)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Parite cinematique Python / JavaScript")
    parser.add_argument("config", nargs="?", default=str(ROOT / "configs" / "delta_v1.yaml"))
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args(argv)

    if not PREVIEW.exists():
        print(f"introuvable : {PREVIEW}", file=sys.stderr)
        return 2
    if shutil.which("node") is None:
        print("node introuvable : impossible de verifier la parite JS.\n"
              "  Installe Node.js, ou lance ce script sur une machine qui l'a.",
              file=sys.stderr)
        return 2

    sys.path.insert(0, str(ROOT))
    from delta.config import load_config
    from delta.kinematics import DeltaKinematics, cylinder_samples, is_reachable

    cfg, der = load_config(args.config)
    if cfg.kind != "delta":
        print(f"{args.config} : ce n'est pas un delta", file=sys.stderr)
        return 2

    kin = DeltaKinematics(cfg, der)

    # La grille de l'espace declare, PLUS une couronne volontairement
    # trop large et deux hauteurs hors du volume : la parite sur les
    # points valides ne prouve rien si les deux implementations ne
    # refusent pas les memes points.
    pts = cylinder_samples(kin, n_radial=7, n_theta=18, n_z=7)
    ws = cfg.workspace
    extra = []
    for r in (ws.radius * 1.5, ws.radius * 2.5):
        for a in np.linspace(0, 2 * np.pi, 12, endpoint=False):
            for z in (ws.z_min, ws.z_max, ws.z_min - 60.0, ws.z_max + 60.0):
                extra.append((r * np.cos(a), r * np.sin(a), z))
    points = np.vstack([pts, np.asarray(extra, dtype=float)])

    py_deg = np.rad2deg(kin.inverse(points))
    py_reach = np.asarray(is_reachable(kin, points))

    try:
        js = js_results(cfg, points)
    except (RuntimeError, subprocess.TimeoutExpired) as exc:
        print(f"\n{exc}\n", file=sys.stderr)
        return 2

    js_deg = np.asarray(js["thetas"], dtype=float)
    js_reach = np.asarray(js["reachable"], dtype=bool)

    # NaN des deux cotes = accord (le point est hors d'atteinte pour ce
    # bras) ; NaN d'un seul cote = divergence, et c'est la plus grave.
    py_nan = ~np.isfinite(py_deg)
    js_nan = ~np.isfinite(js_deg)
    nan_mismatch = np.flatnonzero(np.any(py_nan != js_nan, axis=1))

    both = np.isfinite(py_deg) & np.isfinite(js_deg)
    diff = np.zeros_like(py_deg)
    diff[both] = np.abs(py_deg[both] - js_deg[both])
    worst = float(diff.max()) if both.any() else 0.0

    reach_mismatch = np.flatnonzero(py_reach != js_reach)

    if not args.quiet:
        print(f"\nParite cinematique Python / JavaScript - {cfg.name}")
        print(f"  {len(points)} points testes ({int(py_reach.sum())} atteignables)")
        print(f"  ecart angulaire max ................... {worst:.3e} deg  (seuil {TOL_DEG:.0e})")
        print(f"  desaccords sur l'atteignabilite ....... {len(reach_mismatch)}")
        print(f"  desaccords sur « hors d'atteinte » .... {len(nan_mismatch)}")

    ok = worst <= TOL_DEG and not len(reach_mismatch) and not len(nan_mismatch)
    if ok:
        if not args.quiet:
            print("  OK - les deux implementations concordent.\n")
        return 0

    print("\nDIVERGENCE - le port JS ne dit plus la meme chose que Python.")
    for i in list(nan_mismatch)[:5]:
        x, y, z = points[i]
        print(f"  ({x:+7.1f} ; {y:+7.1f} ; {z:+7.1f}) : "
              f"python {py_deg[i]}  vs  js {js_deg[i]}")
    for i in list(reach_mismatch)[:5]:
        x, y, z = points[i]
        print(f"  ({x:+7.1f} ; {y:+7.1f} ; {z:+7.1f}) : atteignable "
              f"python={bool(py_reach[i])} js={bool(js_reach[i])}")
    if worst > TOL_DEG:
        i, j = np.unravel_index(int(np.argmax(diff)), diff.shape)
        x, y, z = points[i]
        print(f"  pire ecart d'angle : axe {j + 1} en ({x:+.1f} ; {y:+.1f} ; {z:+.1f}) "
              f"-> {py_deg[i, j]:.9f} vs {js_deg[i, j]:.9f} deg")
    print("\n  L'autorite est delta/kinematics/delta.py : c'est le fichier JS "
          "qu'il faut corriger.\n")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
