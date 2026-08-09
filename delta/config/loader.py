"""
Chargement d'une configuration depuis un fichier YAML.

La regle : on refuse de demarrer sur une configuration douteuse, et le
message d'erreur dit quoi faire. Une machine qui bouge merite qu'on
echoue tot et bruyamment plutot que tard et en silence.
"""

from __future__ import annotations

from pathlib import Path

import yaml
from pydantic import ValidationError

from .derived import Derived, derive
from .schema import RobotConfig


class ConfigError(Exception):
    """Configuration invalide. Le message est destine a etre lu par un humain."""


def load_config(path: str | Path) -> tuple[RobotConfig, Derived]:
    """Lit, valide, et renvoie (configuration, valeurs derivees).

    Ne fait que de la validation STRUCTURELLE (types, bornes, coherence
    interne). La validation GEOMETRIQUE -- « l'espace de travail declare
    est-il reellement atteignable ? » -- vit dans kinematics/workspace.py,
    parce qu'elle a besoin de la cinematique. Voir validate_workspace().
    """
    path = Path(path)
    if not path.is_file():
        raise ConfigError(f"fichier de configuration introuvable : {path}")

    try:
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise ConfigError(f"{path} : YAML illisible.\n{exc}") from exc

    if not isinstance(raw, dict):
        raise ConfigError(f"{path} : le fichier doit contenir un dictionnaire a la racine.")

    try:
        cfg = RobotConfig.model_validate(raw)
    except ValidationError as exc:
        raise ConfigError(f"{path} :\n{_format_errors(exc)}") from exc

    return cfg, derive(cfg)


def _format_errors(exc: ValidationError) -> str:
    """Traduit les erreurs pydantic en quelque chose de lisible.

    Le format brut de pydantic est complet mais dense ; ici on garde le
    chemin du champ et le message, une ligne par probleme.
    """
    lines = []
    for err in exc.errors():
        where = " -> ".join(str(p) for p in err["loc"]) or "(racine)"
        msg = err["msg"].removeprefix("Value error, ")
        lines.append(f"  [{where}] {msg}")
    return "\n".join(lines)
