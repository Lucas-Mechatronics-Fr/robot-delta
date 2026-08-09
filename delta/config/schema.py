"""
Schema de configuration d'un robot.

C'est LA reference : si un champ n'est pas declare ici, il n'existe pas.
Toute valeur saisie par l'utilisateur passe par ce fichier et par ses
controles de coherence avant d'atteindre le reste du code.

Conventions d'unites, valables dans tout le fichier de configuration :
  - longueurs   : millimetres
  - angles      : DEGRES  (le code interne travaille en radians, la
                  conversion se fait dans derived.py, jamais ailleurs)
  - temps       : secondes
  - masses      : kilogrammes

Ce module ne fait AUCUN calcul geometrique : il ne sait pas si un espace
de travail est atteignable, seulement si les nombres sont plausibles.
La validation geometrique vit dans kinematics/workspace.py, parce qu'elle
a besoin de la cinematique -- et que config ne doit jamais dependre de
kinematics (voir Documentations/architecture/01-arborescence.md).
"""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator


class _Base(BaseModel):
    """Refuse les champs inconnus : une faute de frappe doit etre une erreur,
    pas un reglage silencieusement ignore."""

    model_config = ConfigDict(extra="forbid")


class Geometry(_Base):
    """Geometrie du delta. Origine au centre du plateau fixe, Z vers le haut
    (donc l'espace de travail est a Z negatif)."""

    base_radius: float = Field(gt=0, description="Rb : centre base -> axe moteur")
    effector_radius: float = Field(gt=0, description="Re : centre plateau -> attache")
    upper_arm: float = Field(gt=0, description="L1 : bras entraine par le moteur")
    forearm: float = Field(gt=0, description="L2 : tige de parallelogramme")
    arm_angles: list[float] = Field(description="orientation des bras autour de Z, deg")

    @field_validator("arm_angles")
    @classmethod
    def _three_arms(cls, v: list[float]) -> list[float]:
        if len(v) != 3:
            raise ValueError(f"un delta a 3 bras, {len(v)} angle(s) fourni(s)")
        return v

    @model_validator(mode="after")
    def _coherence(self) -> Geometry:
        if self.forearm <= self.upper_arm:
            raise ValueError(
                f"forearm ({self.forearm}) doit etre > upper_arm ({self.upper_arm}) : "
                "sinon la geometrie du delta est degeneree et le plateau ne peut pas "
                "descendre sous la base"
            )
        if self.base_radius <= self.effector_radius:
            raise ValueError(
                f"base_radius ({self.base_radius}) doit etre > effector_radius "
                f"({self.effector_radius}) sur un delta classique"
            )
        return self


class Axis(_Base):
    """Un axe motorise. Un bloc par axe pour pouvoir encaisser les differences
    reelles entre les trois (offset de zero mesure, sens de cablage)."""

    name: str
    arm_angle: float = Field(description="orientation du bras autour de Z, deg")
    angle_min: float = Field(description="butee basse, deg")
    angle_max: float = Field(description="butee haute, deg")
    home_offset: float = Field(default=0.0, description="angle reel au declenchement du fin de course, deg")
    direction: Literal[-1, 1] = Field(default=1, description="sens de cablage du moteur")

    @model_validator(mode="after")
    def _range(self) -> Axis:
        span = self.angle_max - self.angle_min
        if span <= 0:
            raise ValueError(
                f"axe {self.name} : angle_min ({self.angle_min}) >= angle_max "
                f"({self.angle_max}) -- saisie probablement inversee"
            )
        if span < 10.0:
            raise ValueError(
                f"axe {self.name} : debattement de {span:.1f} deg seulement. "
                "Sous 10 deg, c'est presque surement une erreur de saisie."
            )
        return self


class Transmission(_Base):
    """Du pas moteur a l'angle du bras. Identique sur les 3 axes."""

    motor_steps_per_rev: int = Field(gt=0, description="200 pour un NEMA17 1,8 deg")
    microsteps: Literal[1, 2, 4, 8, 16] = Field(description="reglage MS1/MS2/MS3 du driver")
    gear_ratio_in: int = Field(gt=0, description="dents poulie moteur")
    gear_ratio_out: int = Field(gt=0, description="dents poulie sortie")
    efficiency: float = Field(default=0.95, gt=0.0, le=1.0, description="rendement de la transmission")

    @model_validator(mode="after")
    def _reduces(self) -> Transmission:
        if self.gear_ratio_out <= self.gear_ratio_in:
            raise ValueError(
                f"gear_ratio_out ({self.gear_ratio_out}) doit etre > gear_ratio_in "
                f"({self.gear_ratio_in}) : on reduit, on ne multiplie pas"
            )
        return self


class Limits(_Base):
    """Limites de mouvement.

    Les limites ARTICULAIRES sont les vraies : c'est le moteur qui decroche,
    pas l'effecteur. Les plafonds cartesiens sont du confort d'usage et ne
    sont presque jamais la contrainte dominante.
    """

    joint_speed_max: float = Field(gt=0, description="deg/s a l'arbre de sortie")
    joint_accel_max: float = Field(gt=0, description="deg/s^2 a l'arbre de sortie")
    joint_jerk_max: float | None = Field(default=None, description="deg/s^3, non utilise en v1")
    cartesian_speed_max: float = Field(gt=0, description="mm/s")
    cartesian_accel_max: float = Field(gt=0, description="mm/s^2")
    safety_factor: float = Field(gt=0.0, le=1.0, description="fraction des limites materielles reellement utilisee")


class Workspace(_Base):
    """Volume dans lequel on s'autorise a travailler. Doit etre STRICTEMENT
    inclus dans l'espace atteignable -- verifie par kinematics/workspace.py."""

    shape: Literal["cylinder"] = "cylinder"
    radius: float = Field(gt=0)
    z_min: float
    z_max: float
    angle_margin: float = Field(ge=0.0, description="deg de marge conservee sous chaque butee")

    @model_validator(mode="after")
    def _range(self) -> Workspace:
        if self.z_min >= self.z_max:
            raise ValueError(f"z_min ({self.z_min}) doit etre < z_max ({self.z_max})")
        return self


class Planner(_Base):
    sample_period_ms: float = Field(ge=1.0, description="pas d'echantillonnage temporel")
    corner_tolerance: float = Field(ge=0.0, description="mm d'arrondi tolere dans les angles vifs")
    min_segment_steps: int = Field(ge=1)


class IO(_Base):
    port: str
    baudrate: int = Field(gt=0)
    timeout_s: float = Field(gt=0)
    buffer_slots: int = Field(gt=0, description="doit correspondre a ce qu'annonce le firmware")


class Assets(_Base):
    enabled: bool = False
    path: str | None = None
    anchors: str | None = None


class Masses(_Base):
    """Masses pour le bilan de couple (tache 1.8) UNIQUEMENT.

    Ce bloc n'est lu par aucun module du pipeline de mouvement : le
    planificateur ne connait pas la dynamique (choix assume, voir le README
    d'architecture). Il alimente seulement delta/dynamics/torque.py, qui est
    un calcul de dimensionnement.
    """

    upper_arm: float = Field(gt=0, description="masse d'UN bras superieur, kg")
    forearm_pair: float = Field(gt=0, description="masse d'UNE paire d'avant-bras, kg")
    platform: float = Field(gt=0, description="plateau mobile nu, kg")
    payload: float = Field(ge=0, description="charge utile, kg")


class RobotConfig(_Base):
    """Configuration complete d'une machine."""

    name: str
    revision: str = "0.0"
    kind: Literal["delta", "bench"] = "delta"

    geometry: Geometry | None = None
    axes: list[Axis]
    transmission: Transmission
    limits: Limits
    workspace: Workspace | None = None
    planner: Planner
    io: IO
    assets: Assets = Assets()
    masses: Masses | None = None

    @model_validator(mode="after")
    def _coherence(self) -> RobotConfig:
        if self.kind == "delta":
            if self.geometry is None:
                raise ValueError("kind: delta exige un bloc 'geometry'")
            if self.workspace is None:
                raise ValueError("kind: delta exige un bloc 'workspace'")
            if len(self.axes) != 3:
                raise ValueError(f"kind: delta exige 3 axes, {len(self.axes)} fourni(s)")

            declared = [a.arm_angle for a in self.axes]
            if declared != self.geometry.arm_angles:
                raise ValueError(
                    "les arm_angle des axes "
                    f"{declared} ne correspondent pas a geometry.arm_angles "
                    f"{self.geometry.arm_angles} -- ces deux listes decrivent la "
                    "meme chose et doivent rester identiques"
                )

        names = [a.name for a in self.axes]
        if len(set(names)) != len(names):
            raise ValueError(f"noms d'axes en double : {names}")

        return self
