"""Configuration A inputs. Physical quantities use SI; body-to-world quaternions are wxyz."""
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

REVISION = "20261223-eq47a-v1"
ROOT = Path(__file__).resolve().parents[1]
DEFAULT = ROOT / "cases" / "phase1.json"


def vector(x, n=3):
    a = np.asarray(x, dtype=float)
    if a.shape != (n,) or not np.isfinite(a).all():
        raise ValueError(f"Expected {n} finite components, got {x!r}")
    return a


def unit(x, n=3):
    a = vector(x, n)
    size = np.linalg.norm(a)
    if not np.isfinite(size) or size < 1e-14:
        raise ValueError("Invalid direction or quaternion")
    return a / size


@dataclass(frozen=True)
class BodySpec:
    mass: float
    inertia: tuple
    position: tuple
    velocity: tuple
    quaternion: tuple
    omega: tuple  # omega_i (body axes); see cases/symbols.csv
    contact: tuple
    anchor: tuple

    @property
    def tensor(self):
        x, y, z, xy, xz, yz = vector(self.inertia, 6)
        return np.array([[x, xy, xz], [xy, y, yz], [xz, yz, z]])

    def __post_init__(self):
        if not np.isfinite(self.mass) or self.mass <= 0:
            raise ValueError("Invalid mass")
        eigen = np.linalg.eigvalsh(self.tensor)
        if eigen[0] <= 0 or eigen[2] > eigen[0] + eigen[1] + 1e-12:
            raise ValueError("Invalid inertia tensor")
        for key in ("position", "velocity", "omega", "contact", "anchor"):
            object.__setattr__(self, key, tuple(vector(getattr(self, key))))
        object.__setattr__(self, "inertia", tuple(self.inertia))
        object.__setattr__(self, "quaternion", tuple(unit(self.quaternion, 4)))


@dataclass(frozen=True)
class Case:
    case_id: str
    name: str
    robot: BodySpec
    target: BodySpec
    guide_axis: tuple  # a_R
    target_normal: tuple  # n_T
    duration: float
    step: float
    load: dict

    def __post_init__(self):
        if not (0 < self.step <= self.duration < float("inf")):
            raise ValueError("Invalid time grid")
        if not self.case_id.isascii() or not self.case_id.replace("_", "").isalnum():
            raise ValueError("Invalid case id")
        object.__setattr__(self, "guide_axis", tuple(unit(self.guide_axis)))
        object.__setattr__(self, "target_normal", tuple(unit(self.target_normal)))


def load_cases(path=DEFAULT):
    doc = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if doc["configuration"] != "A" or doc["model_revision"] != REVISION or doc["units"] != "SI":
        raise ValueError("Incompatible case revision or units")
    cases = {}
    for key, item in doc["cases"].items():
        cfg = {**doc["common"], **item}
        for role in ("robot", "target"):
            cfg[role] = BodySpec(**{**doc["common"][role], **item.get(role, {})})
        cases[key] = Case(case_id=key, **cfg)
    return cases
