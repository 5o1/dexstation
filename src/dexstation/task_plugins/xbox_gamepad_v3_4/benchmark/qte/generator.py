"""Build an evaluator-owned schedule from a profile and loaded capabilities."""

from dataclasses import asdict, dataclass
from fractions import Fraction
import json
import math
from pathlib import Path

import numpy as np

from dexstation.contracts.versions import QTE_DEV_PROFILE, QTE_GENERATOR_VERSION

from .decode import PRESS_POINT, declared_controls
from .trials import PHYSICS_DT, PHYSICS_HZ, QteTrial, STICKS, seconds, validate_timeline


PROFILE_DIRECTORY = Path(__file__).resolve().parents[2] / "data" / "benchmark" / "profiles"


@dataclass(frozen=True)
class QteProfile:
    record: dict
    available_channels: tuple
    frozen_controller_revision: str | None = None


def load_profile(available_channels, path=None, *, frozen_controller_revision=None):
    """Bind the on-disk profile to the loaded asset's channel declaration."""
    declared_controls(available_channels)
    path = PROFILE_DIRECTORY / (QTE_DEV_PROFILE + ".json") if path is None else Path(path)
    return QteProfile(json.loads(path.read_text()), tuple(available_channels),
                      frozen_controller_revision)


@dataclass(frozen=True)
class QteSchedule:
    trials: tuple[QteTrial, ...]
    end_s: float
    control_hz: int
    start_pose: str
    seed: int
    profile_id: str
    split: str
    available_channels: tuple
    population_cells: int
    frozen_controller_revision: str | None
    version: str = QTE_GENERATOR_VERSION
    physics_dt: float = PHYSICS_DT

    def __post_init__(self):
        validate_timeline(self.trials)
        if self.physics_dt != PHYSICS_DT or not 0 < self.control_hz <= PHYSICS_HZ:
            raise ValueError("QTE runner requires a 1 ms physics clock and a valid poll rate")
        end = seconds(self.end_s)
        if end < 0 or (end * PHYSICS_HZ).denominator != 1:
            raise ValueError("recording end must be a nonnegative physics tick")
        if self.trials and end < self.trials[-1].decision_time_exact:
            raise ValueError("recording must cover the final decision point")

    def to_record(self):
        record = asdict(self)
        record["prng"] = {"name": "PCG64", "numpy_version": np.__version__}
        for trial in record["trials"]:
            trial["T_s"] = float(trial["T_s"])
        return record


def _conditions(record, controls):
    leads = record["lead_grid"]["value"]
    periods = [Fraction(value) for value in record["read_periods"]["value"]]
    bands = record["stick_bands"]["value"]
    radii = record["stick_radii"]["value"]
    for family, rows in record["grid"]["value"].items():
        for difficulty, window, requirement in rows:
            stick = family == "stick_hold"
            press = family in ("single_press", "repeated_press", "timed_press")
            for control in controls:
                if (control in STICKS) != stick:
                    continue
                if stick:
                    count, angle_deg, eps_r = bands[difficulty]
                    targets = (
                        dict(target_r=radius, target_theta_rad=math.tau * i / count,
                             eps_theta_rad=math.radians(angle_deg), eps_r=eps_r)
                        for i in range(count) for radius in radii
                    )
                else:
                    targets = ({},)
                for target in targets:
                    # QTE §3.4: a timed press is press-n with L > 0, so the
                    # zero-lead reactive condition does not exist for that row.
                    for lead in (value for value in leads if family != "timed_press" or value > 0):
                        for period in periods:
                            yield dict(control=control, kind="press_n" if press else "hold_t",
                                       T_w=window, n=requirement if press else None,
                                       t=None if press else requirement, lead_L=lead, T_s=period,
                                       stratum=(difficulty, family, window, requirement), **target)


def generate(seed, profile, split):
    """Sample profile cells with PCG64 and keep the entire evaluator schedule."""
    if split not in ("development", "held_out"):
        raise ValueError("split must be development or held_out")
    if split == "held_out" and not profile.frozen_controller_revision:
        raise ValueError("held-out seeds must be recorded with a frozen controller revision")
    record = profile.record
    controls = declared_controls(profile.available_channels)
    if not controls:
        raise ValueError("no QTE controls available from the loaded asset")
    if record["trigger_press_point"]["value"] != PRESS_POINT:
        raise ValueError("trigger press point must match the benchmark predicate")
    cells = tuple(_conditions(record, controls))
    settings = {key: entry["value"] for key, entry in record["population"].items()}
    if settings["sampling"] != "uniform_cells_with_replacement" or settings["aggregate"] != "uniform_cells":
        raise ValueError("unsupported population weights")
    rng = np.random.Generator(np.random.PCG64(seed))
    poses = settings["start_poses"]
    selected_pose = poses[rng.choice(len(poses), p=[pose["probability"] for pose in poses])]
    indices = rng.integers(len(cells), size=settings["trials_per_episode"])
    trials = []
    ready = seconds(settings["first_reveal_s"])
    gap = seconds(settings["decision_gap_s"])
    if ready < 1 or gap <= 0:
        raise ValueError("profile must provide at least one second of initial evidence and a positive gap")
    for i, index in enumerate(indices):
        condition = cells[index]
        opening = ready + seconds(condition["lead_L"])
        tick = math.ceil(opening * PHYSICS_HZ)
        trial = QteTrial(id=f"trial-{i:04d}", t_c=tick / PHYSICS_HZ, **condition)
        trials.append(trial)
        ready = trial.decision_time_exact + gap
    if trials:
        end = trials[-1].decision_time_exact + seconds(settings["recording_tail_s"])
    else:
        end = ready
    return QteSchedule(tuple(trials), math.ceil(end * PHYSICS_HZ) / PHYSICS_HZ,
                       settings["control_hz"], selected_pose["id"], int(seed), record["id"],
                       split, profile.available_channels, len(cells),
                       profile.frozen_controller_revision)
