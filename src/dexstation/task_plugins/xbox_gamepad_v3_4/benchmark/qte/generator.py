"""Build an evaluator-owned schedule from a profile and loaded capabilities."""

from dataclasses import asdict, dataclass, replace
from fractions import Fraction
import json
import math
from pathlib import Path

import numpy as np

from dexstation.contracts.versions import (
    QTE_DECISION_POINT_SPACING, QTE_DEFAULT_PROFILE, QTE_GENERATOR_VERSION,
    QTE_REQUIREMENT_END_SPACING,
)

from . import known_revision, require_known_identity
from .decode import PRESS_POINT, declared_controls, serialized_grid_time
from .trials import (
    PHYSICS_DT, PHYSICS_HZ, QteSessionTrial, QteTrial, STICKS, first_tick_after, seconds,
    validate_timeline,
)


PROFILE_DIRECTORY = Path(__file__).resolve().parents[2] / "data" / "benchmark" / "profiles"


@dataclass(frozen=True)
class QteProfile:
    record: dict
    available_channels: tuple
    frozen_controller_revision: str | None = None

    @property
    def read_periods(self):
        return tuple(Fraction(str(value)) for value in self.record["read_periods"]["value"])

    @property
    def misoperation_exclusions(self) -> tuple[str, ...]:
        return tuple(self.record.get("misoperation_exclusions", {}).get("value", ()))


def load_profile(available_channels, path=None, *, frozen_controller_revision=None):
    """Bind the on-disk profile to the loaded asset's channel declaration."""
    declared_controls(available_channels)
    path = PROFILE_DIRECTORY / (QTE_DEFAULT_PROFILE + ".json") if path is None else Path(path)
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
    spacing_rule: str | None = None
    gap_before_s: float | None = None
    positioning_s: float | None = None

    def __post_init__(self):
        validate_timeline(self.trials)
        if not serialized_grid_time(self.physics_dt, PHYSICS_DT) or not 0 < self.control_hz <= PHYSICS_HZ:
            raise ValueError("QTE runner requires a 1 ms physics clock and a valid poll rate")
        end = seconds(self.end_s)
        tick = round(end * PHYSICS_HZ)
        exact_end = Fraction(tick, PHYSICS_HZ)
        if end < 0 or not serialized_grid_time(self.end_s, float(exact_end)):
            raise ValueError("recording end must be a nonnegative physics tick")
        if self.trials and exact_end < self.trials[-1].decision_time_exact:
            raise ValueError("recording must cover the final decision point")
        object.__setattr__(self, "end_s", float(exact_end))
        object.__setattr__(self, "physics_dt", PHYSICS_DT)

    def to_record(self):
        record = asdict(self)
        record["prng"] = {"name": "PCG64", "numpy_version": np.__version__}
        if self.spacing_rule is None:
            del record["spacing_rule"]
        if self.gap_before_s is None:
            del record["gap_before_s"]
        if self.positioning_s is None:
            del record["positioning_s"]
        for trial in record["trials"]:
            trial["T_s"] = float(trial["T_s"])
            if self.positioning_s is None and trial["gap_before_s"] is None:
                del trial["gap_before_s"]
        return record


def _conditions(profile, controls):
    record = profile.record
    leads = record["lead_grid"]["value"]
    periods = profile.read_periods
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


def _repeat_conditioned_cells(rng, cells, controls, count, repeat_probability):
    if count < 1:
        return
    if not 0 <= repeat_probability <= 1:
        raise ValueError("same-control repeat probability must be between zero and one")
    if len(controls) < 2 and count > 1 and repeat_probability < 1:
        raise ValueError("different-control sampling requires at least two available controls")
    same = {control: [cell for cell in cells if cell["control"] == control] for control in controls}
    different = {control: [cell for cell in cells if cell["control"] != control] for control in controls}
    cell = cells[rng.integers(len(cells))]
    yield cell
    for _ in range(count - 1):
        pool = same if rng.random() < repeat_probability else different
        choices = pool[cell["control"]]
        cell = choices[rng.integers(len(choices))]
        yield cell


def _decision_spaced_trials(conditions, ready, gap):
    trials = []
    for i, condition in enumerate(conditions):
        opening = ready + seconds(condition["lead_L"])
        tick = math.ceil(opening * PHYSICS_HZ)
        trial = QteTrial(id=f"trial-{i:04d}", t_c=tick / PHYSICS_HZ, **condition)
        trials.append(trial)
        ready = trial.decision_time_exact + gap
    return trials


def _requirement_spaced_trials(conditions, ready, gap):
    trials = []
    for i, condition in enumerate(conditions):
        if trials:
            opening = first_tick_after(trials[-1].requirement_end_exact) + gap
        else:
            tick = math.ceil((ready + seconds(condition["lead_L"])) * PHYSICS_HZ)
            opening = Fraction(tick, PHYSICS_HZ)
        trials.append(QteTrial(id=f"trial-{i:04d}", t_c=float(opening),
                               gap_before_s=float(gap), **condition))
    if trials:
        first_reveal = min(trial.reveal_time_exact for trial in trials)
        # A later window can reveal earlier because of its preview lead.
        # Move all windows together to preserve their spacing.
        shift = Fraction(max(0, math.ceil((ready - first_reveal) * PHYSICS_HZ)), PHYSICS_HZ)
        if shift:
            trials = [replace(trial, t_c=float(seconds(trial.t_c) + shift)) for trial in trials]
        # The first window has no preceding trial, so it has no gap condition.
        trials[0] = replace(trials[0], gap_before_s=None)
    return trials


def _validate_profile_spacing(trials, spacing_rule, gap):
    for previous, trial in zip(trials, trials[1:]):
        if spacing_rule == QTE_DECISION_POINT_SPACING:
            reveal = previous.decision_time_exact + gap
            tick = math.ceil((reveal + seconds(trial.lead_L)) * PHYSICS_HZ)
            expected = Fraction(tick, PHYSICS_HZ)
        else:
            expected = first_tick_after(previous.requirement_end_exact) + gap
        if seconds(trial.t_c) != expected:
            raise ValueError(f"window opening does not match the {spacing_rule} spacing rule")


def _draw_gap(rng, settings):
    gaps = settings["gap_strata_s"]
    gap = seconds(gaps[rng.integers(len(gaps))])
    if gap < 0 or (gap * PHYSICS_HZ).denominator != 1:
        raise ValueError("requirement-end spacing requires a nonnegative gap in whole ticks")
    return gap


def _session_trials(seed, rng, settings, cells, controls):
    position_end = seconds(settings["positioning_s"])
    episode_count = settings["episodes_per_session"]
    count = settings["trials_per_episode"]
    lead_ins = tuple(seconds(stratum["seconds"]) for stratum in settings["lead_in_strata_s"])
    if position_end < 0 or (position_end * PHYSICS_HZ).denominator != 1:
        raise ValueError("positioning duration must be a nonnegative physics tick")
    if episode_count < 1 or count < 1:
        raise ValueError("a QTE session requires scored episodes and trials")
    if min(lead_ins) < max(seconds(cell["lead_L"]) for cell in cells):
        raise ValueError("every episode lead-in must cover the maximum trial lead")

    episode_start = position_end
    trials = []
    for episode in range(1, episode_count + 1):
        lead_in = lead_ins[rng.integers(len(lead_ins))]
        gap = _draw_gap(rng, settings)
        conditions = _repeat_conditioned_cells(
            rng, cells, controls, count, settings["same_control_repeat_probability"]
        )
        opening = episode_start + lead_in
        episode_trials = []
        for condition in conditions:
            trial = QteSessionTrial(
                id=f"trial-{len(trials) + len(episode_trials):04d}", t_c=float(opening),
                gap_before_s=float(gap) if episode_trials else None,
                session=int(seed), episode=episode, episode_start_s=float(episode_start),
                lead_in_s=float(lead_in), **condition,
            )
            assert trial.reveal_time_exact >= episode_start
            episode_trials.append(trial)
            opening = first_tick_after(trial.requirement_end_exact) + gap
        _validate_profile_spacing(episode_trials, QTE_REQUIREMENT_END_SPACING, gap)
        trials.extend(episode_trials)
        episode_start = first_tick_after(trials[-1].requirement_end_exact)
    return trials


def generate(seed, profile, split, *, provenance=None):
    """Sample profile cells with PCG64 and keep the entire evaluator schedule."""
    if split not in ("development", "held_out"):
        raise ValueError("split must be development or held_out")
    if split == "held_out":
        if not known_revision(profile.frozen_controller_revision):
            raise ValueError("held-out seeds must be recorded with a frozen controller revision")
        require_known_identity(provenance)
        if provenance["controller_revision"] != profile.frozen_controller_revision:
            raise ValueError("held-out controller revision must match the frozen controller revision")
    record = profile.record
    controls = declared_controls(profile.available_channels)
    if "qte_controls" in record:
        requested = tuple(record["qte_controls"]["value"])
        missing = sorted(set(requested).difference(controls))
        if missing:
            raise ValueError(f"QTE controls not declared by the loaded asset: {', '.join(missing)}")
        controls = requested
    if not controls:
        raise ValueError("no QTE controls available from the loaded asset")
    assert set(controls).isdisjoint(profile.misoperation_exclusions), (
        "QTE target controls must not be in the misoperation exclusion list"
    )
    if record["trigger_press_point"]["value"] != PRESS_POINT:
        raise ValueError("trigger press point must match the benchmark predicate")
    cells = tuple(_conditions(profile, controls))
    settings = {key: entry["value"] for key, entry in record["population"].items()}
    if settings["sampling"] != "uniform_cells_with_replacement" or settings["aggregate"] != "uniform_cells":
        raise ValueError("unsupported population weights")
    rng = np.random.Generator(np.random.PCG64(seed))
    poses = settings["start_poses"]
    selected_pose = poses[rng.choice(len(poses), p=[pose["probability"] for pose in poses])]
    positioning_s = settings.get("positioning_s")
    count = settings["trials_per_episode"]
    # The historical profile declares its rule through decision_gap_s.
    spacing_rule = settings.get("spacing_rule", QTE_DECISION_POINT_SPACING)
    schedule_gap = None
    if positioning_s is None:
        ready = seconds(settings["first_reveal_s"])
        if ready < 1:
            raise ValueError("profile must provide at least one second of initial evidence")
    if positioning_s is not None:
        if spacing_rule != QTE_REQUIREMENT_END_SPACING:
            raise ValueError("QTE sessions require requirement-end spacing")
        trials = _session_trials(seed, rng, settings, cells, controls)
    elif spacing_rule == QTE_DECISION_POINT_SPACING:
        gap = seconds(settings["decision_gap_s"])
        if gap <= 0:
            raise ValueError("decision-point spacing requires a positive gap")
        indices = rng.integers(len(cells), size=count)
        trials = _decision_spaced_trials((cells[index] for index in indices), ready, gap)
    elif spacing_rule == QTE_REQUIREMENT_END_SPACING:
        gap = _draw_gap(rng, settings)
        conditions = _repeat_conditioned_cells(
            rng, cells, controls, count, settings["same_control_repeat_probability"]
        )
        trials = _requirement_spaced_trials(conditions, ready, gap)
        schedule_gap = float(gap)
    else:
        raise ValueError("unsupported QTE spacing rule")
    if positioning_s is None:
        _validate_profile_spacing(trials, spacing_rule, gap)
    end = (max(trial.decision_time_exact for trial in trials) + seconds(settings["recording_tail_s"])
           if trials else ready)
    return QteSchedule(tuple(trials), math.ceil(end * PHYSICS_HZ) / PHYSICS_HZ,
                       settings["control_hz"], selected_pose["id"], int(seed), record["id"],
                       split, profile.available_channels, len(cells),
                       profile.frozen_controller_revision,
                       spacing_rule=spacing_rule if spacing_rule == QTE_REQUIREMENT_END_SPACING else None,
                       gap_before_s=schedule_gap, positioning_s=positioning_s)
