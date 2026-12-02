"""Execute QTE schedules on an evaluator-owned lockstep clock."""

from collections import Counter
from dataclasses import asdict
from fractions import Fraction
import math
import time

from dexstation.contracts.versions import QTE_RUNNER_VERSION

from .cues import QteRevelation
from .trials import PHYSICS_HZ, seconds


class NullController:
    """Accept observations and disclosures without commanding the plant."""

    def deliver(self, cues, *, origin_s):
        pass

    def observe(self, observation):
        pass

    def poll(self, now):
        return ()


def run_qte_session(schedule, plant, controller, evidence):
    """Use step/observe/apply, deliver/observe/poll, and begin/capture/finish.

    Capture tick zero and every completed physics step. Read native ticking
    counters when available, without compensating for a backend clock fault.
    """
    reveal = QteRevelation(schedule.trials)
    reveal_order = sorted(schedule.trials, key=lambda trial: trial.reveal_time_exact)
    final = int(seconds(schedule.end_s) * PHYSICS_HZ)
    cadence = seconds(schedule.control_hz)
    deliveries, compute, latency, clock_anomalies = [], [], [], []
    tick, poll = 0, 0
    failure = None
    started = time.perf_counter()
    native_clock = hasattr(plant, "_ticks")
    evidence.begin(schedule, final + 1)
    sample_tick = 0
    phase = "capture"
    try:
        evidence.capture(0, 0.0)
        for tick in range(final + 1):
            phase = "native_clock"
            if native_clock and plant._ticks != tick:
                clock_anomalies.append({"expected_tick": tick, "executed_tick": plant._ticks})
                raise ValueError("native physics clock disagrees with the evaluator clock")
            now = Fraction(tick, PHYSICS_HZ)
            phase = "callback"
            if tick >= math.ceil(poll * PHYSICS_HZ / cadence):
                seen = len(deliveries)
                fresh = reveal.visible(now)[seen:]
                controller.deliver(fresh, origin_s=0.0)
                for trial, cue in zip(reveal_order[seen:], fresh):
                    deliveries.append({
                        "id": trial.id,
                        "cue_id": cue.id,
                        "cue": asdict(cue),
                        "nominal_reveal_s": float(trial.reveal_time_exact),
                        "delivery_physics_tick": tick,
                        "delivered_s": float(now),
                        "nominal_lead_s": trial.lead_L,
                        "delivered_lead_s": float(seconds(trial.t_c) - now),
                        "cue_poll_index": poll,
                    })
                observed_at = time.perf_counter()
                controller.observe(plant.observe())
                before = time.perf_counter()
                commands = controller.poll(float(now))
                compute.append(time.perf_counter() - before)
                plant.apply(commands)
                latency.append(time.perf_counter() - observed_at)
                poll += 1
            if tick == final:
                break
            sample_tick = tick + 1
            phase = "step"
            try:
                plant.step(schedule.physics_dt)
            except Exception:
                # Preserve the failed-step observation, when the writer can.
                evidence.capture(sample_tick, sample_tick * schedule.physics_dt)
                raise
            phase = "capture"
            evidence.capture(sample_tick, sample_tick * schedule.physics_dt)
    except Exception as error:
        failure = {"type": type(error).__name__, "message": str(error), "tick": tick, "phase": phase}
        if phase in ("step", "capture"):
            failure["sample_tick"] = sample_tick

    wall = time.perf_counter() - started
    result = {
        "version": QTE_RUNNER_VERSION,
        "mode": "lockstep",
        "origin_s": 0.0,
        "end_s": schedule.end_s,
        "physics_hz": PHYSICS_HZ,
        "control_hz": schedule.control_hz,
        "polls": poll,
        "planned_samples": final + 1,
        "last_tick": tick,
        "aborted": failure is not None,
        "error": failure,
        "native_clock_available": native_clock,
        "clock_anomalies": clock_anomalies,
        "deliveries": deliveries,
        "controller_compute_s": compute,
        "observation_to_command_s": latency,
        "wall_elapsed_s": wall,
        "simulated_s": tick / PHYSICS_HZ,
    }
    evidence.finish(result)
    return result


# Single-episode profiles use the same continuous clock.
run_qte_episode = run_qte_session


def add_session_summary(report, schedule):
    """Group scored trials and identify setup edges from the scorer diagnostics."""
    if report["void"] or schedule.positioning_s is None:
        return
    episodes = {}
    outcomes = {outcome["condition"]["id"]: outcome for outcome in report["trials"]}
    for trial in schedule.trials:
        episode = episodes.setdefault(trial.episode, {
            "episode": trial.episode,
            "episode_start_s": trial.episode_start_s,
            "lead_in_s": trial.lead_in_s,
            "trial_ids": [],
            "scheduled": 0,
            "satisfied": 0,
            "failed": 0,
            "flags": Counter(),
        })
        episode["trial_ids"].append(trial.id)
        episode["scheduled"] += 1
        outcome = outcomes.get(trial.id)
        if outcome is None:
            episode.setdefault("void_trial_ids", []).append(trial.id)
        else:
            episode[outcome["status"]] += 1
            episode["flags"].update(outcome["flags"])
    report["session"] = {
        "session": schedule.seed,
        "positioning_s": schedule.positioning_s,
        "positioning_button_edges": [
            edge for edge in report["outside_window_button_edges"]
            if seconds(edge["time_s"]) < seconds(schedule.positioning_s)
        ],
        "episodes": list(episodes.values()),
    }
