"""Legacy scaffold values to replace with model-derived motion and contact parameters."""

from ..autopilot_plan import (
    DISH_TILT_M,  # autopilot_plan._tilt_dish landing depth
    HOVER_M,  # autopilot_plan.hover_depth for the thumb
    LAND_S,  # autopilot_plan._tilt_dish landing duration
    RAMP_S,  # autopilot_plan._press button depth and _tilt_dish lift ramp
    REST_M,  # autopilot_plan.hover_depth for other fingers
    TILT_RAMP_S,  # autopilot_plan._tilt_dish tilt ramp
    TRIGGER_RAMP_S,  # autopilot_plan._press trigger ramp
    hover_depth,  # autopilot_plan hover selection by finger
    smooth,  # autopilot_plan interpolation profile
)
from ..autopilot_source import (
    APPROACH_STEPS,  # autopilot_source._prepare_mode waypoint count
    APPROACH_STEP_DEG,  # autopilot_source._update_arms target quantization
    READY_TOLERANCE_DEG,  # autopilot_source._update_arms on-target threshold
    SETTLE_MOTION_DEG,  # autopilot_source._update_arms at-rest threshold
    SETTLE_TOLERANCE_DEG,  # autopilot_source._update_arms near-target threshold
    TRANSIT_S,  # autopilot_source._target_point transit duration
)

MIN_SINGLE_PRESS_S = 0.2  # benchmark/qte/legacy.py:_translate single-press floor
PRESS_PERIOD_FRACTION = 0.5  # benchmark/qte/legacy.py:_translate half-period press
FINGERS_FIRST_S = TRANSIT_S  # Startup scaffold pending a hand-motion model.
PLAY_POSITION_TOLERANCE_M = 1e-3  # autopilot_source._prepare_mode position tolerance
PLAY_ANGLE_TOLERANCE_DEG = 0.5  # autopilot_source._prepare_mode angle tolerance
APPROACH_IK_ITERATIONS = 300  # autopilot_source._prepare_mode approach solve
GAMEPAD_POSE_ATOL = 1e-6  # autopilot_source initializer pose comparison
FINGER_IK_TOLERANCE_M = 5e-5  # autopilot_source._hand solve tolerance
ARC_SNAP_EPSILON = 1e-9  # autopilot_source._update_arms quantization tolerance

# Construction-time settings for the lead-approved open-loop primitive.
FINGER_IK_ITERATIONS = 300
FINGER_POSITION_TOLERANCE_M = 1e-3

CLOSURE_MODEL = "scaffold: commanded onset"
PLANNER_CONSTANTS = {
    name: globals()[name] for name in (
        "TRANSIT_S", "RAMP_S", "TRIGGER_RAMP_S", "TILT_RAMP_S", "LAND_S",
        "MIN_SINGLE_PRESS_S", "PRESS_PERIOD_FRACTION", "FINGERS_FIRST_S",
    )
}
