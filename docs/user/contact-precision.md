# G20 contact precision

These measurements use the G20/L25 v1c hand and the Xbox One S `full_controls` asset on two stacks. The original run used SAPIEN `3.0.3+concon.physx5.6.1.a5` with `xbox_gamepad_physics` v0.5.1. The rerun used SAPIEN `3.1.0.dev0+concon.physx5.11.a6` with `xbox_gamepad_physics` v0.6.0. Both use the same hand pieces, locked pad orientations, press cases and gamepad mesh bytes. The hand uses link-local convex pieces and the gamepad uses the SAPIEN signed distance field (SDF) path.

## Surface calculations

The hand collision meshbase, C1, is closed and outward-wound. Outward and inward errors are sampled against C1. Candidate samples count toward a contact region when their nearest C1 surface belongs to the inherited patch in the region, which excludes clipping faces made by the region window. The reverse comparison measures C1 samples against eligible exposed candidate samples and treats points inside any piece as covered. C1-to-CAD distances are unsigned and exclude faces added to cap occupied openings.

Each declared hand contact shape uses `contact_offset = 0.2 mm` and `rest_offset = 0 mm`. Native readback in the 1 ms press scene found the same offsets on the gamepad shapes. The contact offset allows contact generation before surface intersection. The rest offset sets the target separation for the constraint. Solver penetration is measured separately from these offsets and the geometric residuals.

Both releases set the SDF grid spacing to 1 mm in `collision_policy.sdf.spacing_m`. The v0.6.0 loader passes the same `spacing` argument to PhysX at lines 449–450. [v0.5.1 reference](https://github.com/5o1/xbox_gamepad_physics/blob/c2cb1e6b5f192fd5791c2879d18e0219dce5824c/references/full_controls.json#L225-L226), [v0.5.1 loader](https://github.com/5o1/xbox_gamepad_physics/blob/c2cb1e6b5f192fd5791c2879d18e0219dce5824c/src/xbox_gamepad_physics/robotwin/loader.py#L441-L443), [v0.6.0 reference](https://github.com/5o1/xbox_gamepad_physics/blob/c5d58f98135263c68a83e7a0e4e9371cb8105842/references/full_controls.json#L225-L226), [v0.6.0 loader](https://github.com/5o1/xbox_gamepad_physics/blob/c5d58f98135263c68a83e7a0e4e9371cb8105842/src/xbox_gamepad_physics/robotwin/loader.py#L448-L450)

The collision meshbase preserves the touchable shape. PhysX evaluates the sampled SDF by trilinear interpolation. Where a cell spans a sharp rim, interpolation can shift the zero contour at subcell scale. That is an inference about the interpolated field. This study measured the source meshes and solver penetration and left the interpolated rim displacement unmeasured. [NVIDIA PhysX SDF documentation](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/docs/Geometry.html#triangle-meshes) · [PhysX trilinear sampler](https://github.com/NVIDIA-Omniverse/PhysX/blob/107.3-physx-5.6.1/physx/source/geomutils/src/GuSDF.h#L482-L526)

### Contact geometry by surface

All distances are in millimetres. The meshbase is C1 and the candidate uses cooked convex pieces. The pad budget is 0.2 mm outward and the palm contact budget is 2 mm outward. All 13 contact regions met their budgets in the sampled checks.

| Hand | Contact surface | Pieces | C1 outward max | C1 outward p95 | C1 inward max | C1-to-CAD unsigned max / p95 |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Left | Thumb distal | 14 | 0.161384 | 0.059494 | 0.148481 | 8.81e-7 / 1.80e-7 |
| Left | Thumb proximal stick side | 11 | 0.163693 | 0.054656 | 0.138221 | 3.02e-6 / 5.42e-7 |
| Left | Index distal | 47 | 0.177195 | 0.035935 | 0.123068 | 5.19e-7 / 9.63e-8 |
| Left | Middle distal | 47 | 0.177195 | 0.035935 | 0.123068 | 5.19e-7 / 9.63e-8 |
| Left | Ring distal | 47 | 0.177195 | 0.035935 | 0.123068 | 5.19e-7 / 9.63e-8 |
| Left | Pinky distal | 47 | 0.177195 | 0.035935 | 0.123068 | 5.19e-7 / 9.63e-8 |
| Right | Thumb distal | 14 | 0.160934 | 0.059154 | 0.166659 | 5.87e-7 / 1.76e-7 |
| Right | Thumb distal stick side | 78 | 0.195125 | 0.023675 | 0.172577 | 3.73e-7 / 2.20e-7 |
| Right | Index distal | 16 | 0.188060 | 0.043446 | 0.131928 | 6.85e-7 / 1.29e-7 |
| Right | Middle distal | 16 | 0.188060 | 0.043446 | 0.131928 | 6.85e-7 / 1.29e-7 |
| Right | Ring distal | 16 | 0.188060 | 0.043446 | 0.131928 | 6.85e-7 / 1.29e-7 |
| Right | Pinky distal | 16 | 0.188060 | 0.043446 | 0.131928 | 6.85e-7 / 1.29e-7 |
| Right | Palm shell contact | 5 | 1.139975 | 0.535065 | 0.974679 | 4.29e-6 / 6.41e-7 |

The largest non-contact outward error is 5.267551 mm. The seven regions above the 5 mm design target are within the 6.25 mm owner-decision envelope.

## Press method

The derived T4 fixture keeps the upstream case location, direction, stroke, 1 ms production scene and translation command. Its 50 g probe requests the sphere reference inertia of `3.2 × 10⁻⁷ kg·m²` per axis. Native readback matched that request on a5 and showed `1.0 × 10⁻⁶ kg·m²` per axis on a6 for both drives, consistent with the a6 engine's inertia floor. The fixture registers the pad point to the forward pole of the reference sphere and records the rotation that makes the pad's inward normal anti-parallel to the press direction. The v1 rig locks the actor's three angular axes. The v2 rig gives those axes fixed joints. Both rigs use hard constraints with no finite rotational stiffness parameter. [Upstream frozen v2 fixture](https://github.com/5o1/xbox_gamepad_physics/blob/v0.5.1/tests/acceptance/data/ruling20_sdf303_v2.json)

The upstream scorer uses the minimum target travel during the stable window. Thresholds are 0.95 for digital controls, 0.9 for analog controls and 0.3 for the D-pad. A press passes when it reaches its threshold, has no disqualifying misfires, centers after withdrawal and has zero internal pairs. The source's `hold_steps: 125` is for 4 ms. The runner rescales it to 500 steps (0.5 s) at 1 ms. The per-case table also records `g20_uniform_travel_0p95`, a separate reviewer design target. The stop rule and its 16 N saturation are upstream protocol outcomes. The v0.6.0 scorer adds rejection of non-finite traces. The thresholds, 0.5 s stable window, misfire and return checks, and pass expression match v0.5.1. [v0.5.1 scorer](https://github.com/5o1/xbox_gamepad_physics/blob/c2cb1e6b5f192fd5791c2879d18e0219dce5824c/tests/acceptance/scoring.py#L34-L73), [v0.6.0 scorer](https://github.com/5o1/xbox_gamepad_physics/blob/c5d58f98135263c68a83e7a0e4e9371cb8105842/tests/acceptance/scoring.py#L36-L94)

Digital signal closure is the first active native signal. For analog channels the measurement is taken at the first crossing of the upstream 0.9 threshold. Bottom-out requires a target contact at the signed joint endpoint within 1 µm for a translation or 1 µrad for a rotation. Penetration is the magnitude of the most negative native separation with the target link, clipped at zero. Event counts distinguish observed measurements from presses that did not produce the event.

ABXY, D-pad and stick clicks use the distal thumb patch. Stick tilts use the thumb side patch, on the left proximal link and right distal link. Bumpers and triggers use the distal index patch. View, Menu, Guide and Pair use the distal thumb patch on both hands under the label `extrapolation: no task mapping`. These rows are validity observations with `gates_acceptance=false`. [Frozen fixtures](../../tests/fixtures/ruling20_sdf303_v2_pad_g20.json)

## Measured results

Each engine ran 104 presses. Both passed all 88 task-mapped rows and 4 of 16 extrapolations. Every case retained its prior pass/fail, reached, return, misfire and internal-pair verdict. The comparison records the measured depths, stop details and shell-contact order for every hand and drive. [All 104 paired cases](contact-precision-cases-a5-a6.csv)

### SAPIEN a5 with XGP v0.5.1

The two probes measured all 26 frozen cases on both hands, for 104 presses. The upstream scorer passes all 88 task-mapped rows and 4 of 16 center extrapolations. The 0.95 reviewer travel target was reached in 78 of 88 task-mapped rows. Storage retains the reached flag, misfires, observed return time, centering verdict and internal pair count for each case.

In the frozen press pose with the pad normal anti-parallel to world −Z, the full C1 thumb touches the shell rim before D-pad Up and Right bottom-out on either hand. On the same line the matched C1 pad and v1c pieces both hit the rim before Right bottom-out. For Up they retain about 0.08 mm of clearance on that line and intersect the source shell at the recorded lateral offsets. The measured native signal closed in all eight Up and Right runs. Minimum held travel was 0.834–0.879 for Up and 0.575–0.584 for Right, above T4’s 0.3 threshold. The presses ended blocked at 16 N before the joint endpoint. Planners need a different approach for those directions when full travel is required.

The right-hand LT probe reached the instantaneous stop signal and the joint endpoint with the shell clear. Its minimum held travel was 0.943 with v1 and 0.909 with v2, both above the analog threshold.

The two upstream sphere runs each passed 25 of 26 cases under the upstream scoring rules. Pair was the sole sphere failure in each drive. The case record places each sphere outcome alongside the corresponding pad result and records the first shell, closure and endpoint observations. The measured maximum probe orientation error was `9.13e-8 rad`. [All 104 cases](contact-precision-cases.csv)

#### Penetration by control class on a5/v0.5.1

Each event column shows the number with a measured target depth, followed by median and maximum depth in millimetres. v1 is the explicit PD probe and v2 is the implicit probe.

| Control class | Drive | Passes / presses | Closure n, median / max | Bottom-out n, median / max |
| --- | --- | ---: | ---: | ---: |
| Face button | v1 | 8 / 8 | 8, 0.017 / 0.019 | 4, 0.022 / 0.024 |
| Face button | v2 | 8 / 8 | 8, 0.016 / 0.019 | 4, 0.021 / 0.024 |
| D-pad | v1 | 8 / 8 | 8, 0.025 / 0.038 | 1, 0.081 / 0.081 |
| D-pad | v2 | 8 / 8 | 8, 0.022 / 0.034 | 1, 0.068 / 0.068 |
| Stick click | v1 | 4 / 4 | 4, 0.009 / 0.012 | 4, 0.010 / 0.013 |
| Stick click | v2 | 4 / 4 | 4, 0.007 / 0.009 | 4, 0.008 / 0.009 |
| Stick tilt | v1 | 16 / 16 | 16, 0.019 / 0.035 | 0, — |
| Stick tilt | v2 | 16 / 16 | 16, 0.020 / 0.046 | 0, — |
| Bumper | v1 | 4 / 4 | 4, 0.011 / 0.012 | 0, — |
| Bumper | v2 | 4 / 4 | 4, 0.010 / 0.011 | 0, — |
| Trigger | v1 | 4 / 4 | 4, 0.012 / 0.013 | 1, 0.200 / 0.200 |
| Trigger | v2 | 4 / 4 | 4, 0.013 / 0.013 | 1, 0.197 / 0.197 |
| Center control extrapolation | v1 | 2 / 8 | 6, 0.022 / 0.024 | 2, 0.052 / 0.052 |
| Center control extrapolation | v2 | 2 / 8 | 6, 0.022 / 0.023 | 2, 0.052 / 0.052 |

### SAPIEN a6 with XGP v0.6.0

The 0.95 reviewer travel target was reached in 80 of 88 task-mapped rows. The a5 run reached it in 78. The maximum probe orientation error was `9.13e-8 rad` under both engines.

The left v1 D-pad Up press reached 0.9999 minimum held travel on a6. It registered bottom-out after shell contact. The other three Up presses registered closure and shell contact with no bottom-out event. All four D-pad Right presses still passed the upstream threshold without registering bottom-out. The right v2 Right press closed before the shell touched on a6, reversing the a5 event order.

The right LT minimum held travel on a6 was 0.938 for v1 and 0.963 for v2, both above 0.9. Both closed with the shell clear. The a6 trace recorded no target-contact sample at the bottom-out criterion for either right LT press. The a5 trace recorded bottom-out for both. Likewise, the two left D-pad Down presses had a bottom-out sample on a5 and none on a6.

#### Penetration by control class on a6/v0.6.0

Each event column shows the measured count, median and maximum depth in millimetres. A count of zero means no target-contact depth was measured for that event.

| Control class | Drive | Passes / presses | Closure n, median / max | Bottom-out n, median / max |
| --- | --- | ---: | ---: | ---: |
| Face button | v1 | 8 / 8 | 8, 0.016 / 0.017 | 4, 0.021 / 0.023 |
| Face button | v2 | 8 / 8 | 8, 0.016 / 0.017 | 4, 0.020 / 0.022 |
| D-pad | v1 | 8 / 8 | 8, 0.002 / 0.002 | 1, 0.001 / 0.001 |
| D-pad | v2 | 8 / 8 | 8, 0.001 / 0.002 | 0, — |
| Stick click | v1 | 4 / 4 | 4, 0.004 / 0.005 | 4, 0.005 / 0.005 |
| Stick click | v2 | 4 / 4 | 4, 0.004 / 0.006 | 4, 0.005 / 0.006 |
| Stick tilt | v1 | 16 / 16 | 16, 0.002 / 0.019 | 0, — |
| Stick tilt | v2 | 16 / 16 | 16, 0.003 / 0.019 | 0, — |
| Bumper | v1 | 4 / 4 | 4, 0.011 / 0.011 | 0, — |
| Bumper | v2 | 4 / 4 | 4, 0.010 / 0.010 | 0, — |
| Trigger | v1 | 4 / 4 | 4, 0.004 / 0.004 | 0, — |
| Trigger | v2 | 4 / 4 | 4, 0.005 / 0.005 | 0, — |
| Center control extrapolation | v1 | 2 / 8 | 6, 0.024 / 0.024 | 2, 0.052 / 0.052 |
| Center control extrapolation | v2 | 2 / 8 | 6, 0.023 / 0.023 | 2, 0.052 / 0.052 |

### Center controls on both stacks

The sphere column uses the archived a5/v0.5.1 sphere reference. Each row below records the same outcome on both hands with both drives. These are distal-thumb extrapolations. Closure can occur below the required stable travel, so closure and the full press score are reported separately.

| Control | Native actuation and shell order | Pad score | Upstream sphere |
| --- | --- | --- | --- |
| View | Signal closed before shell touch. Shell touch preceded a 16 N stop with no bottom-out. | 0 / 4 | Passed with both drives |
| Menu | Signal closed before shell touch. Shell touch preceded a 16 N stop with no bottom-out. | 0 / 4 | Passed with both drives |
| Guide | Signal closed and bottom-out occurred with no shell contact. | 4 / 4 | Passed with both drives |
| Pair | Shell contact occurred with no Pair event or bottom-out. The press stopped at 16 N. | 0 / 4 | Failed with both drives |
