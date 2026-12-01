# G20 contact precision

This document describes the published G20/L25 v1c candidate and the Xbox One S `full_controls` asset from `xbox_gamepad_physics` v0.5.1. The hand asset uses link-local convex pieces. The gamepad uses the SAPIEN signed distance field (SDF) collision path.

## Surface calculations

The hand collision meshbase, C1, is closed and outward-wound. Outward and inward errors are sampled against C1. Candidate samples count toward a contact region when their nearest C1 surface belongs to the inherited patch in the region, which excludes clipping faces made by the region window. The reverse comparison measures C1 samples against eligible exposed candidate samples and treats points inside any piece as covered. C1-to-CAD distances are unsigned and exclude faces added to cap occupied openings.

Each declared hand contact shape uses `contact_offset = 0.2 mm` and `rest_offset = 0 mm`. Native readback in the 1 ms press scene found the same offsets on the gamepad shapes. The contact offset allows contact generation before surface intersection. The rest offset sets the target separation for the constraint. Solver penetration is measured separately from these offsets and the geometric residuals.

The gamepad SDF grid spacing is 1 mm. Between samples, PhysX uses trilinear interpolation. Interpolation reproduces a planar signed-distance field where one plane determines the distance throughout the cell. At cap rims and well edges, the nearest surface can change within a cell, so the zero contour can round the edge at subcell scale. The grid spacing defines the sampling scale. The press suite measures resulting solver penetration at the frozen contact locations. [Gamepad full-controls geometry](https://github.com/5o1/xbox_gamepad_physics/blob/v0.5.1/docs/full_controls.md#L81-L93) · [PhysX SDF interpolation](https://github.com/NVIDIA-Omniverse/PhysX/blob/107.3-physx-5.6.1/physx/source/geomutils/src/GuSDF.h#L482-L526)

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

The derived T4 fixture keeps the upstream case location, direction, stroke, 1 ms production scene and translation command. Its 50 g probe uses the sphere reference inertia of `3.2 × 10⁻⁷ kg·m²` per axis. The fixture registers the pad point to the forward pole of the reference sphere and records the rotation that makes the pad's inward normal anti-parallel to the press direction. The v1 rig locks the actor's three angular axes. The v2 rig gives those axes fixed joints. Both rigs use hard constraints with no finite rotational stiffness parameter. [Upstream frozen v2 fixture](https://github.com/5o1/xbox_gamepad_physics/blob/v0.5.1/tests/acceptance/data/ruling20_sdf303_v2.json)

The pad result uses the minimum target travel during the upstream stable window and a threshold of 0.95. Misfires, return after withdrawal and internal contact are evaluated with the upstream rules. The stop policy remains the upstream one. The result labels an unreached press goal at the drive's 16 N saturation as unreachable. It records the first shell contact with nonpositive separation and whether that event preceded the key reaching its endpoint.

Digital signal closure is the first active native signal. The analog closure measurement is taken when the signed native signal first reaches 0.95. Bottom-out requires a target contact at the signed joint endpoint within 1 µm for a translation or 1 µrad for a rotation. Penetration is the magnitude of the most negative native separation with the target link, clipped at zero. Event counts distinguish observed measurements from presses that did not produce the event.

ABXY, D-pad and stick clicks use the distal thumb patch. Stick tilts use the thumb side patch, on the left proximal link and right distal link. Bumpers and triggers use the distal index patch. View, Menu, Guide and Pair use the distal thumb patch on both hands under the label `extrapolation: no task mapping`. These rows are validity observations with `gates_acceptance=false`. [Frozen fixtures](../../tests/fixtures/ruling20_sdf303_v2_pad_g20.json)

## Measured results

The two probes measured all 26 frozen cases on both hands, for 104 presses. The 88 task-mapped rows produced 78 passes. The ten failures occurred on D-pad up and D-pad right with both hands and both drives, and on LT with the right hand under both drives. The D-pad failures touched the shell without reaching the joint endpoint and stopped at the 16 N limit. Right-hand LT reached the instantaneous stop signal and the joint endpoint without shell contact. Its stable-window minimum was 0.943 with v1 and 0.909 with v2.

The two upstream sphere runs each passed 25 of 26 cases under the upstream scoring rules. Pair was the sole sphere failure in each drive. The case record places each sphere outcome alongside the corresponding pad result and records the first shell, closure and endpoint observations. The measured maximum probe orientation error was `9.13e-8 rad`. [All 104 cases](contact-precision-cases.csv)

### Penetration by control class

Each event column shows the number with a measured target depth, followed by median and maximum depth in millimetres. v1 is the explicit PD probe and v2 is the implicit probe.

| Control class | Drive | Passes / presses | Closure n, median / max | Bottom-out n, median / max |
| --- | --- | ---: | ---: | ---: |
| Face button | v1 | 8 / 8 | 8, 0.017 / 0.019 | 4, 0.022 / 0.024 |
| Face button | v2 | 8 / 8 | 8, 0.016 / 0.019 | 4, 0.021 / 0.024 |
| D-pad | v1 | 4 / 8 | 8, 0.025 / 0.038 | 1, 0.081 / 0.081 |
| D-pad | v2 | 4 / 8 | 8, 0.022 / 0.034 | 1, 0.068 / 0.068 |
| Stick click | v1 | 4 / 4 | 4, 0.009 / 0.012 | 4, 0.010 / 0.013 |
| Stick click | v2 | 4 / 4 | 4, 0.007 / 0.009 | 4, 0.008 / 0.009 |
| Stick tilt | v1 | 16 / 16 | 16, 0.021 / 0.036 | 0, — |
| Stick tilt | v2 | 16 / 16 | 16, 0.022 / 0.040 | 0, — |
| Bumper | v1 | 4 / 4 | 4, 0.011 / 0.012 | 0, — |
| Bumper | v2 | 4 / 4 | 4, 0.010 / 0.011 | 0, — |
| Trigger | v1 | 3 / 4 | 4, 0.013 / 0.014 | 1, 0.200 / 0.200 |
| Trigger | v2 | 3 / 4 | 4, 0.013 / 0.013 | 1, 0.197 / 0.197 |
| Center control extrapolation | v1 | 2 / 8 | 6, 0.022 / 0.024 | 2, 0.052 / 0.052 |
| Center control extrapolation | v2 | 2 / 8 | 6, 0.022 / 0.023 | 2, 0.052 / 0.052 |

### Center controls

Each row below records the same outcome on both hands with both drives. These are distal-thumb extrapolations. Closure can occur below the required stable travel, so closure and the full press score are reported separately.

| Control | Native actuation and shell order | Pad score | Upstream sphere |
| --- | --- | --- | --- |
| View | Signal closed before shell touch. Shell touch preceded a 16 N stop with no bottom-out. | 0 / 4 | Passed with both drives |
| Menu | Signal closed before shell touch. Shell touch preceded a 16 N stop with no bottom-out. | 0 / 4 | Passed with both drives |
| Guide | Signal closed and bottom-out occurred with no shell contact. | 4 / 4 | Passed with both drives |
| Pair | Shell contact occurred with no Pair event or bottom-out. The press stopped at 16 N. | 0 / 4 | Failed with both drives |
