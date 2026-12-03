# Profile provenance

Source repository snapshot: `6db85471a9ec6e401037ae8a2f56d50e4df05324` (`codex/wp2`).
Calibration and baseline inputs below are maintained regular-file clones within this worktree. The base scene is a derived reference; its fixture entries were updated to v3.4.0. No symlinks or runtime reads of an upstream workstation are used.
The table records the original copy receipts. The current gamepad release pins are in `sources/external_resources.json` and `sources/overrides.json`. See `workbench.json` for those files' current digests.

| Repository source | Local clone | SHA256 |
|---|---|---|
| `configs/workcell/teleop_calibration.json` | `calibration/teleop.json` | `9c02e12e83215e7e25c794b5820be851daaef95cb41edb568c3d03134b576608` |
| `configs/workcell/real_robot_calibration.json` | `calibration/real_robot.json` | `2f9d66c5b384f0e3216fe25a94e1e68f19e7a75be7e65bb32ad988970795d4c3` |
| `references/vendor_bench_baseline.json` | `sources/baseline.json` | `a6c1f448e0b0c520b652b2cd3d03c16aead9e977784d9a77f2df180c255d9043` |
| `configs/workcell/vendor_bench_overrides.json` | `sources/overrides.json` | `3f3ef47992f2c152def529471ba1c20dab0ed15221ca51b8b935ceaebe45eebd` |
| `v3.4 fixture metadata and camera declarations` | `sources/base_scene.json` | `413af2c68a7abbe631411efc7e56cf549df14af08c87e762433bd604925af982` |
| `references/external_resources.json` | `sources/external_resources.json` | `0cbae0409c4c3188dc942bc6a08e36cde44305cbce9ba8c9d8955586818f4c67` |

The original vendor composer is recorded in `geometry.generated_by`. The
current vendor CLI refreshes only the baseline snapshot. The workbench's
fixture geometry can be derived from `sources/base_scene.json` and the pinned
inputs with `split_profiles` in `dexstation.examples.ar5_g20.compose`. After
refreshing the geometry, run `PYTHONPATH=src python scripts/rehash_workbench.py src/dexstation/examples/ar5_g20/data`.
Geometry comes from the pinned vendor baseline and recorded overrides; the workbench keeps 50 station fixtures. The 73 v3.4 task pieces are emitted as static task objects in `configs/tasks/xbox_gamepad_v3_4/fixtures.json`.
Reviewer rulings 1-3 move the right-hand pregrasp to task initial_robot_state, separate collision_mesh from collision participants, and preserve the original 13 colliding proxies / 60 visual-only pieces. The v3.4 aluminum base, lower column, and base hardware follow upstream; actuator, mapping, placement, and collision-policy values are retained.
The two calibration files are the maintained canonical copies. The table above records their original import digests.
Ruling 5 includes referenced bytes and pinned external asset metadata in the canonical profile digest; limits.json / takeover.json are null references until supplied by WP5. Regenerate after changing referenced configuration.
External URDF/mesh assets are not copied, opened or hashed by this package; their pinned versions/SHAs remain in sources/external_resources.json and the existing fixture provenance at the maintained reference configuration
This package has not validated physical geometry, rendering, contact, hardware connectivity, or real-time replay. Those session-start checks belong to WP3/WP5/WP8a per reviewer ruling 4.

## Calibration reference

`camera_3` uses the 2026-11-29 flat-board calibration from
`references/calibration/2026-11-29-flat-board/`. The tabletop front-edge check
gave 5.8 px median on that photo (sloped across the measured spans, equivalent
to +6.7 mm median if only X placement is in error). A 2026-12-03 re-solve
(`references/calibration/2026-12-03-flat-board/`) differed by 7.8 mm and 0.66°,
the size of a board re-placement. On the 12-03 photo the 11-29 pose scored
1.3 px median and 1.7 px P95 against the front edge, so the declaration keeps it.

The visual `camera_3_body` D435 shell uses the declared 2026-11-29 optical pose
from the flat-board ChArUco solve in
`references/calibration/2026-11-29-flat-board/result_camera_3.json`. The shell
keeps its nominal optical-to-shell transform from the 2026-10-23 upright
ChArUco calibration (`references/calibration/2026-10-23-ego-upright/result_2.json`).
The shell remains `estimated` with `collision: false`.

`cam_2_1` is a movable overview camera that lets agents see the whole workbench;
its position is not kept fixed. Its declared pose comes from the 2026-12-03
flat-board capture (03:28:59Z) and holds only for that capture. Re-solve it before
any geometric use. That solve gave 0.08 px reprojection median and 6.0 px median
on the front-edge check (−5.6 mm). Both declarations retain the poses from the
assumed flush and centred placement.

`calibration/master_linkerta_range.json` contains reference measurements used in master-mapping design, not loaded by `workbench.json`. Raw recordings and maintenance records remain private. Numerical reference values are unchanged and require validation for another setup.

## Arm bases from the 2026-12-03 eye-to-hand calibration

The private `dexstation_linkerhand` record at commit `9416e3a`,
`references/calibration/2026-12-03-eye-to-hand/`, contains the plans, detections,
solutions, and held-out overlays for collection `collect-20261203-213232`.
The solve fixed `camera_3` at its 2026-11-29 flat-board optical pose and fitted
each AR5 root link and its palm marker. The two sessions were
`session-20261203-213604-5d219b` (left) and
`session-20261203-214753-1a053b` (right).

| Arm | Fit RMS before → after (px) | Held-out RMS before → after (px) |
|---|---:|---:|
| Left | 4.38 → 1.54 | 4.16 → 2.22 |
| Right | 14.11 → 2.58 | 16.44 → 4.00 |

The maintained `workbench.json` and `calibration/real_robot.json` use the full
precision `camera_fixed` solution. For each arm, the correction
`T_corrected @ inverse(T_model)` left-multiplies the former root and bolted
mount plate poses. Its rotation also moves the corresponding teleop reference
into the same world gauge, preserving the relative rotation about J1 and the
home joint angles. The calibration files retain nominal orientations for the
vendor and historical geometry. The bench crossbar and table define independent
world geometry. The vendor baseline and legacy source scene preserve their
original geometry.

## Fixture v3.4 integration

See [fixture regeneration and replay notes](../../../../../docs/dev/gamepad-fixture.md). The generator proves the original v3.3 task and legacy source bytes before deriving v3.4 entries. Meshes remain external; `scripts/tasks/xbox_gamepad_v3_4/fixture_reference.json` records the exact expected source file hashes and sizes for station copy verification.
