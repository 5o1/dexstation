# Mechanical parameters and downstream reads

The workbench owns mechanical parameters in
`src/dexstation/examples/ar5_g20/data/workbench.json#/mechanics`.
`contracts/schemas/workbench.schema.json` validates this section. Shared scalars
apply to each side: a 13-degree controller-soft-limit inset and a 1.2 kg hand
subtree. Each side has seven controller soft limits in degrees. The shared arm
stiffness vector is `[220,220,220,220,30,30,30]` Nm/rad. Command bounds and damping
are derived; neither belongs in a motion algorithm's settings.

```python
from dexstation.model.mechanics import command_limits, hand_mass, arm_drive

bounds = command_limits(scene.spec, 'left')
# lower_deg/upper_deg, lower_rad/upper_rad, margin_deg, controller_soft_limits,
# source and derivation. Array order is scene.spec.left_arm.joint_names.
mass = hand_mass(scene.spec, 'left')  # mass_kg, source
impedance = arm_drive(scene.spec, 'left')  # stiffness, damping, armature, M diagonal, q_home
```

`GET /api/v1/config` exposes the same snapshot in `mechanics.arms.left/right`
(`command_limits`, `drive`) and `mechanics.hands.left/right`. It requires no
running session. K has source `original workstation jointImpedance stiffness`.
D has source `derived: fixed-home diagonal critical damping estimate, not a manufacturer value`.
A machine without model assets returns `damping.values: null` and an explicit
`unavailable` reason; it never substitutes a damping guess. Python `arm_drive`
raises the missing-asset error. Limit, hand-mass, and stiffness reads need no
physics engine or model assets. Composed specs carry the mechanics snapshot;
legacy standalone specs use the packaged workbench. Reads return detached data.

At model build, every hand link's mass and six inertia components are multiplied
by `target_total / original_total`. Inertial origins, rotations, geometry, joint
axes and limits are unchanged. Thus each link CoM and the subtree CoM at any
fixed configuration are unchanged. The common URDF builder supplies SAPIEN and
MuJoCo; MuJoCo retains its existing invalid-inertia projection.

`initial_joint_positions(spec, side)` supplies q_home: the composed arm's
`home_q` and hand's `home_q`, including the task's initial hand state and the
workbench's installation calibration. `urdf_mass_matrix` computes the full
fixed-base rigid-body matrix from the composed, scaled URDF, using link CoM
Jacobians and rotated inertia tensors. It excludes numerical armature. D is
`2*sqrt(K_j*(M_jj(q_home)+armature_j))`, with all other joints locked for this
one-joint approximation. `arm_drive` reads the station motion profile's actual
armature (currently 0.01 kg*m^2 per joint); `JointMotion` passes its effective
profile armature explicitly. This is a fixed-home diagonal estimate, not a
claim of critical damping for the coupled robot at other poses or in contact.
The estimate is computed at build, never on every control tick.

SAPIEN and MuJoCo station drives consume the derived K/D. The legacy no-motion
paths also read mechanics K/D while preserving their existing caps and other
legacy settings. Portable SAPIEN bundles include the derived drive snapshot;
MJCF exports carry the same gains. Hand gains, velocity target zero, force-cap
policy, compensation, mapping, collision policy, and speed/ramp/deadband stay
in their existing paths.

## Migration

- Remove `arm.joint_limit_margin_deg`, `arm.stiffness_nm_rad` and
  `arm.damping_nm_s_rad` from motion profiles. Those overrides are rejected.
  Hand stiffness/damping and armature remain motion-profile settings.
- Replace limits profiles' `joint.controller_soft_limits` with
  `joint.mechanics: "workbench"`. Workspace checks always use command limits.
- Use `command_limits(spec, side)` for downstream algorithms, pose generation,
  validation, and reference clipping. `JointMotion` intersects these bounds
  with loaded articulation bounds without applying the inset again.
- Autopilot owners must replace private `arm_margin_deg` standards and regenerate
  poses against this API. The existing task-owned assets were deliberately left
  unchanged in this change. Until migration, newly invalid poses can be held by
  admission or clipped by the reference generator.
- Private backends merge per-side command limits, hand payload mass and K into
  native writer configuration. Writer defaults are offline guard values checked
  against the API, not a second editable parameter source. SDK payload CoG and
  inertia retain their calibrated/private configuration. No SDK damping setter
  is introduced; estimated D applies to simulation.

Refresh the workbench manifest with `scripts/rehash_workbench.py`, and scene and
episode goldens through `DEXSTATION_UPDATE_GOLDEN=1` as described in testing.md.
Golden snapshots and payload archives are evidence, not parameter authorities.

## Simulation geometry, coupling, materials, and native readback

`mechanics.simulation` is owned by the workbench. It declares modes/backends,
frame-only links, rigid attachments, unresolved adapter geometry and material
regions. A frame-only link retains its frame and inertial block while composition
removes its collision shapes. Importers retain every authored movable-joint URDF
velocity, including loader length scaling for prismatic axes, for readback.
They leave native max-velocity values unchanged: native per-joint clamps coupled
to the existing tendons produced nonfinite state. Velocity enforcement and the
tendon force-law representation are deferred to VEL-REP. SAPIEN a5 loads the
G20 URDF relationships as hard PhysX mimic joints. The follower is joint A,
the leader is joint B, and PhysX receives the negated URDF multiplier and
offset. The follower's drive stiffness, damping and force limit stay at zero.
The scene and episode identity record `mimic: native` for SAPIEN. Earlier
SAPIEN episode indices resolve to `mimic: fixed_tendon`.
The authored coupling ratios still require physical validation.

Rigid attachments are body-pair declarations with `kind: rigid_attachment`.
Load-time topology validation requires a fixed joint chain between the bodies.
Fixtures are world-static regardless of their `parent` metadata, matching the
collision loader. A declaration against a moving link is rejected before native
construction, with the declaring owner identified in the error.
Generic collision and workspace-limit consumers exclude only the declared pair;
there is no penetration tolerance within one rigid assembly. The native ignore
mask encoding preserves all other body-pair filter decisions. Informational hull
measurements are kept separately from attachment applicability. No adapter shape
is generated when its original dimensions/solid are unavailable; the declaration
lists the measurements needed to create a sourced replacement.

The workbench owns fingertip regions and pair targets. Assets own their loaded
surface classes and coefficients. The vendor adapter reads the loaded asset's
manifest in its resource context, exposes the single `contact_material` entry as
the asset's `controller` class, and verifies native shapes against that manifest.
No platform or task configuration restates the asset's numeric coefficients.
Missing/inconsistent asset declarations are load errors naming the asset.

The fingertip/controller pair target is `(static, dynamic, restitution) =
(.8,.6,.3)`, labeled **estimate, literature-based**, with the A2 ranges. The
native average-combine equation derives only the fingertip side:
`fingertip = 2 * pair_target - loaded_asset_value`. The asset's native values
remain unchanged; its contact/rest offsets are preserved. With asset values
(.5,.4,.05), the nominal derived fingertip encoding is (1.1,.8,.55). Invalid
central encodings are rejected without clamping. Pair uncertainty remains on
pair targets; it is not an independent per-shape interval.

There is no asset-declared stick/overmold subclass, so the earlier soft-surface
pair estimate is not applied. Readback retains that omission, the asset owner,
manifest source/status and the fingertip derivation. Other admitted fingertip
contacts, including other robot surfaces and the environment, have **unknown
pair** status and their numerical effective coefficients are read back without
claiming a literature estimate. In an empty task no unrelated asset is loaded
solely to instantiate this pair. MuJoCo does not claim this static/dynamic
material representation.

```python
from dexstation.model.mechanics import physics_manifest
intended = physics_manifest(scene.spec)  # owner declarations, no native engine
applied = backend.physics_readback()     # after construction/reset; read only
```

The versioned native snapshot reports each joint's effective drive/velocity limits,
armature, coupling, native solver counts, shape offsets/materials/filter words,
body recovery caps, actual system configuration, step and executed ticks. Every
parameter has units and source. Physical status is `sourced`, `estimate` or
`unknown`; `derived` marks the numerical fingertip encoding. Declared velocity enforcement has `representation_pending` status and
`pending_package: VEL-REP`. Each joint's `velocity_limit.value` is the native
getter value; `declared` separately carries the URDF value/source and
`enforced: false` makes the loader omission visible even when the two values
happen to match. Native getter availability is explicit. An authored URDF
velocity's physical-rating status remains unknown. Unbounded drive caps and
unidentified hand gains/reflected inertia remain unknown even when their applied
numerical values are readable. No L20 variant specifications are substituted.
Missing per-body speculative-CCD getters are unknown, not invented flags.

This API does not itself declare a run physically valid. Fake and physical
hardware backends report inspection availability without creating physics or
querying devices. The HTTP/server interface and task/benchmark behavior are not
changed by this readback contract.
