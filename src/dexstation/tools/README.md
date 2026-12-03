# Python tools

Use one package per offline tool. Plugins pass plain inputs, platform model and
control data, and output paths. The browser tools live in the sibling
`web_tools` directory.

- Keep task identifiers, task-set kinds, station defaults, and plugin imports
  in the caller.
- Use direct Python calls. Keep platform routes and service clients out of tools.
- Imports may use the standard library, NumPy, SciPy, OpenCV, this package, and
  the platform's model and control modules.

`eye_to_hand.plan.plan` accepts a composed scene, camera poses and intrinsics
keyed by name, the gauge camera's name, and markers keyed by ID. Each marker
supplies its side, link, black-square size in meters (`size_m`), and
`T_link_marker`. Camera transforms are `T_world_camera` in optical axes.
Arm and hand vectors are keyed by side. Each world-frame obstacle box supplies
`name`, `pose_world` (XYZ and WXYZ quaternion), and `size_m` (full extents).
The caller supplies the resolved platform limits and compiler motion settings.

The caller opens a rendering view with
`view_factory(scene, cameras, work_dir)` as a context manager. The view accepts
`set_state(state)` and `set_base_pose(side, matrix)`, and provides
`link_entity_id(side, link)`, `segmentation(camera)`, and `color_bgr(camera)`.
Segmentation is a 2D array of rendered link entity IDs. The tool uses this view
for the corner visibility check, contact sheets, and validation overlays.

`eye_to_hand.detect.detect` reads archived frames and measured joint samples
from an episode directory. `eye_to_hand.solve.solve` fits the observations
against the plan's base. `eye_to_hand.validate.validate` renders held-out
observations using the camera-fixed fit.

The planner rejects a route only for an actual model collision: distance zero
between collision geometry, with no added margin. Three pairs can be switched
off separately: `hand_table` (moving hand links vs the table),
`other_side` (the moving arm and hand vs the other side's arm and hand; this
includes arm–arm, which the platform itself does not check) and
`extra_obstacles` (moving links vs the caller's boxes). All three default to
on, because a calibration route intends no contact. These pairs belong to the
planner only; the platform's own checks stay unchanged.

The planner uses the scene's collision geometry. Bounding boxes and
separating planes prune mesh queries. A positive separation is eligible even
below 1 mm. The route report brackets each continuous minimum with a
conservative lower bound and a measured model distance.
