"""Kinematic inputs shared by design, fitting, and validation."""
import numpy as np

from dexstation.model.kinematics import SerialChain
from dexstation.model.spec import pose_to_matrix


def kinematics(scene, side):
    spec = getattr(scene, "spec", scene)
    arm = getattr(spec, f"{side}_arm")
    hand = getattr(spec, f"{side}_hand")
    chain = SerialChain(arm.urdf, arm.tip_link)
    mount = pose_to_matrix(hand.mount)
    return pose_to_matrix(arm.base_pose), lambda q: chain.forward(q) @ mount


def marker_frames(scene, side, hand_q, markers):
    """Return base-relative link transforms with the measured hand held."""
    from dexstation.control.workspace_limits import RobotGeometry

    spec = getattr(scene, "spec", scene)
    arm = getattr(spec, f"{side}_arm")
    hand = getattr(spec, f"{side}_hand")
    prefix = "right_" if side == "right" else ""
    hand_links = {prefix + hand.root_link: np.eye(4)}
    needed = {marker["link"] for marker in markers.values()}
    arm_links = {arm.base_link: []} if arm.base_link in needed else {}
    _, palm = kinematics(spec, side)
    # The platform stores the underlying hand URDF with unprefixed link names.
    # Read its fixed measured articulation once, then reuse it across samples.
    for name in needed - hand_links.keys() - arm_links.keys():
        local = name.removeprefix(prefix)
        try:
            chain = SerialChain(hand.urdf, local)
        except ValueError:
            arm_links[name] = RobotGeometry._compile(SerialChain(arm.urdf, name))
            continue
        from dexstation.control.workspace_limits import G20_JOINT_NAMES

        values = dict(zip(G20_JOINT_NAMES, hand_q, strict=True))
        hand_links[name] = RobotGeometry._evaluate(
            RobotGeometry._compile(chain), values, np.eye(4),
            {chain.root_link: np.eye(4)}, expand_mimic=False)[chain.tip_link]

    def frames(q):
        root = palm(q)[0]
        result = {name: root if name == prefix + hand.root_link else root @ local
                  for name, local in hand_links.items()}
        if arm_links:
            positions = dict(zip(arm.joint_names, q, strict=True))
            for name, chain in arm_links.items():
                result[name] = RobotGeometry._evaluate(
                    chain, positions, np.eye(4), {arm.base_link: np.eye(4)})[name]
        return result

    return frames


def same_kinematics(current, planned):
    """Compare workbench identity fields including the joint sections digest."""
    def kinematic(identity):
        return {key: value for key, value in identity.items() if key != "sha256"}

    return kinematic(current) == kinematic(planned)


def model_base_report(scene, plan):
    if not same_kinematics(scene.identity["workbench"], plan["workbench"]):
        raise ValueError("The workbench kinematics differ from the planned model")
    deployed = pose_to_matrix(getattr(scene.spec, plan["side"] + "_arm").base_pose)
    planned = plan["calibration"]["base"]
    return dict(planned_T_world_base=planned, deployed_T_world_base=deployed.tolist(),
                differs=not np.allclose(deployed, planned, rtol=0., atol=1e-9))
