"""Build the gravity model without changing the robot's kinematic frames."""

from __future__ import annotations

import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path


def load_gravity_model(load_robot_model, excluded_links, payload=None):
    if not isinstance(excluded_links, list) or any(
        not isinstance(name, str) or not name for name in excluded_links
    ):
        raise ValueError("gravity_compensation.exclude_inertial_links must be a list of link names")
    if len(set(excluded_links)) != len(excluded_links):
        raise ValueError("gravity_compensation.exclude_inertial_links contains duplicate names")
    if not excluded_links:
        return add_payload(load_robot_model(), payload)

    from reBotArm_control_py.kinematics.robot_model import _resolve_urdf

    urdf_path, _ = _resolve_urdf()
    tree = ET.parse(urdf_path)
    links = {link.get("name"): link for link in tree.getroot().findall("link")}
    for name in excluded_links:
        link = links.get(name)
        if link is None or link.find("inertial") is None:
            raise ValueError(f"gravity model link {name!r} is missing or has no inertia")
        link.remove(link.find("inertial"))

    # Pinocchio reads the XML into memory; the temporary URDF can be removed
    # after model construction. Relative mesh paths are not used by this loader.
    with tempfile.TemporaryDirectory(prefix="rebotarm_gravity_") as directory:
        path = Path(directory) / "gravity.urdf"
        tree.write(path, encoding="utf-8", xml_declaration=True)
        return add_payload(load_robot_model(str(path)), payload)


def add_payload(model, payload):
    if payload is None:
        return model
    import numpy as np
    import pinocchio as pin

    if not isinstance(payload, dict):
        raise ValueError("gravity payload must be a mapping")
    frame = payload.get("frame")
    mass = float(payload.get("mass_kg", 0))
    com = np.asarray(payload.get("com_m"), dtype=float)
    if (not isinstance(frame, str) or not model.existFrame(frame)
            or not np.isfinite(mass) or mass <= 0
            or com.shape != (3,) or not np.isfinite(com).all()):
        raise ValueError("invalid gravity payload frame, mass or center of mass")
    frame_info = model.frames[model.getFrameId(frame)]
    # Point mass at the specified center, expressed in the parent joint frame.
    joint_com = frame_info.placement.act(com)
    joint = frame_info.parentJoint
    model.inertias[joint] = model.inertias[joint] + pin.Inertia(
        mass, joint_com, np.zeros((3, 3))
    )
    return model
