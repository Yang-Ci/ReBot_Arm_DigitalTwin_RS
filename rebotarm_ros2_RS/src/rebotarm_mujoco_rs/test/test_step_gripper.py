"""Regression checks for the STEP contact envelope and the passive rack transmission."""
import json
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

from rebotarm_mujoco_rs.arm_tracking import ARM_KD, ARM_KP, ArmTracker
from rebotarm_mujoco_rs.contacts import SceneContacts
from rebotarm_mujoco_rs.gripper import Pinion

MODELS = Path(__file__).resolve().parents[4] / "reBot_Arm_description/RS/mjcf"
STEP = json.loads((MODELS.parent / "config/rs_step.json").read_text(encoding="utf8"))
PADS = {f"gripper_{side}_{pad}_pad_collision"
        for side in ("left", "right") for pad in ("front", "rear")}


@pytest.fixture(scope="module")
def model():
    return mj.MjModel.from_xml_path(str(MODELS / "rs_grasp_scene.xml"))


def set_pose(model, data, travel):
    for name in ("joint7", "joint_left", "joint_right"):
        data.joint(name).qpos[0] = travel
    Pinion(model).sync(data, travel)
    mj.mj_forward(model, data)


def test_coupled_drive_limits(model):
    assert model.numeric("finger_force_limit").data[0] == 32
    assert model.numeric("finger_speed_limit").data[0] == .024
    motor = model.actuator("joint7_motor")
    assert motor.ctrllimited[0] and motor.gear[0] == 1
    np.testing.assert_array_equal(motor.ctrlrange, [-64, 64])
    data = mj.MjData(model)
    for sign in (-1, 1):
        data.actuator("joint7_motor").ctrl[0] = sign * 100
        mj.mj_forward(model, data)
        assert data.actuator("joint7_motor").force[0] == sign * 64


def test_step_contacts_and_rotating_solids(model):
    assert model.nu == 7
    rotating = {s.split("/")[-1] for v in STEP["visuals"]
                if v["link"] == "gripper_pinion" for s in v["solids"]}
    assert rotating == {"5-GEAR-1M16C", "2-M7-ROTOR"}
    contacts = {v["mesh"]: v for v in STEP["contacts"] if v["link"].startswith("gripper_")}
    actual = {model.geom(i).name for i in range(model.ngeom)
              if model.geom_contype[i] and model.geom(i).name.startswith("gripper_")
              and model.body(model.geom_bodyid[i]).name.startswith("gripper_")}
    assert actual == set(contacts)
    for name, entry in contacts.items():
        geom = model.geom(name)
        assert entry["source"].startswith("07-RS-GRIPPER_ASM/")
        assert model.body(geom.bodyid[0]).name == entry["link"]
        assert model.mesh(geom.dataid[0]).name == name
        assert geom.group[0] == 3


def test_closure_phase_and_rack_travel(model):
    data = mj.MjData(model)
    gear = STEP["pinion"]
    pitch = gear["pitch_mm"] * .001
    assert pitch == pytest.approx(.003324841, abs=1e-9)
    assert gear["teeth"] == 16
    assert gear["phase_rad"] == pytest.approx(-.16331, abs=1e-4)
    for travel in (0, pitch, .025, .05, 0):
        set_pose(model, data, travel)
        palm, pinion = data.body("gripper_end"), data.body("gripper_pinion")
        frame = palm.xmat.reshape(3, 3)
        np.testing.assert_allclose(frame.T @ (pinion.xpos - palm.xpos), gear["origin"], atol=1e-8)
        # The lower rack lies at -Z. Opening rotates about -X, carrying it toward -Y.
        theta = travel * 2 * np.pi / (16 * pitch)
        c, s = np.cos(theta), np.sin(theta)
        np.testing.assert_allclose(frame.T @ pinion.xmat.reshape(3, 3),
                                   [[1, 0, 0], [0, c, s], [0, -s, c]], atol=1e-6)
        for name in PADS:
            geom = data.geom(name)
            mesh = model.mesh(model.geom_dataid[geom.id])
            start = mesh.vertadr[0]
            points = model.mesh_vert[start:start + mesh.vertnum[0]]
            world = points @ geom.xmat.reshape(3, 3).T + geom.xpos
            side = -1 if "left" in name else 1
            assert min(side * (world - palm.xpos) @ frame[:, 1]) == pytest.approx(travel, abs=1e-6)


def advance(model, data, tracker, target):
    drive = data.joint("joint7")
    data.ctrl[:6] = tracker.torque(data, np.zeros(6))
    force = 1800 * (target - drive.qpos[0]) - 18 * drive.qvel[0]
    data.actuator("joint7_motor").ctrl[0] = force  # MuJoCo clamps at the coupled limit.
    mj.mj_step(model, data)


@pytest.mark.parametrize("filename", ["rs_arm.xml", "rs_grasp_scene.xml"])
def test_dynamic_transmission(filename, model):
    if filename == "rs_arm.xml":
        model = mj.MjModel.from_xml_path(str(MODELS / filename))
    ratio = STEP["pinion"]["rad_per_m"]
    slides = ("joint7", "joint_left", "joint_right")
    damping = sum(model.dof_damping[model.joint(j).dofadr[0]] for j in slides)
    damping += model.dof_damping[model.joint("pinion_joint").dofadr[0]] * ratio ** 2
    assert damping == pytest.approx(11., abs=1e-5)
    data = mj.MjData(model)
    set_pose(model, data, 0)
    tracker = ArmTracker(model, data, np.arange(6), ARM_KP, ARM_KD)
    for target in (.05, 0):
        for _ in range(400):
            advance(model, data, tracker, target)
            predicted = data.joint("pinion_joint").qpos[0] / ratio
            for rack in slides:
                travel = data.joint(rack).qpos[0]
                # The two visible racks must stay within the tooth clearance.
                tolerance = .00015 if rack == "joint7" else .00002
                assert abs(predicted - travel) < tolerance
                assert -.00015 <= travel <= .05015
        assert data.joint("joint_left").qpos[0] == pytest.approx(target, abs=.00005)


def test_two_separate_finger_taps_in_one_message_are_not_a_grasp(model):
    data = mj.MjData(model)
    set_pose(model, data, .04)
    contacts = SceneContacts(model, [model.body("red_cube").id])
    palm = data.body("gripper_end")
    cube = data.joint("red_cube_freejoint")
    for y in (-.0178, .0178):
        # Offset by the open clearance plus 0.3 mm into a single pad.
        cube.qpos[:3] = palm.xpos + palm.xmat.reshape(3, 3) @ [-.032, y, 0.]
        mj.mj_forward(model, data)
        contacts.sample(data)
        assert not contacts.grasped
    table, taps = contacts.consume()
    assert table is None
    assert {tap["link"] for tap in taps} == {"gripper_left", "gripper_right"}
    assert all(tap["normal_force_n"] > 0 for tap in taps)
    assert contacts.consume() == (None, [])


def test_block_collision_is_a_single_pair_and_disappears_after_reset(model):
    data = mj.MjData(model)
    names = {"red_cube", "blue_block"}
    contacts = SceneContacts(model, [model.body(name).id for name in names])
    red = data.joint("red_cube_freejoint")
    data.joint("blue_block_freejoint").qpos[:3] = red.qpos[:3] + [.047, 0, 0]
    mj.mj_forward(model, data)
    contacts.sample(data)
    table, (impact,) = contacts.consume()
    assert table is None
    assert {impact["object"], impact["link"]} == names
    assert impact["normal_force_n"] > 0
    assert not contacts.grasped
    contacts.sample(data)
    contacts.reset()
    assert contacts.consume() == (None, [])


def test_table_impact_survives_a_bounce_but_resting_weight_is_silent(model):
    data = mj.MjData(model)
    body_id = model.body("red_cube").id
    contacts = SceneContacts(model, [body_id])
    cube = data.joint("red_cube_freejoint")
    for _ in range(100):
        mj.mj_step(model, data)
        contacts.sample(data)
    assert contacts.consume()[1] == []
    cube.qpos[2] += .09
    # Physics steps continue across publication boundaries.
    impacts = []
    for i in range(900):
        mj.mj_step(model, data)
        contacts.sample(data)
        if i % 33 == 32:
            _, hits = contacts.consume()
            impacts.extend(hits)
            if i > 600:
                assert not hits
    assert impacts
    assert all(c["object"] == "red_cube" and c["link"] == "task_table" for c in impacts)
    assert impacts[0]["normal_force_n"] > 0
    assert impacts[0]["position"][2] == pytest.approx(.1, abs=.001)
    assert body_id in contacts.supported(data)
    assert not contacts.grasped


def test_cube_grasp(model):
    data = mj.MjData(model)
    cube_id = model.body("red_cube").id
    contacts = SceneContacts(model, [cube_id])
    left, right = data.joint("joint_left"), data.joint("joint_right")
    set_pose(model, data, .028)
    tracker = ArmTracker(model, data, np.arange(6), ARM_KP, ARM_KD)
    palm = data.body("gripper_end")
    cube = data.joint("red_cube_freejoint")
    offset = np.array([-.032, 0., 0.])
    cube.qpos[:3] = palm.xpos + palm.xmat.reshape(3, 3) @ offset
    mj.mj_forward(model, data)
    for _ in range(700):
        advance(model, data, tracker, 0)
        contacts.sample(data)
    assert contacts.grasped == {cube_id}
    assert cube_id not in contacts.supported(data)
    _, hits = contacts.consume()
    assert {hit["link"] for hit in hits} == {"gripper_left", "gripper_right"}
    assert all(hit["object"] == "red_cube" and hit["normal_force_n"] > 0 for hit in hits)
    pairs = [{model.geom(i).name for i in c.geom} for c in data.contact]
    assert all({"red_cube_geom", pad} in pairs for pad in PADS)
    assert left.qpos[0] + right.qpos[0] == pytest.approx(.045, abs=.0002)
    np.testing.assert_allclose((cube.qpos[:3] - palm.xpos) @ palm.xmat.reshape(3, 3), offset, atol=.001)
    # A verified Agent pick stays between the pads until the user asks to place it.
    held = (cube.qpos[:3] - palm.xpos) @ palm.xmat.reshape(3, 3)
    for _ in range(round(2 / model.opt.timestep)):
        advance(model, data, tracker, 0)
    np.testing.assert_allclose((cube.qpos[:3] - palm.xpos) @ palm.xmat.reshape(3, 3), held, atol=.0001)
    contacts.sample(data)
    for _ in range(100):
        advance(model, data, tracker, .05)
        contacts.sample(data)
    assert cube.qpos[2] < palm.xpos[2] - .02
    assert not contacts.grasped
    assert contacts.consume()[1]  # The final push survives until the next publication.
