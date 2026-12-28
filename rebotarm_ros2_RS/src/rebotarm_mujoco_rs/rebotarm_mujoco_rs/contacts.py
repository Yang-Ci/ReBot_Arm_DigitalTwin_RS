"""Read the RS scene's contact constraints without modifying its dynamics."""

from dataclasses import dataclass
import math

import mujoco
import numpy as np


@dataclass
class _Impact:
    total: float = 0.0
    peak: float = 0.0
    partner: int = -1
    point: list[float] | None = None

    def add(self, normal, partner, contact):
        self.total += normal
        if normal > self.peak:
            self.peak = normal
            self.partner = partner
            self.point = contact.pos.tolist()


class SceneContacts:
    """Accumulate impacts between scene messages and track the current grasp."""

    def __init__(self, model, object_ids):
        self.model = model
        self.objects = frozenset(object_ids)
        self.min_air_steps = max(1, round(.010 / model.opt.timestep))
        self.table = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "task_table")
        arm = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        self.arm_bodies = (model.body_rootid == arm).tolist()
        self.geom_bodies = model.geom_bodyid.tolist()
        self.fingers = {
            model.body("gripper_" + side).id: model.joint("joint_" + side).id
            for side in ("left", "right")
        }
        self.wrench = np.empty(6)
        self.reset()

    def reset(self):
        self.steps = 0
        self.impacts = {}
        self.grasped = set()
        self.air_steps = dict.fromkeys(self.objects, 0)
        self.landings = set()

    def _pairs(self, data):
        # Avoid constructing a Python contact wrapper for every resting block
        # at every 1 ms physics step.
        for index, (a, b) in enumerate(data.contact.geom.tolist()):
            if a >= 0 and b >= 0:
                yield index, self.geom_bodies[a], self.geom_bodies[b]

    def supported(self, data):
        return {b if a == self.table else a for _, a, b in self._pairs(data)
                if a == self.table or b == self.table}

    def sample(self, data):
        self.steps += 1
        pinched = {}
        supported = set()
        for index, a, b in self._pairs(data):
            if a == self.table or b == self.table:
                partner = b if a == self.table else a
                if partner in self.objects:
                    # Preserve a landing even if the object bounces clear before
                    # publication. Ignore resting weight and solver chatter.
                    supported.add(partner)
                    if self.air_steps[partner] >= self.min_air_steps:
                        self.landings.add(partner)
                    if partner not in self.landings:
                        continue
                    body, partner = partner, self.table
                elif self.arm_bodies[partner]:
                    body = self.table
                else:
                    continue
            elif a in self.objects or b in self.objects:
                body, partner = (a, b) if a in self.objects else (b, a)
                if partner in self.objects:
                    body, partner = min(body, partner), max(body, partner)
                elif not self.arm_bodies[partner]:
                    continue
            else:
                continue

            contact = data.contact[index]
            if contact.efc_address < 0:
                continue
            mujoco.mj_contactForce(self.model, data, index, self.wrench)
            normal = float(self.wrench[0])
            if not math.isfinite(normal) or normal <= 0:
                continue
            # Preserve the peak point and the force integral for each pair.
            # All arm/table contacts continue to share one combined reading.
            key = (body, partner) if body != self.table else (self.table, None)
            if key not in self.impacts:
                self.impacts[key] = _Impact()
            self.impacts[key].add(normal, partner, contact)

            if body != self.table and partner in self.fingers:
                # MuJoCo's normal points from geom 1 to geom 2. A pinched
                # object pushes both fingers outwards along their slide axes.
                axis = data.xaxis[self.fingers[partner]]
                opening = float(contact.frame[:3] @ axis) * (1 if partner == b else -1)
                if opening > 0.5:
                    pinched.setdefault(body, set()).add(partner)

        # Never combine two one-sided taps from different physics steps. A
        # released object may still have an impact in this publication window.
        self.grasped = {body for body, fingers in pinched.items() if len(fingers) == 2}
        for body in self.objects:
            self.air_steps[body] = 0 if body in supported else self.air_steps[body] + 1

    def consume(self):
        table_contact = None
        object_contacts = []
        for (body, _), impact in self.impacts.items():
            contact = {
                "link": self.model.body(impact.partner).name,
                "position": impact.point,
                "normal_force_n": impact.total / self.steps,
            }
            if body == self.table:
                table_contact = contact
            else:
                contact["object"] = self.model.body(body).name
                object_contacts.append(contact)
        self.steps = 0
        self.impacts.clear()
        self.landings.clear()
        return table_contact, object_contacts
