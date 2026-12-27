"""Shared B601-RS data for the CAD pipeline and both XML exporters (standard library)."""
from collections import defaultdict
import json
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
DESCRIPTION = ROOT / "config/rs_model.json"
MANIFEST = ROOT / "config/rs_step.json"
URDF = ROOT / "urdf/ReBot_Arm_RS.urdf"
MJCF = ROOT / "mjcf/rs_arm.xml"


def read_json(path):
    return json.loads(path.read_text(encoding="utf8"))


def json_bytes(data):
    return (json.dumps(data, indent=2) + "\n").encode()


def import_mechanism(source):
    """Extract only measured data. Keep original decimal strings and link order."""
    robot = ET.parse(source).getroot()
    joints = {j.find("child").get("link"): j for j in robot.findall("joint")}
    links = {}
    for link in robot.findall("link"):
        name = link.attrib["name"]
        if name == "gripper_pinion":  # derived from STEP, even on re-import
            continue
        inertia = link.find("inertial")
        data = {
            "mass": inertia.find("mass").attrib["value"],
            "com": inertia.find("origin").attrib["xyz"],
            "inertia": inertia.find("inertia").attrib,
        }
        rpy = inertia.find("origin").get("rpy", "0 0 0")
        if any(map(float, rpy.split())):
            data["inertial_rpy"] = rpy
        if name in joints:
            joint = joints[name]
            origin = joint.find("origin")
            data["joint"] = {
                "name": joint.attrib["name"],
                "type": joint.attrib["type"],
                "parent": joint.find("parent").attrib["link"],
                "xyz": origin.attrib["xyz"],
                "rpy": origin.get("rpy", "0 0 0"),
            }
            if joint.find("axis") is not None:
                data["joint"]["axis"] = joint.find("axis").attrib["xyz"]
            if joint.find("limit") is not None:
                data["joint"]["limit"] = joint.find("limit").attrib
        links[name] = data
    return {"name": robot.attrib["name"], "links": links}


def description(source=None):
    data = read_json(DESCRIPTION)
    if source is not None:
        imported = import_mechanism(source)
        # Keep the SDK coordinate order even if the CAD exporter reorders links.
        if imported["links"].keys() == data["links"].keys():
            imported["links"] = {name: imported["links"][name] for name in data["links"]}
        data.update(imported)
    return data


class RSModel:
    """One set of link-local surfaces, convex pieces and measured transmission."""

    def __init__(self, data, step):
        self.name = data["name"]
        self.links = data["links"]
        self.materials = data["materials"]
        self.pinion = step["pinion"]
        self.visuals = step["visuals"]
        self.surfaces = defaultdict(list)
        self.hulls = defaultdict(list)
        for item in self.visuals:
            self.surfaces[item["link"]].append(item)
        for item in step["contacts"]:
            self.hulls[item["link"]].append(item)

        # The enclosed pinion and rotor follow the rack visually. Only the
        # physical links have external collision surfaces and convex parts.
        physical = set(self.links)
        if set(self.surfaces) != physical | {"gripper_pinion"} or set(self.hulls) != physical:
            raise ValueError("The RS mechanism and STEP geometry cover different links")

    @property
    def finger_limit(self):
        return self.links["gripper_left"]["joint"]["limit"]


def visual_path(item):
    return f'meshes/visual/{item["mesh"]}.stl'


def sync_files(files, check=False):
    """Compare all outputs before writing. A check never creates a missing file."""
    changed = []
    for path, expected in files.items():
        current = path.read_bytes() if path.exists() else None
        if current is not None and path.suffix.lower() != ".stl":
            current = current.replace(b"\r\n", b"\n")
        if current != expected:
            changed.append(path)
            print(path.relative_to(ROOT))
    if check and changed:
        raise SystemExit(f"{len(changed)} RS file(s) out of date")
    for path in changed:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(files[path])
    return len(changed)
