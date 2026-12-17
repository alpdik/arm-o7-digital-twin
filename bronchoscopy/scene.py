from pathlib import Path
import xml.etree.ElementTree as ET
import json
import math
import shutil
import sys

import yaml

ROOT = Path(__file__).resolve().parent
grip = dict(
    index_mcp_pitch=0.93,
    middle_mcp_pitch=1.03,
    ring_mcp_pitch=1.09,
    pinky_mcp_pitch=1.13,
)

thumb_names = [
    "thumb_cmc_roll",
    "thumb_cmc_yaw",
    "thumb_cmc_pitch",
    "thumb_mcp",
    "thumb_ip",
]
grip.update(
    zip(thumb_names, json.loads((ROOT / "joystick/contact.json").read_text())[13])
)
lift = 0.35
angle = 0.29
arm_pose = (math.pi / 2, 0.15, 0.55, 0.0, math.pi / 2 - angle - 0.70, 0.0)
c, s = math.cos(angle), math.sin(angle)
mount = (0.035, -0.132, 0.074, 0, math.pi / 2 - angle, math.pi / 2)


def fmt(a):
    return " ".join(f"{x:.9g}" for x in a)


def hand():
    def part(name, p, shape, color):
        return f'<visual name="scope_{name}"><origin xyz="{fmt(p[:3])}" rpy="{fmt(p[3:])}"/><geometry>{shape}</geometry><material name="scope_{name}_color"><color rgba="{color} 1"/></material></visual>'

    body = part(
        "housing",
        mount,
        '<mesh filename="package://arm_o7_description/meshes/BRONKOSKOP_v006.stl"/>',
        ".68 .026 .047",
    )
    for name, x, r, h in [
        ("boot", 0.053, 0.0132, 0.014),
        ("socket", 0.059, 0.011, 0.006),
        ("shaft", 0.064, 0.004, 0.009),
        ("pad", 0.069, 0.009, 0.005),
    ]:
        body += part(
            name,
            (x, mount[1] + 0.205 * c, mount[2] + 0.205 * s, 0, math.pi / 2, 0),
            f'<cylinder radius="{r}" length="{h}"/>',
            ".038 .043 .052",
        )
    return body


def table():
    obj = ET.Element("model", name="bronchoscopy_bench")
    ET.SubElement(obj, "static").text = "true"
    link = ET.SubElement(obj, "link", name="bench")

    def item(name, pos, size, rgb, rot=0):
        a = ET.SubElement(link, "visual", name=name)
        ET.SubElement(a, "pose").text = fmt((*pos, 0, 0, rot))
        g = ET.SubElement(a, "geometry")
        if size:
            ET.SubElement(ET.SubElement(g, "box"), "size").text = fmt(size)
        else:
            ET.SubElement(ET.SubElement(g, "mesh"), "uri").text = (
                "model://arm_o7_description/meshes/BRONS_v009.stl"
            )
        mat = ET.SubElement(a, "material")
        for k in ("ambient", "diffuse"):
            ET.SubElement(mat, k).text = fmt((*rgb, 1))
        ET.SubElement(mat, "specular").text = ".12 .12 .12 1"

    x, y = 0.66, 0.055165
    dark = (0.10, 0.14, 0.18)
    item("base_plate", (0, 0, 0.012), (0.31, 0.31, 0.024), dark)
    item("pedestal", (0, 0, lift / 2), (0.182, 0.182, lift - 0.044), (0.26, 0.32, 0.36))
    item("mount_plate", (0, 0, lift - 0.013), (0.235, 0.235, 0.026), dark)
    item("maple", (x, y, 0.625), (0.44, 0.56, 0.03), (0.79, 0.605, 0.399))
    item("edge", (x, y, 0.607), (0.432, 0.552, 0.006), (0.47, 0.29, 0.15))
    item("frame", (x, y, 0.589), (0.397, 0.517, 0.03), dark)
    for i in (-1, 1):
        for j in (-1, 1):
            pt = (x + 0.18 * i, y + 0.24 * j)
            item(f"leg{i}_{j}", (*pt, 0.297), (0.032, 0.032, 0.554), dark)
            item(
                f"foot{i}_{j}", (*pt, 0.01), (0.036, 0.036, 0.02), (0.026, 0.033, 0.041)
            )
    item("airway", (x - 0.110, y - 0.020, 0.650872), None, (0.69, 0.019, 0.043), 0)
    return ET.tostring(obj, encoding="unicode")


def stage(dest):
    """Prepare an isolated ROS share tree from this checkout, never the installed robot."""
    src = ROOT.parent / "src"
    dest = Path(dest)
    share = dest / "share"
    index = share / "ament_index/resource_index/packages"
    index.mkdir(parents=True, exist_ok=True)
    for name in (
        "arm_o7_description",
        "arm_o7_bringup",
        "arm_o7_moveit_config",
        "arm_o7_twin",
    ):
        shutil.copytree(
            src / name,
            share / name,
            ignore=shutil.ignore_patterns("__pycache__", "*.pyc"),
        )
        (index / name).touch()
    desc = share / "arm_o7_description"
    for mesh in ("BRONS_v009.stl", "BRONKOSKOP_v006.stl"):
        shutil.copyfile(ROOT / mesh, desc / "meshes" / mesh)
    urdf = desc / "urdf"
    ns = "http://www.ros.org/wiki/xacro"
    ET.register_namespace("xacro", ns)
    model = urdf / "arm_o7.urdf.xacro"
    x = ET.parse(model)
    x.find(f".//{{{ns}}}arg[@name='base_xyz']").set("default", f"0 0 {lift}")
    x.write(model, encoding="utf-8")
    h = urdf / "o7_right.macro.xacro"
    x = ET.parse(h)
    x.find(".//link[@name='${prefix}hand_base_link']").extend(
        ET.fromstring("<root>" + hand() + "</root>")
    )
    for name in ("thumb_mcp", "thumb_ip"):
        joint = x.find(".//joint[@name='${prefix}" + name + "']")
        joint.remove(joint.find("mimic"))
    x.write(h, encoding="utf-8")
    ctrl = urdf / "ros2_control.macro.xacro"
    x = ET.parse(ctrl)
    angles = {f"arm_joint_{i}": q for i, q in enumerate(arm_pose, 1)}
    angles.update(grip)
    for tag in ("position_joint", "sim_coupled_position_joint"):
        for node in x.iter(f"{{{ns}}}" + tag):
            name = node.get("name")
            if name in angles:
                node.set("initial", str(angles.pop(name)))
    if angles:
        raise ValueError(f"Unknown initial joints: {angles}")
    x.write(ctrl, encoding="utf-8")

    cfg = desc / "config/sim_controllers.yaml"
    config = yaml.safe_load(cfg.read_text(encoding="utf8"))
    joints = config["/**/hand_controller"]["ros__parameters"]["joints"]
    joints[3:3] = ["thumb_mcp", "thumb_ip"]
    cfg.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf8")
    move = share / "arm_o7_moveit_config/config"
    cfg = move / "moveit_controllers.yaml"
    config = yaml.safe_load(cfg.read_text(encoding="utf8"))
    config["moveit_simple_controller_manager"]["hand_controller"]["joints"] = joints
    cfg.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf8")
    srdf = move / "arm_o7.srdf"
    x = ET.parse(srdf)
    group = x.find("./group[@name='hand']")
    for i, name in enumerate(("thumb_mcp", "thumb_ip"), 3):
        group.insert(i, ET.Element("joint", name=name))
    for state in x.findall("./group_state[@group='hand']"):
        for name in ("thumb_mcp", "thumb_ip"):
            ET.SubElement(state, "joint", name=name, value=str(grip[name]))
    x.write(srdf, encoding="utf-8")
    world = share / "arm_o7_bringup/worlds/arm_lab.sdf"
    x = ET.parse(world)
    x.find("world").append(ET.fromstring(table()))
    x.write(world, encoding="utf-8")


if __name__ == "__main__":
    stage(sys.argv[1])
