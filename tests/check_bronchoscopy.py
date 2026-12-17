"""Run with python3 tests/check_bronchoscopy.py from a Jazzy environment."""

import sys
import subprocess
import tempfile
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
import xacro

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT / "bronchoscopy"
sys.path.insert(0, str(APP))
from scene import stage
from joystick.thumb import JOINTS, POSES


def expand(description):
    return ET.fromstring(
        xacro.process_file(
            str(description / "urdf/arm_o7.urdf.xacro"),
            mappings={
                "hardware_type": "sim",
                "controllers_file": str(description / "config/sim_controllers.yaml"),
            },
        ).toxml()
    )


def check():
    subprocess.run([sys.executable, str(APP / "joystick/check.py")], check=True)
    with tempfile.TemporaryDirectory() as td:
        stage(td)
        share = Path(td) / "share"
        desc = share / "arm_o7_description"
        robot = expand(desc)
        assert (
            robot.find(".//link[@name='hand_base_link']/visual[@name='scope_housing']")
            is not None
        )
        assert robot.find(".//visual[@name='scope_pad']") is not None
        assert len(robot.findall("./joint/mimic")) == 8
        cfg = yaml.safe_load((desc / "config/sim_controllers.yaml").read_text())
        assert cfg["/**/hand_controller"]["ros__parameters"]["joints"] == JOINTS
        move = share / "arm_o7_moveit_config/config"
        assert (
            yaml.safe_load((move / "moveit_controllers.yaml").read_text())[
                "moveit_simple_controller_manager"
            ]["hand_controller"]["joints"]
            == JOINTS
        )
        assert [
            j.get("name")
            for j in ET.parse(move / "arm_o7.srdf").findall(
                "./group[@name='hand']/joint"
            )
        ] == JOINTS
        for j, q in zip(JOINTS, POSES["CENTER"]):
            assert (
                float(
                    robot.find(
                        f"./ros2_control/joint[@name='{j}']/state_interface[@name='position']/param[@name='initial_value']"
                    ).text
                )
                == q
            )
        world = ET.parse(share / "arm_o7_bringup/worlds/arm_lab.sdf")
        assert (
            world.find(
                ".//model[@name='bronchoscopy_bench']/link/visual[@name='airway']"
            )
            is not None
        )
        files = {
            p.relative_to(share).as_posix() for p in share.rglob("*") if p.is_file()
        }
        for uri in [m.get("filename") for m in robot.iter("mesh")] + [
            n.text for n in world.findall(".//mesh/uri")
        ]:
            assert uri.split("://")[1] in files, uri
    standard = expand(ROOT / "src/arm_o7_description")
    assert len(standard.findall("./joint/mimic")) == 10
    assert standard.find(".//visual[@name='scope_housing']") is None
    print("PASS: scene meshes, initial pose, hand controllers, default model")


if __name__ == "__main__":
    check()
