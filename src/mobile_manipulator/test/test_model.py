from pathlib import Path
from xml.etree import ElementTree as ET

import xacro

SHARE = Path(__file__).resolve().parents[1]
ROBOT = ET.fromstring(xacro.process_file(str(SHARE / "urdf/robot.urdf.xacro")).toxml())


def test_channels():
    drives = ROBOT.findall(".//control")
    wheels = {j.get("name") for j in ROBOT.findall("joint[@type='continuous']")}
    arm = {j.get("name") for j in ROBOT.findall("joint[@type='revolute']")}
    assert len(drives) == len(wheels) == len(arm) == 6
    assert {m.findtext("jointName") for m in drives} == wheels
    for m in drives:
        assert m.get("channel") == ("0" if "left" in m.findtext("jointName") else "2")
    plugins = ROBOT.findall(".//plugin[@name='gz::sim::systems::JointPositionController']")
    assert {p.findtext("joint_name") for p in plugins} == arm
    assert len({p.findtext("topic") for p in plugins}) == len(plugins) == 6
    assert arm.isdisjoint(wheels)
