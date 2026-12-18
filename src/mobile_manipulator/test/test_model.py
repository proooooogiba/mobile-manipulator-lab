import subprocess
import sys
from itertools import combinations, product
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

SHARE = Path(__file__).resolve().parents[1]
ROBOT = ET.fromstring(subprocess.check_output(["xacro", SHARE / "urdf/robot.urdf.xacro"]))


sys.path.insert(0, str(SHARE / "scripts"))
import motion

JOINTS = ROBOT.findall("joint")
LINKS = {link.get("name"): link for link in ROBOT.findall("link")}
ARM_LINKS = {j.find("child").get("link") for j in JOINTS if j.get("type") == "revolute"}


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


def test_tree_and_inertia():
    links = set(LINKS)
    children = [j.find("child").get("link") for j in JOINTS]
    assert len(children) == len(set(children)) == len(links) - 1
    assert links - set(children) == {"base_footprint"}
    assert set(poses(dict.fromkeys(motion.AXES, 0))) == links
    mount = ROBOT.find("joint[@name='arm_mount']")
    assert mount.get("type") == "fixed"
    assert mount.find("parent").get("link") == "base_link"
    assert mount.find("child").get("link") == "pedestal"
    for name in links - {"base_footprint"}:
        link = LINKS[name]
        assert link.find("collision") is not None
        assert float(link.find("inertial/mass").get("value")) > 0
        inertia = link.find("inertial/inertia")
        tensor = np.array(
            [[float(inertia.get("i" + "".join(sorted(a + b)))) for a in "xyz"] for b in "xyz"]
        )
        moments = np.linalg.eigvalsh(tensor)
        assert 0 < moments[0] and moments[2] <= moments[0] + moments[1], name


def vector(s):
    return np.fromstring(s, sep=" ")


def rotation(axis, angle):
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * skew @ skew


def poses(angles):
    result = {"base_footprint": (np.zeros(3), np.eye(3))}
    for joint in JOINTS:
        pos, rot = result[joint.find("parent").get("link")]
        pos = pos + rot @ vector(joint.find("origin").get("xyz"))
        if joint.get("type") == "revolute":
            angle = angles[joint.get("name")]
            limit = joint.find("limit")
            assert float(limit.get("lower")) <= angle <= float(limit.get("upper"))
            rot = rot @ rotation(vector(joint.find("axis").get("xyz")), angle)
        result[joint.find("child").get("link")] = pos, rot
    return result


def volumes(name, pose):
    pos, rot = pose
    for collision in LINKS[name].findall("collision"):
        origin = collision.find("origin")
        center = pos + rot @ vector(origin.get("xyz"))
        roll, pitch, yaw = vector(origin.get("rpy", "0 0 0"))
        basis = (
            rot @ rotation([0, 0, 1], yaw) @ rotation([0, 1, 0], pitch) @ rotation([1, 0, 0], roll)
        )
        shape = collision.find("geometry")[0]
        if shape.tag == "box":
            half = vector(shape.get("size")) / 2
        else:
            # The enclosing prism also bounds the cylinder at nonzero wrist angles.
            r = float(shape.get("radius"))
            half = np.array([r, r, float(shape.get("length")) / 2])
        yield center, basis, half


def separated(a, b):
    ca, ra, ha = a
    cb, rb, hb = b
    axes = np.vstack([ra.T, rb.T, np.cross(ra.T[:, None], rb.T).reshape(-1, 3)])
    axes = axes[np.linalg.norm(axes, axis=1) > 1e-8]
    radii = abs(axes @ ra) @ ha + abs(axes @ rb) @ hb
    return np.any(abs(axes @ (ca - cb)) >= radii - 1e-10)


def test_mount_and_trajectory():
    margins = []
    heights = []
    for t in np.linspace(0, 12, 121):
        state = poses(dict(zip(motion.AXES, motion.targets(t))))
        shapes = {name: list(volumes(name, pose)) for name, pose in state.items()}
        base, _, body_half = shapes["base_link"][0]
        stand, _, stand_half = shapes["pedestal"][0]
        assert np.isclose(base[2] + body_half[2], stand[2] - stand_half[2])
        wheel_centers = [s[0][0] for name, s in shapes.items() if name.endswith("_wheel")]
        assert np.allclose(np.array(wheel_centers)[:, 2], 0.09)
        masses, centers = [], []
        for name, (pos, rot) in state.items():
            if name != "base_footprint":
                inertia = LINKS[name].find("inertial")
                masses.append(float(inertia.find("mass").get("value")))
                centers.append(pos + rot @ vector(inertia.find("origin").get("xyz")))
        com = np.average(centers, axis=0, weights=masses)
        margins.append(min(np.max(wheel_centers, axis=0)[:2] - abs(com[:2])))
        heights.append(com[2])
        for a, b in combinations(shapes, 2):
            if t > 0 and a not in ARM_LINKS and b not in ARM_LINKS:
                continue
            for left, right in product(shapes[a], shapes[b]):
                assert separated(left, right), (t, a, b)
    print(
        f"Mass {sum(masses):.2f} kg, min margin {min(margins):.4f} m, max CoM height {max(heights):.4f} m"
    )
    assert min(margins) > 0.14
    assert max(heights) < 0.23
