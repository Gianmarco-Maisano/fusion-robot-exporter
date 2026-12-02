import math
import re
import sys
import tempfile
import unittest
from pathlib import Path


ADDIN = Path(__file__).resolve().parents[1] / "RobotExporter"
sys.path.insert(0, str(ADDIN))

from core import writers  # noqa: E402
from core.model import Joint, Link, Robot  # noqa: E402


def robot():
    # base is rotated 90 deg about Z; arm sits one unit along the base's local Y axis
    half = [0, 0, math.pi / 2]
    return Robot(
        name="pair",
        links=[Link("base", xyz=[1, 2, 0], rpy=half), Link("arm", xyz=[1, 3, 0], rpy=half)],
        joints=[Joint("j", "base", "arm", type="revolute")],
    )


def translate_of(text, prim):
    m = re.search(r'def Xform "%s"[^{]*\{.*?xformOp:translate = \(([^)]*)\)' % prim, text, re.S)
    return [float(v) for v in m.group(1).split(",")]


def export(parent_relative):
    with tempfile.TemporaryDirectory() as tmp:
        path = writers.write_usd(robot(), {}, tmp, parent_relative=parent_relative)
        return Path(path).read_text(encoding="utf-8")


class WriteUsdTransformTests(unittest.TestCase):
    def test_default_uses_world_transforms_with_reset_stack(self):
        text = export(parent_relative=False)
        self.assertIn('"!resetXformStack!"', text)
        for got, want in zip(translate_of(text, "arm"), [1, 3, 0]):
            self.assertAlmostEqual(got, want, places=6)

    def test_parent_relative_transforms_without_reset_stack(self):
        text = export(parent_relative=True)
        self.assertNotIn("resetXformStack", text)
        for got, want in zip(translate_of(text, "arm"), [1, 0, 0]):
            self.assertAlmostEqual(got, want, places=6)
        for got, want in zip(translate_of(text, "base"), [1, 2, 0]):
            self.assertAlmostEqual(got, want, places=6)


def export_joint(**joint_kwargs):
    r = robot()
    r.joints[0] = Joint("j", "base", "arm", type="revolute", **joint_kwargs)
    with tempfile.TemporaryDirectory() as tmp:
        return Path(writers.write_usd(r, {}, tmp)).read_text(encoding="utf-8")


def drive_value(text, attr):
    m = re.search(r"drive:angular:physics:%s = ([-\d.e+]+)" % attr, text)
    return float(m.group(1)) if m else None


class JointDriveTests(unittest.TestCase):
    def test_position_control_writes_stiffness_and_target_in_degrees(self):
        text = export_joint(control="position", target=0.5, stiffness=10.0, damping=2.0)
        self.assertIn("PhysicsDriveAPI:angular", text)
        self.assertAlmostEqual(drive_value(text, "targetPosition"), 0.5 * 180 / math.pi, places=4)
        self.assertAlmostEqual(drive_value(text, "stiffness"), 10.0 * math.pi / 180, places=6)
        self.assertAlmostEqual(drive_value(text, "damping"), 2.0 * math.pi / 180, places=6)

    def test_velocity_zero_target_is_a_passive_damper(self):
        text = export_joint(control="velocity", target=0.0, stiffness=10.0, damping=2.0)
        self.assertIn("PhysicsDriveAPI:angular", text)
        self.assertEqual(drive_value(text, "stiffness"), 0.0)
        self.assertEqual(drive_value(text, "targetVelocity"), 0.0)
        self.assertAlmostEqual(drive_value(text, "damping"), 2.0 * math.pi / 180, places=6)

    def test_free_joint_has_no_drive(self):
        self.assertNotIn("PhysicsDriveAPI", export_joint(control="none", stiffness=10.0))

    def test_friction_coefficient_writes_physx_joint_friction(self):
        text = export_joint(control="none", friction_coef=0.05)
        self.assertIn('"PhysxJointAPI"', text)
        self.assertIn("physxJoint:jointFriction = 0.05", text)
        self.assertNotIn("PhysicsDriveAPI", text)

    def test_default_joint_has_no_physx_friction(self):
        self.assertNotIn("PhysxJointAPI", export_joint(control="none"))


class InertiaFrameTests(unittest.TestCase):
    def test_point_mass_has_zero_inertia_about_its_center_of_mass(self):
        from core.model import inertia_about_com
        c, m = [0.3, -0.2, 0.5], 2.0
        x, y, z = c
        origin = [m * (y * y + z * z), m * (x * x + z * z), m * (x * x + y * y), -m * x * y, -m * x * z, -m * y * z]
        for got in inertia_about_com(origin, m, c):
            self.assertAlmostEqual(got, 0.0, places=12)


if __name__ == "__main__":
    unittest.main()
