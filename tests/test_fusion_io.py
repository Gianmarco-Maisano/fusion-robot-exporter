import importlib.util
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


ADDIN = Path(__file__).resolve().parents[1] / "RobotExporter"
joint_types = SimpleNamespace(RevoluteJointType=1, SliderJointType=2)
adsk = SimpleNamespace(core=SimpleNamespace(), fusion=SimpleNamespace(JointTypes=joint_types))
spec = importlib.util.spec_from_file_location("fusion_io_under_test", ADDIN / "fusion_io.py")
fusion_io = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, {"adsk": adsk, "adsk.core": adsk.core, "adsk.fusion": adsk.fusion}):
    with patch.object(sys, "path", [str(ADDIN), *sys.path]):
        spec.loader.exec_module(fusion_io)


class RootComponent:
    name = "Test Robot v1"

    @property
    def allJoints(self):
        raise RuntimeError("3 : object does not belong to the occurrence's component")

    @property
    def allAsBuiltJoints(self):
        raise RuntimeError("3 : object does not belong to the occurrence's component")


def occurrence(name):
    body = SimpleNamespace(entityToken=name, name=name, isVisible=True)
    properties = SimpleNamespace(
        mass=2,
        centerOfMass=SimpleNamespace(x=10, y=20, z=30),
        getXYZMomentsOfInertia=lambda: (True, 1, 2, 3, 0, 0, 0),
    )
    return SimpleNamespace(
        name=name, fullPathName=name, isLightBulbOn=True,
        bRepBodies=[body], childOccurrences=[], physicalProperties=properties,
    )


class ExtractTests(unittest.TestCase):
    def test_root_joint_collections_do_not_require_assembly_proxies(self):
        for as_built in (False, True):
            with self.subTest(as_built=as_built):
                root = RootComponent()
                base, arm = occurrence("Base:1"), occurrence("Arm:1")
                root.occurrences = [base, arm]
                limits = SimpleNamespace(
                    isMinimumValueEnabled=True, isMaximumValueEnabled=True,
                    minimumValue=-2, maximumValue=5,
                )
                vector = SimpleNamespace(x=0, y=0, z=1)
                motion = SimpleNamespace(
                    jointType=joint_types.SliderJointType if as_built else joint_types.RevoluteJointType,
                    rotationAxisVector=vector, slideDirectionVector=vector,
                    rotationLimits=limits, slideLimits=limits,
                )
                joint = SimpleNamespace(
                    name="Arm Joint", isSuppressed=False,
                    occurrenceOne=SimpleNamespace(fullPathName="Arm:1+Part:1"),
                    occurrenceTwo=base, jointMotion=motion,
                )
                geometry = SimpleNamespace(origin=SimpleNamespace(x=10, y=20, z=30))
                if as_built:
                    joint.geometry = geometry
                else:
                    joint.geometryOrOriginOne = geometry
                root.joints = [] if as_built else [joint]
                root.asBuiltJoints = [joint] if as_built else []

                with patch.object(fusion_io, "_body_color", return_value=[0.7, 0.7, 0.7, 1]):
                    robot, bodies = fusion_io.extract(SimpleNamespace(rootComponent=root))

                self.assertEqual([link.name for link in robot.links], ["base", "arm"])
                self.assertEqual(set(bodies), {"Base:1", "Arm:1"})
                self.assertEqual(len(robot.joints), 1)
                exported = robot.joints[0]
                self.assertEqual((exported.name, exported.parent, exported.child), ("arm_joint", "base", "arm"))
                self.assertEqual(exported.type, "prismatic" if as_built else "revolute")
                self.assertEqual(exported.axis, [0, 0, 1])
                self.assertEqual((exported.lower, exported.upper), (-0.02, 0.05) if as_built else (-2, 5))
                self.assertEqual(robot.link("arm").xyz, [0.1, 0.2, 0.3])


    def test_loop_closing_joint_is_kept_separately(self):
        root = RootComponent()
        a, b = occurrence("A:1"), occurrence("B:1")
        root.occurrences = [a, b]
        vector = SimpleNamespace(x=1, y=0, z=0)
        limits = SimpleNamespace(isMinimumValueEnabled=False, isMaximumValueEnabled=False)
        motion = SimpleNamespace(jointType=joint_types.SliderJointType, slideDirectionVector=vector, slideLimits=limits)
        geometry = SimpleNamespace(origin=SimpleNamespace(x=0, y=0, z=0))

        def mk(name):
            return SimpleNamespace(name=name, isSuppressed=False, occurrenceOne=b, occurrenceTwo=a,
                                   jointMotion=motion, geometryOrOriginOne=geometry)
        root.joints, root.asBuiltJoints = [mk("j1"), mk("j2")], []
        with patch.object(fusion_io, "_body_color", return_value=[0.7, 0.7, 0.7, 1]):
            robot, _ = fusion_io.extract(SimpleNamespace(rootComponent=root))
        self.assertEqual([j.name for j in robot.joints], ["j1"])
        self.assertEqual([(j.name, j.type) for j in robot.loop_joints], [("j2", "prismatic")])


if __name__ == "__main__":
    unittest.main()
