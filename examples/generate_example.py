"""Build a planar four-bar linkage (a closed kinematic chain) and export it without Fusion.

Usage:  python examples/generate_example.py

Writes, next to this script:
  four_bar/four_bar.usda            USD export (the loop joint is excluded from the articulation)
  four_bar_urdf/urdf/four_bar.urdf  URDF export (the loop joint is documented in a comment)
  four_bar.json                     model dump, the same structure the palette edits
Boxes stand in for the CAD bodies.
"""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "RobotExporter"))
from core.model import Joint, Link, Robot, Visual  # noqa: E402
from core import writers  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
BOX_FACES = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
             (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]


def box(center, size):
    """World-frame vertices (flat) and triangle indices of an axis-aligned box."""
    cx, cy, cz = center
    sx, sy, sz = (s / 2 for s in size)
    pts = [(cx + dx * sx, cy + dy * sy, cz + dz * sz)
           for dz in (-1, 1) for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    return [c for p in pts for c in p], [i for f in BOX_FACES for i in f]


def bar(name, a, b, material):
    """A link whose frame sits at `a` (x, z in the world XZ plane) with a bar-shaped body reaching `b`."""
    center = ((a[0] + b[0]) / 2, 0, (a[1] + b[1]) / 2)
    size = (abs(b[0] - a[0]), 0.02, 0.02) if b[1] == a[1] else (0.02, 0.02, abs(b[1] - a[1]))
    link = Link(name, xyz=[a[0], 0.0, a[1]], mass=0.5, com=list(center),
                inertia=[1e-3, 1e-3, 1e-3, 0, 0, 0], visuals=[Visual(f"{name}_body", name, material)])
    return link, box(center, size)


def main():
    robot = Robot(name="four_bar")
    robot.materials.update({"steel": [0.6, 0.65, 0.7, 1.0], "orange": [0.95, 0.5, 0.1, 1.0]})
    base = Link("base_link", xyz=[0, 0, 0], mass=2.0, com=[0.2, 0, -0.025],
                inertia=[5e-3, 5e-3, 5e-3, 0, 0, 0], visuals=[Visual("base_body", "base", "steel")])
    crank, crank_mesh = bar("crank", (0.0, 0.0), (0.0, 0.2), "orange")
    coupler, coupler_mesh = bar("coupler", (0.0, 0.2), (0.4, 0.2), "steel")
    rocker, rocker_mesh = bar("rocker", (0.4, 0.0), (0.4, 0.2), "orange")
    robot.links = [base, crank, coupler, rocker]
    meshes = {
        "base_link": [(base.visuals[0], *box((0.2, 0, -0.025), (0.5, 0.1, 0.05)))],
        "crank": [(crank.visuals[0], *crank_mesh)],
        "coupler": [(coupler.visuals[0], *coupler_mesh)],
        "rocker": [(rocker.visuals[0], *rocker_mesh)],
    }
    y_axis = [0.0, 1.0, 0.0]
    limits = dict(lower=-3.14159, upper=3.14159)
    robot.joints = [
        Joint("crank_joint", "base_link", "crank", "revolute", axis=y_axis, origin=[0, 0, 0], **limits),
        Joint("coupler_joint", "crank", "coupler", "revolute", axis=y_axis, origin=[0, 0, 0.2], **limits),
        Joint("rocker_joint", "base_link", "rocker", "revolute", axis=y_axis, origin=[0.4, 0, 0], **limits),
    ]
    # The joint between coupler and rocker closes the loop, so it cannot be part of the tree.
    robot.loop_joints = [Joint("loop_joint", "coupler", "rocker", "revolute", axis=y_axis, origin=[0.4, 0, 0.2], **limits)]
    robot.normalize()
    assert not robot.validate()

    print(writers.write_usd(robot, meshes, os.path.join(HERE, "four_bar")))
    print(writers.write_urdf(robot, meshes, os.path.join(HERE, "four_bar_urdf"), "dae"))
    with open(os.path.join(HERE, "four_bar.json"), "w", encoding="utf-8") as f:
        json.dump(robot.to_dict(), f, indent=1)


if __name__ == "__main__":
    main()
