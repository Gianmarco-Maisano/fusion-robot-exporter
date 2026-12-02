"""Fusion 360 API bridge: design -> Robot, bodies -> mesh data."""
import itertools
import re
from types import SimpleNamespace

import adsk.core
import adsk.fusion

from core.model import Robot, Link, Joint, Visual, matrix_to_rpy, inertia_about_com

CM = 0.01  # Fusion internal length unit (cm) -> m
KGCM2 = 1e-4  # Fusion inertia unit (kg*cm^2) -> kg*m^2


def _body_color(body):
    """RGBA (0-1) of a body's appearance, or neutral grey when it cannot be read."""
    try:
        app = body.appearance
        for p in app.appearanceProperties:
            if p.objectType == adsk.core.ColorProperty.classType() and p.name.lower().startswith("color"):
                c = p.value
                return [c.red / 255, c.green / 255, c.blue / 255, c.opacity / 255]
    except Exception:
        pass
    return [0.7, 0.7, 0.7, 1.0]


def _safe(name):
    """ROS-style snake_case identifier; drops Fusion's ':1' instance suffix."""
    name = re.sub(r":\d+$", "", name)
    return re.sub(r"[^0-9a-zA-Z]+", "_", name).strip("_").lower() or "unnamed"


def _collect_bodies(occ):
    """Visible bodies of an occurrence, recursing into child occurrences whose light bulb is on."""
    out = [b for b in occ.bRepBodies if b.isVisible]
    for child in occ.childOccurrences:
        if child.isLightBulbOn:
            out += _collect_bodies(child)
    return out


def _top(occ):
    """fullPathName of the top-level ancestor occurrence."""
    return occ.fullPathName.split("+")[0]


def _cad_frame(link, occ):
    """Link frame = the occurrence's own coordinate system as placed in the CAD."""
    t = getattr(occ, "transform2", None)
    if t is None:
        return
    o, x, y, z = t.getAsCoordinateSystem()
    link.xyz = [o.x * CM, o.y * CM, o.z * CM]
    link.rpy = matrix_to_rpy(_rotation([x.x, x.y, x.z], [y.x, y.y, y.z], [z.x, z.y, z.z]))


def _rotation(x, y, z):
    """Rows-matrix with columns x, y, z made orthonormal and right-handed (mirrored/scaled occurrences)."""
    def norm(v):
        n = sum(a * a for a in v) ** 0.5 or 1.0
        return [a / n for a in v]

    def cross(a, b):
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    x = norm(x)
    z = norm(cross(x, y))  # right-handed z; a mirrored frame loses its flipped axis here
    y = cross(z, x)
    return [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]


def extract(design):
    """Returns (Robot, bodies: dict body_id -> BRepBody), with one link per top-level occurrence."""
    robot = Robot(name=_safe(design.rootComponent.name.split(" v")[0]))
    bodies, occ_to_link, used = {}, {}, set()

    def unique(n):
        base, i = n, 2
        while n in used:
            n, i = f"{base}_{i}", i + 1
        used.add(n)
        return n

    for occ in design.rootComponent.occurrences:
        if not occ.isLightBulbOn:
            continue
        occ_bodies = _collect_bodies(occ)
        if not occ_bodies:
            continue
        link = Link(unique(_safe(occ.name)))
        _cad_frame(link, occ)
        pp = occ.physicalProperties
        link.mass = pp.mass
        c = pp.centerOfMass
        link.com = [c.x * CM, c.y * CM, c.z * CM]
        ok, ixx, iyy, izz, ixy, iyz, ixz = pp.getXYZMomentsOfInertia()  # about the world origin, not the CoM
        origin = [ixx * KGCM2, iyy * KGCM2, izz * KGCM2, ixy * KGCM2, ixz * KGCM2, iyz * KGCM2]
        link.inertia = inertia_about_com(origin, link.mass, link.com)
        for i, b in enumerate(occ_bodies):
            bid = b.entityToken
            bodies[bid] = b
            rgba = _body_color(b)
            mname = "color_" + "".join(f"{round(x * 255):02x}" for x in rgba[:3]) + ("" if rgba[3] >= 0.999 else f"_a{round(rgba[3] * 100)}")
            robot.materials.setdefault(mname, rgba)
            link.visuals.append(Visual(bid, _safe(b.name), mname))
        robot.links.append(link)
        occ_to_link[occ.fullPathName] = link

    root = design.rootComponent
    # Subcomponent joints stay within one link; avoid Fusion's failing aggregate proxy creation.
    cands = []
    for j in itertools.chain(root.joints, root.asBuiltJoints):
        if j.isSuppressed or not j.occurrenceOne or not j.occurrenceTwo:
            continue
        a = occ_to_link.get(_top(j.occurrenceOne))
        b = occ_to_link.get(_top(j.occurrenceTwo))
        if a and b and a is not b:
            cands.append((j, a, b))

    # Fusion's one/two order is arbitrary: orient joints as a tree growing from the grounded link.
    ground = next((l for l in robot.links if l.name == "base_link"), None) or next(
        (occ_to_link[o.fullPathName] for o in design.rootComponent.occurrences
         if o.fullPathName in occ_to_link and getattr(o, "isGrounded", False)), None)
    reached = {(ground or robot.links[0]).name} if robot.links else set()
    pending, ordered = list(cands), []
    while pending:
        rest = []
        for c in pending:
            j, a, b = c
            if b.name in reached and a.name not in reached:
                ordered.append((j, a, b, False))
                reached.add(a.name)
            elif a.name in reached and b.name not in reached:
                ordered.append((j, b, a, True))
                reached.add(b.name)
            else:
                rest.append(c)
        if len(rest) == len(pending):
            island = next((c for c in rest if c[1].name not in reached and c[2].name not in reached), None)
            if island is None:
                break  # remaining joints all close loops
            ordered.append((island[0], island[1], island[2], False))  # disconnected sub-assembly
            reached.update((island[1].name, island[2].name))
            rest.remove(island)
        pending = rest

    def build(j, parent, child, flipped):
        # Use the joint origin on the child's side: Fusion's one/two geometries differ while the joint is not at its zero pose.
        names = ("geometryOrOriginTwo", "geometry", "geometryOrOriginOne") if flipped else \
                ("geometryOrOriginOne", "geometry", "geometryOrOriginTwo")
        g = next((x for x in (getattr(j, n, None) for n in names) if x is not None), None)
        o = g.origin if g is not None else None
        if o is None:  # fall back to the joint's own origin entity (e.g. a vertex or sketch point)
            for n in (("originTwo", "originOne") if flipped else ("originOne", "originTwo")):
                ent = getattr(j, n, None)
                o = getattr(getattr(ent, "geometry", None), "origin", None) or getattr(ent, "geometry", None)
                if o is not None and hasattr(o, "x"):
                    break
                o = None
        if o is None:  # no geometry from Fusion: use the child's CAD frame origin
            o = SimpleNamespace(x=child.xyz[0] / CM, y=child.xyz[1] / CM, z=child.xyz[2] / CM)
        joint = Joint(_safe(j.name), parent.name, child.name, origin=[o.x * CM, o.y * CM, o.z * CM])
        m = j.jointMotion
        jt = j.jointMotion.jointType
        J = adsk.fusion.JointTypes
        if jt == J.RevoluteJointType:
            v = m.rotationAxisVector
            joint.axis = [v.x, v.y, v.z]
            lim = m.rotationLimits
            if lim.isMinimumValueEnabled and lim.isMaximumValueEnabled:
                joint.type, joint.lower, joint.upper = "revolute", lim.minimumValue, lim.maximumValue
            else:
                joint.type = "continuous"
        elif jt == J.SliderJointType:
            v = m.slideDirectionVector
            joint.axis = [v.x, v.y, v.z]
            lim = m.slideLimits
            joint.type = "prismatic"
            if lim.isMinimumValueEnabled and lim.isMaximumValueEnabled:
                joint.lower, joint.upper = lim.minimumValue * CM, lim.maximumValue * CM
            else:  # unlimited slider: URDF prismatic needs finite limits
                joint.lower, joint.upper = -1.0, 1.0
        if flipped and joint.type != "fixed":
            joint.axis = [-x for x in joint.axis]
            if joint.type != "continuous":
                joint.lower, joint.upper = -joint.upper, -joint.lower
        return joint

    for j, child, parent, flipped in ordered:
        joint = build(j, parent, child, flipped)
        if joint.type != "fixed":  # fixed joints keep the link frame as placed in the CAD
            child.xyz = list(joint.origin)
        robot.joints.append(joint)
    # Joints closing a kinematic loop can't be part of the tree (URDF), so they are kept separately.
    for j, a, b in pending:
        robot.loop_joints.append(build(j, b, a, False))
    return robot, bodies


def _outward_indices(verts, idx, normals):
    """Swap triangle winding where it disagrees with Fusion's node normals (inverted faces render black)."""
    out = list(idx)
    for t in range(0, len(out) - 2, 3):
        i0, i1, i2 = out[t], out[t + 1], out[t + 2]
        a, b, c = (verts[3 * i:3 * i + 3] for i in (i0, i1, i2))
        u = [b[k] - a[k] for k in range(3)]
        w = [c[k] - a[k] for k in range(3)]
        n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]]
        ref = [sum(normals[3 * i + k] for i in (i0, i1, i2)) for k in range(3)]
        if sum(n[k] * ref[k] for k in range(3)) < 0:
            out[t + 1], out[t + 2] = i2, i1
    return out


def mesh_data(robot, bodies, progress=None):
    """link name -> [(Visual, verts_world_m flat, indices)]. progress(done, total) is called per body."""
    out = {}
    total = sum(len(l.visuals) for l in robot.links)
    done = 0
    for l in robot.links:
        for v in l.visuals:
            body = bodies.get(v.body_id)
            done += 1
            if progress:
                progress(done, total)
            if body is None:
                continue
            calc = body.meshManager.createMeshCalculator()
            calc.setQuality(adsk.fusion.TriangleMeshQualityOptions.NormalQualityTriangleMesh)
            m = calc.calculate()
            verts = [c * CM for c in m.nodeCoordinatesAsDouble]
            idx = _outward_indices(verts, list(m.nodeIndices), list(m.normalVectorsAsDouble))
            out.setdefault(l.name, []).append((v, verts, idx))
    return out
