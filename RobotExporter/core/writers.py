"""URDF / USDA / STL / DAE writers.

Mesh data is a dict ``link_name -> list of (visual, verts_world, indices)``, where ``verts_world``
is a flat list of world-frame coordinates (metres). Writers convert it to each link's local frame.
All outputs use SI units (m, kg, rad).
"""
import math
import os
import pathlib
import re
import xml.etree.ElementTree as ET
from xml.sax.saxutils import quoteattr

from .model import (world_to_local, relative_pose, link_inertial, joint_axis_local,
                    rpy_to_matrix, transpose, mat_mul)


def _f(vals):
    """Format numbers as a space-separated string with up to 9 significant digits."""
    return " ".join(f"{v:.9g}" for v in vals)


def _local_verts(link, verts):
    """Convert a flat world-frame vertex list into a list of link-frame points."""
    return [world_to_local(link, verts[i:i + 3]) for i in range(0, len(verts), 3)]


def write_stl(path, link, parts):
    """Write all bodies of a link as a single ASCII STL in the link frame."""
    with open(path, "w") as f:
        f.write(f"solid {link.name}\n")
        for _, verts, idx in parts:
            pts = _local_verts(link, verts)
            for t in range(0, len(idx), 3):
                a, b, c = (pts[idx[t + k]] for k in range(3))
                u = [b[i] - a[i] for i in range(3)]
                v = [c[i] - a[i] for i in range(3)]
                n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
                ln = math.sqrt(sum(x * x for x in n)) or 1.0
                f.write(f"facet normal {_f([x / ln for x in n])}\n outer loop\n")
                for p in (a, b, c):
                    f.write(f"  vertex {_f(p)}\n")
                f.write(" endloop\nendfacet\n")
        f.write(f"endsolid {link.name}\n")


def write_dae(path, link, parts, materials):
    """Write a single COLLADA file per link, keeping one material per body."""
    used = sorted({v.material for v, _, _ in parts})
    out = ['<?xml version="1.0" encoding="utf-8"?>',
           '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">',
           '<asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>',
           "<library_effects>"]
    for m in used:
        out.append(f'<effect id="{m}-fx"><profile_COMMON><technique sid="common"><phong>'
                   f'<emission><color>0 0 0 1</color></emission><ambient><color>{_f(materials[m])}</color></ambient>'
                   f'<diffuse><color>{_f(materials[m])}</color></diffuse><specular><color>0.2 0.2 0.2 1</color></specular>'
                   f'<shininess><float>20</float></shininess></phong></technique></profile_COMMON></effect>')
    out.append("</library_effects><library_materials>")
    for m in used:
        out.append(f'<material id="{m}" name="{m}"><instance_effect url="#{m}-fx"/></material>')
    out.append("</library_materials><library_geometries>")
    for i, (vis, verts, idx) in enumerate(parts):
        pts = _local_verts(link, verts)
        flat, nrm = [], []
        for t in range(0, len(idx) - 2, 3):  # flat-shaded, unrolled triangles so every vertex has a normal
            a, b, c = (pts[idx[t + k]] for k in range(3))
            u = [b[q] - a[q] for q in range(3)]
            v = [c[q] - a[q] for q in range(3)]
            n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
            ln = math.sqrt(sum(x * x for x in n)) or 1.0
            for p in (a, b, c):
                flat += p
                nrm += [x / ln for x in n]
        cnt = len(flat) // 3
        seq = " ".join(map(str, range(cnt)))
        out.append(
            f'<geometry id="g{i}"><mesh><source id="g{i}-pos"><float_array id="g{i}-arr" count="{len(flat)}">{_f(flat)}</float_array>'
            f'<technique_common><accessor source="#g{i}-arr" count="{cnt}" stride="3">'
            f'<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>'
            f'<source id="g{i}-nrm"><float_array id="g{i}-narr" count="{len(nrm)}">{_f(nrm)}</float_array>'
            f'<technique_common><accessor source="#g{i}-narr" count="{cnt}" stride="3">'
            f'<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>'
            f'<vertices id="g{i}-v"><input semantic="POSITION" source="#g{i}-pos"/></vertices>'
            f'<triangles material="{vis.material}" count="{cnt // 3}"><input semantic="VERTEX" source="#g{i}-v" offset="0"/>'
            f'<input semantic="NORMAL" source="#g{i}-nrm" offset="0"/>'
            f'<p>{seq}</p></triangles></mesh></geometry>')
    out.append('</library_geometries><library_visual_scenes><visual_scene id="S">')
    for i, (vis, _, _) in enumerate(parts):
        out.append(f'<node id="n{i}" name="{vis.name}"><instance_geometry url="#g{i}"><bind_material><technique_common>'
                   f'<instance_material symbol="{vis.material}" target="#{vis.material}"/></technique_common></bind_material></instance_geometry></node>')
    out.append('</visual_scene></library_visual_scenes><scene><instance_visual_scene url="#S"/></scene></COLLADA>')
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(out))
    ET.parse(path)  # raises if the DAE is not well-formed XML


def _write_package_files(robot, folder):
    """Emit a minimal ament_cmake package (package.xml + CMakeLists.txt) so the output is a ROS 2 package."""
    n = robot.name
    with open(os.path.join(folder, "package.xml"), "w", encoding="utf-8") as f:
        f.write(f'<?xml version="1.0"?>\n<package format="3">\n  <name>{n}</name>\n  <version>0.1.0</version>\n'
                f'  <description>{n} robot description</description>\n  <maintainer email="user@example.com">user</maintainer>\n'
                '  <license>BSD-3-Clause</license>\n  <buildtool_depend>ament_cmake</buildtool_depend>\n'
                '  <export><build_type>ament_cmake</build_type></export>\n</package>\n')
    with open(os.path.join(folder, "CMakeLists.txt"), "w", encoding="utf-8") as f:
        f.write(f'cmake_minimum_required(VERSION 3.8)\nproject({n})\nfind_package(ament_cmake REQUIRED)\n'
                f'install(DIRECTORY urdf meshes DESTINATION share/${{PROJECT_NAME}})\nament_package()\n')


def write_urdf(robot, meshes, folder, mesh_format="dae", uri_mode="package"):
    """uri_mode: 'package' (ROS package layout, package://), 'relative' (meshes/x), 'absolute' (file:///).
    Writes meshes under <folder>/meshes; URDF goes to <folder>/urdf/ in package mode, else <folder>/."""
    mdir = os.path.join(folder, "meshes")
    os.makedirs(mdir, exist_ok=True)
    udir = os.path.join(folder, "urdf") if uri_mode == "package" else folder
    os.makedirs(udir, exist_ok=True)
    if uri_mode == "package":
        _write_package_files(robot, folder)

    def uri(fn):
        if uri_mode == "package":
            return f"package://{robot.name}/meshes/{fn}"
        if uri_mode == "absolute":
            return pathlib.Path(mdir).resolve().joinpath(fn).as_uri()
        return f"meshes/{fn}"
    x = [f'<?xml version="1.0"?>', f"<robot name={quoteattr(robot.name)}>"]
    for name, rgba in robot.materials.items():
        x.append(f'  <material name={quoteattr(name)}><color rgba="{_f(rgba)}"/></material>')
    for l in robot.links:
        x.append(f"  <link name={quoteattr(l.name)}>")
        if l.mass > 0:
            com, i = link_inertial(l)
            x.append(f'    <inertial><origin xyz="{_f(com)}" rpy="0 0 0"/><mass value="{l.mass:.9g}"/>'
                     f'<inertia ixx="{i[0]:.9g}" iyy="{i[1]:.9g}" izz="{i[2]:.9g}" ixy="{i[3]:.9g}" ixz="{i[4]:.9g}" iyz="{i[5]:.9g}"/></inertial>')
        parts = meshes.get(l.name, [])
        if parts:  # one visual mesh per link
            fn = f"{l.name}.{mesh_format}"
            mxml = ""
            if mesh_format == "dae":  # DAE carries per-body materials
                write_dae(os.path.join(mdir, fn), l, parts, robot.materials)
            else:  # STL has no color: use the first body's material
                write_stl(os.path.join(mdir, fn), l, parts)
                m = parts[0][0].material
                mxml = f'<material name={quoteattr(m)}><color rgba="{_f(robot.materials[m])}"/></material>'
            x.append(f'    <visual name={quoteattr(l.name)}><origin xyz="0 0 0" rpy="0 0 0"/>'
                     f'<geometry><mesh filename="{uri(fn)}"/></geometry>{mxml}</visual>')
        if parts:  # single combined mesh for collision
            cfn = f"{l.name}_collision.stl"
            write_stl(os.path.join(mdir, cfn), l, parts)
            cxml = f'<collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="{uri(cfn)}"/></geometry></collision>'
            x.append(f'    {cxml}' if l.collision else f'    <!-- {cxml} -->')
        x.append("  </link>")
    for j in robot.joints:
        xyz, rpy = relative_pose(robot.link(j.parent), robot.link(j.child))
        x.append(f"  <joint name={quoteattr(j.name)} type={quoteattr(j.type)}>")
        x.append(f'    <origin xyz="{_f(xyz)}" rpy="{_f(rpy)}"/><parent link={quoteattr(j.parent)}/><child link={quoteattr(j.child)}/>')
        if j.type != "fixed":
            x.append(f'    <axis xyz="{_f(joint_axis_local(robot, j))}"/>')
            x.append(f'    <dynamics damping="{j.damping:.9g}" friction="{j.friction:.9g}"/>')
            lim = f'lower="{j.lower:.9g}" upper="{j.upper:.9g}" ' if j.type in ("revolute", "prismatic") else ""
            x.append(f'    <limit {lim}effort="{j.effort:.9g}" velocity="{j.velocity:.9g}"/>')
        x.append("  </joint>")
    for j in robot.loop_joints:  # URDF is a tree: loop-closing joints can only be documented
        x.append(f"  <!-- loop closure (not supported by URDF): {j.type} joint {j.name}, parent={j.parent}, child={j.child}, "
                 f"origin={_f(j.origin)}, axis={_f(j.axis)}, lower={j.lower:.9g}, upper={j.upper:.9g} -->")
    x.append("</robot>")
    path = os.path.join(udir, f"{robot.name}.urdf")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(x))
    return path


def _matrix4(link):
    """Return (3x4 rotation rows, translation) of a link's world pose."""
    r = rpy_to_matrix(link.rpy)
    rows = [[r[i][0], r[i][1], r[i][2], 0] for i in range(3)]
    return rows, link.xyz


def _quat(m):
    """Rotation matrix -> quaternion [w, x, y, z]."""
    t = m[0][0] + m[1][1] + m[2][2]
    if t > 0:
        s = math.sqrt(t + 1) * 2
        return [s / 4, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s]
    i = max(range(3), key=lambda k: m[k][k])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(m[i][i] - m[j][j] - m[k][k] + 1) * 2
    q = [0.0] * 4
    q[0] = (m[k][j] - m[j][k]) / s
    q[i + 1] = s / 4
    q[j + 1] = (m[j][i] + m[i][j]) / s
    q[k + 1] = (m[k][i] + m[i][k]) / s
    return q


def _joint_frame(axis):
    """Rotation matrix whose X column is `axis` (USD joints rotate about the local X/Y/Z of this frame)."""
    n = math.sqrt(sum(v * v for v in axis)) or 1.0
    ax = [v / n for v in axis]
    ref = [0, 0, 1] if abs(ax[2]) < .9 else [1, 0, 0]
    y = [ax[1] * ref[2] - ax[2] * ref[1], ax[2] * ref[0] - ax[0] * ref[2], ax[0] * ref[1] - ax[1] * ref[0]]
    ny = math.sqrt(sum(v * v for v in y))
    y = [v / ny for v in y]
    z = [ax[1] * y[2] - ax[2] * y[1], ax[2] * y[0] - ax[0] * y[2], ax[0] * y[1] - ax[1] * y[0]]
    return transpose([ax, y, z])


def _principal_inertia(i6):
    """Jacobi eigen-decomposition of [ixx,iyy,izz,ixy,ixz,iyz] -> (diagonal, rotation matrix with principal axes as columns)."""
    a = [[i6[0], i6[3], i6[4]], [i6[3], i6[1], i6[5]], [i6[4], i6[5], i6[2]]]
    v = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
    for _ in range(50):
        p, q = max(((0, 1), (0, 2), (1, 2)), key=lambda t: abs(a[t[0]][t[1]]))
        if abs(a[p][q]) < 1e-18:
            break
        th = 0.5 * math.atan2(2 * a[p][q], a[q][q] - a[p][p])
        c, s = math.cos(th), math.sin(th)
        g = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
        g[p][p] = g[q][q] = c
        g[p][q], g[q][p] = s, -s
        a = mat_mul(mat_mul(transpose(g), a), g)
        v = mat_mul(v, g)
    d = [a[0][0], a[1][1], a[2][2]]
    if sum(v[r][0] * (v[(r + 1) % 3][1] * v[(r + 2) % 3][2] - v[(r + 2) % 3][1] * v[(r + 1) % 3][2]) for r in range(3)) < 0:
        v = [[row[0], row[1], -row[2]] for row in v]  # keep it a proper rotation
    return d, v


def _ident(name):
    """Valid USD prim name."""
    s = re.sub(r"\W", "_", str(name))
    return s if s and not s[0].isdigit() else "_" + s


def _drive(j):
    """(applied API schemas, attribute lines) for a joint's drive and friction; empty for fixed joints."""
    schemas, attrs = [], []
    if j.type == "fixed":
        return schemas, attrs
    if j.friction_coef > 0:  # PhysX joint friction is a dimensionless coefficient, not a torque
        schemas.append("PhysxJointAPI")
        attrs.append(f"float physxJoint:jointFriction = {j.friction_coef:.9g}")
    if j.control != "none":
        axis = "linear" if j.type == "prismatic" else "angular"
        s = 180 / math.pi if axis == "angular" else 1  # USD angular drives use degrees (stiffness/damping per degree)
        pre = f"drive:{axis}:physics:"
        pos = j.control == "position"
        attrs += [
            f'uniform token {pre}type = "force"',
            f"float {pre}maxForce = {j.effort:.9g}",
            f"float {pre}stiffness = {(j.stiffness / s if pos else 0):.9g}",
            f"float {pre}damping = {j.damping / s:.9g}",
            f"float {pre}targetPosition = {(j.target * s if pos else 0):.9g}",
            f"float {pre}targetVelocity = {(0 if pos else j.target * s):.9g}",
        ]
        schemas.append(f"PhysicsDriveAPI:{axis}")
    return schemas, attrs


def _schemas_decl(schemas):
    return f' (prepend apiSchemas = [{", ".join(chr(34) + s + chr(34) for s in schemas)}])' if schemas else ""


def write_usd(robot, meshes, folder, fix_base=False, physics_scene=True, parent_relative=False):
    """Write <folder>/<robot>.usda using UsdPhysics (importable in Isaac Sim).

    Layout: one Xform per link, nested along the joint tree; each joint is a child of its child link.
    Loop-closing joints are written at the robot level and excluded from the articulation.
    fix_base pins the root link to the world; otherwise the base is free (falls under gravity).
    physics_scene adds a PhysicsScene prim with standard gravity.
    parent_relative writes each link's transform relative to its parent link (so moving a link moves its
    children too); by default transforms are world-space and each link resets the xform stack.
    Joints with a control mode other than "none" get a PhysicsDriveAPI (position servo or velocity motor/damper).
    """
    if not robot.links:
        raise ValueError("No links to export")
    os.makedirs(folder, exist_ok=True)
    rn = _ident(robot.name)
    root = f"/{rn}"
    taken, uid = {"physics_scene", "root_fixed"}, {}

    def U(kind, name):  # unique, valid prim name for a link / joint / material (all share one namespace under the robot prim)
        if (kind, name) not in uid:
            base = _ident(name)
            n, i = base, 2
            while n in taken:
                n, i = f"{base}_{i}", i + 1
            taken.add(n)
            uid[(kind, name)] = n
        return uid[(kind, name)]
    mat = lambda m: U("mat", "mat_" + m)
    o = ['#usda 1.0', '(\n    defaultPrim = "%s"\n    metersPerUnit = 1\n    kilogramsPerUnit = 1\n    upAxis = "Z"\n)' % rn,
         f'def Xform "{rn}"\n{{']
    if physics_scene:
        o.append('  def PhysicsScene "physics_scene"\n  {\n    vector3f physics:gravityDirection = (0, 0, -1)\n    float physics:gravityMagnitude = 9.81\n  }')
    for name, rgba in robot.materials.items():
        mn = mat(name)
        o.append(f'  def Material "{mn}"\n  {{\n    token outputs:surface.connect = <{root}/{mn}/s.outputs:surface>\n'
                 f'    def Shader "s"\n    {{\n      uniform token info:id = "UsdPreviewSurface"\n'
                 f'      color3f inputs:diffuseColor = ({_f(rgba[:3]).replace(" ", ", ")})\n'
                 f'      float inputs:opacity = {rgba[3]}\n      token outputs:surface\n    }}\n  }}')
    root_link = robot.root().name
    kids = {}
    for j in robot.joints:
        kids.setdefault(j.parent, []).append(j)
    paths = {}
    in_c = lambda v: ", ".join(f"{x:.9g}" for x in v)

    def emit_link(l, parent_path, ind, parent_joint):
        """Recursively emit a link prim (meshes, mass properties) followed by its parent joint and child links."""
        pad = " " * ind
        path = f"{parent_path}/{U('link', l.name)}"
        paths[l.name] = path
        if parent_relative and parent_joint is not None:
            xyz, rpy = relative_pose(robot.link(parent_joint.parent), l)
        else:
            xyz, rpy = l.xyz, l.rpy
        q = _quat(rpy_to_matrix(rpy))
        schemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"] + (["PhysicsArticulationRootAPI"] if parent_joint is None else [])
        o.append(f'{pad}def Xform "{U("link", l.name)}" (prepend apiSchemas = [{", ".join(chr(34) + s + chr(34) for s in schemas)}])\n{pad}{{')
        o.append(f'{pad}  double3 xformOp:translate = ({in_c(xyz)})')
        o.append(f'{pad}  quatf xformOp:orient = ({in_c(q)})')
        order = '"xformOp:translate", "xformOp:orient"'
        if not parent_relative:  # world-space poses: stop nested rigid bodies from inheriting the parent transform
            order = '"!resetXformStack!", ' + order
        o.append(f'{pad}  uniform token[] xformOpOrder = [{order}]')
        if l.mass > 0:
            com, i = link_inertial(l)
            d, pa = _principal_inertia(i)
            o.append(f'{pad}  float physics:mass = {l.mass:.9g}\n{pad}  point3f physics:centerOfMass = ({in_c(com)})')
            o.append(f'{pad}  float3 physics:diagonalInertia = ({in_c(d)})')
            o.append(f'{pad}  quatf physics:principalAxes = ({in_c(_quat(pa))})')
        elif not (l.collision and meshes.get(l.name)):  # PhysX rejects a body with neither mass nor collider
            o.append(f'{pad}  float physics:mass = 0.001\n{pad}  float3 physics:diagonalInertia = (1e-6, 1e-6, 1e-6)')
        for k, (vis, verts, idx) in enumerate(meshes.get(l.name, [])):
            pts = _local_verts(l, verts)
            mname = _ident(f"{vis.name}_{k}")
            lo = [min(p[a] for p in pts) for a in range(3)] if pts else [0, 0, 0]
            hi = [max(p[a] for p in pts) for a in range(3)] if pts else [0, 0, 0]
            if l.collision:
                o.append(f'{pad}  def Mesh "{mname}" (prepend apiSchemas = ["MaterialBindingAPI", "PhysicsCollisionAPI", "PhysicsMeshCollisionAPI"])\n{pad}  {{')
                o.append(f'{pad}    uniform token physics:approximation = "convexHull"')
            else:
                o.append(f'{pad}  def Mesh "{mname}" (prepend apiSchemas = ["MaterialBindingAPI"])\n{pad}  {{')
            o.append(f'{pad}    float3[] extent = [({in_c(lo)}), ({in_c(hi)})]')  # renderers cull meshes without a bounding box
            o.append(f'{pad}    point3f[] points = [{", ".join("(" + in_c(p) + ")" for p in pts)}]')
            o.append(f'{pad}    int[] faceVertexCounts = [{", ".join(["3"] * (len(idx) // 3))}]')
            o.append(f'{pad}    int[] faceVertexIndices = [{", ".join(map(str, idx))}]')
            o.append(f'{pad}    uniform token orientation = "rightHanded"')
            o.append(f'{pad}    uniform bool doubleSided = 1')
            o.append(f'{pad}    rel material:binding = <{root}/{mat(vis.material)}>')
            o.append(f'{pad}    uniform token subdivisionScheme = "none"\n{pad}  }}')
        if parent_joint is not None:  # joint lives under its child link
            p = robot.link(parent_joint.parent)
            xyz, rpy = relative_pose(p, l)
            r_rel = rpy_to_matrix(rpy)
            j = parent_joint
            rj = _joint_frame(joint_axis_local(robot, j)) if j.type != "fixed" else [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
            typ = {"fixed": "PhysicsFixedJoint", "revolute": "PhysicsRevoluteJoint",
                   "continuous": "PhysicsRevoluteJoint", "prismatic": "PhysicsPrismaticJoint"}[j.type]
            schemas, drive = _drive(j)
            o.append(f'{pad}  def {typ} "{U("joint", j.name)}"' + _schemas_decl(schemas) + f'\n{pad}  {{')
            o.append(f'{pad}    rel physics:body0 = <{paths[p.name]}>\n{pad}    rel physics:body1 = <{path}>')
            o.append(f'{pad}    point3f physics:localPos0 = ({in_c(xyz)})\n{pad}    point3f physics:localPos1 = (0, 0, 0)')
            o.append(f'{pad}    quatf physics:localRot0 = ({in_c(_quat(mat_mul(r_rel, rj)))})\n{pad}    quatf physics:localRot1 = ({in_c(_quat(rj))})')
            if j.type != "fixed":
                o.append(f'{pad}    uniform token physics:axis = "X"')
                if j.type in ("revolute", "prismatic"):
                    s = 180 / math.pi if j.type == "revolute" else 1
                    o.append(f'{pad}    float physics:lowerLimit = {j.lower * s:.9g}\n{pad}    float physics:upperLimit = {j.upper * s:.9g}')
            o.extend(f"{pad}    {line}" for line in drive)
            o.append(f'{pad}  }}')
        for cj in kids.get(l.name, []):
            emit_link(robot.link(cj.child), path, ind + 2, cj)
        o.append(f"{pad}}}")

    emit_link(robot.root(), root, 2, None)
    if fix_base:  # pin the root link to the world
        o.append(f'  def PhysicsFixedJoint "root_fixed"\n  {{\n    rel physics:body1 = <{paths[root_link]}>\n'
                 f'    point3f physics:localPos0 = ({in_c(robot.root().xyz)})\n'
                 f'    quatf physics:localRot0 = ({in_c(_quat(rpy_to_matrix(robot.root().rpy)))})\n'
                 f'    point3f physics:localPos1 = (0, 0, 0)\n    quatf physics:localRot1 = (1, 0, 0, 0)\n  }}')
    for j in robot.loop_joints:
        p, c = robot.link(j.parent), robot.link(j.child)
        rj = _joint_frame(j.axis)  # joint frame in world, X = joint axis
        typ = {"fixed": "PhysicsFixedJoint", "revolute": "PhysicsRevoluteJoint",
               "continuous": "PhysicsRevoluteJoint", "prismatic": "PhysicsPrismaticJoint"}[j.type]
        schemas, drive = _drive(j)
        o.append(f'  def {typ} "{U("joint", j.name)}"' + _schemas_decl(schemas) + '\n  {')
        o.append(f'    rel physics:body0 = <{paths[p.name]}>\n    rel physics:body1 = <{paths[c.name]}>')
        o.append(f'    point3f physics:localPos0 = ({in_c(world_to_local(p, j.origin))})')
        o.append(f'    point3f physics:localPos1 = ({in_c(world_to_local(c, j.origin))})')
        o.append(f'    quatf physics:localRot0 = ({in_c(_quat(mat_mul(transpose(rpy_to_matrix(p.rpy)), rj)))})')
        o.append(f'    quatf physics:localRot1 = ({in_c(_quat(mat_mul(transpose(rpy_to_matrix(c.rpy)), rj)))})')
        o.append('    bool physics:excludeFromArticulation = 1')  # closes a loop: kept out of the articulation tree
        if j.type != "fixed":
            o.append('    uniform token physics:axis = "X"')
            if j.type in ("revolute", "prismatic"):
                s = 180 / math.pi if j.type == "revolute" else 1
                o.append(f'    float physics:lowerLimit = {j.lower * s:.9g}\n    float physics:upperLimit = {j.upper * s:.9g}')
        o.extend(f"    {line}" for line in drive)
        o.append('  }')
    o.append("}")
    path = os.path.join(folder, f"{rn}.usda")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(o))
    return path
