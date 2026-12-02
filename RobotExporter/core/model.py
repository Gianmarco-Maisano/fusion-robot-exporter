"""Robot data model and pose math (pure Python, units: m, kg, rad)."""
import math
from dataclasses import dataclass, field, asdict

JOINT_TYPES = ("fixed", "revolute", "continuous", "prismatic")
# none: free joint (no drive). position: servo/spring toward `target` (stiffness + damping).
# velocity: motor toward `target` speed; with target 0 it is a passive damper (damping only).
CONTROL_TYPES = ("none", "position", "velocity")


@dataclass
class Visual:
    body_id: str
    name: str
    material: str = "default"


@dataclass
class Link:
    name: str
    xyz: list = field(default_factory=lambda: [0.0, 0.0, 0.0])  # world frame origin
    rpy: list = field(default_factory=lambda: [0.0, 0.0, 0.0])  # world frame orientation
    mass: float = 0.0
    collision: bool = True
    com: list = field(default_factory=lambda: [0.0, 0.0, 0.0])  # world
    inertia: list = field(default_factory=lambda: [0.0] * 6)  # ixx iyy izz ixy ixz iyz, world axes, about com
    visuals: list = field(default_factory=list)


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    type: str = "fixed"
    axis: list = field(default_factory=lambda: [0.0, 0.0, 1.0])  # world axes
    lower: float = 0.0
    upper: float = 0.0
    effort: float = 100.0
    velocity: float = 1.0
    damping: float = 0.0
    friction: float = 0.0
    friction_coef: float = 0.0  # PhysX joint friction coefficient (USD only, dimensionless)
    control: str = "none"  # see CONTROL_TYPES
    target: float = 0.0  # drive set point: position (m or rad) or velocity (m/s or rad/s)
    stiffness: float = 0.0  # position control only: N*m/rad (N/m for prismatic)
    origin: list = field(default_factory=lambda: [0.0, 0.0, 0.0])  # world, only used by loop joints


@dataclass
class Robot:
    name: str = "robot"
    links: list = field(default_factory=list)
    joints: list = field(default_factory=list)
    # Closed-chain joints that don't fit the spanning tree; `origin` is the world joint position.
    loop_joints: list = field(default_factory=list)
    materials: dict = field(default_factory=lambda: {"default": [0.7, 0.7, 0.7, 1.0]})

    def to_dict(self):
        return asdict(self)

    @staticmethod
    def from_dict(d):
        return Robot(
            name=d["name"],
            links=[Link(**{**l, "visuals": [Visual(**v) for v in l["visuals"]]}) for l in d["links"]],
            joints=[Joint(**j) for j in d["joints"]],
            loop_joints=[Joint(**j) for j in d.get("loop_joints", [])],
            materials=d["materials"],
        )

    def link(self, name):
        return next(l for l in self.links if l.name == name)

    def normalize(self):
        """Ensure a single root named base_link (REP-120); extra roots are attached by fixed joints."""
        children = {j.child for j in self.joints}
        roots = [l for l in self.links if l.name not in children]
        names = {l.name for l in self.links}
        existing = next((r for r in roots if r.name == "base_link"), None)
        if existing:  # reuse a link already named base_link as the root
            for r in roots:
                if r is not existing:
                    self.joints.append(Joint(f"{existing.name}_to_{r.name}", existing.name, r.name))
            return self
        base_free = "base_link" not in names
        # Attach roots to a new root link; never reuse an existing link (it may be a descendant -> cycle).
        if len(roots) > 1 or (roots and roots[0].name != "base_link" and base_free):
            name = "base_link" if base_free else "root_link"
            while name in names:
                name += "_"
            base = Link(name)
            self.links.insert(0, base)
            for r in roots:
                self.joints.append(Joint(f"{base.name}_to_{r.name}", base.name, r.name))
        return self

    def root(self):
        """The link that is not the child of any joint."""
        children = {j.child for j in self.joints}
        return next(l for l in self.links if l.name not in children)

    def validate(self):
        """Return a list of human-readable errors (empty when the model is exportable)."""
        errs = []
        names = [l.name for l in self.links]
        if len(set(names)) != len(names):
            errs.append("Duplicate link names")
        jn = [j.name for j in self.joints]
        if len(set(jn)) != len(jn):
            errs.append("Duplicate joint names")
        seen = set()
        for j in self.joints:
            if j.parent not in names or j.child not in names:
                errs.append(f"Joint {j.name}: unknown link")
            if j.child in seen:
                errs.append(f"Link {j.child} has multiple parent joints")
            seen.add(j.child)
        for j in self.loop_joints:
            if j.parent not in names or j.child not in names:
                errs.append(f"Loop joint {j.name}: unknown link")
        for l in self.links:  # cycle check
            cur, hops = l.name, 0
            while True:
                pj = next((j for j in self.joints if j.child == cur), None)
                if pj is None:
                    break
                cur, hops = pj.parent, hops + 1
                if hops > len(self.links):
                    errs.append(f"Cycle at link {l.name}")
                    break
        for j in self.joints + self.loop_joints:
            if j.control not in CONTROL_TYPES:
                errs.append(f"Joint {j.name}: unknown control {j.control}")
            if j.stiffness < 0 or j.damping < 0 or j.friction_coef < 0:
                errs.append(f"Joint {j.name}: stiffness, damping and friction coefficient must be >= 0")
        for v in (v for l in self.links for v in l.visuals):
            if v.material not in self.materials:
                errs.append(f"Unknown material {v.material}")
        return errs


# ---- pose math: R = Rz(y) Ry(p) Rx(r), matrices are 3x3 row lists ----
def rpy_to_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def matrix_to_rpy(m):
    """Inverse of rpy_to_matrix; at gimbal lock (|pitch| = 90 deg) yaw is set to 0."""
    sp = -m[2][0]
    p = math.asin(max(-1.0, min(1.0, sp)))
    if abs(sp) < 0.999999:
        return [math.atan2(m[2][1], m[2][2]), p, math.atan2(m[1][0], m[0][0])]
    return [math.atan2(-m[1][2], m[1][1]), p, 0.0]


def transpose(m):
    return [[m[j][i] for j in range(3)] for i in range(3)]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat_vec(m, v):
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def world_to_local(link, p):
    """World point -> link frame."""
    return mat_vec(transpose(rpy_to_matrix(link.rpy)), sub(p, link.xyz))


def relative_pose(parent, child):
    """Child frame expressed in parent frame -> (xyz, rpy)."""
    rp = transpose(rpy_to_matrix(parent.rpy))
    return mat_vec(rp, sub(child.xyz, parent.xyz)), matrix_to_rpy(mat_mul(rp, rpy_to_matrix(child.rpy)))


def inertia_about_com(i6, mass, c):
    """Shift a world-origin inertia tensor [ixx,iyy,izz,ixy,ixz,iyz] to the center of mass c (parallel-axis theorem)."""
    x, y, z = c
    return [i6[0] - mass * (y * y + z * z), i6[1] - mass * (x * x + z * z), i6[2] - mass * (x * x + y * y),
            i6[3] + mass * x * y, i6[4] + mass * x * z, i6[5] + mass * y * z]


def link_inertial(link):
    """(com in link frame, [ixx,iyy,izz,ixy,ixz,iyz] in link-frame axes)."""
    rt = transpose(rpy_to_matrix(link.rpy))
    ixx, iyy, izz, ixy, ixz, iyz = link.inertia
    i = [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]
    o = mat_mul(mat_mul(rt, i), transpose(rt))
    return world_to_local(link, link.com), [o[0][0], o[1][1], o[2][2], o[0][1], o[0][2], o[1][2]]


def joint_axis_local(robot, joint):
    """Joint axis (stored in world axes) expressed in the child link frame."""
    return mat_vec(transpose(rpy_to_matrix(robot.link(joint.child).rpy)), joint.axis)
