# Robot Exporter for Autodesk Fusion

A Fusion add-in that turns a CAD assembly into a simulation-ready robot description. It extracts links, joints, masses, inertias and colors from your design, lets you review and edit them in a visual palette, and exports to **URDF** (with DAE or STL meshes) or **USD** (for NVIDIA Isaac Sim).

![Robot Exporter palette showing a four-bar linkage: link/joint tree, joint properties and 3D frame preview](docs/images/palette-tree.png)

> **Note:** this project was vibe-coded with AI assistance. It grew out of a lot of time spent hand-editing URDF files, which is tedious and frustrating, and the goal was to automate that work. It is tested on the author's own robots and on the bundled example, not on every possible design, so review the exported files before relying on them and please report any issues you find.

*The palette with the bundled four-bar example loaded: kinematic tree on the left, properties and 3D frame preview on the right.*

## Highlights

- **Regular joints and as-built joints** – both Fusion joint families are read (`Joint` and `As-built Joint`), so assemblies built either way export correctly.
- **Closed kinematic chains, including in USD** – loop-closing joints are detected automatically and written as real physics joints in USD (excluded from the articulation tree so PhysX accepts them). URDF cannot express loops, so there they are documented in a comment.
- **Colors preserved** – each body's appearance color is read from Fusion and exported as a material: per-body colors inside a single DAE, `UsdPreviewSurface` materials in USD, and named `<material>` colors in URDF. Colors can be edited in the palette, and STL (which has no color data) falls back to the first body's material.
- **One mesh per link** – a single DAE (with per-body colors) or STL per link, not one file per body.
- **Edit before you export** – fix masses, inertias, frame orientation and joint limits in the palette, then save your edits and restore them later.

## Features

- **Automatic extraction** – one link per top-level occurrence, with mass, center of mass, inertia tensor, per-body colors and meshes taken from the design.
- **Joints from Fusion** – revolute, continuous, slider (prismatic) and rigid joints, from both regular and as-built joints, including limits. The tree is oriented from the grounded component.
- **Closed kinematic chains** – joints that close a loop are kept separately and shown in the tree as dashed *(loop)* joints with a dotted *↻ link* reference. They are written as `excludeFromArticulation` physics joints in USD and as an XML comment in URDF.
- **Interactive editor** – a link/joint tree (drag to re-parent), a 3D view of the frames, and a property panel for every item. Undo/redo is supported.
- **Multi-selection editing** – Ctrl+click several links to edit mass, inertia, position, rotation, center of mass or joint parameters at once. Values shared by all selected items are shown; differing ones are left blank (*mixed*) and typing overwrites them. A frame-offset tool applies a relative translation/rotation to every selected link.

  ![Multi-selection of three links: shared mass and inertia are shown, differing positions read "mixed"](docs/images/palette-multi-select.png)
- **Display units** – switch between m / cm / mm and rad / deg in the UI. Exported files always use SI units (m, kg, rad).
- **Save / Open** – store your edits (for example, corrected frame orientations) in a `.json` file and restore them later, even after the design changes.
- **Clear** – reset the palette and import again without restarting the add-in.
- **Validation** – duplicate names, unknown links, multiple parents, cycles and missing materials are reported before export.

## Export formats

| Format | Output | Notes |
|---|---|---|
| URDF + DAE | `urdf/<robot>.urdf`, `meshes/<link>.dae` | One mesh per link, colors preserved per body. |
| URDF + STL | `urdf/<robot>.urdf`, `meshes/<link>.stl` | One mesh per link, no color (first body's material is used). |
| USD (`.usda`) | `<robot>.usda` | Single self-contained file with UsdPhysics rigid bodies, articulation, joints, collision and materials. |

For URDF, every link also gets a combined `<link>_collision.stl`. Mesh paths can be written as `package://` (a minimal ROS 2 `ament_cmake` package is generated), relative, or absolute `file:///` URIs.

For USD:

- Links are nested rigid bodies with `PhysicsMassAPI` (mass, center of mass, diagonalized inertia).
- The articulation root is placed on the root link.
- A `PhysicsScene` with standard gravity is included.
- The **fixed base** option pins the root link to the world; by default the base is free and falls under gravity.
- The **parent-relative transforms** option writes each link's transform relative to its parent, so moving a link in Isaac Sim also moves its children. By default transforms are world-space.
- Joints can carry a drive via **Control**: `none` (free joint), `position` (servo/spring toward **Target** with **Stiffness** and **Damp**), or `velocity` (motor toward a target speed; with Target 0 it is a passive damper using Damp only). **Effort** is the drive force limit. **Friction coef.** (non-negative) writes PhysX `jointFriction`, a dimensionless coefficient, so it is not the same unit as URDF `friction`. Drives and friction are USD-only; URDF output is unchanged.
- Link inertias are shifted from the origin tensor Fusion reports to the center of mass (parallel-axis theorem), so the exported values are about the CoM as USD expects.

## Worked example: a four-bar linkage

The repository includes a small closed-chain robot, built without Fusion, so you can see the output before trying your own design:

```
python examples/generate_example.py
```

The model has a base, a crank, a coupler and a rocker. Three joints form the spanning tree; the fourth (`loop_joint`, between coupler and rocker) closes the loop.

**USD** ([examples/four_bar/four_bar.usda](examples/four_bar/four_bar.usda)) – the tree joints are nested under their child links and the loop joint is a top-level physics joint kept out of the articulation:

```usda
def PhysicsRevoluteJoint "loop_joint"
{
    rel physics:body0 = </four_bar/base_link/crank/coupler>
    rel physics:body1 = </four_bar/base_link/rocker>
    bool physics:excludeFromArticulation = 1
    ...
}
```

**URDF** ([examples/four_bar_urdf/urdf/four_bar.urdf](examples/four_bar_urdf/urdf/four_bar.urdf)) – only the three tree joints are emitted, and the loop is recorded for reference:

```xml
<!-- loop closure (not supported by URDF): revolute joint loop_joint, parent=coupler, child=rocker, origin=0.4 0 0.2, axis=0 1 0, ... -->
```

### Typical workflows

| Goal | Steps |
|---|---|
| Simulate in Isaac Sim | Choose **USD**, export, then open the `.usda` (*File → Open*) or drag it into the stage. Leave **fixed base** off for a floating robot, or tick it for a manipulator bolted to the ground. |
| Use in ROS 2 | Choose **URDF + DAE** with `package://` paths, export into your workspace's `src` folder, then `colcon build` and load `urdf/<robot>.urdf` in RViz or `robot_state_publisher`. |
| CAD frames are rotated differently from what you need | Select all links, open **Frame offset**, apply a rotation (in link or world axes), check the 3D view, then export. **Save** the result so you can reapply it after the design changes. |
| Values in the wrong unit | Switch the length/angle selectors in the toolbar (m/cm/mm, rad/deg). Only the display changes; exports always use m and rad. |
| Start over without restarting the add-in | Click **Clear**, then **Load** again. |

## Requirements

- Autodesk Fusion (Windows or macOS).
- Optional for USD: NVIDIA Isaac Sim to simulate the result.

No third-party Python packages are needed to run the add-in.

## Installation

1. Copy the [RobotExporter](RobotExporter) folder into the Fusion add-ins directory:
   - Windows: `%APPDATA%\Autodesk\Autodesk Fusion 360\API\AddIns`
   - macOS: `~/Library/Application Support/Autodesk/Autodesk Fusion 360/API/AddIns`
2. In Fusion, open **Utilities → Add-Ins → Scripts and Add-Ins** (`Shift+S`), select the **Add-Ins** tab, choose *RobotExporter* and click **Run**.
3. Open the palette from **Utilities → Add-Ins → Robot Exporter**.

## Preparing your design

Robot Exporter is not a substitute for a well-structured Fusion design. It reads the structure you give it: each top-level occurrence becomes a link, and Fusion joints define the kinematics. The better the assembly is organized, the less you have to fix in the palette.

If a project was not set up this way from the start, the approach the author uses is:

1. **Break the link** of the components that need regrouping (right-click the component → *Break Link*), so they can be edited independently of the original design.
2. **Move the parts** so that everything forming a single rigid body of the robot sits under the same top-level component (for example a wheel, its hub and its screws together).
3. Add joints between those top-level components, ground the base, and then load the design.

Keeping one top-level component per rigid body also gives you correct per-link mass and inertia, since these are computed per occurrence.

## Usage

1. Open your design and prepare it:
   - Each top-level occurrence becomes a link. Hide (light bulb off) anything you do not want exported.
   - Create Fusion joints between occurrences to define the kinematics. Ground the component that should be the base.
2. Click **Load** to import the design.
3. Review the model:
   - Select a link or joint in the tree to edit its properties. Drag a link onto another to change its parent.
   - Use **+ Link** / **+ Joint** to add elements, and the trash buttons to delete them.
   - Check the frames in the 3D view and fix orientations if the CAD frames are not what you want.
   - Edit colors in **Materials**.
4. Choose a **Format**, mesh path style and, for USD, whether the base is fixed. Click **Export** and pick a destination; the robot is written to `<folder>/<robot name>/`.
5. Use **Save** at any point to keep your edits, and **Open** to restore them later (the design must be open, since meshes are re-read from it).

### Conventions

- A root link named `base_link` is created automatically when the design has several roots (REP-120).
- Link frames default to each occurrence's own coordinate system in the CAD. Frames are kept right-handed; a mirrored occurrence loses its flipped axis.
- Orientation uses roll-pitch-yaw with `R = Rz(yaw) · Ry(pitch) · Rx(roll)`.
- Inertia is exported about the center of mass, expressed in the link frame.
- Sliders without limits are exported with limits of ±1 m, since URDF requires finite limits.

## Project structure

```
RobotExporter/
├── RobotExporter.py        Add-in entry point: palette, event handling, export orchestration
├── RobotExporter.manifest  Fusion add-in manifest
├── fusion_io.py            Fusion API bridge: design → Robot model, bodies → triangle meshes
├── core/
│   ├── model.py            Robot / Link / Joint data model, validation and pose math (no Fusion dependency)
│   └── writers.py          URDF, DAE, STL and USD writers (no Fusion dependency)
└── ui/palette.html         Editor UI (HTML + JavaScript)
examples/                   Fusion-free four-bar example (generator script and its outputs)
docs/images/                Screenshots used in this README
tests/                      Unit tests for the Fusion bridge
```

`core/` is plain Python and can be reused or tested outside Fusion.

## Development

Run the tests (they mock the Fusion API):

```
python -m unittest discover tests
```

To debug inside Fusion, use the add-in's `.vscode/launch.json` attach configuration (port 9000).

## Limitations

- Only top-level occurrences become links; joints inside sub-assemblies are ignored.
- URDF cannot represent closed loops. The loop joints are only documented in a comment.
- Joint types other than fixed, revolute, slider and continuous (for example ball or planar) are exported as fixed.
- Meshes are exported as triangulated, flat-shaded geometry with no textures.
- Collision geometry reuses the visual mesh (a convex hull in USD).

## License

Released under the [MIT License](LICENSE).

This repository contains no Autodesk code: the add-in only calls the Fusion API (`adsk`) that ships with Fusion, which is not redistributed here. Use of the Fusion API remains subject to Autodesk's terms. Autodesk and Fusion are registered trademarks or trademarks of Autodesk, Inc., and/or its subsidiaries and/or affiliates in the USA and/or other countries. NVIDIA, Isaac Sim and Omniverse are trademarks of NVIDIA Corporation. This project is an independent add-in "for use with" Autodesk Fusion and is not affiliated with or endorsed by either company.
