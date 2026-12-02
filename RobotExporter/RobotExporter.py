import json
import os
import pathlib
import sys
import traceback

import adsk.core
import adsk.fusion

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# Fusion keeps imported modules across add-in restarts: drop them so edits take effect.
for _m in ("fusion_io", "core.writers", "core.model", "core"):
    sys.modules.pop(_m, None)

from core.model import Robot, Link, Joint  # noqa: E402
from core import writers  # noqa: E402
import fusion_io  # noqa: E402

CMD_ID = "RobotExporterCmd"
PALETTE_ID = "RobotExporterPalette"
_handlers = []
_state = {"bodies": {}, "robot": None}
app = adsk.core.Application.get()
ui = app.userInterface


def _send(action, payload):
    pal = ui.palettes.itemById(PALETTE_ID)
    if pal:
        pal.sendInfoToHTML(action, json.dumps(payload))


def _load():
    design = adsk.fusion.Design.cast(app.activeProduct)
    if not design:
        ui.messageBox("Open a Fusion design first.")
        return
    robot, bodies = fusion_io.extract(design)
    _state["bodies"] = bodies
    _send("model", robot.normalize().to_dict())


def _save(data):
    dlg = ui.createFileDialog()
    dlg.title = "Save robot edits"
    dlg.filter = "Robot Exporter project (*.json)"
    dlg.initialFilename = data["robot"].get("name", "robot") + ".json"
    if dlg.showSave() != adsk.core.DialogResults.DialogOK:
        return
    with open(dlg.filename, "w", encoding="utf-8") as f:
        json.dump(data["robot"], f, indent=1)
    _send("info", f"Saved: {dlg.filename}")


def _open():
    design = adsk.fusion.Design.cast(app.activeProduct)
    if not design:
        ui.messageBox("Open a Fusion design first.")
        return
    dlg = ui.createFileDialog()
    dlg.title = "Open robot edits"
    dlg.filter = "Robot Exporter project (*.json)"
    if dlg.showOpen() != adsk.core.DialogResults.DialogOK:
        return
    with open(dlg.filename, encoding="utf-8") as f:
        robot = Robot.from_dict(json.load(f))
    # Bodies are re-read from the design; saved visuals reference them by entityToken.
    _, _state["bodies"] = fusion_io.extract(design)
    missing = {v.body_id for l in robot.links for v in l.visuals} - set(_state["bodies"])
    _send("model", robot.to_dict())
    if missing:
        _send("error", [f"{len(missing)} saved bodies not found in this design (skipped on export)"])
    else:
        _send("info", f"Opened: {dlg.filename}")


def _export(data):
    if _state.get("busy"):
        return
    _state["busy"] = True
    try:
        _do_export(data)
    except Exception:
        _send("error", ["Export failed"])
        ui.messageBox("Export failed:\n" + traceback.format_exc())
    finally:
        _state["busy"] = False
        _send("idle", "")


def _do_export(data):
    robot = Robot.from_dict(data["robot"]).normalize()
    errs = robot.validate()
    if errs:
        _send("error", errs)
        ui.messageBox("Export failed:\n" + "\n".join(errs))
        return
    dlg = ui.createFolderDialog()
    dlg.title = "Export folder"
    if dlg.showDialog() != adsk.core.DialogResults.DialogOK:
        _send("idle", "")
        return
    folder = os.path.join(dlg.folder, robot.name)
    fmt = data["format"]  # urdf_dae | urdf_stl | usd
    total = sum(len(l.visuals) for l in robot.links) + 1
    pd = ui.createProgressDialog()
    pd.isBackgroundTranslucent = False
    pd.isCancelButtonShown = False
    pd.show("Robot Exporter", "Exporting meshes... %p%", 0, total, 0)
    try:
        def step(done, _total):
            pd.progressValue = done
        meshes = fusion_io.mesh_data(robot, _state["bodies"], step)
        pd.message = "Writing files..."
        if fmt == "usd":
            path = writers.write_usd(robot, meshes, folder, fix_base=bool(data.get("fix_base", False)),
                                     parent_relative=bool(data.get("parent_relative", False)))
        else:
            path = writers.write_urdf(robot, meshes, folder, "dae" if fmt == "urdf_dae" else "stl", data.get("uri", "package"))
    except Exception:
        err = traceback.format_exc()
        _send("error", ["Export failed"])
        ui.messageBox("Export failed:\n" + err)
        return
    finally:
        pd.hide()
    _send("info", f"Exported: {path}")
    ui.messageBox(f"Export succeeded:\n{path}")


class _HtmlHandler(adsk.core.HTMLEventHandler):
    def notify(self, args):
        try:
            a = adsk.core.HTMLEventArgs.cast(args)
            data = json.loads(a.data) if a.data else {}
            if a.action == "load":
                _load()
            elif a.action == "clear":
                _state["bodies"] = {}
            elif a.action == "save":
                _save(data)
            elif a.action == "open":
                _open()
            elif a.action == "export":
                _export(data)
        except Exception:
            ui.messageBox(traceback.format_exc())


class _CreatedHandler(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        try:
            pal = ui.palettes.itemById(PALETTE_ID)
            if not pal:
                url = pathlib.Path(__file__).resolve().parent.joinpath("ui", "palette.html").as_uri()
                pal = ui.palettes.add(PALETTE_ID, "Robot Exporter", url, True, True, True, 900, 700)
                h = _HtmlHandler()
                pal.incomingFromHTML.add(h)
                _handlers.append(h)
            pal.isVisible = True
        except Exception:
            ui.messageBox(traceback.format_exc())


def run(context):
    try:
        cmd = ui.commandDefinitions.itemById(CMD_ID)
        if not cmd:
            cmd = ui.commandDefinitions.addButtonDefinition(CMD_ID, "Robot Exporter", "Review and export robot description")
        h = _CreatedHandler()
        cmd.commandCreated.add(h)
        _handlers.append(h)
        panel = ui.allToolbarPanels.itemById("SolidScriptsAddinsPanel")
        if not panel.controls.itemById(CMD_ID):
            panel.controls.addCommand(cmd)
    except Exception:
        ui.messageBox(traceback.format_exc())


def stop(context):
    try:
        pal = ui.palettes.itemById(PALETTE_ID)
        if pal:
            pal.deleteMe()
        panel = ui.allToolbarPanels.itemById("SolidScriptsAddinsPanel")
        ctl = panel.controls.itemById(CMD_ID)
        if ctl:
            ctl.deleteMe()
        cmd = ui.commandDefinitions.itemById(CMD_ID)
        if cmd:
            cmd.deleteMe()
    except Exception:
        ui.messageBox(traceback.format_exc())
