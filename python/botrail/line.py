"""A line: cells built on their own, stood on one floor.

A cell is authored where it is easiest to — at its own origin, its robot
called `arm`, its belt `in_belt`, its start button `desk/run`. A line is
several such cells, some of them twice, and what runs between them. This
module stands cells into one scene:

    cast = casting_cell()                       # a bt.Scene, built and programmed
    cut = machining_cell()
    line = bt.line.assemble([
        bt.line.Placed("cast", cast, (0.0, 0.0)),
        bt.line.Placed("cut_a", cut, (9.0, -8.0), yaw=math.pi / 2),
        bt.line.Placed("cut_b", cut, (15.0, -8.0), yaw=math.pi / 2),
    ])
    line.simulate_sequences(["cast/arm", "cut_a/tend", "cut_b/tend", ...])

Every name of a placed cell — robots, obstacles, frames, signals, words,
sensors, devices, programs, I/O nodes, scenarios, part programs — is
found again under the cell's name (`cut_a/arm`, `cut_a/desk/run`, the
word `cut_a/count.out`, the lane `cut_a/in_belt.encoder`), and everything
that stands in the world is moved to the cell's place and turned by its
`yaw`. What a cell says of itself stays true of it: its programs, its
interlocks, its bill, its I/O list read the same, a prefix on.

`shared` names what is the line's and not a cell's: a name that begins
with one of those prefixes is left as it is, and where several cells
declare it (a part that one cell makes and the next one takes, a signal
the line gives every cell) it is one thing — the first cell's that
declares it, and what that cell says it is on the bill.

The scene that comes back is an ordinary scene: the line's own
equipment — the vehicles between the cells, the programs that call them
— is authored on it as on any other.

A cell is carried over as its project file is (`Scene.save_project`), so
what a project keeps is what a line keeps. A cell with something this
module does not know how to move — a taught Cartesian motion, a mounted
sensor, an assigned I/O map — is refused by name rather than stood
wrong.
"""

from __future__ import annotations

import hashlib
import json
import math
import tempfile
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional, Sequence, Union

__all__ = ["Placed", "assemble", "LineError"]


class LineError(ValueError):
    """A cell that cannot be stood in a line as it is, and why."""


@dataclass(frozen=True)
class Placed:
    """A cell (`scene`, built on its own) under `name`, its origin at
    `position` (x, y) and turned by `yaw` about the vertical."""

    name: str
    scene: Any
    position: tuple = (0.0, 0.0)
    yaw: float = 0.0


def assemble(cells: Sequence[Placed], *, shared: Sequence[str] = (),
             path: Union[str, Path, None] = None):
    """Stands `cells` into one scene and returns it. `shared` are the name
    prefixes that belong to the line (see the module's text); `path` keeps
    the line's project file there (a `.botrail`), instead of in a
    temporary directory."""
    from . import Scene

    names = [cell.name for cell in cells]
    for name in names:
        if not name or name.endswith("/") or names.count(name) > 1:
            raise LineError(f"a cell's name is its own and not empty: {names}")
    shared = tuple(shared)
    work = Path(tempfile.mkdtemp(prefix="botrail-line-"))
    merged: dict = {}
    assets: dict[str, bytes] = {}
    for cell in cells:
        data, files = _read(cell.scene, work / f"{cell.name.replace('/', '_')}.botrail")
        placed = _Placer(cell.name, cell.position, cell.yaw, shared, data).place()
        _bundle(placed, files, assets)
        _merge(merged, placed, shared)
    out = Path(path) if path is not None else work / "line.botrail"
    _write(out, merged, assets)
    return Scene.load_project(out)


# ------------------------------------------------------------------ files
def _read(scene, path: Path) -> tuple[dict, dict[str, bytes]]:
    scene.save_project(path)
    if zipfile.is_zipfile(path):
        with zipfile.ZipFile(path) as archive:
            data = json.loads(archive.read("project.json"))
            files = {name: archive.read(name) for name in archive.namelist() if name != "project.json"}
        return data, files
    return json.loads(path.read_text()), {}


def _write(path: Path, data: dict, assets: dict[str, bytes]) -> None:
    text = json.dumps(data)
    if not assets:
        path.write_text(text)
        return
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as archive:
        archive.writestr("project.json", text)
        for name, payload in assets.items():
            archive.writestr(name, payload)


def _bundle(data: dict, files: dict[str, bytes], assets: dict[str, bytes]) -> None:
    """Carries a cell's bundled files into the line's, a folder of them
    under the name of what is in it — so what two cells both bring is
    kept once — and points the cell's references there."""
    folders: dict[str, dict[str, bytes]] = {}
    for name, payload in files.items():
        folder, _, leaf = name.rpartition("/")
        folders.setdefault(folder, {})[leaf] = payload
    moved = {}
    for folder, content in folders.items():
        digest = hashlib.sha1()
        for leaf in sorted(content):
            digest.update(leaf.encode())
            digest.update(content[leaf])
        target = f"assets/{digest.hexdigest()[:16]}"
        moved[folder] = target
        for leaf, payload in content.items():
            assets[f"{target}/{leaf}"] = payload

    # A reference is a path that begins with the folder's name: in a mesh's
    # `url`, and inside the text of a robot's description.
    order = sorted(moved, key=len, reverse=True)

    def repoint(value):
        if isinstance(value, dict):
            return {key: repoint(item) for key, item in value.items()}
        if isinstance(value, list):
            return [repoint(item) for item in value]
        if isinstance(value, str) and "assets/" in value:
            for folder in order:
                value = value.replace(f"{folder}/", f"\0{moved[folder]}/")
            return value.replace("\0", "")
        return value

    for section, content in list(data.items()):
        data[section] = repoint(content)


# ------------------------------------------------------------------ merge
#: The sections of a project that are lists of things with a name of
#: their own: one of the line's (a shared name) is kept once.
_NAMED = ("robots", "obstacles", "frames", "scenery_joints", "sequences", "signals", "words", "analogs", "sensors",
          "devices", "cameras", "flashes", "scenarios", "toolpaths", "nc_programs")
#: ... and those that are lists of statements: said twice, kept once.
_STATED = ("grasps", "allowed_contacts", "allowed_object_contacts", "nc_machines")


def _merge(into: dict, data: dict, shared: tuple) -> None:
    into.setdefault("version", data["version"])
    into.setdefault("motions", [])
    if into["version"] != data["version"]:
        raise LineError(f"cells of different project versions ({into['version']} and {data['version']})")
    for section in _NAMED:
        have = {item["name"] for item in into.setdefault(section, [])}
        for item in data.get(section, []):
            if item["name"] in have:
                if not _is_shared(item["name"], shared):
                    raise LineError(f"two cells both have `{item['name']}` ({section})")
                continue
            have.add(item["name"])
            into[section].append(item)
    for section in _STATED:
        have = {json.dumps(item, sort_keys=True) for item in into.setdefault(section, [])}
        for item in data.get(section, []):
            key = json.dumps(item, sort_keys=True)
            if key not in have:
                have.add(key)
                into[section].append(item)
    # What a thing is on the bill: said once of each. Of something that is
    # the line's, the first cell's word stands (each cell knows the part
    # it handles by what it is there — a casting, a machined case).
    described = {item["target"] for item in into.setdefault("parts", [])}
    for item in data.get("parts", []):
        if item["target"] not in described:
            described.add(item["target"])
            into["parts"].append(item)
    nodes = into.setdefault("io", {}).setdefault("nodes", [])
    nodes.extend(data.get("io", {}).get("nodes", []))


def _is_shared(name: str, shared: tuple) -> bool:
    return any(name == prefix.rstrip("/") or name.startswith(prefix) for prefix in shared)


# ------------------------------------------------------------------ place
def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz]


class _Placer:
    """One cell's project, its names put under the cell's and its world
    moved to the cell's place. Written section by section, shape by
    shape: what is not known here is refused, not passed through."""

    def __init__(self, prefix: str, position, yaw: float, shared: tuple, data: dict):
        self.prefix, self.shared, self.data = prefix, shared, data
        self.x, self.y = float(position[0]), float(position[1])
        self.yaw = float(yaw)
        self.cos, self.sin = math.cos(yaw), math.sin(yaw)
        self.turn = [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]
        robots = data.get("robots", [])
        self.first = robots[0]["name"] if robots else None

    # -- names ---------------------------------------------------------------
    def name(self, value):
        if not isinstance(value, str) or value == "":
            return value
        return value if _is_shared(value, self.shared) else f"{self.prefix}/{value}"

    def names(self, values) -> list:
        return [self.name(value) for value in values]

    def robot(self, value):
        """A robot by name; `None` is a project's word for its first one."""
        if value is None:
            return self.name(self.first) if self.first is not None else None
        return self.name(value)

    def operand(self, value):
        return self.name(value) if isinstance(value, str) else value

    # -- the world -----------------------------------------------------------
    def vector(self, v) -> list:
        return [self.cos * v[0] - self.sin * v[1], self.sin * v[0] + self.cos * v[1], *v[2:]]

    def point(self, p) -> list:
        x, y, *rest = self.vector(p)
        return [x + self.x, y + self.y, *rest]

    def pose(self, pose: dict) -> dict:
        return {**pose, "position": self.point(pose["position"]), "quaternion": _qmul(self.turn, pose["quaternion"])}

    # -- refusing ------------------------------------------------------------
    def refuse(self, what: str):
        raise LineError(f"cell `{self.prefix}`: {what} — a line cannot stand that yet")

    def only(self, what: str, item: dict, known: Sequence[str]) -> None:
        extra = sorted(key for key, value in item.items() if key not in known and value not in (None, [], {}, ""))
        if extra:
            self.refuse(f"{what} with {', '.join(f'`{key}`' for key in extra)}")

    # -- the sections ----------------------------------------------------------
    def place(self) -> dict:
        d = self.data
        for section in ("motions", "lidars", "applicators", "brushes"):
            if d.get(section):
                self.refuse(f"it has {section}")
        for section in ("connection_plan", "routing"):
            if any(d.get(section, {}).values()) if isinstance(d.get(section), dict) else d.get(section):
                self.refuse(f"it has a {section.replace('_', ' ')}")
        io = d.get("io", {})
        self.only("an I/O map", io, ("nodes",))
        return {
            "version": d["version"],
            "robots": [self.a_robot(r) for r in d.get("robots", [])],
            "obstacles": [self.an_obstacle(o) for o in d.get("obstacles", [])],
            "frames": [self.a_frame(f) for f in d.get("frames", [])],
            "scenery_joints": [self.a_joint(j) for j in d.get("scenery_joints", [])],
            "sequences": [self.a_sequence(s) for s in d.get("sequences", [])],
            "signals": [{**s, "name": self.name(s["name"])} for s in d.get("signals", [])],
            "words": [{**w, "name": self.name(w["name"])} for w in d.get("words", [])],
            "analogs": [self.an_analog(a) for a in d.get("analogs", [])],
            "sensors": [self.a_sensor(s) for s in d.get("sensors", [])],
            "devices": [self.a_device(dev) for dev in d.get("devices", [])],
            "cameras": [self.a_camera(c) for c in d.get("cameras", [])],
            "flashes": [self.a_flash(f) for f in d.get("flashes", [])],
            "grasps": [self.a_grasp(g) for g in d.get("grasps", [])],
            "scenarios": [self.a_scenario(s) for s in d.get("scenarios", [])],
            "toolpaths": [self.a_toolpath(t) for t in d.get("toolpaths", [])],
            "nc_machines": [{**m, "robot": self.robot(m["robot"])} for m in d.get("nc_machines", [])],
            "nc_programs": [{**p, "name": self.name(p["name"])} for p in d.get("nc_programs", [])],
            "allowed_contacts": [{**c, "robot": self.robot(c["robot"]), "obstacle": self.name(c["obstacle"])}
                                 for c in d.get("allowed_contacts", [])],
            "allowed_object_contacts": [self.an_object_contact(c) for c in d.get("allowed_object_contacts", [])],
            "io": {"nodes": [self.a_node(n) for n in io.get("nodes", [])]},
            "parts": [self.a_part(p) for p in d.get("parts", [])],
        }

    def a_part(self, p: dict) -> dict:
        # An item names the resident or group it belongs to, which moves with it.
        out = {**p, "target": self.name(p["target"])}
        if p.get("parent") is not None:
            out["parent"] = self.name(p["parent"])
        if p.get("generator") is not None:
            out["generator"] = {**p["generator"], "args": self.a_record(p["generator"]["name"], p["generator"]["args"])}
        return out

    def a_record(self, generator: str, args: dict) -> dict:
        """A generator's record, moved with its cell: a record is the
        generator's call in the cell's own world, so where it built —
        `position`, `yaw` or `quaternion` — moves to the cell's place; a
        bolted joint's (`bt.assembly.bolt_on`) names the parts it holds,
        and those take the cell's name, as what a cylinder's rod carries
        does."""
        out = dict(args)
        if generator == "bolt_on":
            out["part"], out["onto"] = self.name(args["part"]), self.name(args["onto"])
            out["through"] = self.names(args.get("through") or [])
            if args.get("at") is not None:
                position, quaternion = args["at"]
                out["at"] = [self.point(position), _qmul(self.turn, quaternion)]
            return out
        if generator == "cylinder":
            # Its axis is a direction in the cell's world, and what the rod
            # carries is named there.
            out["axis"] = self.vector(args.get("axis") or [0.0, 0.0, 1.0])
            out["carries"] = self.names(args.get("carries") or [])
            if args.get("lifts_at") is not None:
                out["lifts_at"] = self.point(args["lifts_at"])
            if args.get("lifts") is not None and abs(math.sin(self.yaw)) > 0.5:
                # The tray is an upright box: a quarter turn swaps its sides.
                sx, sy, sz = args["lifts"]
                out["lifts"] = [sy, sx, sz]
        if generator in ("actuator", "linear_guide"):
            # A rail lies along a direction of the cell's world, on a seat
            # that faces another; a table carries what is named there.
            out["axis"] = self.vector(args.get("axis") or [1.0, 0.0, 0.0])
            out["normal"] = self.vector(args.get("normal") or [0.0, 0.0, 1.0])
            if generator == "actuator":
                out["carries"] = self.names(args.get("carries") or [])
        if args.get("position") is not None:
            out["position"] = self.point(args["position"])
            if "yaw" in args:
                out["yaw"] = float(args["yaw"] or 0.0) + self.yaw
            if "quaternion" in args and (args["quaternion"] is not None or self.yaw != 0.0):
                out["quaternion"] = _qmul(self.turn, args["quaternion"] or [0.0, 0.0, 0.0, 1.0])
        return out

    def a_robot(self, r: dict) -> dict:
        self.only(f"robot `{r['name']}`", r, ("name", "source", "base_pose", "joint_positions"))
        return {**r, "name": self.name(r["name"]), "base_pose": self.pose(r["base_pose"])}

    def an_obstacle(self, o: dict) -> dict:
        out = {**o, "name": self.name(o["name"]), "pose": self.pose(o["pose"])}
        attached = o.get("attached_to")
        if attached:
            out["attached_to"] = {**attached, "robot": self.robot(attached.get("robot"))}
        return out

    def a_frame(self, f: dict) -> dict:
        self.only(f"frame `{f['name']}`", f, ("name", "pose"))
        return {"name": self.name(f["name"]), "pose": self.pose(f["pose"])}

    def a_joint(self, j: dict) -> dict:
        out = {**j, "name": self.name(j["name"]), "objects": self.names(j["objects"])}
        if j.get("base") is None:               # no base: its axis is said in the world
            out["origin"], out["axis"] = self.point(j["origin"]), self.vector(j["axis"])
        else:
            out["base"] = self.name(j["base"])
        return out

    def an_analog(self, a: dict) -> dict:
        self.only(f"analog `{a['name']}`", a, ("name", "source", "range", "raw", "unit", "place"))
        out = {**a, "name": self.name(a["name"]), "source": self.name(a["source"])}
        if a.get("place") is not None:
            out["place"] = self.name(a["place"])
        return out

    def a_sensor(self, s: dict) -> dict:
        self.only(f"sensor `{s['name']}`", s, ("name", "kind", "watch", "ids"))
        kind, watch = dict(s["kind"]), dict(s["watch"])
        if kind["kind"] == "zone":
            kind["pose"] = self.pose(kind["pose"])
        elif kind["kind"] == "beam":
            kind["from"], kind["to"] = self.point(kind["from"]), self.point(kind["to"])
        elif kind["kind"] == "vision":
            kind["camera"] = self.name(kind["camera"])
        else:
            self.refuse(f"sensor `{s['name']}` is a {kind['kind']} sensor")
        if "names" in watch:
            watch["names"] = self.names(watch["names"])
        elif watch.get("kind") != "robot":
            self.refuse(f"sensor `{s['name']}` watches {watch.get('kind')}")
        out = {**s, "name": self.name(s["name"]), "kind": kind, "watch": watch}
        if "ids" in s:
            out["ids"] = [{**entry, "obstacle": self.name(entry["obstacle"])} for entry in s["ids"]]
        return out

    def a_device(self, dev: dict) -> dict:
        kind = dict(dev["kind"])
        what = kind["kind"]
        if what == "conveyor":
            kind["zone_pose"], kind["velocity"] = self.pose(kind["zone_pose"]), self.vector(kind["velocity"])
        elif what == "source":
            kind["pool"] = self.names(kind["pool"])
            kind["park"], kind["pose"] = self.pose(kind["park"]), self.pose(kind["pose"])
            kind["pitch"] = self.vector(kind["pitch"])
        elif what == "sink":
            kind["zone_pose"], kind["source"] = self.pose(kind["zone_pose"]), self.name(kind["source"])
        elif what == "linear_axis":
            kind["objects"], kind["axis"] = self.names(kind["objects"]), self.vector(kind["axis"])
            if kind.get("tray") is not None:
                # A lifter's tray is an upright box: it moves with the cell,
                # and stays square to the world as long as the cell is.
                if abs(math.sin(2.0 * self.yaw)) > 1e-9:
                    self.refuse(f"device `{dev['name']}` has a tray, and the cell is turned off the square")
                tray = dict(kind["tray"])
                tray["pose"] = {**tray["pose"], "position": self.point(tray["pose"]["position"])}
                if abs(math.sin(self.yaw)) > 0.5:
                    tray["size"] = [tray["size"][1], tray["size"][0], tray["size"][2]]
                kind["tray"] = tray
        else:
            self.refuse(f"device `{dev['name']}` is a {what}")
        return {**dev, "name": self.name(dev["name"]), "kind": kind}

    def a_camera(self, c: dict) -> dict:
        if c.get("mount", {}).get("kind") != "world":
            self.refuse(f"camera `{c['name']}` is mounted on something that moves")
        return {**c, "name": self.name(c["name"]), "pose": self.pose(c["pose"])}

    def a_flash(self, f: dict) -> dict:
        out = {**f, "name": self.name(f["name"]), "signal": self.name(f["signal"]), "robot": self.name(f["robot"])}
        if f.get("obstacle") is not None:
            out["obstacle"] = self.name(f["obstacle"])
        return out

    def a_grasp(self, g: dict) -> dict:
        return {**g, "signal": self.name(g["signal"]), "robot": self.robot(g.get("robot")), "parts": self.names(g["parts"])}

    def a_scenario(self, s: dict) -> dict:
        self.only(f"scenario `{s['name']}`", s, ("name", "signals", "obstacles", "faults"))
        out = {**s, "name": self.name(s["name"])}
        if "signals" in s:
            out["signals"] = [{**entry, "name": self.name(entry["name"])} for entry in s["signals"]]
        if "obstacles" in s:
            out["obstacles"] = [{**entry, "name": self.name(entry["name"]), "pose": self.pose(entry["pose"])}
                                for entry in s["obstacles"]]
        if "faults" in s:
            out["faults"] = [{**entry, "target": self.name(entry["target"])} for entry in s["faults"]]
        return out

    def a_toolpath(self, t: dict) -> dict:
        self.only(f"toolpath `{t['name']}`", t, ("name", "frame", "moves"))
        if t.get("frame") is None:
            self.refuse(f"toolpath `{t['name']}` is taught in the world, not in a frame")
        return {**t, "name": self.name(t["name"]), "frame": self.name(t["frame"])}

    def an_object_contact(self, c: dict) -> dict:
        out = {**c, "object": self.name(c["object"]), "obstacle": self.name(c["obstacle"])}
        window = c.get("window")
        if window:
            out["window"] = {**window, "point": self.point(window["point"]), "axis": self.vector(window["axis"])}
        return out

    def a_node(self, n: dict) -> dict:
        self.only(f"I/O node `{n['name']}`", n, ("name", "kind", "programs", "place", "model", "label", "monitor"))
        kind = dict(n["kind"])
        if "robots" in kind:
            kind["robots"] = self.names(kind["robots"])
        out = {**n, "name": self.name(n["name"]), "kind": kind, "programs": self.names(n.get("programs", []))}
        if n.get("place") is not None:
            out["place"] = self.name(n["place"])
        return out

    # -- programs ------------------------------------------------------------------
    def a_sequence(self, s: dict) -> dict:
        self.only(f"program `{s['name']}`", s, ("name", "steps", "logic"))
        out = {**s, "name": self.name(s["name"]), "steps": self.steps(s["name"], s.get("steps", []))}
        logic = s.get("logic")
        if logic:
            placed = dict(logic)
            if "rungs" in logic:
                placed["rungs"] = [{**rung, "condition": self.condition(s["name"], rung["condition"]),
                                    "outputs": [self.output(s["name"], o) for o in rung["outputs"]]}
                                   for rung in logic["rungs"]]
            for gate in ("enable", "reset"):
                if isinstance(logic.get(gate), dict):
                    placed[gate] = self.condition(s["name"], logic[gate])
            out["logic"] = placed
        return out

    def steps(self, program: str, steps: list) -> list:
        out = []
        for step in steps:
            self.only(f"a step of `{program}`", step, ("name", "actions", "transition", "select"))
            placed = {**step, "actions": [self.action(program, a) for a in step.get("actions", [])]}
            if step.get("transition") is not None:
                placed["transition"] = self.condition(program, step["transition"])
            if step.get("select"):
                placed["select"] = [{**arm, "condition": self.condition(program, arm["condition"]),
                                     "steps": self.steps(program, arm["steps"])} for arm in step["select"]]
            out.append(placed)
        return out

    def expression(self, value):
        if isinstance(value, dict):
            return {**value, **{side: self.operand(value[side]) for side in ("left", "right") if side in value}}
        return self.operand(value)

    def action(self, program: str, a: dict) -> dict:
        kind = a.get("type")
        if kind == "set":
            return {**a, "signal": self.name(a["signal"])}
        if kind == "set_word":
            return {**a, "word": self.name(a["word"]), "value": self.expression(a["value"])}
        if kind == "start_ramp":
            return {**a, "robot": self.robot(a.get("robot"))}
        if kind == "start_toolpath":
            return {**a, "robot": self.robot(a.get("robot")), "toolpath": self.name(a["toolpath"])}
        if kind == "run_program":
            return {**a, "robot": self.robot(a.get("robot")), "program": self.name(a["program"])}
        if kind == "device":
            return {**a, "device": self.name(a["device"])}
        self.refuse(f"program `{program}` has a `{kind}` action")

    def output(self, program: str, o: dict) -> dict:
        kind = o.get("type")
        if kind == "coil":
            return {**o, "target": self.name(o["target"])}
        if kind in ("set", "reset", "ton", "ctu"):
            return {**o, "signal": self.name(o["signal"])}
        if kind == "move":
            return {**o, "word": self.name(o["word"]), "value": self.expression(o["value"])}
        self.refuse(f"program `{program}` has a `{kind}` output")

    def condition(self, program: str, c: dict) -> dict:
        kind = c.get("type")
        if kind in ("all", "any"):
            return {**c, "conditions": [self.condition(program, sub) for sub in c["conditions"]]}
        if kind == "not":
            return {**c, "condition": self.condition(program, c["condition"])}
        if kind in ("signal", "rising", "falling"):
            return {**c, "name": self.name(c["name"])}
        if kind == "compare":
            return {**c, "left": self.operand(c["left"]), "right": self.operand(c["right"])}
        if kind == "device_done":
            return {**c, "device": self.name(c["device"])}
        if kind == "step_active":
            return {**c, "sequence": self.name(c["sequence"])}
        if kind == "robot_done":
            return {**c, "robot": self.robot(c.get("robot"))}
        if kind in ("done", "immediately", "elapsed", "otherwise"):
            return dict(c)
        self.refuse(f"program `{program}` waits on a `{kind}` condition")


def placed_name(cell: str, name: Optional[str]) -> Optional[str]:
    """The name a cell's `name` goes by in a line."""
    return None if name is None else f"{cell}/{name}"
