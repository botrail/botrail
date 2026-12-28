"""Standard structures, generated from parameters: fences, walls, tables,
pedestals, racks, conveyor bodies, pallets, light curtains, stairs, control
cabinets, a machining centre with its door, its panel and a vise — the
scenery every cell has and nobody wants to model.

Each generator composes the ordinary scene API — `add_box`, `add_frame`,
`add_conveyor`, `add_beam_sensor`, `set_part` — so what it builds is plain
residents: boxes under a name prefix (`fence/panels/n0`, `table/top`), a
frame where the next thing mounts, a device or a sensor where one belongs,
and a *part* on the group with the quantity, so the BOM counts panels and
posts and the layout sheet labels the assembly once. Change a parameter and
the geometry, the BOM line and the sheet change together.

    bt.parts.fence(scene, "fence", path=[(-2, -2), (2, -2), (2, 2), (-2, 2)],
                   height=2.0, panel_pitch=1.0, door=(1, 1), model="ST20")
    ped = bt.parts.pedestal(scene, "pedestal", height=0.5, position=(0, 0))
    scene.set_robot_base_pose(*scene.frame(ped.frames[0]))

Pass `catalog=` instead of a model string and the parameters come from the
catalog: the height is checked against the ones that are sold, the panels are
laid out in widths that exist, and every line of the BOM carries the part
number you would order it by.

    bt.parts.fence(scene, "fence", path=[...], catalog="botrail/fence/mesh-guard",
                   height=2.0, door=(0, 1))

botrail does not model shapes. These are boxes arranged by parameters, and
that is the point: a fence is *panels of a pitch along a path*, a table is
*a top on legs* — the meaning is what the BOM and the sheet need, and the
few centimetres a real profile differs by change nothing a cell verifies.
Anything with a shape of its own comes in from CAD as a mesh (see the
Geometry Provider pattern in the standard-parts guide) and gets its
identity the same way, with `set_part`.

The forms a box cannot draw but every cell has — a carton with its lids
and tape, a pressed tray, a perforated basket, an adjuster foot — are a
small *shape library* shipped with botrail (`SHAPES`, unit-box USD layers
under `botrail/_shapes/`, authored in botrail-assets): `appearance` draws
an obstacle as one of them, scaled to its box, so the collision stays the
box the cell was taught against and the picture travels with the
resident; `shaped_box` places one as decoration. The props built on it —
`tray`, `stage`, `carton`, `unit_load`, `marking`, `person`, `gantry` — are
the generic things a cell is full of and nobody orders by part number,
generated from their dimensions like everything else here.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import TYPE_CHECKING, Any, Mapping, Optional, Sequence, Union

if TYPE_CHECKING:
    from ._spec import CatalogRef

Point2 = tuple[float, float]
Point3 = tuple[float, float, float]
Color = tuple[float, float, float]

# Muted linear-RGB colours: galvanised fence, dark posts, grey steel, wood.
FENCE_PANEL: Color = (0.55, 0.58, 0.60)
FENCE_POST: Color = (0.16, 0.17, 0.19)
STEEL: Color = (0.42, 0.44, 0.47)
DARK_STEEL: Color = (0.20, 0.21, 0.23)
WOOD: Color = (0.52, 0.36, 0.18)
# 縞鋼板 — the bright non-slip plate a stair tread is made of, and the
# safety colour its handrail is painted (both linear RGB, like the rest).
CHECKER_PLATE: Color = (0.50, 0.52, 0.53)
# The light beige a control cabinet is painted (Munsell 5Y7/1, the colour
# the big Japanese enclosure series ship in).
CABINET: Color = (0.58, 0.56, 0.49)
SAFETY_ORANGE: Color = (0.91, 0.36, 0.02)
BELT: Color = (0.10, 0.10, 0.11)
# The two surfaces a building is made of: painted plasterboard, and the
# fair-faced slab it is built off.
PLASTER: Color = (0.62, 0.60, 0.56)
CONCRETE: Color = (0.40, 0.40, 0.39)

# Authored appearance defaults (metalness, roughness), not measured product
# data or physics materials. Generators choose by surface role, never by RGB.
_Finish = tuple[float, float]
_PAINT: _Finish = (0.0, 0.50)
_MACHINED_METAL: _Finish = (1.0, 0.35)
_CAST_METAL: _Finish = (1.0, 0.70)
_RUBBER: _Finish = (0.0, 0.85)
_PLASTIC: _Finish = (0.0, 0.45)
_GLOSS: _Finish = (0.0, 0.15)


def _finish(scene, name: str, finish: _Finish) -> None:
    scene.set_obstacle_material(name, metalness=finish[0], roughness=finish[1])


@dataclass
class Built:
    """What a generator put into the scene, by name — the obstacles, and the
    frames, devices and sensors that came with them — so the caller can
    mount on the frame, drive the device, or take the whole thing down."""

    name: str
    obstacles: list[str] = field(default_factory=list)
    frames: list[str] = field(default_factory=list)
    devices: list[str] = field(default_factory=list)
    sensors: list[str] = field(default_factory=list)
    nodes: list[str] = field(default_factory=list)

    def remove(self, scene) -> None:
        """Takes everything this generator added out of the scene (parts go
        with their residents)."""
        for name in self.nodes:
            scene.remove_io_node(name)
        for name in self.sensors:
            scene.remove_sensor(name)
        for name in self.devices:
            scene.remove_device(name)
        for name in self.obstacles:
            scene.remove_obstacle(name)
        for name in self.frames:
            scene.remove_frame(name)


def _under(name: str, group: str) -> bool:
    """Whether `name` sits under `group` in the name tree: `guard/panels/back`
    is under `guard`, `guardrail` is not."""
    return name.startswith(group + "/")


def remove(scene, name: str) -> None:
    """Takes a unit out of the scene by its name: every obstacle, frame,
    sensor and device called `name` or sitting under `name/`. The parts
    pinned to them go with them, and so do the items that belong to the
    unit — what a `Built` does for the generator that still holds one,
    done for a unit that came back from a project file."""
    mine = lambda other: other == name or _under(other, name)  # noqa: E731
    for sensor in [n for n in scene.sensor_names if mine(n)]:
        scene.remove_sensor(sensor)
    for device in [n for n in scene.device_names if mine(n)]:
        scene.remove_device(device)
    for frame in [n for n in scene.frames if mine(n)]:
        scene.remove_frame(frame)
    for obstacle in [n for n in scene.obstacle_names if mine(n)]:
        scene.remove_obstacle(obstacle)


def _record(name: str, args: dict) -> Optional[tuple[str, dict]]:
    """A generator's call as `set_part(generator=...)` takes it — its name
    and its arguments as plain JSON — or `None` when an argument is not
    something JSON holds: a generator never fails over its own record."""
    import json

    def plain(value):
        if isinstance(value, Path):
            return str(value)
        raise TypeError(type(value).__name__)

    try:
        return name, json.loads(json.dumps(args, default=plain, allow_nan=False))
    except (TypeError, ValueError):
        return None


def _tupled(value):
    """JSON back as the generators were called: a list was a tuple."""
    if isinstance(value, list):
        return tuple(_tupled(v) for v in value)
    if isinstance(value, dict):
        return {key: _tupled(v) for key, v in value.items()}
    return value


def _pack_arg(spec) -> Union[None, str, list]:
    """How a rebuild finds the pack a unit was built from: by the revision
    it came from the catalog at, or — a local build — by its directory."""
    if spec is None:
        return None
    if spec.revision is not None:
        return [spec.id, spec.revision]
    return str(spec.directory)


def rebuild(scene, name: str, **changes) -> Built:
    """Builds a generated unit again with some of its arguments changed:

        bt.parts.frame_unit(scene, "base", (0.8, 0.6, 0.72), catalog="misumi/hfs/6-series")
        ...
        bt.parts.rebuild(scene, "base", size=(0.9, 0.6, 0.72))

    A generator that records itself leaves its name and its arguments on
    the unit's part (`scene.part(name)["generator"]`), and the record
    travels with the project file — so a cell opened again still knows its
    base is a `frame_unit` of this size, not a list of boxes. `rebuild`
    reads the record, takes everything under `name` out (`remove`), and
    calls the same generator with `changes` laid over the recorded
    arguments: the geometry, the cut list and the bill follow.

    What was done to the unit after it was generated — a member moved, a
    part re-pinned, a door hooked to an axis — is the generator's output
    again; apply it afterwards, by name, as after a USD import. A change
    the generator refuses leaves the unit as it was recorded. Recorded so
    far: `frame_unit` and `FrameUnit`, `plate`, `cylinder` (a `stopper`
    is one), `linear_guide` and `actuator`."""
    entry = next((p for p in scene.parts() if p["target"] == name and p["generator"] is not None), None)
    if entry is None:
        raise ValueError(
            f"rebuild: `{name}` carries no generator record — it was not built by a generator "
            "that records itself, or its part has been removed"
        )
    record = entry["generator"]
    generator = _REBUILD.get(record["name"])
    if generator is None:
        raise ValueError(f"rebuild: `{name}` was built by {record['name']!r}, which this botrail does not rebuild")
    recorded = _tupled(record["args"])
    remove(scene, name)
    try:
        return generator(scene, name, **{**recorded, **changes})
    except Exception:
        remove(scene, name)
        generator(scene, name, **recorded)
        raise


def _yaw_quat(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def _identity(model: Optional[str], manufacturer: Optional[str], attrs: dict) -> dict:
    out = dict(attrs)
    if model is not None:
        out["model"] = model
    if manufacturer is not None:
        out["manufacturer"] = manufacturer
    return out



# ------------------------------------------------------------------- detail

# `detail="full"` draws a machine the way it looks — a mesh panel as a frame
# and a grid of wire, a conveyor with its drive and pulleys, a rack with its
# beams and braces. Everything it adds is **decoration**: drawn, never
# collided. The massing underneath is unchanged, so how a cell verifies never
# depends on how it looks (the pair of switches in the obstacles guide).
DETAIL_MODES = ("plain", "full")

FENCE_FRAME: Color = (0.38, 0.40, 0.42)
MOTOR: Color = (0.24, 0.26, 0.30)


def _detail(mode: Optional[str], has_catalog: bool) -> str:
    """A catalog knows the real sections, so a catalog part is drawn in full
    unless asked otherwise; a hand-written one stays the plain massing."""
    if mode is None:
        return "full" if has_catalog else "plain"
    if mode not in DETAIL_MODES:
        raise ValueError(f"detail must be one of {DETAIL_MODES}, not {mode!r}")
    return mode


def _load_trim(
    scene, built: Built, spec, role: str, prefix: str, position: Point3,
    quaternion=None, *, parameters=None, **args,
) -> bool:
    """Draw a part from the file the catalog ships for it, expanded to this
    size. Everything it adds is decoration, the same as `_trim`. Returns
    False when the pack names no file, so the caller draws its own."""
    path = None if spec is None else spec.trim(role)
    if path is None:
        return False
    before = set(scene.frames)
    names = scene.load_urdf(
        str(path), prefix=prefix, position=position, quaternion=quaternion,
        args={key: str(value) if isinstance(value, str) else repr(float(value))
              for key, value in {**(parameters or {}), **args}.items()}, frames=False,
    )
    for name in names:
        scene.set_obstacle_enabled(name, False)
        built.obstacles.append(name)
    built.frames.extend(sorted(set(scene.frames) - before))
    return True


def _load_visual(scene, spec, role: str, name: str) -> bool:
    """Draw a part as the prim the pack ships for it — bound to the resident
    in its own frame at its authored size, so the picture moves, attaches
    and saves with it while the collision stays the generator's. The layer's
    finishes replace any material override. Returns False when the pack
    names none, so the caller keeps its own look."""
    ref = None if spec is None else spec.visual(role)
    if ref is None:
        return False
    layer, prim = ref
    scene.set_obstacle_visual_asset(
        name, layer, prim,
        (1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    )
    scene.set_obstacle_material(name)
    return True


def _trim(scene, built: Built, name: str, size, position, quaternion=None, color=None,
          *, finish: Optional[_Finish] = None) -> str:
    """Add a decorative box: rendered, out of collision."""
    made = scene.add_box(name, size=size, position=position, quaternion=quaternion, color=color)
    if finish is not None:
        _finish(scene, made, finish)
    scene.set_obstacle_enabled(made, False)
    built.obstacles.append(made)
    return made


def _bars(span: float, pitch_hint: float, most: int = 5) -> list[float]:
    """Offsets, centred on 0, for the bars drawn across `span`. The drawn
    pitch is never finer than the span allows for `most` bars — a 49 mm mesh
    is read as a grid, not modelled wire by wire."""
    pitch = max(pitch_hint, span / (most + 1))
    count = max(0, int(round(span / pitch)) - 1)
    if count <= 0:
        return []
    step = span / (count + 1)
    return [-span / 2 + step * (i + 1) for i in range(count)]


def _axis_quat(nx: float, ny: float) -> tuple[float, float, float, float]:
    """Turns +Z (a cylinder's axis) onto the horizontal direction (nx, ny)."""
    half = math.sqrt(0.5)
    return (-ny * half, nx * half, 0.0, half)


def _basis_quat(x: Point3, z: Point3) -> tuple[float, float, float, float]:
    """The rotation that takes +X onto `x` and +Z onto `z` (unit vectors,
    square to each other) — a box laid along one direction, facing another."""
    y = (z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0])
    m = ((x[0], y[0], z[0]), (x[1], y[1], z[1]), (x[2], y[2], z[2]))
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        k = math.sqrt(trace + 1.0) * 2
        return ((m[2][1] - m[1][2]) / k, (m[0][2] - m[2][0]) / k, (m[1][0] - m[0][1]) / k, k / 4)
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        k = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        return (k / 4, (m[0][1] + m[1][0]) / k, (m[0][2] + m[2][0]) / k, (m[2][1] - m[1][2]) / k)
    if m[1][1] > m[2][2]:
        k = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        return ((m[0][1] + m[1][0]) / k, k / 4, (m[1][2] + m[2][1]) / k, (m[0][2] - m[2][0]) / k)
    k = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
    return ((m[0][2] + m[2][0]) / k, (m[1][2] + m[2][1]) / k, k / 4, (m[1][0] - m[0][1]) / k)


def _unit(v, what: str) -> Point3:
    x, y, z = (float(c) for c in v)
    norm = math.sqrt(x * x + y * y + z * z)
    if norm <= 0:
        raise ValueError(f"{what} must not be zero")
    return (x / norm, y / norm, z / norm)


def _pitch_quat(angle: float) -> tuple[float, float, float, float]:
    """A rotation about X — takes +Y (a bar's long axis) up by `angle`."""
    return (math.sin(angle / 2.0), 0.0, 0.0, math.cos(angle / 2.0))


def _slope_quat(angle: float) -> tuple[float, float, float, float]:
    """A rotation about +Y. `-pitch` lays a box's long +X axis up a
    slope; `pi/2 - pitch` stands a cylinder's +Z axis along one.
    (`_pitch_quat` turns about X, which is what a +Y-long bar needs.)"""
    return (0.0, math.sin(angle / 2.0), 0.0, math.cos(angle / 2.0))


def _mul_quat(a, b):
    """a then b, both (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _trim_cylinder(scene, built: Built, name: str, radius, length, position, quaternion, color,
                   *, finish: Optional[_Finish] = None) -> str:
    made = scene.add_cylinder(name, radius=radius, length=length, position=position,
                              quaternion=quaternion, color=color)
    if finish is not None:
        _finish(scene, made, finish)
    scene.set_obstacle_enabled(made, False)
    built.obstacles.append(made)
    return made


def _aperture(mesh: object, default: float = 0.049) -> float:
    """The wire spacing a mesh code names ("49x49" -> 49 mm), in metres."""
    if isinstance(mesh, (int, float)):
        return float(mesh) / 1000.0
    if isinstance(mesh, str):
        head = mesh.split("x")[0].strip()
        try:
            return float(head) / 1000.0
        except ValueError:
            return default
    return default


def _mesh_panel(
    scene, built: Built, prefix: str, centre: Point3, size: Point3, yaw: float, *,
    frame: float, wire: float, aperture: float,
    frame_color: Color = FENCE_FRAME, wire_color: Color = FENCE_PANEL,
) -> None:
    """A mesh panel as it looks: a tube frame with a grid of wire in it. The
    panel's own slab collides; none of this does."""
    cx, cy, cz = centre
    width, thickness, height = size
    c, sn = math.cos(yaw), math.sin(yaw)
    q = _yaw_quat(yaw)

    def at(tag: str, along: float, up: float, box: Point3, color: Color) -> None:
        _trim(scene, built, f"{prefix}/{tag}", box,
              (cx + c * along, cy + sn * along, cz + up), q, color)

    inner_w, inner_h = width - 2 * frame, height - 2 * frame
    at("frame_t", 0.0, height / 2 - frame / 2, (width, thickness, frame), frame_color)
    at("frame_b", 0.0, -height / 2 + frame / 2, (width, thickness, frame), frame_color)
    at("frame_l", -width / 2 + frame / 2, 0.0, (frame, thickness, inner_h), frame_color)
    at("frame_r", width / 2 - frame / 2, 0.0, (frame, thickness, inner_h), frame_color)
    for i, along in enumerate(_bars(inner_w, aperture)):
        at(f"wire_v{i}", along, 0.0, (wire, wire, inner_h), wire_color)
    for i, up in enumerate(_bars(inner_h, aperture)):
        at(f"wire_h{i}", 0.0, up, (inner_w, wire, wire), wire_color)


# ------------------------------------------------------------------ packing


def _reachable(
    limit: int, options: Sequence[int], post_mm: float
) -> tuple[list[int], list[Optional[int]], int]:
    """`best[s]` = fewest panels that fill exactly s mm, `used[s]` = the last
    one placed. Options are walked widest first and a tie never overwrites,
    so reconstruction is stable."""
    unreachable = limit + 1
    best = [unreachable] * (limit + 1)
    best[0] = 0
    used: list[Optional[int]] = [None] * (limit + 1)
    for filled in range(limit + 1):
        if best[filled] == unreachable:
            continue
        for width in options:
            reach = filled + int(round(width + post_mm))
            if reach <= limit and best[reach] > best[filled] + 1:
                best[reach] = best[filled] + 1
                used[reach] = width
    return best, used, unreachable


def buildable_lengths(length_mm: float, widths_mm: Sequence[int], post_mm: float) -> list[int]:
    """The edge lengths nearest `length_mm` that these panels can actually
    make — what to move a corner to when a run does not come out."""
    options = sorted({int(w) for w in widths_mm}, reverse=True)
    if not options:
        return []
    target = int(round(length_mm))
    limit = target + int(round(options[0] + post_mm))
    best, _, unreachable = _reachable(limit, options, post_mm)
    below = next((s for s in range(min(target, limit), 0, -1) if best[s] != unreachable), None)
    above = next((s for s in range(target, limit + 1) if best[s] != unreachable), None)
    return sorted({s for s in (below, above) if s})


def _pack_edge(
    length_mm: float, widths_mm: Sequence[int], post_mm: float, tolerance_mm: float,
    reserve_mm: float = 0.0,
) -> Optional[list[int]]:
    """Fill one edge with panel widths that exist.

    An edge carries a post at each corner and one between every pair of
    panels, and the corner posts are centred on the corner, so the edge is
    exactly `sum(width + post)` long. Returns the widths (widest first) that
    reach within `tolerance_mm` of the edge, or None when the edge cannot be
    built from these widths. `reserve_mm` takes a slot out first — that is
    where a door goes.

    Deterministic, and picked the way a bill is read rather than the way a
    solver finds it first: **fewest panels, then fewest different widths**
    (each one is another line to order and another part to store), then the
    widest bay. So a 2.4 m run comes back as 1000 + 1000 + 200, not
    1500 + 400 + 300.
    """
    target = int(round(length_mm - reserve_mm - (post_mm if reserve_mm else 0.0)))
    if target < 0:
        return None
    slack = int(round(tolerance_mm))
    options = sorted({int(w) for w in widths_mm}, reverse=True)
    # best[s] = fewest panels that fill exactly s mm, and the width that got
    # there. Options are walked widest first and a tie never overwrites, so
    # the reconstruction is stable.
    best, used, unreachable = _reachable(target, options, post_mm)

    def tail(room: int) -> Optional[list[int]]:
        """The fewest panels that come within `slack` of `room`."""
        if room < 0:
            return None
        reachable = [s for s in range(max(0, room - slack), room + 1) if best[s] != unreachable]
        if not reachable:
            return None
        # Fewest panels, and among those the longest run (smallest gap left).
        cursor = min(reachable, key=lambda s: (best[s], -s))
        plan: list[int] = []
        while cursor > 0:
            width = used[cursor]
            assert width is not None
            plan.append(width)
            cursor -= int(round(width + post_mm))
        return plan

    chosen: Optional[list[int]] = None
    key: Optional[tuple[int, int, int]] = None
    for primary in options:
        step = int(round(primary + post_mm))
        for repeats in range(target // step, -1, -1):
            rest = tail(target - repeats * step)
            if rest is None:
                continue
            plan = [primary] * repeats + rest
            if not plan:
                continue
            candidate = (len(plan), len(set(plan)), -primary)
            if key is None or candidate < key:
                key, chosen = candidate, plan
            break  # more of the primary bay never means fewer panels
    return sorted(chosen, reverse=True) if chosen else None


def _plan_edge(
    length_mm: float, widths_mm: Sequence[int], post_mm: float, tolerance_mm: float,
    door_widths_mm: Optional[Sequence[int]] = None,
) -> Optional[tuple[list[int], Optional[int]]]:
    """`_pack_edge`, with a door taking one of the slots when asked for.

    The door is as wide as the edge affords: widths are tried widest first
    and the one needing the fewest panels around it wins.
    """
    if not door_widths_mm:
        plan = _pack_edge(length_mm, widths_mm, post_mm, tolerance_mm)
        return (plan, None) if plan is not None else None
    best: Optional[tuple[list[int], Optional[int]]] = None
    for door_width in sorted({int(w) for w in door_widths_mm}, reverse=True):
        plan = _pack_edge(length_mm, widths_mm, post_mm, tolerance_mm, reserve_mm=door_width)
        if plan is not None and (best is None or len(plan) < len(best[0])):
            best = (plan, door_width)
    return best


# --------------------------------------------------------------------- fence


def fence(
    scene,
    name: str,
    path: Sequence[Point2],
    *,
    catalog: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    height: Optional[float] = None,
    panel_pitch: Optional[float] = None,
    post: Optional[float] = None,
    panel_thickness: Optional[float] = None,
    closed: bool = True,
    door: Optional[tuple[int, int]] = None,
    door_model: Optional[str] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    post_model: Optional[str] = None,
    panel_color: Color = FENCE_PANEL,
    post_color: Color = FENCE_POST,
    **attributes,
) -> Built:
    """A safety fence along `path` (floor corners, metres), with a post at
    every corner and between panels. `closed` joins the last corner back to
    the first. `door=(edge, slot)` makes that slot the door — its own
    obstacle `<name>/door` and its own BOM line, hung on a hinge of the
    same name at the end away from its handle (`scene.set_scenery_joint`,
    or a hand in the studio, swings it either way; shut is 0).

    Without a catalog each edge is split into panels of about `panel_pitch`
    (the pitch is stretched so an edge takes a whole number), and two parts
    are pinned: `<name>` (the panels, `qty` = panels, with the `model` /
    `manufacturer` / `mass_kg` you passed) and `<name>/posts`.

    With `catalog=` — the id of a fence spec pack, or a package directory —
    the fence is built out of panels that exist. `height` is checked against
    the heights that are sold, the widths come from the catalog and each edge
    is filled with the fewest of them that reach its length, and any catalog
    parameter can be set by name (`mesh_mm="20x20"`). The parts pinned are
    then `<name>` (the fence as one product, so the layout sheet still labels
    it once), one group **per panel width** carrying that width's part number
    and count, `<name>/posts` and `<name>/door` — a bill you can order from.

    `detail="full"` (the default with a catalog) draws each panel the way it
    looks — a tube frame with a grid of wire in it, posts of the section the
    catalog sells, a plate under each — as decoration that never collides;
    the panel slab underneath still does, so nothing about the verification
    changes. `detail="plain"` is the bare massing. Returns the names it
    made."""
    pts = [tuple(map(float, p)) for p in path]
    if len(pts) < 2:
        raise ValueError("fence: path needs at least two corners")

    spec = None
    params: dict = {}
    widths_mm: list[int] = []
    door_widths_mm: Optional[list[int]] = None
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("fence")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if height is not None and "height_mm" in spec.params():
            params["height_mm"] = spec.choose("height_mm", round(height * 1000.0, 3))
        height = _sized(params, "height_mm", height)
        post = post if post is not None else _mm(spec.dimension_mm("post", "section_w", 60.0))
        panel_thickness = (
            panel_thickness
            if panel_thickness is not None
            else _mm(spec.dimension_mm("panel", "thickness", 30.0))
        )
        model = model or spec.name
        manufacturer = manufacturer or spec.manufacturer
        widths_mm = _usable_widths(spec, post, panel_pitch)
        if spec.has_component("door"):
            door_widths_mm = spec.widths_mm("door")
        post_depth = _mm(spec.dimension_mm("post", "section_d", None))
        frame_mm = spec.dimension_mm("panel", "frame", 30.0)
        wire_mm = spec.dimension_mm("panel", "wire", 5.0)
        aperture = _aperture(params.get("mesh_mm"))

    mode = _detail(detail, spec is not None)
    height = 2.0 if height is None else height
    post = 0.06 if post is None else post
    panel_thickness = 0.03 if panel_thickness is None else panel_thickness
    if spec is None:
        post_depth, frame_mm, wire_mm, aperture = None, 30.0, 5.0, 0.049
    if height <= 0 or post <= 0:
        raise ValueError("fence: height and post must be positive")
    # height remains the orderable PANEL height. Posts reach its upper edge;
    # both collision and decoration start the panel above the catalog floor gap.
    floor_gap = 0.0 if spec is None else float(spec.rule("floor_gap_mm", 0.0) or 0.0) / 1000.0
    if not math.isfinite(floor_gap) or floor_gap < 0:
        raise ValueError("fence: floor_gap_mm must be finite and non-negative")
    post_height = height + floor_gap
    if spec is None and (panel_pitch is not None and panel_pitch <= 0):
        raise ValueError("fence: panel_pitch must be positive")
    pitch_hint = 1.0 if panel_pitch is None else panel_pitch

    edges = list(zip(pts, pts[1:] + ([pts[0]] if closed and len(pts) > 2 else [])))
    built = Built(name)
    per_width: dict[int, int] = {}
    panels = 0
    posts = 0
    door_width_mm: Optional[int] = None
    corner_posts: list[str] = []
    # Posts at every distinct corner (a closed loop shares its ends).
    for i, (x, y) in enumerate(pts):
        pname = scene.add_box(
            f"{name}/posts/c{i}", size=(post, post, post_height),
            position=(x, y, post_height / 2), color=post_color
        )
        built.obstacles.append(pname)
        corner_posts.append(pname)
        posts += 1
        if mode == "full":
            drawn = _load_trim(
                scene, built, spec, "post", f"{name}/trim/c{i}", (x, y, 0.0), None,
                height=post_height, section_w=post, section_d=post_depth or post, square=1.0,
                parameters=params,
            )
            if drawn:
                scene.set_obstacle_visible(pname, False)
            else:
                _trim(scene, built, f"{name}/trim/base_c{i}", (post * 2.4, post * 2.4, post / 4),
                      (x, y, post / 8), None, post_color)
    for e, ((x0, y0), (x1, y1)) in enumerate(edges):
        length = math.hypot(x1 - x0, y1 - y0)
        if length < 1e-9:
            continue
        door_slot = door[1] if door is not None and door[0] == e else None
        bays, joints = _slots(spec, length, widths_mm, post, pitch_hint, door_widths_mm, door_slot)
        yaw = math.atan2(y1 - y0, x1 - x0)
        ux, uy = (x1 - x0) / length, (y1 - y0) / length
        for i, (along, width, is_door) in enumerate(bays):
            if is_door:
                oname = f"{name}/door"
            elif spec is None:
                oname = f"{name}/panels/e{e}_{i}"
            else:
                # A group per width so the BOM carries one line per part number.
                oname = f"{name}/panels/w{round(width * 1000)}/e{e}_{i}"
            first_of_bay = len(built.obstacles)
            oname = scene.add_box(
                oname,
                size=(width, panel_thickness, height),
                position=(x0 + ux * along, y0 + uy * along, floor_gap + height / 2),
                quaternion=_yaw_quat(yaw),
                color=panel_color,
            )
            built.obstacles.append(oname)
            if mode == "full":
                # The slab keeps collision; what you see is the frame and the
                # wire in it — from the pack's own file when it ships one.
                scene.set_obstacle_visible(oname, False)
                prefix = f"{name}/trim/e{e}_{i}"
                px, py = x0 + ux * along, y0 + uy * along
                drawn = _load_trim(
                    scene, built, spec, "door" if is_door else "panel", prefix,
                    (px, py, floor_gap), _yaw_quat(yaw), parameters=params,
                    width=width, height=height, thickness=panel_thickness,
                    frame=frame_mm / 1000.0, wire=wire_mm / 1000.0, aperture=aperture,
                    handle=1.0 if is_door else 0.0,
                )
                if not drawn:
                    _mesh_panel(
                        scene, built, prefix, (px, py, floor_gap + height / 2),
                        (width, panel_thickness, height), yaw,
                        frame=frame_mm / 1000.0, wire=wire_mm / 1000.0, aperture=aperture,
                        wire_color=panel_color,
                    )
                    if is_door:  # a handle where it opens
                        grip = width / 2 - frame_mm / 1000.0 * 2
                        _trim(scene, built, f"{prefix}/handle",
                              (frame_mm / 1000.0 * 3, panel_thickness * 2, wire_mm / 500.0),
                              (x0 + ux * (along + grip), y0 + uy * (along + grip), floor_gap + height / 2),
                              _yaw_quat(yaw), FENCE_FRAME)
            if is_door:
                door_width_mm = round(width * 1000)
                if spec is None:  # pinned here so the BOM keeps its order
                    scene.set_part(oname, category="structure.door", model=door_model, qty=1)
                # The leaf — its slab and everything drawn of it — hangs on
                # the end away from the handle, off a post that stays.
                hinge_at = along - width / 2
                scene.add_hinge(
                    f"{name}/door", built.obstacles[first_of_bay:],
                    origin=(x0 + ux * hinge_at, y0 + uy * hinge_at, 0.0),
                    range=(-_DOOR_SWING, _DOOR_SWING), base=corner_posts[e],
                )
            else:
                panels += 1
                per_width[round(width * 1000)] = per_width.get(round(width * 1000), 0) + 1
            # An intermediate post between bays (not at the edge ends — those
            # are corners).
            if i < len(joints):
                px, py = x0 + ux * joints[i], y0 + uy * joints[i]
                # A post between panels stands along the run, so it can be the
                # section the catalog actually sells (60 x 40, not 60 square).
                section = (post, post_depth or post, post_height)
                pname = scene.add_box(
                    f"{name}/posts/e{e}_{i}", size=section,
                    position=(px, py, post_height / 2),
                    quaternion=_yaw_quat(yaw) if post_depth else None,
                    color=post_color,
                )
                built.obstacles.append(pname)
                posts += 1
                if mode == "full":
                    drawn = _load_trim(
                        scene, built, spec, "post", f"{name}/trim/p{e}_{i}", (px, py, 0.0),
                        _yaw_quat(yaw), height=post_height, section_w=post, parameters=params,
                        section_d=post_depth or post, square=0.0,
                    )
                    if drawn:
                        scene.set_obstacle_visible(pname, False)
                    else:
                        _trim(scene, built, f"{name}/trim/base_e{e}_{i}",
                              (post * 2.4, post * 2.4, post / 4), (px, py, post / 8), None,
                              post_color)

    if spec is None:
        scene.set_part(
            name, kind="group", category="structure.fence", qty=max(panels, 1),
            **_identity(model, manufacturer, attributes),
        )
        scene.set_part(f"{name}/posts", kind="group", category="structure.fence.post", qty=posts,
                       model=post_model)
        return built

    # The fence as one product: what the layout sheet labels, and what the
    # BOM carries the configuration on. No mass — the panels have it, and it
    # must not be counted twice. The parameters go on as text: they are a
    # record of what was ordered, and a column of heights has no sum.
    recorded = {key: str(_plain(value)) for key, value in params.items()}
    scene.set_part(
        name, kind="group", category="structure.fence", qty=1, catalog=spec.catalog_ref,
        **_identity(model, manufacturer, {**recorded, **attributes}),
    )
    for width_mm, count in sorted(per_width.items(), reverse=True):
        scene.set_part(
            f"{name}/panels/w{width_mm}", kind="group", category="structure.fence", qty=count,
            catalog=spec.catalog_ref, manufacturer=manufacturer,
            model=spec.part_number("panel", **params, width_mm=width_mm),
            **_kg(spec.mass_kg("panel", **params, width_mm=width_mm)),
        )
    scene.set_part(
        f"{name}/posts", kind="group", category="structure.fence.post", qty=posts,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=post_model or spec.part_number("post", **params),
        **_kg(spec.mass_kg("post", **params)),
    )
    if door_width_mm is not None:
        scene.set_part(
            f"{name}/door", category="structure.door", qty=1, catalog=spec.catalog_ref,
            manufacturer=manufacturer,
            model=door_model or spec.part_number("door", **params, width_mm=door_width_mm),
            **_kg(spec.mass_kg("door", **params, width_mm=door_width_mm)),
        )
    return built


# How far a fence door swings either way off shut (rad).
_DOOR_SWING = math.radians(110.0)


def _mm(value: Optional[float]) -> Optional[float]:
    return None if value is None else float(value) / 1000.0


def _sized(params: dict, key: str, given: Optional[float]) -> Optional[float]:
    """A dimension in metres: what the catalog resolved, else what the caller
    passed. A pack that does not sell a size by that name simply leaves it to
    the caller."""
    value = params.get(key)
    return given if value is None else float(value) / 1000.0


def _sized_box(spec, params: dict, given, keys) -> tuple[float, float, float]:
    """The three sides in metres, from the catalog where it sells them and
    from the caller where it does not. Asking for a size the pack cannot
    resolve either way says which axis is missing."""
    if given is not None:
        for key, value in zip(keys, given):
            if key in spec.params():
                params[key] = spec.choose(key, round(float(value) * 1000.0, 3))
    sides = [_sized(params, key, side) for key, side in zip(keys, given or (None, None, None))]
    missing = [key[: -len("_mm")] for key, side in zip(keys, sides) if side is None]
    if missing:
        raise ValueError(f"{spec.id}: this pack does not size the {', '.join(missing)} — pass size=")
    return (sides[0], sides[1], sides[2])


def _plain(value):
    """2000.0 reads as 2000 — these end up in part numbers and on the BOM."""
    if isinstance(value, float) and abs(value - round(value)) < 1e-6:
        return int(round(value))
    return value


def _kg(mass: Optional[float]) -> dict:
    return {"mass_kg": mass} if mass is not None else {}


def _usable_widths(spec, post: float, panel_pitch: Optional[float]) -> list[int]:
    """The catalog's panel widths, minus the ones this fence cannot use."""
    widths = spec.widths_mm("panel")
    if not widths:
        raise ValueError(f"{spec.id}: the panel component declares no widths_mm")
    pitch_max = spec.rule("post_pitch_max_mm")
    usable = list(widths)
    if pitch_max is not None:
        usable = [w for w in usable if w + post * 1000.0 <= float(pitch_max) + 1e-6]
    if panel_pitch is not None:
        usable = [w for w in usable if w <= panel_pitch * 1000.0 + 1e-6]
    if not usable:
        raise ValueError(
            f"{spec.id}: no panel width fits (widths {widths}, post pitch max {pitch_max}"
            + (f", panel_pitch {panel_pitch * 1000:.0f} mm" if panel_pitch else "")
            + ")"
        )
    return usable


def _slots(
    spec, length: float, widths_mm: Sequence[int], post: float, pitch_hint: float,
    door_widths_mm: Optional[Sequence[int]], door_slot: Optional[int],
) -> tuple[list[tuple[float, float, bool]], list[float]]:
    """One edge as (bays, joints), measured from its start in metres: a bay is
    (centre, width, is_door), a joint is where a post goes between two of them.

    The corner posts are centred on the corners, so the run starts half a post
    in and every joint costs a whole post: `length = sum(width) + bays * post`.
    A uniform pitch is taken straight from the index rather than accumulated,
    so an edge without a catalog lays out to the last bit as it always has.
    """
    if spec is None:
        count = max(1, round(length / pitch_hint))
        pitch = length / count
        bays = [(pitch * (i + 0.5), pitch - post, door_slot == i) for i in range(count)]
        return bays, [pitch * (i + 1) for i in range(count - 1)]
    tolerance = float(spec.rule("tolerance_mm", 25.0))
    plan = _plan_edge(
        length * 1000.0, widths_mm, post * 1000.0, tolerance,
        door_widths_mm if door_slot is not None else None,
    )
    if plan is None:
        near = buildable_lengths(length * 1000.0, widths_mm, post * 1000.0)
        hint = " / ".join(f"{n} mm" for n in near) or "none nearby"
        raise ValueError(
            f"{spec.id}: an edge of {length * 1000:.0f} mm cannot be built from panels of "
            f"{'/'.join(str(w) for w in widths_mm)} mm with {post * 1000:.0f} mm posts "
            f"(within {tolerance:.0f} mm). Nearest buildable: {hint} — move the corner, "
            f"or raise rules.tolerance_mm in the catalog"
        )
    panel_widths, door_width = plan
    widths = [(width / 1000.0, False) for width in panel_widths]
    if door_width is not None:
        widths.insert(min(door_slot or 0, len(widths)), (door_width / 1000.0, True))
    bays: list[tuple[float, float, bool]] = []
    joints: list[float] = []
    cursor = post / 2.0
    for i, (width, is_door) in enumerate(widths):
        bays.append((cursor + width / 2.0, width, is_door))
        cursor += width
        if i < len(widths) - 1:
            joints.append(cursor + post / 2.0)
            cursor += post
    return bays, joints


# --------------------------------------------------------------------- table


def table(
    scene,
    name: str,
    size: Optional[Point3] = None,
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    catalog: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    top_thickness: Optional[float] = None,
    leg: Optional[float] = None,
    yaw: float = 0.0,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    top_model: Optional[str] = None,
    color: Color = STEEL,
    top_color: Optional[Color] = None,
    **attributes,
) -> Built:
    """A table `size = (length, width, height)` standing on the floor at
    `position` (its centre, x, y[, floor z]): a top of `top_thickness` on
    four legs. Adds the frame `<name>/top` at the centre of the top face —
    where a fixture or a workpiece sits — and pins one part
    (`structure.table`) on the group. `top_color` paints the board apart
    from the legs (a laminate top on a painted frame); `color` is both.

    With `catalog=` — the id of a table spec pack, or a package directory — a
    stand you can order: the sides are matched against the ones that are sold
    (omit `size` for the pack's defaults, so `position` alone will do), the
    profile section and the board thickness come from the pack, and where the
    maker sells the board separately it lands on the BOM as its own line.

    `detail="full"` (the default with a catalog) adds the rails under the
    board and a pad under each foot — decoration that never collides, so the
    legs and the board stay the only thing a robot can hit. A pack may put
    the legs in from the board's edge the way the maker does
    (`dimensions_mm.inset_length` / `inset_width`, to the leg centre) and
    draw the whole frame, board included, from its `frame` trim."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("table")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        size = _sized_box(spec, params, size, ("width_mm", "depth_mm", "height_mm"))
        if top_thickness is None:
            # A board sold separately states its thickness on itself; one that
            # comes with the frame states it on the frame.
            thickness_mm = spec.dimension_mm("top", "thickness")
            if thickness_mm is None:
                thickness_mm = spec.dimension_mm("frame", "top_thickness", 30.0)
            top_thickness = _mm(thickness_mm)
        leg = leg if leg is not None else _mm(spec.dimension_mm("frame", "leg", 40.0))
        manufacturer = manufacturer or spec.manufacturer

    mode = _detail(detail, spec is not None)
    if size is None:
        raise ValueError("table: size is required without a catalog")
    top_thickness = 0.03 if top_thickness is None else top_thickness
    leg = 0.04 if leg is None else leg
    lx, wy, h = (float(v) for v in size)
    if min(lx, wy, h) <= 0:
        raise ValueError("table: size must be positive")

    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    c, s = math.cos(yaw), math.sin(yaw)

    def world(dx: float, dy: float) -> tuple[float, float]:
        return x + c * dx - s * dy, y + s * dx + c * dy

    # Where the legs stand: flush with the board's corners, unless the pack
    # says how far in from the edge the maker puts them (leg centre).
    inset_x = inset_y = leg / 2
    if spec is not None:
        inset_x = _mm(spec.dimension_mm("frame", "inset_length", leg * 500.0)) or leg / 2
        inset_y = _mm(spec.dimension_mm("frame", "inset_width", leg * 500.0)) or leg / 2
        if not (leg / 2 - 1e-9 <= inset_x < lx / 2 and leg / 2 - 1e-9 <= inset_y < wy / 2):
            raise ValueError(f"table: the pack's leg inset ({inset_x * 1e3:.0f} / {inset_y * 1e3:.0f} mm) does not fit the board")

    built = Built(name)
    built.obstacles.append(
        scene.add_box(f"{name}/top", size=(lx, wy, top_thickness), position=(x, y, z0 + h - top_thickness / 2),
                      quaternion=q, color=top_color or color)
    )
    corners = [(-1, -1), (1, -1), (1, 1), (-1, 1)]
    _finish(scene, f"{name}/top", _PAINT)
    for i, (sx, sy) in enumerate(corners):
        px, py = world(sx * (lx / 2 - inset_x), sy * (wy / 2 - inset_y))
        built.obstacles.append(
            scene.add_box(f"{name}/leg{i}", size=(leg, leg, h - top_thickness),
                          position=(px, py, z0 + (h - top_thickness) / 2), quaternion=q, color=color)
        )
        _finish(scene, f"{name}/leg{i}", _PAINT)
    scene.add_frame(f"{name}/top", position=(x, y, z0 + h), quaternion=q)
    built.frames.append(f"{name}/top")

    if mode == "full":
        drawn = _load_trim(
            scene, built, spec, "frame", f"{name}/trim/frame", (x, y, z0), q,
            width=lx, depth=wy, height=h, leg=leg, top_thickness=top_thickness,
            inset_length=inset_x, inset_width=inset_y,
        )
        if drawn:
            for i in range(len(corners)):
                scene.set_obstacle_visible(f"{name}/leg{i}", False)
            # A frame trim that draws the board names it `top`: the massing
            # board then hides behind it, as the legs do behind the frame.
            if f"{name}/trim/frame/top" in built.obstacles:
                scene.set_obstacle_visible(f"{name}/top", False)
        else:
            # An aluminium stand is legs plus the rails that tie them together
            # under the board, and a pad under each foot.
            rail = leg * 0.8
            under = z0 + h - top_thickness - rail / 2
            for i, (ex, ey) in enumerate([(0, -1), (0, 1), (-1, 0), (1, 0)]):
                span = (rail * 0.6, wy - 2 * leg, rail) if ex else (lx - 2 * leg, rail * 0.6, rail)
                px, py = world(ex * (lx / 2 - leg / 2), ey * (wy / 2 - leg / 2))
                _trim(scene, built, f"{name}/trim/rail{i}", span, (px, py, under), q, DARK_STEEL,
                      finish=_PAINT)
            for i, (sx, sy) in enumerate(corners):
                px, py = world(sx * (lx / 2 - inset_x), sy * (wy / 2 - inset_y))
                _trim(scene, built, f"{name}/trim/foot{i}", (leg * 1.8, leg * 1.8, leg / 4),
                      (px, py, z0 + leg / 8), q, DARK_STEEL, finish=_RUBBER)
        if _load_trim(
            scene, built, spec, "top", f"{name}/trim/top", (x, y, z0 + h), q,
            width=lx, depth=wy, thickness=top_thickness,
        ):
            scene.set_obstacle_visible(f"{name}/top", False)

    if spec is None:
        scene.set_part(name, kind="group", category="structure.table", **_identity(model, manufacturer, attributes))
        return built

    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    scene.set_part(
        name, kind="group", category=spec.category("frame", "structure.table"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("frame", **params), description=spec.name,
        **{**recorded, **_kg(spec.mass_kg("frame", **params)), **attributes},
    )
    if spec.has_component("top"):
        # The board is its own article where the maker sells it that way.
        scene.set_part(
            f"{name}/top", category=spec.category("top", "structure.table"), qty=1,
            catalog=spec.catalog_ref, manufacturer=manufacturer,
            model=top_model or spec.part_number("top", **params),
            **_kg(spec.mass_kg("top", **params)),
        )
    return built


# ------------------------------------------------------------------ pedestal


def pedestal(
    scene,
    name: str,
    height: Optional[float] = None,
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    catalog: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    top: Optional[Point2] = None,
    base: Optional[Point2] = None,
    column: Optional[float] = None,
    plate: Optional[float] = None,
    yaw: float = 0.0,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = DARK_STEEL,
    **attributes,
) -> Built:
    """A robot pedestal: base plate, column, top plate, `height` from floor
    to the top face at `position`. Adds the frame `<name>/mount` at the top
    centre — the robot's base pose (`scene.set_robot_base_pose(*scene.frame(
    "<name>/mount"))`) — and pins one part (`structure.pedestal`).

    With `catalog=` — the id of a pedestal spec pack, or a package directory —
    a stand you can order: the height is matched against the ones that are
    sold (omit it for the pack's default) and the column, plates and their
    footprints come from the pack, so the BOM names the stand a robot is
    actually bolted to.

    `detail="full"` (the default with a catalog) adds the gussets between the
    column and the base — decoration that never collides."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("pedestal")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if height is not None and "height_mm" in spec.params():
            params["height_mm"] = spec.choose("height_mm", round(height * 1000.0, 3))
        height = _sized(params, "height_mm", height)
        if height is None:
            raise ValueError(f"{spec.id}: this pack does not size the height — pass height=")
        base = base if base is not None else (
            _mm(spec.dimension_mm("pedestal", "base_w", 500.0)),
            _mm(spec.dimension_mm("pedestal", "base_d", 500.0)),
        )
        top = top if top is not None else (
            _mm(spec.dimension_mm("pedestal", "top_w", 350.0)),
            _mm(spec.dimension_mm("pedestal", "top_d", 350.0)),
        )
        column = column if column is not None else _mm(spec.dimension_mm("pedestal", "column", 200.0))
        plate = plate if plate is not None else _mm(spec.dimension_mm("pedestal", "plate", 20.0))
        manufacturer = manufacturer or spec.manufacturer

    mode = _detail(detail, spec is not None)
    if height is None:
        raise ValueError("pedestal: height is required without a catalog")
    top = (0.35, 0.35) if top is None else top
    base = (0.5, 0.5) if base is None else base
    column = 0.2 if column is None else column
    plate = 0.02 if plate is None else plate
    if height <= 0 or column <= 0 or plate <= 0:
        raise ValueError("pedestal: height, column and plate must be positive")

    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    built = Built(name)
    built.obstacles.append(
        scene.add_box(f"{name}/base", size=(base[0], base[1], plate), position=(x, y, z0 + plate / 2),
                      quaternion=q, color=color)
    )
    shaft = max(height - 2 * plate, plate)
    built.obstacles.append(
        scene.add_box(f"{name}/column", size=(column, column, shaft), position=(x, y, z0 + plate + shaft / 2),
                      quaternion=q, color=color)
    )
    built.obstacles.append(
        scene.add_box(f"{name}/top", size=(top[0], top[1], plate), position=(x, y, z0 + height - plate / 2),
                      quaternion=q, color=color)
    )
    for part in ("base", "column", "top"):
        _finish(scene, f"{name}/{part}", _PAINT)
    scene.add_frame(f"{name}/mount", position=(x, y, z0 + height), quaternion=q)
    built.frames.append(f"{name}/mount")

    if mode == "full":
        drawn = _load_trim(
            scene, built, spec, "pedestal", f"{name}/trim/stand", (x, y, z0), q,
            height=height, column=column, plate=plate,
            base_w=base[0], base_d=base[1], top_w=top[0], top_d=top[1],
        )
        if drawn:
            for part in ("base", "column", "top"):
                scene.set_obstacle_visible(f"{name}/{part}", False)
        else:
            # The gussets that take the moment out of a robot into the floor.
            c, s_ = math.cos(yaw), math.sin(yaw)
            reach = max(min(base[0], base[1]) / 2 - column / 2, 0.0) * 0.7
            rise = min(shaft * 0.35, max(reach * 1.4, plate * 3))
            web = max(plate / 2, 0.004)
            if reach > web:
                for i, (ux, uy) in enumerate([(1, 0), (-1, 0), (0, 1), (0, -1)]):
                    dx, dy = ux * (column / 2 + reach / 2), uy * (column / 2 + reach / 2)
                    px, py = x + c * dx - s_ * dy, y + s_ * dx + c * dy
                    _trim(scene, built, f"{name}/trim/gusset{i}",
                          (reach if ux else web, reach if uy else web, rise),
                          (px, py, z0 + plate + rise / 2), q, color, finish=_PAINT)

    if spec is None:
        scene.set_part(name, kind="group", category="structure.pedestal", **_identity(model, manufacturer, attributes))
        return built

    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    scene.set_part(
        name, kind="group", category=spec.category("pedestal", "structure.pedestal"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("pedestal", **params), description=spec.name,
        **{**recorded, **_kg(spec.mass_kg("pedestal", **params)), **attributes},
    )
    return built


# ---------------------------------------------------------------- frame unit
# Aluminium extrusion frames — the stands, benches and enclosures built from a
# maker's profile system (MISUMI HFS, SUS SF, Bosch Rexroth, item). The catalog
# does not ship a frame; it ships the *system pack*, the parts bin: the profiles
# (sold by the millimetre — the pack states the range, the step and the kg/m),
# the bracket that joins two of them, the bolts and nuts a bracket takes, the
# caps and the feet. What botrail adds is the arrangement — a template
# (`frame_unit(template="table" / "enclosure")`) or the members you place
# yourself (`FrameUnit`) — and from either the cut list falls out: one BOM
# line per profile length, one per hardware article, counted from the joints.

ALUMINIUM: Color = (0.72, 0.74, 0.76)
BLACK_ANODIZED: Color = (0.09, 0.09, 0.10)
CAP_BLACK: Color = (0.05, 0.05, 0.06)
# A clear polycarbonate or acrylic sheet, drawn faintly tinted and mostly
# see-through (an authored look, like the finishes above).
CLEAR_SHEET: Color = (0.78, 0.85, 0.90)
_CLEAR_OPACITY = 0.16
_CLEAR_SHEETS: tuple[str, ...] = ("PC", "acrylic", "PET")
_ANODIZED: _Finish = (0.8, 0.45)
FRAME_TEMPLATES: tuple[str, ...] = ("table", "enclosure")
PANEL_MOUNTS: tuple[str, ...] = ("slot", "bracket")
_TAPS: tuple[str, ...] = ("frm", "to", "both")
_BEAM_ENDS: tuple[str, ...] = ("supported", "fixed")
FACES: tuple[str, ...] = ("front", "back", "left", "right", "top")
_CAP_THICKNESS = 0.003
_PANEL_INSERT = 0.006  # how far a panel runs into the slot of each member around it
_DOOR_GAP = 0.010  # a door leaf's clearance off the face it closes
_MIN_BAY = 0.020  # the narrowest strip of panel a member is worth putting beside

# A profile's cross-section in metres: (w, d), the two sides as the pack
# names them (`dimensions_mm.w` / `.d`) — equal for a square profile.
Section = tuple[float, float]


def _section(value: Union[float, Section]) -> Section:
    if isinstance(value, (int, float)):
        return (float(value), float(value))
    w, d = value
    return (float(w), float(d))


def _perm_sign(axes: Sequence[int]) -> float:
    """+1 for an even permutation of (0, 1, 2), -1 for an odd one."""
    inversions = sum(1 for i in range(3) for j in range(i + 1, 3) if axes[i] > axes[j])
    return -1.0 if inversions % 2 else 1.0


def _columns(axes: Sequence[int], scales: Sequence[float], flip: int) -> tuple[Point3, Point3, Point3]:
    """The three columns of a column-major transform that send a prim's x,
    y and z onto the obstacle's axes `axes`, scaled by `scales` (signed).
    A mirror — an odd permutation, or an odd number of negative scales —
    would turn the prim inside out, so column `flip` is negated to keep the
    frame right-handed: pick one the prim is symmetric across (the length
    of an extrusion, the width of a bracket, the breadth of a cap)."""
    product = scales[0] * scales[1] * scales[2]
    sign = _perm_sign(axes) * (1.0 if product > 0 else -1.0)
    cols = [[0.0, 0.0, 0.0] for _ in range(3)]
    for k in range(3):
        cols[k][axes[k]] = scales[k] * (sign if k == flip else 1.0)
    return (
        (cols[0][0], cols[0][1], cols[0][2]),
        (cols[1][0], cols[1][1], cols[1][2]),
        (cols[2][0], cols[2][1], cols[2][2]),
    )


def _transform(columns: tuple[Point3, Point3, Point3], translation: Point3 = (0.0, 0.0, 0.0)) -> tuple[float, ...]:
    cx, cy, cz = columns
    return (*cx, 0.0, *cy, 0.0, *cz, 0.0, *translation, 1.0)


@dataclass(frozen=True)
class Member:
    """One profile of a frame unit: the pack's profile component it is cut
    from (`role`) and its two end centres in the unit's own frame — metres,
    floor centre, x along the width, before `yaw`. Members run along one
    axis. `wide` is the axis across the member that the section's `d` side
    runs along, which only matters for a rectangular profile: left out, a
    vertical member turns it along x and a horizontal member stands on
    edge (along z). `tap` is the end machined with a thread — `frm`, `to`
    or `both` — which the pack writes into the part number."""

    tag: str
    role: str
    frm: Point3
    to: Point3
    wide: Optional[int] = None
    tap: Optional[str] = None

    @property
    def axis(self) -> int:
        """0 / 1 / 2 for a member running along x / y / z."""
        moving = [i for i in range(3) if abs(self.to[i] - self.frm[i]) > 1e-9]
        if len(moving) != 1:
            raise ValueError(
                f"member {self.tag!r} must run along one axis, not from {self.frm} to {self.to}"
            )
        return moving[0]

    @property
    def length(self) -> float:
        return abs(self.to[self.axis] - self.frm[self.axis])

    @property
    def centre(self) -> Point3:
        return (
            (self.frm[0] + self.to[0]) / 2,
            (self.frm[1] + self.to[1]) / 2,
            (self.frm[2] + self.to[2]) / 2,
        )

    def end(self, which: str) -> Point3:
        if which not in ("frm", "to"):
            raise ValueError(f"a member's end is 'frm' or 'to', not {which!r}")
        return self.frm if which == "frm" else self.to

    def across(self) -> tuple[int, int]:
        """The two axes across the member: (the one the section's `w` side
        runs along, the one its `d` side runs along)."""
        axis = self.axis
        wide = self.wide
        if wide is None:
            wide = 0 if axis == 2 else 2
        if wide not in (0, 1, 2) or wide == axis:
            raise ValueError(
                f"member {self.tag!r}: wide must be an axis across the member (not its own, {axis}), not {self.wide!r}"
            )
        narrow = next(k for k in range(3) if k not in (axis, wide))
        return narrow, wide

    def size(self, section: Section) -> Point3:
        """The box the member fills for a `section` (w, d) in metres."""
        w_axis, d_axis = self.across()
        size = [0.0, 0.0, 0.0]
        size[self.axis] = self.length
        size[w_axis] = float(section[0])
        size[d_axis] = float(section[1])
        return (size[0], size[1], size[2])

    def bounds(self, section: Union[float, Section]) -> tuple[Point3, Point3]:
        """The box the member fills, for a square side or a (w, d) section (metres)."""
        half = [v / 2.0 for v in self.size(_section(section))]
        c = self.centre
        return (
            (c[0] - half[0], c[1] - half[1], c[2] - half[2]),
            (c[0] + half[0], c[1] + half[1], c[2] + half[2]),
        )


@dataclass(frozen=True)
class FramePlan:
    """A template's cut list before anything is built: the members, the pairs
    joined with a bracket, the member ends that take a cap, the members that
    stand on a foot, the board on top (size, centre) if there is one, and an
    enclosure's panels (tag, size, centre) and door leaf (size, centre, the
    face it closes); `bays` names the four members around each panel (low
    and high along the face's first axis, then along its second) — the
    corners a bolted panel is held at. Pure data — `frame_unit_plan` makes
    it, `frame_unit` builds it, tests read it without a scene."""

    members: tuple[Member, ...]
    joints: tuple[tuple[str, str], ...]
    caps: tuple[tuple[str, str], ...]
    feet: tuple[str, ...]
    board: Optional[tuple[Point3, Point3]] = None
    panels: tuple[tuple[str, Point3, Point3], ...] = ()
    door: Optional[tuple[Point3, Point3, str]] = None
    bays: Mapping[str, tuple[str, str, str, str]] = field(default_factory=dict)

    def lengths(self) -> dict[float, int]:
        """How many members there are of each length (metres, to 0.1 mm)."""
        out: dict[float, int] = {}
        for member in self.members:
            key = round(member.length, 4)
            out[key] = out.get(key, 0) + 1
        return dict(sorted(out.items(), reverse=True))


def frame_unit_plan(
    template: str,
    size: Point3,
    section: Union[float, Section],
    *,
    lower_rails: Optional[float] = 0.0,
    foot: float = 0.0,
    top: float = 0.0,
    role: str = "profile",
    legs: Optional[Union[float, Section]] = None,
    rails: Optional[Union[float, Section]] = None,
    legs_role: Optional[str] = None,
    rails_role: Optional[str] = None,
    panels: Optional[Sequence[str]] = None,
    openings: Optional[dict] = None,
    door: Optional[str] = None,
    panel: float = 0.005,
    panel_mount: str = "slot",
    panel_clearance: float = 0.001,
    panel_seat: Optional[float] = None,
    panel_step: float = 0.0,
) -> FramePlan:
    """The members a template is cut into — arithmetic only, no scene.

    `table`: four legs under a ring of rails, `size = (width, depth, height)`
    the frame's envelope (the height is to the top of the ring, a board
    goes above it), `section` the profile's cross-section — a square side,
    or `(w, d)` for a rectangular one; `legs` / `rails` give the legs and
    the rails a section of their own (and `legs_role` / `rails_role` the
    pack component each is cut from). The rule is the one the makers'
    standard units follow (MISUMI's HAU-BA set contents): the two width
    rails on top run the full width and sit **on** the legs; every other
    rail is butt-jointed between them (a depth rail between the width
    rails, a lower rail between the legs); the legs are a rail's height
    shorter than the frame, less the `foot` under them. A rectangular rail
    stands on edge (its `d` side vertical) and a rectangular leg turns its
    `d` side along the width. `lower_rails` is the height of the lower
    ring's underside above the legs' bottom (0 = flush with the floor, the
    standard unit; `None` = no lower ring). Every 3-member corner is three
    bracketed joints, the four exposed ends of the top width rails get a
    cap, each leg a foot when `foot` > 0, and `top` > 0 puts a board that
    thick on the ring.

    For W 620 x D 480 x H 570 on a 30 mm section this is 620 x2, 560 x2,
    420 x4, 540 x4 — MISUMI's published set for `HAUBA6-3030-W620-D480-H570`.

    `enclosure`: the same box of twelve members — the lower ring flush with
    the bottom, standing on whatever is under it — clad with `panel`-thick
    sheets set into the slots of the members around each bay (6 mm into
    each slot, the sheet on the members' centre line) on the faces
    `panels` names (`front` -y, `back` +y, `left` -x, `right` +x, `top`;
    default all five). `openings` maps a face to the one opening it has,
    `((lo, hi), (lo, hi))` along the face's two axes in the unit's frame
    (x then z for front / back, y then z for left / right, x then y for the
    top; `None` runs that side to the face's edge): a mid-post or mid-rail
    frames each side that stops short of the edge, butt-jointed between the
    members around it, and the bays left beside, below and above the
    opening take panels. `door` names a side face whose opening gets a
    leaf: a sheet lapping half a member over every edge, standing just
    proud of the face so it can slide over the panels beside it.

    `panel_mount="bracket"` bolts the sheets to the brackets in the corners
    of their bays instead — the way a frame joined with brackets takes its
    panels (MISUMI's panel design rule): a sheet is `panel_clearance`
    (1 mm) short of its bay on every side, cut down to the `panel_step`
    grid its maker sells it on, and stands outside the brackets — its
    inner face `panel_seat` (half a bracket's width) off the members'
    centre line, or, left out, flush with the face of the frame."""
    if template not in FRAME_TEMPLATES:
        raise ValueError(
            f"frame_unit: template must be one of {'/'.join(FRAME_TEMPLATES)}, not {template!r}"
        )
    if template != "enclosure" and (panels is not None or openings or door is not None):
        raise ValueError("frame_unit: panels, openings and door belong to template='enclosure'")
    if template == "enclosure":
        if lower_rails != 0.0:
            raise ValueError("frame_unit: an enclosure's lower ring is flush with its bottom (lower_rails=0)")
        if top:
            raise ValueError("frame_unit: an enclosure takes a top panel, not a board — leave top out")
        if panel <= 0:
            raise ValueError("frame_unit: panel is a sheet's thickness in metres")
        if panel_mount not in PANEL_MOUNTS:
            raise ValueError(f"frame_unit: panel_mount is one of {'/'.join(PANEL_MOUNTS)}, not {panel_mount!r}")
    w, d, h = (float(v) for v in size)
    leg_w, leg_d = _section(section if legs is None else legs)
    rail_w, rail_d = _section(section if rails is None else rails)
    if min(w, d, h, leg_w, leg_d, rail_w, rail_d) <= 0:
        raise ValueError("frame_unit: size and section must be positive")
    if foot < 0 or top < 0:
        raise ValueError("frame_unit: foot and top must not be negative")
    legs_role = legs_role or role
    rails_role = rails_role or role
    # A leg turns its `d` side along x; a rail stands on edge, `d` up.
    lx, ly = leg_d, leg_w
    r, rz = rail_w, rail_d
    if w <= 2 * lx or d <= 2 * ly:
        raise ValueError(
            f"frame_unit: a {w * 1e3:.0f} x {d * 1e3:.0f} mm frame has no room for rails "
            f"between {lx * 1e3:.0f} x {ly * 1e3:.0f} mm legs"
        )
    if lower_rails is not None and lower_rails < 0:
        raise ValueError("frame_unit: lower_rails is a height above the legs' bottom")
    ring_from = foot + (0.0 if lower_rails is None else lower_rails + rz)
    if h - rz <= ring_from + 1e-9:
        raise ValueError(
            f"frame_unit: a {h * 1e3:.0f} mm frame is not tall enough for its rings "
            f"({rz * 1e3:.0f} mm rails, foot {foot * 1e3:.0f} mm)"
        )

    members: list[Member] = []
    joints: list[tuple[str, str]] = []
    corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
    cx = w / 2 - lx / 2  # leg centres
    cy = d / 2 - ly / 2
    top_z = h - rz / 2

    # The ring on top: two full-width rails on the legs, two depth rails between them.
    for iy, sy in enumerate((-1.0, 1.0)):
        y = sy * (d / 2 - r / 2)
        members.append(Member(f"rail_top_x{iy}", rails_role, (-w / 2, y, top_z), (w / 2, y, top_z), wide=2))
    for ix, sx in enumerate((-1.0, 1.0)):
        x = sx * (w / 2 - r / 2)
        members.append(
            Member(f"rail_top_y{ix}", rails_role, (x, -(d / 2 - r), top_z), (x, d / 2 - r, top_z), wide=2)
        )
    for i, (sx, sy) in enumerate(corners):
        members.append(Member(f"leg{i}", legs_role, (sx * cx, sy * cy, foot), (sx * cx, sy * cy, h - rz), wide=0))
    if lower_rails is not None:
        low_z = foot + lower_rails + rz / 2
        for iy, sy in enumerate((-1.0, 1.0)):
            y = sy * (d / 2 - r / 2)
            members.append(
                Member(f"rail_low_x{iy}", rails_role, (-(w / 2 - lx), y, low_z), (w / 2 - lx, y, low_z), wide=2)
            )
        for ix, sx in enumerate((-1.0, 1.0)):
            x = sx * (w / 2 - r / 2)
            members.append(
                Member(f"rail_low_y{ix}", rails_role, (x, -(d / 2 - ly), low_z), (x, d / 2 - ly, low_z), wide=2)
            )
    # Three bracketed joints at every corner where a leg meets two rails.
    for i, (sx, sy) in enumerate(corners):
        ix, iy = (0 if sx < 0 else 1), (0 if sy < 0 else 1)
        joints += [
            (f"leg{i}", f"rail_top_x{iy}"),
            (f"leg{i}", f"rail_top_y{ix}"),
            (f"rail_top_x{iy}", f"rail_top_y{ix}"),
        ]
        if lower_rails is not None:
            joints += [
                (f"leg{i}", f"rail_low_x{iy}"),
                (f"leg{i}", f"rail_low_y{ix}"),
                (f"rail_low_x{iy}", f"rail_low_y{ix}"),
            ]
    caps = tuple((f"rail_top_x{iy}", end) for iy in (0, 1) for end in ("frm", "to"))
    feet = tuple(f"leg{i}" for i in range(4)) if foot > 0 else ()
    board = ((w, d, top), (0.0, 0.0, h + top / 2)) if top > 0 else None
    if template != "enclosure":
        return FramePlan(tuple(members), tuple(joints), caps, feet, board)

    def section_of(member: Member) -> Section:
        if member.tag.startswith("leg"):
            return (leg_w, leg_d)
        if member.tag.startswith("rail_"):
            return (rail_w, rail_d)
        return _section(section)

    sheets, leaf, bays = _clad(
        members, joints, section_of, role, panels, openings or {}, door, panel,
        mount=panel_mount, clearance=panel_clearance, seat=panel_seat, step=panel_step,
    )
    return FramePlan(tuple(members), tuple(joints), caps, feet, None, sheets, leaf, bays)


# A face of the box: the axis it looks along and which way is out, its two
# axes (u, v), and the members around it — u low, u high, v low (whose
# centre line the panels sit on), v high.
_FACE = {
    "front": (1, -1.0, 0, 2, ("leg0", "leg1", "rail_low_x0", "rail_top_x0")),
    "back": (1, 1.0, 0, 2, ("leg3", "leg2", "rail_low_x1", "rail_top_x1")),
    "left": (0, -1.0, 1, 2, ("leg0", "leg3", "rail_low_y0", "rail_top_y0")),
    "right": (0, 1.0, 1, 2, ("leg1", "leg2", "rail_low_y1", "rail_top_y1")),
    "top": (2, 1.0, 0, 1, ("rail_top_y0", "rail_top_y1", "rail_top_x0", "rail_top_x1")),
}


def _clad(
    members: list[Member],
    joints: list[tuple[str, str]],
    section_of,
    role: str,
    panels: Optional[Sequence[str]],
    openings: dict,
    door: Optional[str],
    thickness: float,
    *,
    mount: str = "slot",
    clearance: float = 0.001,
    seat: Optional[float] = None,
    step: float = 0.0,
) -> tuple[
    tuple[tuple[str, Point3, Point3], ...], Optional[tuple[Point3, Point3, str]], dict[str, tuple[str, str, str, str]],
]:
    """An enclosure's cladding on a box frame: frames each opening with
    mid-members (appended to `members` / `joints`) and returns the panels
    for the bays, the door leaf and the four members around each panel.
    A `slot` panel runs into the slots of the members around it, on their
    centre line; a `bracket` one is a clearance short of its bay and sits
    outside the brackets that hold it."""
    faces = FACES if panels is None else tuple(panels)
    for face in (*faces, *openings):
        if face not in FACES:
            raise ValueError(f"frame_unit: a face is one of {'/'.join(FACES)}, not {face!r}")
    if door is not None:
        if door not in openings:
            raise ValueError(f"frame_unit: door={door!r} needs an opening on that face (openings={{{door!r}: ...}})")
        if door == "top":
            raise ValueError("frame_unit: a door goes on a side face, not the top")
    by_tag = {m.tag: m for m in members}

    def bounds(member: Member) -> tuple[Point3, Point3]:
        return member.bounds(section_of(member))

    def extent(member: Member, axis: int) -> float:
        return member.size(section_of(member))[axis]

    sheets: list[tuple[str, Point3, Point3]] = []
    framed: dict[str, tuple[str, str, str, str]] = {}
    leaf: Optional[tuple[Point3, Point3, str]] = None
    for face in FACES:
        n, out, u, v, (ulo, uhi, vlo, vhi) = _FACE[face]
        a0, a1 = bounds(by_tag[ulo])[1][u], bounds(by_tag[uhi])[0][u]
        b0, b1 = bounds(by_tag[vlo])[1][v], bounds(by_tag[vhi])[0][v]
        plane = by_tag[vlo].centre[n]

        def at(pu: float, pv: float, pn: float = plane) -> Point3:
            p = [0.0, 0.0, 0.0]
            p[n], p[u], p[v] = pn, pu, pv
            return (p[0], p[1], p[2])

        bays = [((a0, a1), (b0, b1), (ulo, uhi, vlo, vhi))]
        hole = openings.get(face)
        if hole is not None:
            try:
                (u0, u1), (v0, v1) = hole
            except (TypeError, ValueError):
                raise ValueError(f"frame_unit: an opening is ((lo, hi), (lo, hi)) along the face, not {hole!r}") from None
            post = extent(Member("probe", role, at(0.0, b0), at(0.0, b1)), u)
            rail = extent(Member("probe", role, at(a0, 0.0), at(a1, 0.0)), v)
            lo_u = a0 if u0 is None else float(u0)
            hi_u = a1 if u1 is None else float(u1)
            lo_v = b0 if v0 is None else float(v0)
            hi_v = b1 if v1 is None else float(v1)
            # Every side that stops short of the edge needs a member of its
            # own and a strip of panel beyond it worth the member.
            if (
                (u0 is not None and lo_u - post < a0 + _MIN_BAY)
                or (u1 is not None and hi_u + post > a1 - _MIN_BAY)
                or (v0 is not None and lo_v - rail < b0 + _MIN_BAY)
                or (v1 is not None and hi_v + rail > b1 - _MIN_BAY)
                or hi_u - lo_u < _MIN_BAY
                or hi_v - lo_v < _MIN_BAY
            ):
                raise ValueError(
                    f"frame_unit: the {face} opening {hole!r} does not fit its face — inside "
                    f"({a0:.3f}, {a1:.3f}) x ({b0:.3f}, {b1:.3f}) with a {post * 1e3:.0f} mm member and "
                    f"{_MIN_BAY * 1e3:.0f} mm of panel beside every side that stops short (None runs to the edge)"
                )
            bays = []
            sides = {"lo_u": ulo, "hi_u": uhi}
            if u0 is not None:
                tag = f"{face}_post0"
                members.append(Member(tag, role, at(lo_u - post / 2, b0), at(lo_u - post / 2, b1)))
                joints += [(tag, vlo), (tag, vhi)]
                sides["lo_u"] = tag
                bays.append(((a0, lo_u - post), (b0, b1), (ulo, tag, vlo, vhi)))
            if u1 is not None:
                tag = f"{face}_post1"
                members.append(Member(tag, role, at(hi_u + post / 2, b0), at(hi_u + post / 2, b1)))
                joints += [(tag, vlo), (tag, vhi)]
                sides["hi_u"] = tag
                bays.append(((hi_u + post, a1), (b0, b1), (tag, uhi, vlo, vhi)))
            if v0 is not None:
                tag = f"{face}_rail0"
                members.append(Member(tag, role, at(lo_u, lo_v - rail / 2), at(hi_u, lo_v - rail / 2)))
                joints += [(tag, sides["lo_u"]), (tag, sides["hi_u"])]
                bays.append(((lo_u, hi_u), (b0, lo_v - rail), (sides["lo_u"], sides["hi_u"], vlo, tag)))
            if v1 is not None:
                tag = f"{face}_rail1"
                members.append(Member(tag, role, at(lo_u, hi_v + rail / 2), at(hi_u, hi_v + rail / 2)))
                joints += [(tag, sides["lo_u"]), (tag, sides["hi_u"])]
                bays.append(((lo_u, hi_u), (hi_v + rail, b1), (sides["lo_u"], sides["hi_u"], tag, vhi)))
            if face == door:
                # Lapping half a member over each edge, just proud of the
                # face: it slides over the panels beside it.
                lap = min(post, rail) / 2
                around = [by_tag[t] for t in (ulo, uhi, vlo, vhi)]
                outer = (min(bounds(m)[0][n] for m in around) if out < 0 else max(bounds(m)[1][n] for m in around))
                size = [0.0, 0.0, 0.0]
                size[n], size[u], size[v] = thickness, hi_u - lo_u + 2 * lap, hi_v - lo_v + 2 * lap
                centre = at((lo_u + hi_u) / 2, (lo_v + hi_v) / 2, outer + out * (_DOOR_GAP + thickness / 2))
                leaf = ((size[0], size[1], size[2]), centre, face)
        if face not in faces:
            continue
        placed = {m.tag: m for m in members}
        for k, ((p0, p1), (q0, q1), frame) in enumerate(bays):
            size = [0.0, 0.0, 0.0]
            if mount == "bracket":
                # A clearance short of the bay all round, on the maker's
                # grid, outside the brackets it is bolted to — flush with
                # the thinnest member around it unless the seat is given.
                across, up = _floor_to(p1 - p0 - 2 * clearance, step), _floor_to(q1 - q0 - 2 * clearance, step)
                if across <= 0 or up <= 0:
                    raise ValueError(f"frame_unit: the {face} bay is too small for a panel bolted to its brackets")
                inner = seat if seat is not None else max(min(extent(placed[t], n) for t in frame) / 2 - thickness, 0.0)
                normal = plane + out * (inner + thickness / 2)
            else:
                across, up = p1 - p0 + 2 * _PANEL_INSERT, q1 - q0 + 2 * _PANEL_INSERT
                normal = plane
            size[n], size[u], size[v] = thickness, across, up
            tag = face if len(bays) == 1 else f"{face}{k}"
            sheets.append((tag, (size[0], size[1], size[2]), at((p0 + p1) / 2, (q0 + q1) / 2, normal)))
            framed[tag] = frame
    return tuple(sheets), leaf, framed


def frame_loads_declared(loads) -> list[tuple[str, float, bool, str]]:
    """The loads a frame unit's record carries, as (member, kg, spread,
    ends): a template's `loads=` mapping (a member's tag -> kg, or ->
    `{"kg": ..., "spread": ..., "ends": ...}`) or a `FrameUnit`'s list."""
    if not loads:
        return []
    out = []
    if isinstance(loads, Mapping):
        for tag, value in loads.items():
            if isinstance(value, Mapping):
                unknown = set(value) - {"kg", "spread", "ends"}
                if unknown or "kg" not in value:
                    raise ValueError(f"frame_unit: loads[{tag!r}] takes kg, spread and ends, not {sorted(value)}")
                out.append((str(tag), value["kg"], bool(value.get("spread", False)), str(value.get("ends", "supported"))))
            else:
                out.append((str(tag), value, False, "supported"))
        return out
    for tag, kg, spread, ends in loads:
        out.append((str(tag), kg, bool(spread), str(ends)))
    return out


def _tapped(have: Optional[str], end: str) -> str:
    """A member's tap after `end` is threaded too."""
    return end if have in (None, end) else "both"


def _floor_to(value: float, step: float) -> float:
    """`value` cut down to a multiple of `step` (as it stands without one)."""
    if step <= 0:
        return value
    return math.floor(value / step + 1e-6) * step


def _corner_frame(
    a: Member, b: Member, size_a: Point3, size_b: Point3, interior: Point3,
) -> tuple[Point3, int, float, int, float, int, float]:
    """The inside corner of a bracketed joint between two perpendicular
    members, where the bracket goes: the corner point — where the face of
    `a` that looks into the unit meets the face of `b` that does — then
    `a`'s axis and the way (+1 / -1) `a` runs from the corner, the same for
    `b`, the fold axis (the third one) and the breadth the two members
    share along it."""
    ja, jb = a.axis, b.axis
    if ja == jb:
        raise ValueError(f"FrameUnit: members {a.tag!r} and {b.tag!r} are parallel — nothing to bracket")
    i = next(k for k in range(3) if k not in (ja, jb))
    lo_a = [a.centre[k] - size_a[k] / 2 for k in range(3)]
    hi_a = [a.centre[k] + size_a[k] / 2 for k in range(3)]
    lo_b = [b.centre[k] - size_b[k] / 2 for k in range(3)]
    hi_b = [b.centre[k] + size_b[k] / 2 for k in range(3)]
    c = [0.0, 0.0, 0.0]
    c[ja] = lo_b[ja] if interior[ja] < b.centre[ja] else hi_b[ja]
    c[jb] = lo_a[jb] if interior[jb] < a.centre[jb] else hi_a[jb]
    lo_i, hi_i = max(lo_a[i], lo_b[i]), min(hi_a[i], hi_b[i])
    if hi_i <= lo_i + 1e-9:
        raise ValueError(
            f"FrameUnit: members {a.tag!r} and {b.tag!r} do not lie side by side — nothing to bracket"
        )
    c[i] = (lo_i + hi_i) / 2
    # Each flange runs along its member away from the other one — which,
    # in the middle of a rail, is not where the rail's own centre lies.
    sa = 1.0 if c[ja] > b.centre[ja] else -1.0
    sb = 1.0 if c[jb] > a.centre[jb] else -1.0
    return (c[0], c[1], c[2]), ja, sa, jb, sb, i, hi_i - lo_i


def _profile_look(
    scene, name: str, member: Member, size: Point3, layer: Optional[Path] = None, prim: Optional[str] = None,
) -> bool:
    """Draws a frame member as an extrusion, its length (the prim's z) turned
    along the member's axis and scaled to the cut length, tinted the member's
    colour (clear or black anodising). With `layer` / `prim` — the pack's own
    profile, authored at its real cross-section (x along `w`, y along `d`)
    one metre long and centred — only the length is scaled; without them
    the library's T-slot (`tslot` for a square section, `tslot_2` for a
    1 : 2 one) is scaled to the section too. Collision stays the box either
    way. Returns False, leaving the box, when no library shape fits."""
    w_axis, d_axis = member.across()
    w, d = size[w_axis], size[d_axis]
    length = size[member.axis]
    square = abs(w - d) < 1e-9
    axes = (w_axis, d_axis, member.axis)
    if square and _perm_sign(axes) < 0:
        axes = (d_axis, w_axis, member.axis)  # a square section reads the same either way round
    if layer is None:
        if square:
            shape = "tslot"
        elif abs(d - 2 * w) < 1e-9:
            shape = "tslot_2"
        elif abs(w - 2 * d) < 1e-9:
            shape, axes, w, d = "tslot_2", (d_axis, w_axis, member.axis), d, w  # the short side first
        else:
            return False
        layer, prim = shape_path(shape), f"/Shapes/{shape}"
        columns = _columns(axes, (w, d, length), flip=2)
    else:
        columns = _columns(axes, (1.0, 1.0, length), flip=2)
    scene.set_obstacle_visual_asset(name, str(layer), str(prim), _transform(columns), color_override=True)
    scene.set_obstacle_material(name)
    return True


def _sheet_mm(size: Point3) -> tuple[str, str, str]:
    """A sheet's width, height and thickness in mm, as its BOM line reads:
    the thinnest side is the thickness, the other two in axis order (across,
    then up — or x then y for a sheet lying flat)."""
    t_axis = min(range(3), key=lambda k: size[k])
    w, h = (size[k] for k in range(3) if k != t_axis)
    return (
        str(_plain(round(w * 1000.0))), str(_plain(round(h * 1000.0))),
        str(_plain(round(size[t_axis] * 1000.0, 1))),
    )


def _clear(material: str) -> bool:
    """A see-through sheet — by its material, whatever the grade
    (`acrylic-economy` is acrylic)."""
    return material.split("-")[0] in _CLEAR_SHEETS


def _sheet_colour(material: str) -> Color:
    return CLEAR_SHEET if _clear(material) else STEEL


def _sheet_look(scene, name: str, material: str) -> None:
    if _clear(material):
        scene.set_obstacle_material(name, metalness=0.0, roughness=0.08, opacity=_CLEAR_OPACITY)
    else:
        _finish(scene, name, _PAINT)


class FrameUnit:
    """A frame built member by member from a system pack — for the shapes no
    template has (an L-shaped bench, a camera post with an outrigger, a
    cover with an opening). Place members in the unit's own frame (metres:
    floor centre, x along the width, before `yaw`), say which pairs are
    joined, where a cap or a foot goes, then `build()`:

        F = bt.parts.FrameUnit(scene, "rig", catalog="misumi/hfs/6-series", finish="black")
        leg = F.member("leg", (0.0, 0.0, 0.05), (0.0, 0.0, 0.72))
        beam = F.member("beam", (0.0, 0.0, 0.72), (1.14, 0.0, 0.72), section="3060")
        F.joint(leg, beam)          # one bracket, with the bolts and nuts it takes
        F.cap(beam, "to")
        F.foot(leg, "adjuster_pad") # screws into the leg: the leg is ordered with an end tap
        F.load(beam, 20.0)          # kg at its middle, for bt.assembly.check_frames
        built = F.build()

    Every member is a box the robot can hit, cut to a length the pack sells
    (matched against the profile's `length_mm` range and step — 1140.5 is a
    length on a 0.5 mm grid, 1140.3 is refused with the nearest) and weighed
    by the pack's kg/m. A rectangular profile (`w` x `d`) stands on edge when
    horizontal and turns its `d` side along x when vertical, unless `wide=`
    says which axis across the member the `d` side takes. With
    `detail="full"` (the default with a catalog) the members are drawn as
    the pack's own profile where it ships one (a `visual` authored at the
    real cross-section, `visual_scale: length`) and as the shape library's
    generic T-slot extrusion otherwise, tinted for clear or black anodising;
    the brackets and caps are drawn as the pack's own articles where it
    ships a `visual` for them (a bracket authored with its fold corner at
    the origin, a cap as a plate with +z outward) and as the library's
    bracket and a plain plate otherwise, the feet as the library's adjuster
    — all out of collision — and counted; bolts and nuts sit inside the
    slots and are not drawn at all, but they are still counted, as items of
    the unit (`<name>/hardware/bolts` — a line of the bill with no body in
    the scene). The BOM is the cut list: the
    unit on the group line, one line per profile length and end machining
    (`tap`), one per hardware article — a cap line per section where the
    pack sells them that way (`cap_3030`, `cap_3060` …), a foot line per
    kind and section. Where the pack sells its brackets as sets
    (`bracket_set`), a joint is one line — the bracket with its bolts and
    nuts, the two-row set where the members share a face that broad —
    unless the pack's `hardware` is `loose`. Changing `detail` changes
    none of it. `panel` closes a bay with a sheet — set into the slots, or
    bolted to tapped brackets in its corners, where it is the pack's
    article with its holes if the pack sells it — and `door` hangs a leaf
    over an opening; they collide, and they are counted on lines of their
    own in either mode.

    Without a catalog give `section=` (metres, a square side or `(w, d)`):
    the members are one line (`structure.frame`, `model=` / `manufacturer=`)
    and nothing is counted."""

    def __init__(
        self,
        scene,
        name: str,
        *,
        catalog: Optional["CatalogRef"] = None,
        section: Optional[Union[float, Section]] = None,
        position: Point2 | Point3 = (0.0, 0.0),
        yaw: float = 0.0,
        detail: Optional[str] = None,
        model: Optional[str] = None,
        manufacturer: Optional[str] = None,
        color: Optional[Color] = None,
        **params,
    ) -> None:
        self.scene = scene
        self.name = name
        self.spec = None
        self.params: dict = {}
        self.attributes: dict = {}
        if catalog is not None:
            from ._spec import Spec

            self.spec = Spec.load(catalog)
            self.spec.expect_generator("frame_unit")
            self.params = {key: self.spec.default(key) for key in self.spec.params()}
            for key in list(params):
                if key in self.params:
                    self.params[key] = self.spec.choose(key, params.pop(key))
            manufacturer = manufacturer or self.spec.manufacturer
        self.attributes = params
        self.mode = _detail(detail, self.spec is not None)
        self.model = model
        self.manufacturer = manufacturer
        self._section_given = None if section is None else _section(section)
        self._color = color
        self.x, self.y = float(position[0]), float(position[1])
        self.z0 = float(position[2]) if len(position) > 2 else 0.0
        self.yaw = float(yaw)
        self._members: dict[str, Member] = {}
        self._joints: list[tuple] = []  # (a, b) or (a, b, the point its bracket faces)
        self._caps: list[tuple[str, str]] = []
        self._feet: list[Union[str, tuple[str, str]]] = []  # a leg, or (a horizontal member, its end)
        self._foot_kind: Optional[str] = None
        self._loads: dict[str, tuple[float, bool, str]] = {}  # the member -> (kg, spread, ends)
        self._slabs: list[tuple[str, Point3, Point3, Optional[str]]] = []
        self._panels: list[tuple[str, Point3, Point3, str, str, Optional[tuple[str, str, str, str]]]] = []
        self._door: Optional[tuple[Point3, Point3, str, Optional[str]]] = None
        self._frames: list[tuple[str, Point3]] = []
        # What `build` records on the unit's part; a template states its own call.
        self._generator: Optional[tuple[str, dict]] = None
        self._profile_roles = (
            [
                c["role"]
                for c in self.spec.components()
                if str(c.get("category", "")).endswith(".profile")
            ]
            if self.spec is not None
            else []
        )

    # ------------------------------------------------------------ authoring

    def profile_role(self, section: Optional[str] = None) -> str:
        """The pack's profile component for `section` — its role
        (`profile_3030`), the role without the `profile_` prefix (`3030`),
        or, left out, the first profile the pack declares."""
        if self.spec is None:
            return "profile"
        if not self._profile_roles:
            raise ValueError(f"{self.spec.id}: this pack declares no profile component")
        if section is None:
            return self._profile_roles[0]
        for role in self._profile_roles:
            if role == section or role == f"profile_{section}":
                return role
        raise ValueError(
            f"{self.spec.id}: no profile {section!r} — it sells "
            + " / ".join(self._profile_roles)
        )

    @staticmethod
    def _short(role: str) -> str:
        return role.removeprefix("profile_")

    def section(self, role: Optional[str] = None) -> Section:
        """A profile's cross-section (w, d), metres — from the pack's
        `dimensions_mm.w` / `.d` (`d` defaults to `w`), or `section=`
        without a catalog."""
        if self.spec is not None:
            role = role or self.profile_role()
            w = self.spec.dimension_mm(role, "w", None)
            if w is None:
                raise ValueError(f"{self.spec.id}: profile {role!r} declares no dimensions_mm.w")
            d = self.spec.dimension_mm(role, "d", w)
            return (w / 1000.0, (w if d is None else d) / 1000.0)
        if self._section_given is None:
            raise ValueError("FrameUnit: section= (metres) is required without a catalog")
        return self._section_given

    def member(
        self, tag: str, frm: Point3, to: Point3, *, section: Optional[str] = None, wide: Optional[int] = None,
        tap: Optional[str] = None,
    ) -> str:
        """A profile from `frm` to `to` (local metres, along one axis), cut
        from the pack's profile `section` (default: its first). For a
        rectangular profile `wide` is the axis across the member its `d`
        side runs along (default: x for a vertical member, z for a
        horizontal one — on edge). `tap` threads an end (`frm`, `to` or
        `both`, see [`tap`][botrail.parts.FrameUnit.tap]). Returns `tag`."""
        if tag in self._members:
            raise ValueError(f"FrameUnit: a member named {tag!r} is already placed")
        if tap is not None and tap not in _TAPS:
            raise ValueError(f"FrameUnit: a member's tap is one of {'/'.join(_TAPS)}, not {tap!r}")
        member = Member(
            tag, self.profile_role(section), tuple(float(v) for v in frm), tuple(float(v) for v in to), wide, tap,  # type: ignore[arg-type]
        )
        member.across()  # validates the geometry now, not at build
        self._members[tag] = member
        return tag

    def tap(self, tag: str, end: str) -> None:
        """An end tap on the `frm` or `to` end of a member (`both` for the
        two): the thread a screw-in foot, a caster or a screw joint goes
        into. It is machining the maker does to order, so it shows in the
        profile's part number where the pack sells it
        (`HFS6-3030-800-LTP` — `frm` is the article's left end, `to` its
        right) and nowhere in the picture."""
        member = self._members.get(tag)
        if member is None:
            raise ValueError(f"FrameUnit: no member {tag!r} to tap")
        if end not in _TAPS:
            raise ValueError(f"FrameUnit: a member is tapped at {'/'.join(_TAPS)}, not {end!r}")
        self._members[tag] = replace(member, tap=_tapped(member.tap, end))

    def joint(self, a: str, b: str, *, toward: Optional[Point3] = None) -> None:
        """A bracketed butt joint between two members — one bracket
        (`rules.brackets_per_joint`), with its bolts and nuts. The bracket
        sits in the corner the two make that faces the middle of the unit,
        or the one that faces `toward` (a local point): a second joint of
        the same pair facing the other way puts a bracket either side of
        the member that butts, as a cross member in the middle of a rail
        takes them."""
        for tag in (a, b):
            if tag not in self._members:
                raise ValueError(f"FrameUnit: no member {tag!r} to join")
        if a == b:
            raise ValueError("FrameUnit: a joint needs two different members")
        self._joints.append((a, b) if toward is None else (a, b, tuple(float(v) for v in toward)))

    def cap(self, tag: str, end: str) -> None:
        """A frame cap on the `frm` or `to` end of a member."""
        if tag not in self._members:
            raise ValueError(f"FrameUnit: no member {tag!r} to cap")
        self._members[tag].end(end)
        self._caps.append((tag, end))

    def foot(self, tag: str, kind: Optional[str] = None, *, end: Optional[str] = None) -> None:
        """A foot under the lower end of a vertical member — or, with
        `end` (`frm` / `to`), under that end of a horizontal one, where a
        frame stands on its lower ring. The member should already stop a
        foot's height above the floor — a foot fills the gap it leaves, or
        stands as tall as the pack says its article is. `kind` picks among
        the feet the pack sells (its `foot` component's `kind` — an
        adjuster unit on a plate, a screw-in adjuster pad, a unit with a
        caster; default the pack's own), one kind to a unit; the article
        follows the member's section. A kind that screws into the profile
        (`rules.foot_tap`) goes under a leg, whose lower end it taps."""
        member = self._members.get(tag)
        if member is None:
            raise ValueError(f"FrameUnit: no member {tag!r} to stand on a foot")
        if member.axis == 2:
            if end is not None:
                raise ValueError(f"FrameUnit: member {tag!r} is vertical — its foot goes under its lower end")
        elif end is None:
            raise ValueError(
                f"FrameUnit: member {tag!r} is not vertical — a foot goes under a leg, or under an end "
                "(end='frm' / 'to') of a horizontal member"
            )
        else:
            member.end(end)
        if kind is not None:
            if self._foot_kind not in (None, kind):
                raise ValueError(f"FrameUnit: one kind of foot to a unit — {self._foot_kind!r} is already under a leg")
            self._foot_kind = kind
        self._feet.append(tag if end is None else (tag, end))

    def load(self, tag: str, kg: float, *, spread: bool = False, ends: str = "supported") -> None:
        """What a horizontal member carries, for the maker's deflection
        guide ([`bt.assembly.check_frames`][botrail.assembly.check_frames]):
        `kg` at its middle, or with `spread` evenly along it. `ends` is how
        its two ends are held — `supported` (free to turn: the safe
        reading, and how a single profile is rated) or `fixed` (how a
        member of a bracketed frame unit is rated). Nothing is built from
        it: the load is kept on the unit's record and rated against the
        pack's stiffness figures when asked."""
        member = self._members.get(tag)
        if member is None:
            raise ValueError(f"FrameUnit: no member {tag!r} to load")
        if member.axis == 2:
            raise ValueError(f"FrameUnit: member {tag!r} is vertical — the deflection guide rates beams")
        if not (isinstance(kg, (int, float)) and kg > 0):
            raise ValueError(f"FrameUnit: the load on {tag!r} is a mass in kg, not {kg!r}")
        if ends not in _BEAM_ENDS:
            raise ValueError(f"FrameUnit: a loaded member's ends are {'/'.join(_BEAM_ENDS)}, not {ends!r}")
        if tag in self._loads:
            raise ValueError(f"FrameUnit: member {tag!r} already carries a declared load")
        self._loads[tag] = (float(kg), bool(spread), ends)

    def slab(self, tag: str, size: Point3, at: Point3, *, role: Optional[str] = None) -> str:
        """A board or a panel: a box (local size and centre) that collides.
        With `role`, the pack's component of that role is its BOM line."""
        if tag in self._members or any(t == tag for t, _, _, _ in self._slabs):
            raise ValueError(f"FrameUnit: {tag!r} is already used")
        self._slabs.append((tag, tuple(float(v) for v in size), tuple(float(v) for v in at), role))  # type: ignore[arg-type]
        return tag

    def panel(
        self, tag: str, size: Point3, at: Point3, *, material: str = "PC", mount: str = "slot",
        around: Optional[Sequence[str]] = None,
    ) -> str:
        """A sheet closing a bay: a box (local size and centre, its
        thinnest side the thickness) that collides, drawn see-through for a
        clear `material` (PC, acrylic, PET). Panels are counted by size —
        one BOM line per `material` and width x height
        (`<name>/panels/PET-905x700`).

        `mount="slot"` (the default) sets it into the slots of the members
        around it; it carries no part number. `mount="bracket"` bolts it to
        the brackets in the four corners of its bay — `around` names the
        members there (low and high along the sheet's first axis, then
        along its second): where two of them are joined, that joint's
        bracket is the tapped one that takes a panel screw, and where they
        are not, a tapped bracket is added. Each such panel takes four
        screws, and where the pack sells the sheet — in that `material`,
        thickness and size — its line is the article ordered with its four
        holes (`PYA4H-905-700-5-F883-G678-N5`)."""
        if any(t == tag for t, *_ in self._panels):
            raise ValueError(f"FrameUnit: a panel named {tag!r} is already placed")
        size_ = tuple(float(v) for v in size)
        if min(size_) <= 0:
            raise ValueError(f"FrameUnit: panel {tag!r} needs a positive size, not {size}")
        if mount not in PANEL_MOUNTS:
            raise ValueError(f"FrameUnit: a panel's mount is one of {'/'.join(PANEL_MOUNTS)}, not {mount!r}")
        frame: Optional[tuple[str, str, str, str]] = None
        if mount == "bracket":
            if around is None or len(around) != 4:
                raise ValueError(
                    f"FrameUnit: panel {tag!r} is bolted to brackets — around= names the four members "
                    "around its bay (low and high along its first axis, then along its second)"
                )
            for other in around:
                if other not in self._members:
                    raise ValueError(f"FrameUnit: no member {other!r} around panel {tag!r}")
            frame = (around[0], around[1], around[2], around[3])
        self._panels.append((tag, size_, tuple(float(v) for v in at), material, mount, frame))  # type: ignore[arg-type]
        return tag

    def door(self, size: Point3, at: Point3, *, material: str = "PC", model: Optional[str] = None) -> str:
        """The leaf that closes an opening: a box (local size and centre)
        that collides, `<name>/door`, drawn like a panel of `material`, with
        a frame of the same name at its centre and a BOM line of its own
        (`structure.door`, `model` or one made from its size). It stands
        closed; how it opens is the cell's — `scene.add_linear_axis` on
        `<name>/door` makes it a sliding or a lifting door."""
        if self._door is not None:
            raise ValueError("FrameUnit: one door per unit")
        size_ = tuple(float(v) for v in size)
        if min(size_) <= 0:
            raise ValueError(f"FrameUnit: the door needs a positive size, not {size}")
        self._door = (size_, tuple(float(v) for v in at), material, model)  # type: ignore[assignment]
        return f"{self.name}/door"

    def frame(self, tag: str, at: Point3) -> None:
        """A named frame `<name>/<tag>` at a local point (the unit's yaw applies)."""
        self._frames.append((tag, tuple(float(v) for v in at)))  # type: ignore[arg-type]

    def plan(
        self, plan: FramePlan, *, panel_material: str = "PC", door_model: Optional[str] = None,
        panel_mount: str = "slot", foot_kind: Optional[str] = None,
    ) -> "FrameUnit":
        """Everything a template planned, in one go — an enclosure's panels
        and door in `panel_material`, the panels mounted the way the plan
        was made for (`panel_mount`), the feet of `foot_kind`."""
        for member in plan.members:
            self.member(
                member.tag, member.frm, member.to,
                section=None if member.role == "profile" else member.role, wide=member.wide, tap=member.tap,
            )
        for a, b in plan.joints:
            self.joint(a, b)
        for tag, end in plan.caps:
            self.cap(tag, end)
        for tag in plan.feet:
            self.foot(tag, foot_kind)
        if plan.board is not None:
            size, at = plan.board
            self.slab("top", size, at, role="top")
        for tag, size, at in plan.panels:
            self.panel(tag, size, at, material=panel_material, mount=panel_mount, around=plan.bays.get(tag))
        if plan.door is not None:
            size, at, _face = plan.door
            self.door(size, at, material=panel_material, model=door_model)
        return self

    # ---------------------------------------------------------------- build

    def _world(self, p: Point3) -> Point3:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (self.x + c * p[0] - s * p[1], self.y + s * p[0] + c * p[1], self.z0 + p[2])

    def _colour(self) -> Color:
        if self._color is not None:
            return self._color
        if any("black" in str(v).lower() for v in self.params.values()):
            return BLACK_ANODIZED
        return ALUMINIUM

    def _size(self, member: Member) -> Point3:
        return member.size(self.section(member.role))

    def _extent(self) -> tuple[Point3, Point3]:
        los, his = [], []
        for member in self._members.values():
            lo, hi = member.bounds(self.section(member.role))
            los.append(lo)
            his.append(hi)
        if not los:
            raise ValueError("FrameUnit: place at least one member before build()")
        return (
            (min(p[0] for p in los), min(p[1] for p in los), min(p[2] for p in los)),
            (max(p[0] for p in his), max(p[1] for p in his), max(p[2] for p in his)),
        )

    def _cap_role(self, member: Member) -> Optional[str]:
        """The cap article for a member's section: `cap_<section>` where the
        pack sells caps per section, else its one `cap`, else none."""
        if self.spec is None:
            return None
        per_section = f"cap_{self._short(member.role)}"
        if self.spec.has_component(per_section):
            return per_section
        return "cap" if self.spec.has_component("cap") else None

    def _bracket_dims(self, a: Member, b: Member, role: str = "bracket") -> tuple[float, float, float]:
        """(leg, width, thickness) of a bracket, metres: the pack's
        `dimensions_mm` for that bracket article (`leg` / `width` /
        `thickness`), else in proportion to the smaller section the way a
        30 mm system's bracket is (28 x 20, 4.5 thick)."""
        s = min(*self.section(a.role), *self.section(b.role))

        def dim(key: str, ratio: float) -> float:
            value = _mm(self.spec.dimension_mm(role, key, None)) if self.spec is not None else None
            return value if value else s * ratio

        return dim("leg", 28 / 30), dim("width", 20 / 30), dim("thickness", 4.5 / 30)

    def build(self) -> Built:
        scene, name, spec, q = self.scene, self.name, self.spec, _yaw_quat(self.yaw)
        built = Built(name)
        colour = self._colour()
        lo, hi = self._extent()
        interior = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2)
        full = self.mode == "full"

        def has(role: str) -> bool:
            return spec is not None and spec.has_component(role)

        # ---- What the pack is asked for, settled before anything is placed:
        # a length it does not cut, an end tap it does not machine, a foot it
        # does not sell under that leg, a panel bolted to brackets it does
        # not have — each stops the unit here.
        footed = has("foot") and bool(self._feet)
        foot_kind: Optional[str] = None
        foot_kinded = footed and spec.local("foot", "kind") is not None  # type: ignore[union-attr]
        foot_sectioned = footed and spec.local("foot", "section") is not None  # type: ignore[union-attr]
        if self._foot_kind is not None and self._feet:
            if not foot_kinded:
                raise ValueError(
                    f"{'FrameUnit' if spec is None else spec.id}: a foot of kind {self._foot_kind!r} needs a pack "
                    "that sells its feet by kind"
                )
        if foot_kinded:
            foot_kind = spec.choose("kind", self._foot_kind, role="foot")  # type: ignore[union-attr]
        taps = {tag: member.tap for tag, member in self._members.items()}
        standing = [(foot, None) if isinstance(foot, str) else (foot[0], foot[1]) for foot in self._feet]
        screwed = foot_kind is not None and foot_kind in (spec.rule("foot_tap") or ())  # type: ignore[union-attr]
        for tag, end in standing if screwed else ():
            # A foot that screws into the leg: the leg's lower end is tapped.
            member = self._members[tag]
            if end is not None:
                raise ValueError(
                    f"{spec.id}: a foot of kind {foot_kind!r} screws into the end of a leg — "  # type: ignore[union-attr]
                    f"member {tag!r} is horizontal"
                )
            taps[tag] = _tapped(taps[tag], "frm" if member.frm[2] <= member.to[2] else "to")
        feet: list[tuple[str, Optional[str], dict, str]] = []  # the member, its end, what the foot is ordered by, its group
        for tag, end in standing if footed else ():
            values = dict(self.params)
            if foot_kinded:
                values["kind"] = foot_kind
            group = f"{name}/hardware/feet"
            if foot_sectioned:
                values["section"] = spec.choose("section", self._short(self._members[tag].role), role="foot")  # type: ignore[union-attr]
                group += f"/{values['section']}"
            spec.part_number("foot", **values)  # type: ignore[union-attr] — a kind not sold under this section stops here
            feet.append((tag, end, values, group))

        cuts: dict[str, tuple[float, Optional[str], dict]] = {}  # tag -> (mm, tap, what the profile is ordered by)
        for tag, member in self._members.items():
            mm = round(member.length * 1000.0, 3)
            tap = taps[tag]
            values = dict(self.params)
            if spec is not None:
                mm = float(spec.choose("length_mm", mm, role=member.role))
                if spec.local(member.role, "tap") is not None:
                    values["tap"] = spec.choose("tap", tap or "none", role=member.role)
                elif tap is not None:
                    raise ValueError(
                        f"{spec.id}: profile {self._short(member.role)!r} is not sold with an end tap "
                        f"(member {tag!r})"
                    )
            cuts[tag] = (mm, tap, {**values, "length_mm": mm})

        def corner(a_tag: str, b_tag: str, facing: Optional[Point3]) -> tuple:
            """Where the bracket of a joint goes: the corner the two
            members make that faces `facing` (the middle of the unit
            unless the joint or a panel says otherwise)."""
            a, b = self._members[a_tag], self._members[b_tag]
            return _corner_frame(a, b, self._size(a), self._size(b), interior if facing is None else facing)

        # Panels bolted to brackets: each takes the brackets in the four
        # corners of its bay — the joint's own where the two members are
        # joined (a joint holds one panel; one that already faces the bay
        # first), one more where they are not.
        pairs = [(pair[0], pair[1]) for pair in self._joints]
        faces: list[Optional[Point3]] = [pair[2] if len(pair) > 2 else None for pair in self._joints]
        held: dict[int, Point3] = {}  # the joint -> the centre of the panel it holds
        added: list[tuple[str, str, Point3]] = []
        bolted = 0
        for tag, _size, at, _material, mount, around in self._panels:
            if mount != "bracket" or around is None:
                continue
            bolted += 1
            ulo, uhi, vlo, vhi = around
            for a_tag, b_tag in ((ulo, vlo), (ulo, vhi), (uhi, vlo), (uhi, vhi)):
                want = corner(a_tag, b_tag, at)[0]
                free = [j for j, pair in enumerate(pairs) if j not in held and set(pair) == {a_tag, b_tag}]
                facing = [j for j in free if math.dist(corner(*pairs[j], faces[j])[0], want) < 1e-9]
                if facing or free:
                    held[(facing or free)[0]] = at
                else:
                    added.append((a_tag, b_tag, at))
        # Every bracket: the members it joins, the point its corner faces,
        # and whether it holds a panel.
        joints: list[tuple[str, str, Optional[Point3], bool]] = [
            (a, b, held.get(j, faces[j]), j in held) for j, (a, b) in enumerate(pairs)
        ] + [(a, b, at, True) for a, b, at in added]

        set_family = has("bracket_set")
        hardware = str(self.params.get("hardware", "set" if set_family else "loose"))
        wide_from = _mm(spec.rule("wide_bracket_from_mm")) if spec is not None else None

        def bracket_role(room: float, panel: bool) -> Optional[str]:
            """The bracket article for a joint: the plain bracket that takes
            its bolts and nuts as lines of their own, or one of the pack's
            sets — the wide one where the members share a face that broad,
            the tapped one where the bracket holds a panel."""
            if not panel and (hardware == "loose" or not set_family):
                return "bracket" if has("bracket") else None
            suffix = "_tapped" if panel else ""
            wide = wide_from is not None and room >= wide_from - 1e-9
            for role in ([f"bracket_set_wide{suffix}"] if wide else []) + [f"bracket_set{suffix}"]:
                if has(role):
                    return role
            if panel:
                raise ValueError(
                    f"{spec.id}: this pack sells no tapped bracket, so a panel cannot be bolted to its "  # type: ignore[union-attr]
                    "frame — mount='slot' sets it into the slots"
                )
            return "bracket" if has("bracket") else None

        placed: list[tuple[int, str, tuple]] = []  # the joint, its bracket article, where the bracket goes
        for j, (a_tag, b_tag, facing_at, holds) in enumerate(joints):
            if spec is None:
                break
            frame = corner(a_tag, b_tag, facing_at)
            role = bracket_role(frame[6], holds)
            if role is not None:
                placed.append((j, role, (self._members[a_tag], self._members[b_tag], frame)))

        def sheet_mm(size: Point3) -> tuple[float, float, float]:
            """A sheet's long side, short side and thickness in mm — how a
            panel is ordered (the long side first)."""
            t_axis = min(range(3), key=lambda k: size[k])
            sides = sorted((round(size[k] * 1000.0, 3) for k in range(3) if k != t_axis), reverse=True)
            return sides[0], sides[1], round(size[t_axis] * 1000.0, 3)

        def sheet_article(size: Point3, material: str, mount: str) -> tuple[Optional[dict], Optional[str]]:
            """What a bolted panel is ordered by where the pack lists it in
            that material — its sides, thickness and the pitch of its four
            holes. A sheet the pack does not supply is a plain line; one it
            supplies but not at this size keeps its holes and its hardware
            and says so on its line, the way the maker's own design tool
            lists a non-standard panel."""
            if mount != "bracket" or not has("panel"):
                return None, None
            sold = spec.local("panel", "material")  # type: ignore[union-attr]
            if not isinstance(sold, dict) or material not in (sold.get("values") or ()):
                return None, None
            long, short, thick = sheet_mm(size)
            # The holes sit where the brackets' taps are: a fixed way in
            # from the frame, so a clearance less from the sheet's edge.
            edge = float(spec.rule("panel_hole_inset_mm", 12.0)) - float(spec.rule("panel_clearance_mm", 1.0))  # type: ignore[union-attr]
            values = {**self.params, "material": material}
            for key, value in (
                ("thickness_mm", thick), ("width_mm", long), ("height_mm", short),
                ("pitch_w_mm", long - 2 * edge), ("pitch_h_mm", short - 2 * edge),
            ):
                if spec.local("panel", key) is None:  # type: ignore[union-attr]
                    values[key] = value
                    continue
                try:
                    values[key] = spec.choose(key, value, role="panel")  # type: ignore[union-attr]
                except ValueError:
                    return None, f"not a size {spec.id} lists"  # type: ignore[union-attr]
            return values, None

        sheet_values = [sheet_article(size, material, mount) for _tag, size, _at, material, mount, _ in self._panels]

        # ---- Members: the massing, grouped by profile, cut length and end
        # machining so the BOM carries one line per part number.
        groups: dict[tuple[str, float, Optional[str]], list[str]] = {}
        for member in self._members.values():
            size = self._size(member)
            mm, tap, _values = cuts[member.tag]
            if spec is not None:
                cut = f"l{_plain(mm)}" + (f"-{tap}" if tap else "")
                oname = f"{name}/profiles/{self._short(member.role)}/{cut}/{member.tag}"
            else:
                oname = f"{name}/members/{member.tag}"
            made = scene.add_box(oname, size=size, position=self._world(member.centre), quaternion=q, color=colour)
            _finish(scene, made, _ANODIZED)
            if full:
                # The pack's own profile (its real cross-section, stretched to
                # the cut) where it ships one; the library's T-slot otherwise.
                own = spec.visual(member.role) if spec is not None else None
                if own is not None and spec.visual_scale(member.role) == "length":  # type: ignore[union-attr]
                    _profile_look(scene, made, member, size, own[0], own[1])
                elif own is not None:
                    _load_visual(scene, spec, member.role, made)
                else:
                    _profile_look(scene, made, member, size)
            built.obstacles.append(made)
            groups.setdefault((member.role, mm, tap), []).append(made)

        # Boards and panels: massing too.
        for tag, size, at, _role in self._slabs:
            made = scene.add_box(f"{name}/{tag}", size=size, position=self._world(at), quaternion=q, color=STEEL)
            _finish(scene, made, _PAINT)
            built.obstacles.append(made)
        # Panels and the door leaf: massing too, counted after the frame.
        sheets: dict[str, list[str]] = {}
        sheet_rows: dict[str, tuple[str, Optional[dict]]] = {}
        for (tag, size, at, material, mount, _around), (values, unlisted) in zip(self._panels, sheet_values):
            w_mm, h_mm, t_mm = _sheet_mm(size)
            group = f"{name}/panels/{''.join(c if c.isalnum() else '_' for c in material)}-{w_mm}x{h_mm}"
            made = scene.add_box(f"{group}/{tag}", size=size, position=self._world(at), quaternion=q,
                                 color=_sheet_colour(material))
            _sheet_look(scene, made, material)
            built.obstacles.append(made)
            sheets.setdefault(group, []).append(made)
            text = f"{material} panel {w_mm}x{h_mm} t{t_mm}"
            if mount == "bracket":
                holes = int(spec.rule("panel_holes", 4) or 4) if spec is not None else 4
                text += f", {holes} holes" + (f" ({unlisted})" if unlisted else "")
            sheet_rows[group] = (text, values)
        leaf_row: Optional[str] = None
        if self._door is not None:
            size, at, material, door_model = self._door
            made = scene.add_box(f"{name}/door", size=size, position=self._world(at), quaternion=q,
                                 color=_sheet_colour(material))
            _sheet_look(scene, made, material)
            built.obstacles.append(made)
            scene.add_frame(f"{name}/door", position=self._world(at), quaternion=q)
            built.frames.append(f"{name}/door")
            w_mm, h_mm, t_mm = _sheet_mm(size)
            leaf_row = door_model or f"{material} door {w_mm}x{h_mm} t{t_mm}"

        def pin_sheets() -> None:
            for group, names in sheets.items():
                text, values = sheet_rows[group]
                if values is None:
                    scene.set_part(group, kind="group", category="structure.frame.panel", qty=len(names), model=text)
                else:
                    # The sheet as the maker cuts and drills it to order.
                    scene.set_part(
                        group, kind="group", category=spec.category("panel", "structure.frame.panel"),  # type: ignore[union-attr]
                        qty=len(names), catalog=spec.catalog_ref, manufacturer=self.manufacturer,  # type: ignore[union-attr]
                        model=spec.part_number("panel", **values), description=text,  # type: ignore[union-attr]
                        **_kg(spec.mass_kg("panel", **values)),  # type: ignore[union-attr]
                    )
            if leaf_row is not None:
                scene.set_part(f"{name}/door", category="structure.door", qty=1, model=leaf_row)

        for tag, at in self._frames:
            scene.add_frame(f"{name}/{tag}", position=self._world(at), quaternion=q)
            built.frames.append(f"{name}/{tag}")

        # Hardware: the brackets, caps and feet are residents in both detail
        # modes (the BOM stands on them), drawn only in full — and never
        # collided. The bolts and nuts in the slots have no body: items.
        def hidden(made: str, drawn: bool) -> str:
            scene.set_obstacle_enabled(made, False)
            if not drawn:
                scene.set_obstacle_visible(made, False)
            built.obstacles.append(made)
            return made

        # A pack that sells its brackets as sets keeps a line per article —
        # plain, wide, tapped — so they stand in groups of their own.
        bracket_groups: dict[str, str] = {}
        bracket_counts: dict[str, int] = {}
        per_joint = int(spec.rule("brackets_per_joint", 1) or 1) if spec is not None else 1
        for j, role, (a, b, frame) in placed:
            c, ja, sa, jb, sb, i, room = frame
            leg, width, thickness = self._bracket_dims(a, b, role)
            width = min(width, room)
            group = f"{name}/hardware/brackets"
            if set_family:
                group += "/" + ("loose" if role == "bracket" else role.removeprefix("bracket_"))
            bracket_groups[role] = group
            own = spec.visual(role)  # type: ignore[union-attr]
            # The resident is the bracket's own box, in the inside corner
            # of the joint with its flanges along the two members.
            centre = list(c)
            centre[ja] += sa * leg / 2
            centre[jb] += sb * leg / 2
            box = [0.0, 0.0, 0.0]
            box[ja], box[jb], box[i] = leg, leg, width
            for k in range(per_joint):
                suffix = f"{j}" + (f"_{k}" if per_joint > 1 else "")
                made = scene.add_box(
                    f"{group}/{suffix}", size=(box[0], box[1], box[2]),
                    position=self._world((centre[0], centre[1], centre[2])), quaternion=q, color=DARK_STEEL,
                )
                _finish(scene, made, _CAST_METAL)
                hidden(made, full)
                bracket_counts[role] = bracket_counts.get(role, 0) + 1
                if not full:
                    continue
                if own is not None:
                    # The pack's article: authored with its fold corner at
                    # the origin, one flange along +x, the other along +y,
                    # the width centred on z — turned onto the members.
                    columns = _columns((ja, jb, i), (sa, sb, 1.0), flip=2)
                    shift = [0.0, 0.0, 0.0]
                    shift[ja], shift[jb] = -sa * leg / 2, -sb * leg / 2
                    scene.set_obstacle_visual_asset(
                        made, str(own[0]), own[1], _transform(columns, (shift[0], shift[1], shift[2])),
                        color_override=False,
                    )
                    scene.set_obstacle_material(made)
                elif _load_trim(
                    scene, built, spec, role, f"{name}/trim/bracket{suffix}", self._world(c), q,
                    parameters=self.params, leg=leg, width=width, thickness=thickness,
                ):
                    scene.set_obstacle_visible(made, False)
                else:
                    # The library's bracket: a unit box whose (-x, -y) corner
                    # is the fold, scaled to (leg, leg, width).
                    columns = _columns((ja, jb, i), (sa * leg, sb * leg, width), flip=2)
                    scene.set_obstacle_visual_asset(
                        made, str(shape_path("bracket")), "/Shapes/bracket", _transform(columns), color_override=False,
                    )
                    scene.set_obstacle_material(made)
        cap_rows: dict[str, tuple[str, int]] = {}
        for k, (tag, end) in enumerate(self._caps):
            member = self._members[tag]
            role = self._cap_role(member)
            if role is None:
                continue
            size = self._size(member)
            w_axis, d_axis = member.across()
            thickness = _mm(spec.dimension_mm(role, "thickness", _CAP_THICKNESS * 1000.0)) or _CAP_THICKNESS  # type: ignore[union-attr]
            point = list(member.end(end))
            outward = 1.0 if point[member.axis] > member.centre[member.axis] else -1.0
            point[member.axis] += outward * thickness / 2
            plate = [0.0, 0.0, 0.0]
            plate[w_axis], plate[d_axis], plate[member.axis] = size[w_axis], size[d_axis], thickness
            group = f"{name}/hardware/caps" if role == "cap" else f"{name}/hardware/caps/{self._short(member.role)}"
            made = scene.add_box(
                f"{group}/{k}", size=(plate[0], plate[1], plate[2]),
                position=self._world((point[0], point[1], point[2])), quaternion=q, color=CAP_BLACK,
            )
            _finish(scene, made, _PLASTIC)
            hidden(made, full)
            cap_rows[group] = (role, cap_rows.get(group, (role, 0))[1] + 1)
            if not full:
                continue
            own = spec.visual(role)  # type: ignore[union-attr]
            if own is not None:
                # The pack's cap: a plate authored in the section's frame (x
                # along w, y along d), centred, its outer face toward +z.
                columns = _columns((w_axis, d_axis, member.axis), (1.0, 1.0, outward), flip=0)
                scene.set_obstacle_visual_asset(made, str(own[0]), own[1], _transform(columns), color_override=False)
                scene.set_obstacle_material(made)
            elif _load_trim(
                scene, built, spec, role, f"{name}/trim/cap{k}", self._world((point[0], point[1], point[2])), q,
                parameters=self.params, w=size[w_axis], d=size[d_axis], thickness=thickness,
            ):
                scene.set_obstacle_visible(made, False)
        foot_rows: dict[str, tuple[dict, int]] = {}
        stated = _mm(spec.dimension_mm("foot", "height", None)) if footed else None  # type: ignore[union-attr]
        for k, (tag, end, values, group) in enumerate(feet):
            member = self._members[tag]
            size = self._size(member)
            across = max(size[axis] for axis in member.across())
            if end is None:
                bottom = min(member.frm[2], member.to[2])
                under = (member.centre[0], member.centre[1])
            else:
                # Under the corner at that end of a horizontal member: half
                # a section in from the end.
                point = list(member.end(end))
                point[member.axis] += (-1.0 if point[member.axis] > member.centre[member.axis] else 1.0) * across / 2
                bottom = member.centre[2] - size[2] / 2
                under = (point[0], point[1])
            # As tall as the pack says the article is; else the gap the member
            # leaves above the unit's floor (30 mm under one that leaves none).
            rise = stated or (bottom if bottom > 1e-6 else 0.03)
            at = (under[0], under[1], bottom - rise / 2)
            pad = _mm(spec.dimension_mm("foot", "pad", across * 1200.0)) or across * 1.2  # type: ignore[union-attr]
            oname = f"{group}/{k}"
            if full and not spec.trim("foot"):  # type: ignore[union-attr]
                made = shaped_box(scene, oname, "adjuster", (pad, pad, rise), self._world(at), quaternion=q)
                built.obstacles.append(made)
            else:
                made = scene.add_box(oname, size=(pad, pad, rise), position=self._world(at), quaternion=q, color=DARK_STEEL)
                hidden(made, False)
                if full:
                    _load_trim(
                        scene, built, spec, "foot", f"{name}/trim/foot{k}", self._world(at), q,
                        parameters=self.params, section=across, height=rise, pad=pad,
                    )
            foot_rows[group] = (values, foot_rows.get(group, (values, 0))[1] + 1)

        # The bill: the unit, then one line per profile length, then the hardware.
        extent = tuple(round((hi[i] - lo[i]) * 1000.0) for i in range(3))
        label = f"{extent[0]}x{extent[1]}x{extent[2]}"
        generator = self._generator or self._snapshot()
        if spec is None:
            scene.set_part(
                name, kind="group", category="structure.frame", qty=1, generator=generator,
                **_identity(self.model or f"frame unit {label}", self.manufacturer, self.attributes),
            )
            pin_sheets()
            return built

        section_label = self._section_label()
        recorded = {key: str(_plain(value)) for key, value in {**self.params, **spec.specs()}.items()}
        scene.set_part(
            name, kind="group", category="structure.frame", qty=1, catalog=spec.catalog_ref,
            manufacturer=self.manufacturer, model=self.model or f"frame unit {label} ({section_label})",
            description=spec.name, generator=generator,
            **{**recorded, "section_mm": section_label, **self.attributes},
        )
        for (role, mm, tap), names in sorted(groups.items(), key=lambda item: (item[0][0], -item[0][1], item[0][2] or "")):
            prefix = names[0].rsplit("/", 1)[0]
            values = cuts[names[0].rsplit("/", 1)[1]][2]
            scene.set_part(
                prefix, kind="group", category=spec.category(role, "structure.frame.profile"), qty=len(names),
                catalog=spec.catalog_ref, manufacturer=self.manufacturer,
                model=spec.part_number(role, **values), **_kg(spec.mass_kg(role, **values)),
            )
        for role, count in bracket_counts.items():
            # The brackets stand in the scene, so their line is the group's.
            scene.set_part(
                bracket_groups[role], kind="group", category=spec.category(role, "structure.frame.hardware"),
                qty=count, catalog=spec.catalog_ref, manufacturer=self.manufacturer,
                model=spec.part_number(role, **self.params), **_kg(spec.mass_kg(role, **self.params)),
            )
        nuts_per = int(spec.rule("nuts_per_bracket", 2) or 0)
        bolts_per = int(spec.rule("bolts_per_bracket", nuts_per) or 0)
        # What a bracket takes that it does not come with — its bolts and
        # nuts — and the screws of the bolted panels: counted, not placed.
        for role, plural, qty in (
            ("bolt", "bolts", bracket_counts.get("bracket", 0) * bolts_per),
            ("nut", "nuts", bracket_counts.get("bracket", 0) * nuts_per),
            ("panel_screw", "panel_screws", bolted * int(spec.rule("panel_holes", 4) or 0)),
        ):
            if has(role) and qty:
                scene.set_part(
                    f"{name}/hardware/{plural}", kind="item", parent=name,
                    category=spec.category(role, "structure.frame.hardware"), qty=qty,
                    catalog=spec.catalog_ref, manufacturer=self.manufacturer,
                    model=spec.part_number(role, **self.params), **_kg(spec.mass_kg(role, **self.params)),
                )
        for group, (role, count) in cap_rows.items():
            scene.set_part(
                group, kind="group", category=spec.category(role, "structure.frame.hardware"), qty=count,
                catalog=spec.catalog_ref, manufacturer=self.manufacturer,
                model=spec.part_number(role, **self.params), **_kg(spec.mass_kg(role, **self.params)),
            )
        for group, (values, count) in foot_rows.items():
            scene.set_part(
                group, kind="group",
                category=spec.category("foot", "structure.frame.hardware"), qty=count,
                catalog=spec.catalog_ref, manufacturer=self.manufacturer,
                model=spec.part_number("foot", **values), **_kg(spec.mass_kg("foot", **values)),
            )
        for tag, _size, _at, role in self._slabs:
            if role is not None and spec.has_component(role):
                scene.set_part(
                    f"{name}/{tag}", category=spec.category(role, "structure.frame.panel"), qty=1,
                    catalog=spec.catalog_ref, manufacturer=self.manufacturer,
                    model=spec.part_number(role, **self.params), **_kg(spec.mass_kg(role, **self.params)),
                )
        pin_sheets()
        return built

    def _section_label(self) -> str:
        labels = []
        for role in sorted({m.role for m in self._members.values()}):
            w, d = self.section(role)
            labels.append(f"{_plain(round(w * 1000.0, 3))}x{_plain(round(d * 1000.0, 3))}")
        return " + ".join(labels)

    def _snapshot(self) -> Optional[tuple[str, dict]]:
        """The unit as it stands at `build` — what was placed, not how the
        calls came — as the record a rebuild replays (`_frame_unit_replay`)."""
        return _record("FrameUnit", {
            "catalog": _pack_arg(self.spec), "section": self._section_given,
            "position": (self.x, self.y, self.z0), "yaw": self.yaw, "detail": self.mode,
            "model": self.model, "manufacturer": self.manufacturer, "color": self._color,
            "params": {**self.params, **self.attributes},
            "members": [
                (m.tag, None if m.role == "profile" else m.role, m.frm, m.to, m.wide, m.tap)
                for m in self._members.values()
            ],
            "joints": self._joints, "caps": self._caps, "feet": self._feet, "foot_kind": self._foot_kind,
            "slabs": self._slabs, "panels": self._panels, "door": self._door, "frames": self._frames,
            "loads": [(tag, kg, spread, ends) for tag, (kg, spread, ends) in self._loads.items()],
        })


def _frame_unit_replay(
    scene, name: str, *, catalog=None, section=None, position=(0.0, 0.0), yaw=0.0, detail=None,
    model=None, manufacturer=None, color=None, params=None, members=(), joints=(), caps=(), feet=(),
    slabs=(), panels=(), door=None, frames=(), foot_kind=None, loads=(),
) -> Built:
    """A `FrameUnit` built again from the record its `build` left (one
    written before members had taps and panels a mount reads the same)."""
    unit = FrameUnit(
        scene, name, catalog=catalog, section=section, position=position, yaw=yaw, detail=detail,
        model=model, manufacturer=manufacturer, color=color, **(params or {}),
    )
    for tag, profile, frm, to, wide, *more in members:
        unit.member(tag, frm, to, section=profile, wide=wide, tap=more[0] if more else None)
    for a, b, *more in joints:
        unit.joint(a, b, toward=more[0] if more else None)
    for tag, end in caps:
        unit.cap(tag, end)
    for foot in feet:
        tag, end = (foot, None) if isinstance(foot, str) else foot
        unit.foot(tag, foot_kind, end=end)
    for tag, kg, spread, ends in frame_loads_declared(loads):
        unit.load(tag, kg, spread=spread, ends=ends)
    for tag, size, at, role in slabs:
        unit.slab(tag, size, at, role=role)
    for tag, size, at, material, *more in panels:
        mount, around = more if more else ("slot", None)
        unit.panel(tag, size, at, material=material, mount=mount, around=around)
    if door is not None:
        size, at, material, door_model = door
        unit.door(size, at, material=material, model=door_model)
    for tag, at in frames:
        unit.frame(tag, at)
    return unit.build()


def frame_unit(
    scene,
    name: str,
    size: Optional[Point3] = None,
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    catalog: Optional["CatalogRef"] = None,
    template: str = "table",
    detail: Optional[str] = None,
    section: Optional[Union[str, float, Section]] = None,
    legs: Optional[str] = None,
    rails: Optional[str] = None,
    lower_rails: Optional[float] = 0.0,
    feet: Optional[Union[bool, str]] = None,
    foot: Optional[float] = None,
    top: Optional[float] = None,
    panels: Optional[Sequence[str]] = None,
    openings: Optional[dict] = None,
    door: Optional[str] = None,
    panel: float = 0.005,
    panel_material: str = "PC",
    panel_mount: Optional[str] = None,
    door_model: Optional[str] = None,
    loads: Optional[Mapping[str, Any]] = None,
    yaw: float = 0.0,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Optional[Color] = None,
    **attributes,
) -> Built:
    """An aluminium-frame unit from a template — `table`: four legs under a
    ring of rails, `size = (width, depth, height)` the frame's envelope,
    standing on the floor at `position` (its centre, x, y[, floor z]),
    turned by `yaw`. Adds the frame `<name>/top` at the centre of the top
    face (the board's, if `top` gives one a thickness) and pins the unit
    (`structure.frame`) on the group.

    `enclosure`: a machine guard — the same box of twelve members, its
    lower ring flush with the bottom so it stands on a base (`position`
    with the base's top as its z; no feet unless asked), clad with
    `panel`-thick sheets of `panel_material` in the slots of the members
    on the faces `panels` names (default all five: `front` -y, `back`,
    `left`, `right`, `top`). `openings={face: ((lo, hi), (lo, hi))}` cuts
    one opening in a face — the unit's own coordinates along the face's
    two axes (x, z for front and back; y, z for the sides; x, y for the
    top), `None` for a side that runs to the edge — framed by mid-posts and
    mid-rails that join the cut list; `door=face` hangs a leaf over that
    face's opening, `<name>/door`, standing closed just proud of the face
    (drive it with `scene.add_linear_axis`). Panels are BOM lines by size
    and the door one line (`door_model` names it). `panel_mount` is how
    the sheets are held: `"slot"` sets them into the slots, without part
    numbers; `"bracket"` bolts each to the brackets in the corners of its
    bay — a millimetre short of the bay all round, four tapped brackets
    and four screws to a sheet, and, where the pack sells sheets of that
    material and thickness, the line is the article ordered with its
    holes. The default is `"bracket"` where the pack sells the tapped
    bracket and the sheet, `"slot"` otherwise.

    With `catalog=` — the id of a frame *system* pack (a maker's profile
    series: profiles by the millimetre, brackets, bolts, nuts, caps, feet),
    or a package directory — the members are cut to lengths the pack sells,
    from the profile `section` chosen (`"3030"`; default the pack's first;
    `legs=` / `rails=` give the legs and the rails a profile of their own —
    a rectangular rail stands on edge, a rectangular leg turns its wide side
    along the width), and the BOM is the cut list: one line per profile
    length (`HFS6-3030-1140` x2 …), one per hardware article, counted from
    the joints the way the makers' own standard units are (see
    [`frame_unit_plan`][botrail.parts.frame_unit_plan]). The brackets are
    the pack's sets where it sells them (a bracket with its bolts and
    nuts, one line — the wide one where two members share a face that
    broad), or with `hardware="loose"` the plain bracket and its bolts and
    nuts on lines of their own. `lower_rails` is the lower ring's height
    above the legs' bottom (`None` for none); `feet` puts the pack's feet
    under the legs — `True`, or the kind where the pack sells several
    (`"adjuster_pad"` screws into the legs, which are then ordered with an
    end tap) — and `foot` is the height they stand the legs off the floor
    (metres; the pack's own figure where it states one, and 30 mm of room
    under the legs where the pack sells no feet at all). Left out, a
    table stands on feet when the pack sells one of a stated height; a
    pack that sizes `width_mm` / `depth_mm` / `height_mm` may leave `size`
    out. Without a catalog `section` is the profile's side in metres (or
    `(w, d)`) and the unit is one line.

    `loads` says what the horizontal members carry, by their tags
    (`{"rail_top_x0": 20.0}` — kg at the middle of the front top rail; or
    `{"kg": 20.0, "spread": True, "ends": "fixed"}` for a load spread
    along it and ends held as in a bracketed unit; see
    [`FrameUnit.load`][botrail.parts.FrameUnit.load]). It builds nothing:
    [`bt.assembly.check_frames`][botrail.assembly.check_frames] rates each
    against the deflection guide the pack carries.

    `detail="full"` (the default with a catalog) draws the members as T-slot
    extrusions (the pack's own profile, or the shape library's `tslot`,
    tinted for the finish) and adds the brackets, caps and feet — decoration
    that never collides. The members are what a robot can hit in either
    mode, and the BOM is the same in either mode.

    The call is recorded on the unit's part, so
    [`rebuild`][botrail.parts.rebuild] can build it again with one argument
    changed — also after the cell has been through a project file."""
    call = {
        "size": size, "position": position, "template": template, "detail": detail, "section": section,
        "legs": legs, "rails": rails, "lower_rails": lower_rails, "feet": feet, "foot": foot, "top": top,
        "panels": panels, "openings": openings, "door": door, "panel": panel, "panel_material": panel_material,
        "panel_mount": panel_mount, "door_model": door_model, "loads": loads, "yaw": yaw, "model": model,
        "manufacturer": manufacturer, "color": color,
        **attributes,
    }
    spec = None
    params: dict = {}
    side: Optional[Section] = None
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("frame_unit")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        keys = ("width_mm", "depth_mm", "height_mm")
        if size is not None:
            for key, value in zip(keys, size):
                if key in spec.params():
                    params[key] = spec.choose(key, round(float(value) * 1000.0, 3))
        sized = [_sized(params, key, side_) for key, side_ in zip(keys, size or (None, None, None))]
        if any(v is None for v in sized):
            # A system pack sells profiles, not a size: the template's default stands.
            sized = [v if v is not None else default for v, default in zip(sized, (1.2, 0.8, 0.75))]
        size = (float(sized[0]), float(sized[1]), float(sized[2]))
    elif size is None:
        raise ValueError("frame_unit: size is required without a catalog")
    elif section is None or isinstance(section, str):
        raise ValueError("frame_unit: section (metres) is required without a catalog")
    else:
        side = _section(section)

    unit = FrameUnit(
        scene, name, catalog=None if spec is None else catalog, section=side, position=position, yaw=yaw,
        detail=detail, model=model, manufacturer=manufacturer, color=color, **params, **attributes,
    )
    if panel_mount is not None and panel_mount not in PANEL_MOUNTS:
        raise ValueError(f"frame_unit: panel_mount is one of {'/'.join(PANEL_MOUNTS)}, not {panel_mount!r}")
    cladding: dict = {"panels": panels, "openings": openings, "door": door, "panel": panel}
    foot_kind = feet if isinstance(feet, str) else None
    if spec is not None:
        default_role = unit.profile_role(None if section is None else str(section))
        legs_role = unit.profile_role(legs) if legs is not None else default_role
        rails_role = unit.profile_role(rails) if rails is not None else default_role
        sells_feet = spec.has_component("foot")
        stated = _mm(spec.dimension_mm("foot", "height", None)) if sells_feet else None
        if feet is None:
            # A guard stands on the base it guards; a table on the floor — on
            # the pack's foot where it states how tall that stands, or on
            # one as tall as the caller says.
            feet = foot is not None or (template == "table" and stated is not None)
        if feet and foot is None:
            if sells_feet and stated is None:
                raise ValueError(
                    f"{spec.id}: this pack does not say how tall its feet stand — give foot= "
                    "(metres from the floor to the legs' lower ends)"
                )
            # A pack that sells no feet leaves the room for them: 30 mm under
            # the legs, and nothing on the bill.
            foot = stated if stated is not None else 0.03
        if template == "enclosure":
            # Bolted to the brackets where the pack sells what that takes:
            # the tapped bracket, and the sheet in this material.
            sold = spec.local("panel", "material") if spec.has_component("panel") else None
            sells = isinstance(sold, dict) and panel_material in (sold.get("values") or ())
            if panel_mount is None:
                panel_mount = "bracket" if sells and spec.has_component("bracket_set_tapped") else "slot"
            if panel_mount == "bracket":
                grid = spec.local("panel", "width_mm") if sells else None
                cladding.update(
                    panel_mount="bracket",
                    panel_clearance=_mm(spec.rule("panel_clearance_mm", 1.0)) or 0.001,
                    panel_seat=_mm(spec.rule("panel_seat_mm")),
                    panel_step=(_mm(grid.get("step")) or 0.0) if isinstance(grid, dict) else 0.0,
                )
        if top is None and template == "table" and spec.has_component("top"):
            top = _mm(spec.dimension_mm("top", "thickness", 20.0)) or 0.02
        plan = frame_unit_plan(
            template, size, unit.section(default_role), lower_rails=lower_rails, foot=(foot or 0.0) if feet else 0.0,
            top=top or 0.0, role=default_role, legs=unit.section(legs_role), rails=unit.section(rails_role),
            legs_role=legs_role, rails_role=rails_role, **cladding,
        )
    else:
        if legs is not None or rails is not None:
            raise ValueError("frame_unit: legs= and rails= name a pack's profiles — give catalog=")
        assert side is not None
        if template == "enclosure" and panel_mount == "bracket":
            cladding.update(panel_mount="bracket")
        plan = frame_unit_plan(
            template, size, side, lower_rails=lower_rails, foot=foot or 0.0, top=top or 0.0, **cladding,
        )
    unit.plan(
        plan, panel_material=panel_material, door_model=door_model, panel_mount=cladding.get("panel_mount", "slot"),
        foot_kind=foot_kind,
    )
    for tag, kg, spread, ends in frame_loads_declared(loads):
        unit.load(tag, kg, spread=spread, ends=ends)
    unit.frame("top", (0.0, 0.0, size[2] + (top or 0.0)))
    if unit.model is None:
        w, d, h = (round(v * 1000.0) for v in size)
        unit.model = f"{template} {w}x{d}x{h}" + (f" ({unit._section_label()})" if spec is not None else "")
    unit.attributes = {
        "template": template,
        "width_mm": str(_plain(round(size[0] * 1000.0, 3))),
        "depth_mm": str(_plain(round(size[1] * 1000.0, 3))),
        "height_mm": str(_plain(round(size[2] * 1000.0, 3))),
        **unit.attributes,
    }
    unit._generator = _record("frame_unit", {**call, "catalog": _pack_arg(spec)})
    return unit.build()


_REBUILD = {"frame_unit": frame_unit, "FrameUnit": _frame_unit_replay}


# --------------------------------------------------------- fabricated parts
# What a cell's builder has *made* rather than bought: a base plate, an
# adapter, a bracket. It has no part number to look up — it has a material,
# a thickness, a size and, once things are bolted to it, holes. botrail does
# not draw it (no tolerances, no surface finish, no views); it names it,
# weighs it and says where its holes are (`bt.assembly.bolt_on`,
# `bt.assembly.hole_table`), which is what a shop is asked to quote.

#: Nominal densities (kg/m³) for a plate's mass — the figures the JIS mass
#: tables compute with: JIS H 4000 for the aluminium alloys, 7.85 for steel
#: (JIS G 3193), JIS G 4304 for the stainless. A material that is not here
#: needs `density=`; nothing is guessed.
MATERIALS: dict[str, float] = {
    "A5052": 2680.0,
    "A6061": 2700.0,
    "SS400": 7850.0,
    "S45C": 7850.0,
    "SUS304": 7930.0,
}


def fabricate(
    scene,
    name: str,
    *,
    material: str,
    kind: Optional[str] = None,
    finish: Optional[str] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    density: Optional[float] = None,
    category: Optional[str] = None,
    description: Optional[str] = None,
    qty: int = 1,
    generator: Optional[tuple[str, dict]] = None,
    **attributes,
) -> str:
    """Identifies a *made* part — a plate, an adapter, a bracket — on the
    obstacle or the group `name`: what it is made of rather than what it is
    ordered as. The part carries its `material` and `finish`; a box also
    carries what a plate is specified by, read off the box itself — the
    `thickness_mm` (its smallest side), `length_mm` and `width_mm` — and
    its `mass_kg` where the material's density is known (`MATERIALS`, or
    `density=` in kg/m³).

    The category is `fabricated.plate` for a box and `fabricated` for
    anything else. The `model` is the drawing number you give it; left
    out, it is what the part is called and made from (`adapter (A5052
    t12 190x190)`), so the same plate in two cells of a line is one line
    of the bill, and two plates that merely share a blank are two. Parts
    drilled alike under different names want one `model`. Returns the
    kind it pinned to.

    The holes are not typed in here: they follow from what is bolted to
    the part ([`bt.assembly.bolt_on`][botrail.assembly.bolt_on]) and are
    listed by [`bt.assembly.hole_table`][botrail.assembly.hole_table]."""
    names = scene.obstacle_names
    is_group = any(_under(other, name) for other in names)
    if kind is None:
        if is_group:
            kind = "group"
        elif name in names:
            kind = "obstacle"
        else:
            raise ValueError(f"fabricate: {name!r} is not an obstacle or a group of obstacles in this scene")
    if kind not in ("obstacle", "group"):
        raise ValueError("fabricate: a made part is an obstacle or a group (kind=)")
    figures: dict = {"material": material}
    if finish is not None:
        figures["finish"] = finish
    size = scene.obstacle_box(name) if kind == "obstacle" and name in names else None
    if size is not None:
        thickness, width, length = sorted(float(v) for v in size)
        figures.update(
            thickness_mm=_plain(round(thickness * 1000.0, 3)),
            length_mm=_plain(round(length * 1000.0, 3)),
            width_mm=_plain(round(width * 1000.0, 3)),
        )
        rho = density if density is not None else MATERIALS.get(material)
        if rho is not None:
            figures["mass_kg"] = round(thickness * width * length * float(rho), 3)
        if model is None:
            model = (f"{name.rsplit('/', 1)[-1]} ({material} t{figures['thickness_mm']} "
                     f"{figures['length_mm']}x{figures['width_mm']})")
    if model is None:
        model = f"{name.rsplit('/', 1)[-1]} ({material})"
    return scene.set_part(
        name, kind=kind, category=category or ("fabricated.plate" if size is not None else "fabricated"),
        model=model, manufacturer=manufacturer, description=description, qty=qty, generator=generator,
        **{**figures, **attributes},
    )


def plate(
    scene,
    name: str,
    size: Point3,
    position: Point3,
    quaternion=None,
    *,
    material: str,
    finish: Optional[str] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    density: Optional[float] = None,
    color: Optional[Color] = None,
    collide: bool = True,
    description: Optional[str] = None,
    **attributes,
) -> Built:
    """A made plate: a box `size` (metres) with its centre at `position`,
    identified as a fabricated part ([`fabricate`][botrail.parts.fabricate]
    — material, thickness, length and width, mass) and drawn as bare
    metal. `collide=False` keeps it out of the collision check (a spacer
    under a robot's base, which the base stands on).

        bt.parts.plate(scene, "base/adapter", (0.19, 0.19, 0.012), (0, 0, 0.766), material="A5052")
        bt.assembly.bolt_on(scene, "base/arm_mount", "arm", onto="base/adapter", pattern=..., fastener=...)

    What is bolted to it decides its holes; the call is recorded, so
    [`rebuild`][botrail.parts.rebuild] makes it again at another size."""
    call = {
        "size": size, "position": position, "quaternion": quaternion, "material": material, "finish": finish,
        "model": model, "manufacturer": manufacturer, "density": density, "color": color, "collide": collide,
        "description": description, **attributes,
    }
    if min(float(v) for v in size) <= 0:
        raise ValueError("plate: size must be positive")
    if color is None:
        color = ALUMINIUM if material[:1] == "A" and material[1:2].isdigit() else STEEL
    made = scene.add_box(name, size=size, position=position, quaternion=quaternion, color=color)
    _finish(scene, made, _MACHINED_METAL)
    if not collide:
        scene.set_obstacle_enabled(made, False)
    fabricate(
        scene, made, kind="obstacle", material=material, finish=finish, model=model, manufacturer=manufacturer,
        density=density, description=description, generator=_record("plate", call), **attributes,
    )
    return Built(name, obstacles=[made])


_REBUILD["plate"] = plate


# ------------------------------------------------------------------- cabinet


def cabinet(
    scene,
    name: str,
    size: Optional[Point3] = None,
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    catalog: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    base: Optional[bool] = None,
    plate: Optional[bool] = None,
    base_height: Optional[float] = None,
    yaw: float = 0.0,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = CABINET,
    **attributes,
) -> Built:
    """A control cabinet: `size = (width, depth, height)` standing at
    `position` (its centre, x, y[, floor z]), door face on -Y before `yaw`.
    Adds the frame `<name>/front` at the centre of the door face at floor
    level — where an operator stands, and what a maintenance-space check
    will measure from — and pins the enclosure (`structure.cabinet`).

    The panel builder's customisation is what this generator carries: the
    *enclosure* is the article (what is inside it is other people's BOM
    lines), and the plinth base and the mounting plate are articles of their
    own. `base=` stands the body on its plinth (`<name>/base`), `plate=`
    stands the mounting plate inside (`<name>/plate`) — each is one more
    line on the BOM when a catalog names it.

    With `catalog=` — the id of a cabinet spec pack, or a package directory —
    an enclosure you can order: width, depth and height are matched against
    the sizes that are sold, the BOM row carries the article number they
    compose into, and base and plate default to whatever the pack sells
    (pass `base=False` / `plate=False` to leave them out). A combination
    nobody sells is refused by the pack's mass table.

    `detail="full"` (the default with a catalog) draws the door leaves and
    their handles — or the pack's own drawing (`trim:`) — as decoration that
    never collides. The massing stays the body (and its plinth)."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("cabinet")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        size = _sized_box(spec, params, size, ("width_mm", "depth_mm", "height_mm"))
        if base is None:
            base = spec.has_component("base")
        if plate is None:
            plate = spec.has_component("plate")
        if "base_height_mm" in spec.params():
            # The plinth height is an ordering axis of its own (a base is
            # sold 50 or 100 mm tall) — validated like any other dimension.
            if base_height is not None:
                params["base_height_mm"] = spec.choose(
                    "base_height_mm", round(base_height * 1000.0, 3))
            base_height = _sized(params, "base_height_mm", base_height)
        elif base_height is None and spec.has_component("base"):
            base_height = _mm(spec.dimension_mm("base", "height", 100.0))
        manufacturer = manufacturer or spec.manufacturer

    mode = _detail(detail, spec is not None)
    if size is None:
        raise ValueError("cabinet: size is required without a catalog")
    base = False if base is None else base
    plate = False if plate is None else plate
    base_height = 0.1 if base_height is None else base_height
    w, d, h = (float(v) for v in size)
    if min(w, d, h) <= 0:
        raise ValueError("cabinet: size must be positive")
    if base and base_height <= 0:
        raise ValueError("cabinet: base_height must be positive")

    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    built = Built(name)

    def world(dx: float, dy: float) -> tuple[float, float]:
        return x + c * dx - s * dy, y + s * dx + c * dy

    plinth = base_height if base else 0.0
    if base:
        built.obstacles.append(
            scene.add_box(f"{name}/base", size=(w, d, plinth),
                          position=(x, y, z0 + plinth / 2), quaternion=q, color=DARK_STEEL)
        )
    built.obstacles.append(
        scene.add_box(f"{name}/body", size=(w, d, h),
                      position=(x, y, z0 + plinth + h / 2), quaternion=q, color=color)
    )
    # Optional conservative top envelope for lifting eyes. It is present in
    # plain and full modes alike; the authored rings remain decoration.
    lifting = 0.0 if spec is None else (spec.dimension_mm("body", "lifting_eye_height", 0.0) or 0.0) / 1000.0
    if not math.isfinite(lifting) or lifting < 0:
        raise ValueError("cabinet: lifting_eye_height must be finite and non-negative")
    if lifting > 0:
        built.obstacles.append(scene.add_box(
            f"{name}/lifting_clearance", size=(w, d, lifting),
            position=(x, y, z0 + plinth + h + lifting / 2), quaternion=q, color=STEEL))
    if plate:
        # The mounting plate stands against the back wall, inside the
        # enclosure — massing like the body (it is steel you ordered), and
        # enclosed by it, so it never collides with anything the body does
        # not.
        thick = 0.0023 if spec is None else (_mm(spec.dimension_mm("plate", "thickness", 2.3)) or 0.0023)
        pw = None if spec is None else _mm(spec.dimension_mm("plate", "width"))
        ph = None if spec is None else _mm(spec.dimension_mm("plate", "height"))
        pw = pw if pw is not None else max(w - 0.15, w * 0.5)
        ph = ph if ph is not None else max(h - 0.25, h * 0.5)
        px, py = world(0.0, d / 2 - 0.05)
        built.obstacles.append(
            scene.add_box(f"{name}/plate", size=(pw, thick, ph),
                          position=(px, py, z0 + plinth + h / 2), quaternion=q, color=STEEL)
        )

    fx, fy = world(0.0, -d / 2)
    scene.add_frame(f"{name}/front", position=(fx, fy, z0), quaternion=q)
    built.frames.append(f"{name}/front")

    if mode == "full":
        drawn = _load_trim(
            scene, built, spec, "body", f"{name}/trim/shell", (x, y, z0), q,
            width=w, depth=d, height=h, base=plinth, parameters=params,
        )
        if drawn:
            for part in ["body"] + (["base"] if base else []) + (["plate"] if plate else []):
                scene.set_obstacle_visible(f"{name}/{part}", False)
            if lifting > 0:
                scene.set_obstacle_visible(f"{name}/lifting_clearance", False)
        else:
            _door_leaves(scene, built, name, w, d, h, plinth, (x, y, z0), yaw, color)

    if spec is None:
        scene.set_part(name, kind="group", category="structure.cabinet",
                       **_identity(model, manufacturer, attributes))
        return built

    if not base:
        # No plinth ordered — its axis has nothing to say on the BOM.
        params.pop("base_height_mm", None)
    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    scene.set_part(
        name, kind="group", category=spec.category("body", "structure.cabinet"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("body", **params), description=spec.name,
        **{**recorded, **_kg(spec.mass_kg("body", **params)), **attributes},
    )
    if base and spec.has_component("base"):
        scene.set_part(
            f"{name}/base", kind="obstacle",
            category=spec.category("base", "structure.cabinet.base"), qty=1,
            catalog=spec.catalog_ref, manufacturer=manufacturer,
            model=spec.part_number("base", **params),
            **_kg(spec.mass_kg("base", **params)),
        )
    if plate and spec.has_component("plate"):
        scene.set_part(
            f"{name}/plate", kind="obstacle",
            category=spec.category("plate", "structure.cabinet.plate"), qty=1,
            catalog=spec.catalog_ref, manufacturer=manufacturer,
            model=spec.part_number("plate", **params),
            **_kg(spec.mass_kg("plate", **params)),
        )
    return built


# ---------------------------------------------------------------------- rack


def rack(
    scene,
    name: str,
    size: Optional[Point3] = None,
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    catalog: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    levels: Optional[int] = None,
    upright: Optional[float] = None,
    shelf_thickness: Optional[float] = None,
    yaw: float = 0.0,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    shelf_model: Optional[str] = None,
    color: Color = STEEL,
    **attributes,
) -> Built:
    """Shelving: `size = (width, depth, height)` standing on the floor at
    `position` (its centre, x, y[, floor z]), with `levels` shelves evenly
    spaced and the top one at `height`, on four corner uprights.

    Adds a frame at the centre of every shelf's top face — `<name>/level0` at
    the bottom, upwards — which is where the parts on that shelf sit and what
    a pick targets. Pins the bay (`structure.rack`) on the group.

    With `catalog=` — the id of a rack spec pack, or a package directory — the
    bay is one you can order: the width, depth, height and number of levels
    are matched against what is sold (omit them for the catalog's defaults),
    the shelves are a line of their own on the BOM with their own part number,
    and a level spacing the catalog does not allow is refused.

    Shelving sold as posts and shelves rather than as a bay works the same
    way: a pack with an `upright` component and no `bay` puts the series on
    the group line and the posts on their own, four of them, counted in the
    packs the maker sells them in (`rules.uprights_per_pack`).

    `detail="full"` (the default with a catalog) adds the beams under each
    deck, the diagonal braces on the sides and the foot plates — decoration
    that never collides, so the uprights and decks stay the only thing a
    robot can hit."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("rack")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if levels is not None and "levels" in spec.params():
            params["levels"] = spec.choose("levels", levels)
        size = _sized_box(spec, params, size, ("width_mm", "depth_mm", "height_mm"))
        if params.get("levels") is not None:
            levels = int(round(float(params["levels"])))
        section = spec.dimension_mm("upright", "section", None)
        if section is None:
            section = spec.dimension_mm("bay", "upright", 40.0)
        upright = upright if upright is not None else _mm(section)
        shelf_thickness = (
            shelf_thickness
            if shelf_thickness is not None
            else _mm(spec.dimension_mm("shelf", "thickness", 30.0))
        )
        beam_mm = spec.dimension_mm("bay", "beam", 40.0)
        pitch_min = spec.rule("level_pitch_min_mm")
        pitch = size[2] * 1000.0 / levels
        if pitch_min is not None and pitch < float(pitch_min) - 1e-6:
            raise ValueError(
                f"{spec.id}: {levels} levels in {size[2] * 1000:.0f} mm leaves {pitch:.0f} mm "
                f"between shelves, under the {float(pitch_min):.0f} mm this rack allows — "
                f"take a level out or a taller bay"
            )
        manufacturer = manufacturer or spec.manufacturer

    mode = _detail(detail, spec is not None)
    if spec is None:
        beam_mm = 40.0
    if size is None:
        raise ValueError("rack: size is required without a catalog")
    levels = 4 if levels is None else levels
    upright = 0.04 if upright is None else upright
    shelf_thickness = 0.03 if shelf_thickness is None else shelf_thickness
    if levels < 1:
        raise ValueError("rack: levels must be at least one")
    lx, wy, h = (float(v) for v in size)
    if min(lx, wy, h) <= 0:
        raise ValueError("rack: size must be positive")

    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    built = Built(name)
    uprights: list[str] = []

    def world(dx: float, dy: float) -> tuple[float, float]:
        return x + c * dx - s * dy, y + s * dx + c * dy

    for i, (sx, sy) in enumerate([(-1, -1), (1, -1), (1, 1), (-1, 1)]):
        px, py = world(sx * (lx / 2 - upright / 2), sy * (wy / 2 - upright / 2))
        built.obstacles.append(
            scene.add_box(f"{name}/uprights/c{i}", size=(upright, upright, h),
                          position=(px, py, z0 + h / 2), quaternion=q, color=color)
        )
        uprights.append(f"{name}/uprights/c{i}")
    bay_drawn = mode == "full" and _load_trim(
        scene, built, spec, "bay", f"{name}/trim/bay", (x, y, z0), q,
        width=lx, depth=wy, height=h, upright=upright, beam=beam_mm / 1000.0,
        shelf_thickness=shelf_thickness, levels=levels,
    )
    if bay_drawn:
        for pname in uprights:
            scene.set_obstacle_visible(pname, False)
    elif mode == "full":
        for i, pname in enumerate(uprights):
            lo, hi = scene.obstacle_bounds(pname)
            _trim(scene, built, f"{name}/trim/foot{i}", (upright * 2, upright * 2, upright / 4),
                  ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, z0 + upright / 8), q, DARK_STEEL)

    # Shelves are evenly spaced with the top one at `height`; each frame sits
    # on the deck, where the parts go.
    for level in range(levels):
        top = z0 + h * (level + 1) / levels
        built.obstacles.append(
            scene.add_box(f"{name}/shelves/l{level}",
                          size=(lx - 2 * upright, wy - 2 * upright, shelf_thickness),
                          position=(x, y, top - shelf_thickness / 2), quaternion=q, color=color)
        )
        fname = f"{name}/level{level}"
        scene.add_frame(fname, position=(x, y, top), quaternion=q)
        built.frames.append(fname)
        if mode == "full":
            drawn = _load_trim(
                scene, built, spec, "shelf", f"{name}/trim/l{level}", (x, y, top), q,
                width=lx, depth=wy, thickness=shelf_thickness, upright=upright,
            )
            if drawn:
                scene.set_obstacle_visible(f"{name}/shelves/l{level}", False)
            if not bay_drawn:
                # The beams the deck rests on, front and back.
                beam = beam_mm / 1000.0
                for edge, side in (("f", -1.0), ("b", 1.0)):
                    px, py = world(0.0, side * (wy / 2 - upright / 2))
                    _trim(scene, built, f"{name}/trim/beam{level}{edge}",
                          (lx - 2 * upright, upright * 0.6, beam),
                          (px, py, top - shelf_thickness - beam / 2), q, DARK_STEEL)

    if mode == "full" and not bay_drawn:
        # A diagonal on each side — what keeps shelving from racking over.
        run, rise = wy - upright, h
        brace = math.hypot(run, rise)
        tilt = _mul_quat(q, _pitch_quat(math.atan2(rise, run)))
        for side, sx in (("l", -1.0), ("r", 1.0)):
            px, py = world(sx * (lx / 2 - upright / 2), 0.0)
            _trim(scene, built, f"{name}/trim/brace_{side}",
                  (upright / 3, brace, upright / 3), (px, py, z0 + h / 2), tilt, DARK_STEEL)

    if spec is None:
        # `levels` as text: it is what the rack is, not a quantity to sum.
        scene.set_part(name, kind="group", category="structure.rack", qty=1,
                       **_identity(model, manufacturer, {"levels": str(levels), **attributes}))
        return built

    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    # Shelving is sold two ways. A bay is one article you order as a unit (the
    # shelves on top of it are extra); a post system has no such article — you
    # buy posts and shelves — so the group line carries the series name and the
    # posts get a line of their own, priced by the pack they come in.
    bay = spec.has_component("bay")
    scene.set_part(
        name, kind="group",
        category=spec.category("bay", "structure.rack") if bay else "structure.rack",
        qty=1, catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or (spec.part_number("bay", **params) if bay else spec.name),
        **({"description": spec.name} if bay else {}),
        **{**recorded, **(_kg(spec.mass_kg("bay", **params)) if bay else {}), **attributes},
    )
    if spec.has_component("upright"):
        per_pack = float(spec.rule("uprights_per_pack", 1) or 1)
        scene.set_part(
            f"{name}/uprights", kind="group",
            category=spec.category("upright", "structure.rack"),
            qty=max(1, math.ceil(4 / per_pack)),
            catalog=spec.catalog_ref, manufacturer=manufacturer,
            model=spec.part_number("upright", **params),
            **_kg(spec.mass_kg("upright", **params)),
        )
    if spec.has_component("shelf"):
        scene.set_part(
            f"{name}/shelves", kind="group", category=spec.category("shelf", "structure.rack.shelf"),
            qty=levels, catalog=spec.catalog_ref, manufacturer=manufacturer,
            model=shelf_model or spec.part_number("shelf", **params),
            **_kg(spec.mass_kg("shelf", **params)),
        )
    return built


# ------------------------------------------------------------------ conveyor


def conveyor(
    scene,
    name: str,
    length: Optional[float] = None,
    width: Optional[float] = None,
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    catalog: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    direction: Point2 = (1.0, 0.0),
    speed: Optional[float] = None,
    running: bool = False,
    zone_height: float = 0.15,
    belt_thickness: Optional[float] = None,
    rail: Optional[float] = None,
    legs: bool = True,
    leg: Optional[float] = None,
    stand_span: Optional[float] = None,
    rollers: Optional[tuple[float, float]] = None,
    roller_color: Optional[Color] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = DARK_STEEL,
    **attributes,
) -> Built:
    """A belt conveyor: `length` along `direction`, `width` across, its belt
    surface centred at `position` (x, y, z of the surface). Builds the body —
    belt slab, two side rails, legs — as obstacles under `<name>/`, and the
    conveyor *device* `<name>` whose transport zone sits on the belt
    (`zone_height` tall, `speed` along `direction`). The part is pinned on the
    device (`conveyor`): the body is its geometry, not a second product. Adds
    the frames `<name>/infeed` and `<name>/outfeed` at the belt ends.

    `rollers=(pitch, diameter)` makes it a roller conveyor: the same slab
    collides, but full detail draws the rollers across the frame — tops at
    the conveying height, `roller_color` (zinc by default) — as one mesh out
    of collision, and the part is a `conveyor.roller`. `stand_span` spaces
    the stands at most that far apart (a pair at each end without it).

    With `catalog=` — the id of a conveyor spec pack, or a package directory —
    a conveyor you can order: the length, belt width and stand height are
    matched against the ones that are sold (omit them and the catalog's
    defaults apply, so `position` may be given as (x, y)), the speed is
    checked against the range the drive covers, and the mass follows the
    length. The stands are spaced by the catalog's maximum span and land on
    the BOM as their own line."""
    spec = None
    params: dict = {}
    stand_span_mm = None
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("conveyor")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if length is not None and "length_mm" in spec.params():
            params["length_mm"] = spec.choose("length_mm", round(length * 1000.0, 3))
        if width is not None and "width_mm" in spec.params():
            params["width_mm"] = spec.choose("width_mm", round(width * 1000.0, 3))
        if len(position) > 2 and "height_mm" in spec.params():
            params["height_mm"] = spec.choose("height_mm", round(float(position[2]) * 1000.0, 3))
        length = _sized(params, "length_mm", length)
        width = _sized(params, "width_mm", width)
        speed = spec.behavior("speed_mps", speed)
        belt_thickness = (
            belt_thickness
            if belt_thickness is not None
            else _mm(spec.dimension_mm("unit", "belt_thickness", 50.0))
        )
        rail = rail if rail is not None else _mm(spec.dimension_mm("unit", "rail", 30.0))
        if spec.has_component("stand"):
            leg = leg if leg is not None else _mm(spec.dimension_mm("stand", "leg", 50.0))
            stand_span_mm = spec.rule("stand_span_max_mm")
        if rollers is None and spec.dimension_mm("unit", "roller_pitch") is not None:
            rollers = (_mm(spec.dimension_mm("unit", "roller_pitch")), _mm(spec.dimension_mm("unit", "roller_diameter")))
        manufacturer = manufacturer or spec.manufacturer

    mode = _detail(detail, spec is not None)
    if length is None or width is None:
        raise ValueError("conveyor: length and width are required without a catalog")
    speed = 0.2 if speed is None else speed
    belt_thickness = 0.05 if belt_thickness is None else belt_thickness
    rail = 0.03 if rail is None else rail
    leg = 0.05 if leg is None else leg

    dx, dy = float(direction[0]), float(direction[1])
    norm = math.hypot(dx, dy)
    if norm < 1e-9:
        raise ValueError("conveyor: direction must be a non-zero xy vector")
    dx, dy = dx / norm, dy / norm
    yaw = math.atan2(dy, dx)
    q = _yaw_quat(yaw)
    x, y = float(position[0]), float(position[1])
    if len(position) > 2:
        z = float(position[2])
    elif params.get("height_mm") is not None:
        z = float(params["height_mm"]) / 1000.0
    else:
        raise ValueError("conveyor: position needs the belt height (x, y, z)")
    built = Built(name)
    built.obstacles.append(
        scene.add_box(f"{name}/belt", size=(length, width, belt_thickness), position=(x, y, z - belt_thickness / 2),
                      quaternion=q, color=BELT)
    )
    nx, ny = -dy, dx  # across the belt
    _finish(scene, f"{name}/belt", _RUBBER)
    rail_rise = 0.04 if spec is None else float(spec.dimension_mm("unit", "rail_rise", 40.0)) / 1000.0
    if not math.isfinite(rail_rise) or rail_rise < 0:
        raise ValueError("conveyor: rail_rise must be finite and non-negative")
    for side, s in (("rail_l", 1.0), ("rail_r", -1.0)):
        ox, oy = nx * s * (width / 2 + rail / 2), ny * s * (width / 2 + rail / 2)
        built.obstacles.append(
            scene.add_box(f"{name}/{side}", size=(length, rail, belt_thickness + rail_rise),
                          position=(x + ox, y + oy, z - belt_thickness / 2 + rail_rise / 2), quaternion=q, color=color)
        )
        _finish(scene, f"{name}/{side}", _PAINT)
    # A center-drive envelope is opt-in data, not a brand check. These three
    # dimensions must be supplied together; old packs retain their massing.
    drive_dims = [] if spec is None else [spec.dimension_mm("unit", key)
                                         for key in ("drive_length", "drive_drop", "drive_overhang")]
    has_drive = bool(drive_dims) and any(value is not None for value in drive_dims)
    if has_drive:
        if any(value is None or not math.isfinite(value) or value <= 0 for value in drive_dims):
            raise ValueError("conveyor: drive_length, drive_drop and drive_overhang must all be positive")
        dl, dh, overhang = [value / 1000.0 for value in drive_dims]
        if dl > length or dh + belt_thickness > z:
            raise ValueError("conveyor: drive envelope exceeds the machine length or available height")
        built.obstacles.append(scene.add_box(
            f"{name}/drive", size=(dl, width + 2 * rail + overhang, dh),
            position=(x - nx * overhang / 2, y - ny * overhang / 2, z - belt_thickness - dh / 2),
            quaternion=q, color=color))
    tension_after = None if spec is None else spec.dimension_mm("unit", "mid_tension_after_length")
    has_tension = tension_after is not None and length * 1000 > tension_after
    if has_tension:
        tl = spec.dimension_mm("unit", "mid_tension_length")
        td = spec.dimension_mm("unit", "mid_tension_drop")
        if any(v is None or not math.isfinite(v) or v <= 0 for v in (tension_after, tl, td)):
            raise ValueError("conveyor: mid-tension dimensions must be positive and finite")
        built.obstacles.append(scene.add_box(
            f"{name}/mid_tension", size=(tl / 1000, width + 2 * rail, td / 1000),
            position=(x + dx * length / 4, y + dy * length / 4, z - belt_thickness - td / 2000),
            quaternion=q, color=color))
    if rollers is not None:
        pitch, diameter = float(rollers[0]), float(rollers[1])
        if not (math.isfinite(pitch) and math.isfinite(diameter)) or pitch <= 0 or diameter <= 0 or diameter > pitch:
            raise ValueError("conveyor: rollers are (pitch, diameter), positive, no wider than the pitch")
    if stand_span_mm is None and stand_span is not None:
        if not math.isfinite(stand_span) or stand_span <= 0:
            raise ValueError("conveyor: stand_span must be positive")
        stand_span_mm = stand_span * 1000.0
    stands = 0
    if legs and z - belt_thickness > leg:
        h = z - belt_thickness
        # Without a catalog: a pair at each end, as before. With one: pairs
        # spaced by the catalog's maximum span, so a longer run gets more.
        count = 2
        if stand_span_mm:
            count = max(2, math.ceil(length * 1000.0 / float(stand_span_mm)) + 1)
        # Legacy inset: a leg's width in from each end. With a catalog the
        # stands sit flush with the belt ends (half a leg in) and spread
        # evenly, so the outermost pair stays under the pulleys.
        inset = None if spec is None else spec.dimension_mm("stand", "inset")
        if inset is not None and (not math.isfinite(inset) or inset < leg * 500 or inset * 2 >= length * 1000):
            raise ValueError("conveyor: stand inset must leave room for the supports")
        run = length - (2 * leg if spec is None else leg) if inset is None else length - 2 * inset / 1000.0
        for i in range(count):
            along = -run / 2 + (run * i / (count - 1) if count > 1 else 0.0)
            ex, ey = dx * along, dy * along
            pair = []
            for side, s in (("l", 1.0), ("r", -1.0)):
                ox, oy = nx * s * (width / 2 - leg / 2), ny * s * (width / 2 - leg / 2)
                end = f"s{i}" if spec is not None else "in" if i == 0 else "out" if i == count - 1 else f"s{i}"
                pname = f"{name}/leg_{end}{side}" if spec is None else f"{name}/stands/{end}_{side}"
                pair.append(
                    scene.add_box(pname, size=(leg, leg, h),
                                  position=(x + ex + ox, y + ey + oy, h / 2), quaternion=q, color=color)
                )
            built.obstacles.extend(pair)
            if mode == "full":
                drawn = _load_trim(
                    scene, built, spec, "stand", f"{name}/trim/s{stands}",
                    (x + ex, y + ey, 0.0), q,
                    height=z, belt_thickness=belt_thickness, width=width, leg=leg, parameters=params,
                )
                if drawn:
                    for pname in pair:
                        scene.set_obstacle_visible(pname, False)
                else:
                    for side, s in (("l", 1.0), ("r", -1.0)):
                        ox, oy = nx * s * (width / 2 - leg / 2), ny * s * (width / 2 - leg / 2)
                        _trim(scene, built, f"{name}/trim/foot_{stands}{side}",
                              (leg * 1.8, leg * 1.8, leg / 4),
                              (x + ex + ox, y + ey + oy, leg / 8), q, DARK_STEEL)
                    _trim(scene, built, f"{name}/trim/tie_{stands}",
                          (leg * 0.7, width - leg, leg * 0.7),
                          (x + ex, y + ey, h * 0.25), q, color)
            stands += 1
    if mode == "full" and _load_trim(
        scene, built, spec, "unit", f"{name}/trim/unit", (x, y, 0.0), q,
        length=length, width=width, height=z, belt_thickness=belt_thickness, rail=rail, parameters=params,
    ):
        # The pack draws the whole body — the massing keeps collision only.
        for part in ("belt", "rail_l", "rail_r"):
            scene.set_obstacle_visible(f"{name}/{part}", False)
        if has_drive:
            scene.set_obstacle_visible(f"{name}/drive", False)
        if has_tension:
            scene.set_obstacle_visible(f"{name}/mid_tension", False)
    elif mode == "full" and rollers is not None:
        # The goods ride the roller tops: the slab stays the collision, the
        # rollers are one mesh across the frame at their pitch.
        scene.set_obstacle_visible(f"{name}/belt", False)
        pitch, diameter = float(rollers[0]), float(rollers[1])
        count = max(1, int(math.floor((length - diameter) / pitch + 1e-9)) + 1)
        first = -(count - 1) * pitch / 2
        deck = compound(
            scene, f"{name}/trim/rollers",
            [Cylinder(diameter / 2, width, (first + i * pitch, 0.0, -width / 2)) for i in range(count)],
            (x, y, z - diameter / 2),
            # the rollers' axis (+Z of the compound) across the frame, their
            # row (+X) along the conveyor
            quaternion=_mul_quat(q, _pitch_quat(math.pi / 2)),
            color=roller_color if roller_color is not None else ZINC, finish=_MACHINED_METAL, segments=16,
        )
        scene.set_obstacle_enabled(deck, False)
        built.obstacles.append(deck)
    elif mode == "full":
        # The rollers the belt runs on, and the drive under the outfeed end.
        # A nose roller is about as thick as the frame it sits in.
        roller = belt_thickness * 0.45
        for end, e in (("head", 1.0), ("tail", -1.0)):
            _trim_cylinder(
                scene, built, f"{name}/trim/{end}_roller", roller, width,
                (x + dx * e * (length / 2 - roller), y + dy * e * (length / 2 - roller),
                 z - belt_thickness / 2),
                _axis_quat(nx, ny), DARK_STEEL,
            )
        drive_l, drive_w = min(0.22, length / 4), min(0.16, width * 0.6)
        along = length / 2 - drive_l
        _trim(scene, built, f"{name}/trim/drive", (drive_l, drive_w, drive_w),
              (x + dx * along, y + dy * along, z - belt_thickness - drive_w / 2), q, MOTOR)
        motor = drive_w * 0.75
        across = width / 2 + motor / 2
        _trim_cylinder(
            scene, built, f"{name}/trim/motor", motor / 2, motor,
            (x + dx * along + nx * across, y + dy * along + ny * across,
             z - belt_thickness - drive_w / 2),
            _axis_quat(nx, ny), MOTOR,
        )

    scene.add_conveyor(
        name,
        zone_position=(x, y, z + zone_height / 2),
        zone_size=(length, width, zone_height),
        velocity=(dx * speed, dy * speed, 0.0),
        zone_quaternion=q,
        running=running,
    )
    built.devices.append(name)
    for end, e in (("infeed", -1.0), ("outfeed", 1.0)):
        fname = f"{name}/{end}"
        scene.add_frame(fname, position=(x + dx * e * length / 2, y + dy * e * length / 2, z), quaternion=q)
        built.frames.append(fname)

    if spec is None:
        scene.set_part(name, kind="device", category="conveyor.roller" if rollers is not None else "conveyor",
                       **_identity(model, manufacturer, attributes))
        return built

    # The device row is the unit itself, so it carries the part number you
    # would order it by; the series name goes in the description.
    # The speed that was actually set, not the catalog's default.
    running = {**spec.behaviors(), "speed_mps": speed}
    recorded = {key: str(_plain(value)) for key, value in {**params, **running}.items()}
    scene.set_part(
        name, kind="device", category=spec.category("unit", "conveyor"),
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("unit", **params), description=spec.name,
        **{**recorded, **_kg(spec.mass_kg("unit", **params)), **attributes},
    )
    if stands and spec.has_component("stand"):
        scene.set_part(
            f"{name}/stands", kind="group", category=spec.category("stand", "structure.pedestal"),
            qty=stands, catalog=spec.catalog_ref, manufacturer=manufacturer,
            model=spec.part_number("stand", **params),
            **_kg(spec.mass_kg("stand", **params)),
        )
    return built


# -------------------------------------------------------------------- pallet


def _pallet_boards(scene, name: str, x: float, y: float, z0: float, size: Point3, yaw: float,
                   colors: Sequence[Color], deck_boards: int = 5) -> list[str]:
    """The timber of a pallet `size = (length, width, height)` standing at
    `(x, y, z0)` turned by `yaw`, laid out like an EPAL 1 (EN 13698-1):
    three bottom boards along the length (100 / 145 / 100 wide), nine
    blocks (145 along the length, 100 across on the outer rows and 145 in
    the middle), three stringer boards across the width under the deck, and
    `deck_boards` deck boards along the length — coloured plank by plank
    from `colors`. Returns the boxes' names.

    The pockets are what a fork enters. From the short side it runs between
    the bottom boards (227.5 mm on an EUR pallet) and under the stringers;
    from the long side, between the blocks. A pallet truck's or a stacker's
    support arms roll between the bottom boards, so the short side is the
    one they take — which is why the bottom deck runs along the length."""
    lx, wy, h = size
    q = _yaw_quat(yaw)
    c, s = math.cos(yaw), math.sin(yaw)

    def place(local_x: float, local_y: float) -> tuple[float, float]:
        return x + c * local_x - s * local_y, y + s * local_x + c * local_y

    names: list[str] = []

    def add(tag: str, size_: Point3, at: tuple[float, float, float]) -> None:
        names.append(scene.add_box(f"{name}/{tag}", size=size_, position=at, quaternion=q,
                                   color=colors[len(names) % len(colors)]))

    board = 0.022
    # Every layer stands a millimetre clear of the next: a pallet carried as
    # one attached group (a pallet lift, a fork) is checked as the machine's
    # own body, and layers in exact contact would read as that body
    # touching itself.
    clear = 0.001
    block = h - 3 * board - 3 * clear
    outer, mid = 0.100, 0.145
    columns = (-lx / 2 + mid / 2, 0.0, lx / 2 - mid / 2)          # block columns along the length
    rows = ((-wy / 2 + outer / 2, outer), (0.0, mid), (wy / 2 - outer / 2, outer))   # rows across the width
    # Bottom boards run along the length, one under each row of blocks.
    for j, (by, bw) in enumerate(rows):
        add(f"bottom{j}", (lx, bw, board), (*place(0.0, by), z0 + board / 2))
    z_block = z0 + board + clear + block / 2
    for i, bx in enumerate(columns):
        for j, (by, bw) in enumerate(rows):
            add(f"block{i}{j}", (mid, bw, block), (*place(bx, by), z_block))
    # Stringer boards run across the width, one over each column of blocks.
    z_stringer = z0 + board + clear + block + clear + board / 2
    for i, bx in enumerate(columns):
        add(f"stringer{i}", (mid, wy, board), (*place(bx, 0.0), z_stringer))
    n = max(1, deck_boards)
    pitch = wy / n
    for k in range(n):
        add(f"deck{k}", (lx, pitch * 0.8, board), (*place(0.0, -wy / 2 + pitch * (k + 0.5)), z0 + h - board / 2))
    return names


def pallet(
    scene,
    name: str,
    position: Point2 | Point3,
    *,
    size: Point3 = (1.2, 1.0, 0.144),
    deck_boards: int = 5,
    yaw: float = 0.0,
    model: Optional[str] = "EPAL 1",
    manufacturer: Optional[str] = None,
    color: Color = WOOD,
    **attributes,
) -> Built:
    """A wooden pallet `size = (length, width, height)` on the floor at
    `position` (centre), laid out like an EPAL 1: three bottom boards along
    the length, nine blocks, three stringers and `deck_boards` deck boards,
    so a fork — or a pallet truck's arms — enters from the short side
    between the bottom boards. Adds the frame `<name>/top` at the centre
    of the deck and pins one part (`pallet`)."""
    lx, wy, h = size
    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    built = Built(name)
    built.obstacles.extend(_pallet_boards(scene, name, x, y, z0, size, yaw, (color,), deck_boards))
    scene.add_frame(f"{name}/top", position=(x, y, z0 + h), quaternion=q)
    built.frames.append(f"{name}/top")
    scene.set_part(name, kind="group", category="pallet", **_identity(model, manufacturer, attributes))
    return built


# ------------------------------------------------------------- pallet stand


def pallet_stand(
    scene,
    name: str,
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    catalog: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    yaw: float = 0.0,
    length: Optional[float] = None,
    width: Optional[float] = None,
    inner: Optional[float] = None,
    support: Optional[float] = None,
    height: Optional[float] = None,
    leg: Optional[float] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = DARK_STEEL,
    **attributes,
) -> Built:
    """A pallet stand: the floor-standing rack a pallet-lift AMR drives under
    to pick a pallet up or set it down. Two sections stand either side of the
    vehicle's path, each two posts under a support rail with a stop at the
    far end; the pallet rests across both rails, `support` over the floor.

    `position` is the stand's centre on the floor; the open end faces local
    +X (rotated by `yaw`), so a vehicle drives in along -X and backs out the
    way it came. `length` runs along the path, `width` is the outside of the
    two sections, `inner` the gap between them the vehicle passes through.
    Adds the frame `<name>/pallet` at the centre of the pallet seat (+Z up)
    and `<name>/entry` on the floor at the open end with +X pointing into the
    stand — the vehicle's heading when it docks. Pins the stand
    (`structure.pallet_stand`).

    With `catalog=` — the id of a pallet stand spec pack, or a package
    directory — every dimension comes from the pack (omit them all), the
    pallet it takes is recorded, and the stand lands on the BOM under the
    article the maker sells it as."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("pallet_stand")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        dims = {key: _mm(spec.dimension_mm("stand", key, None))
                for key in ("length", "width", "height", "support", "inner", "leg")}
        length = length if length is not None else dims["length"]
        width = width if width is not None else dims["width"]
        height = height if height is not None else dims["height"]
        support = support if support is not None else dims["support"]
        inner = inner if inner is not None else dims["inner"]
        leg = leg if leg is not None else dims["leg"]
        manufacturer = manufacturer or spec.manufacturer

    mode = _detail(detail, spec is not None)
    length = 1.30 if length is None else float(length)
    width = 1.178 if width is None else float(width)
    inner = 1.00 if inner is None else float(inner)
    support = 0.348 if support is None else float(support)
    height = max(support, 0.389 if height is None else float(height))
    leg = 0.06 if leg is None else float(leg)
    if min(length, width, inner, support, leg) <= 0:
        raise ValueError("pallet_stand: dimensions must be positive")
    if inner >= width - 2 * leg:
        raise ValueError(
            f"pallet_stand: an inner gap of {inner * 1000:.0f} mm leaves no rail in a "
            f"{width * 1000:.0f} mm stand"
        )

    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    c, s_ = math.cos(yaw), math.sin(yaw)
    rail_w = (width - inner) / 2.0
    rail_t = 0.04
    rail_y = inner / 2.0 + rail_w / 2.0
    built = Built(name)

    def world(dx: float, dy: float) -> tuple[float, float]:
        return x + c * dx - s_ * dy, y + s_ * dx + c * dy

    boxes: list[str] = []
    for side, sy in (("l", 1.0), ("r", -1.0)):
        px, py = world(0.0, sy * rail_y)
        boxes.append(scene.add_box(f"{name}/rail_{side}", size=(length, rail_w, rail_t),
                                   position=(px, py, z0 + support - rail_t / 2), quaternion=q,
                                   color=color))
        for end, sx in (("f", 1.0), ("b", -1.0)):
            px, py = world(sx * (length / 2 - leg / 2), sy * rail_y)
            boxes.append(scene.add_box(f"{name}/post_{side}{end}", size=(leg, leg, support - rail_t),
                                       position=(px, py, z0 + (support - rail_t) / 2), quaternion=q,
                                       color=color))
        if height - support > 1e-6:
            px, py = world(-(length / 2 - leg / 2), sy * rail_y)
            boxes.append(scene.add_box(f"{name}/stop_{side}", size=(leg, rail_w, height - support),
                                       position=(px, py, z0 + (height + support) / 2), quaternion=q,
                                       color=color))
    built.obstacles.extend(boxes)
    drawn = mode == "full" and _load_trim(
        scene, built, spec, "stand", f"{name}/trim", (x, y, z0), q,
        length=length, width=width, height=height, support=support, inner=inner, leg=leg,
    )
    if drawn:
        for box in boxes:
            scene.set_obstacle_visible(box, False)

    scene.add_frame(f"{name}/pallet", position=(x, y, z0 + support), quaternion=q)
    ex, ey = world(length / 2, 0.0)
    scene.add_frame(f"{name}/entry", position=(ex, ey, z0), quaternion=_yaw_quat(yaw + math.pi))
    built.frames.extend([f"{name}/pallet", f"{name}/entry"])

    recorded = {
        "support_mm": str(round(support * 1000)),
        "inner_mm": str(round(inner * 1000)),
    }
    if spec is None:
        scene.set_part(name, kind="group", category="structure.pallet_stand", qty=1,
                       **_identity(model, manufacturer, {**recorded, **attributes}))
        return built
    recorded.update({key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()})
    pallet_mm = spec.rule("pallet_mm")
    if pallet_mm:
        recorded["pallet_mm"] = "x".join(str(_plain(v)) for v in pallet_mm)
    scene.set_part(
        name, kind="group", category=spec.category("stand", "structure.pallet_stand"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("stand", **params), description=spec.name,
        **{**recorded, **_kg(spec.mass_kg("stand", **params)), **attributes},
    )
    return built


# --------------------------------------------------------- charging station


def charging_station(
    scene,
    name: str,
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    catalog: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    yaw: float = 0.0,
    length: Optional[float] = None,
    width: Optional[float] = None,
    height: Optional[float] = None,
    plate: Optional[float] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = STEEL,
    **attributes,
) -> Built:
    """A vehicle charging station: the housing, and the charging plate on the
    floor in front of it that the vehicle backs onto. `position` is the
    housing's centre on the floor; the plate extends along local +X (rotated
    by `yaw`), which is the side the vehicle arrives from. Adds the frame
    `<name>/dock` on the floor at the plate's outer edge with +X pointing
    away from the housing — the vehicle's charging face stands here, so a
    vehicle whose contacts are at the back parks with its body centred half a
    body length along that +X. Pins the charger (`vehicle.charger`).

    With `catalog=` — the id of a charger spec pack, or a package directory —
    the housing and plate come from the pack (omit the sizes) and the supply
    the site provides (`supply_vac=`) is checked against what it takes."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("charging_station")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        dims = {key: _mm(spec.dimension_mm("station", key, None))
                for key in ("length", "width", "height", "plate")}
        length = length if length is not None else dims["length"]
        width = width if width is not None else dims["width"]
        height = height if height is not None else dims["height"]
        plate = plate if plate is not None else dims["plate"]
        manufacturer = manufacturer or spec.manufacturer

    mode = _detail(detail, spec is not None)
    length = 0.24 if length is None else float(length)
    width = 0.62 if width is None else float(width)
    height = 0.29 if height is None else float(height)
    plate = 0.25 if plate is None else float(plate)
    if min(length, width, height) <= 0 or plate < 0:
        raise ValueError("charging_station: dimensions must be positive")

    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    c, s_ = math.cos(yaw), math.sin(yaw)
    built = Built(name)

    def world(dx: float, dy: float) -> tuple[float, float]:
        return x + c * dx - s_ * dy, y + s_ * dx + c * dy

    boxes = [scene.add_box(f"{name}/housing", size=(length, width, height),
                           position=(x, y, z0 + height / 2), quaternion=q, color=color)]
    if plate > 1e-6:
        px, py = world(length / 2 + plate / 2, 0.0)
        boxes.append(scene.add_box(f"{name}/plate", size=(plate, width * 0.8, 0.008),
                                   position=(px, py, z0 + 0.004), quaternion=q, color=DARK_STEEL))
    built.obstacles.extend(boxes)
    drawn = mode == "full" and _load_trim(
        scene, built, spec, "station", f"{name}/trim", (x, y, z0), q,
        length=length, width=width, height=height, plate=plate,
    )
    if drawn:
        for box in boxes:
            scene.set_obstacle_visible(box, False)
    dx_, dy_ = world(length / 2 + plate, 0.0)
    scene.add_frame(f"{name}/dock", position=(dx_, dy_, z0), quaternion=q)
    built.frames.append(f"{name}/dock")

    if spec is None:
        scene.set_part(name, kind="group", category="vehicle.charger", qty=1,
                       **_identity(model, manufacturer, attributes))
        return built
    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    currents = spec.rule("charging_current_a")
    if isinstance(currents, dict) and "supply_vac" in params:
        for key, amps in currents.items():
            try:
                if abs(float(key) - float(params["supply_vac"])) < 1e-6:
                    recorded["charging_current_a"] = str(_plain(amps))
            except (TypeError, ValueError):
                continue
    scene.set_part(
        name, kind="group", category=spec.category("station", "vehicle.charger"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("station", **params),
        **{**recorded, **_kg(spec.mass_kg("station", **params)), **attributes},
    )
    return built


# ------------------------------------------------------------- pallet rack


def pallet_rack(
    scene,
    name: str,
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    catalog: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    yaw: float = 0.0,
    bays: int = 1,
    width: Optional[float] = None,
    depth: Optional[float] = None,
    height: Optional[float] = None,
    levels: Optional[int] = None,
    beam_heights: Optional[Sequence[float]] = None,
    upright: Optional[float] = None,
    upright_depth: Optional[float] = None,
    beam: Optional[float] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = STEEL,
    **attributes,
) -> Built:
    """Pallet racking: `bays` bays of clear `width` in a row along local +X
    (rotated by `yaw`), `depth` deep, `height` tall, with `levels` beam
    levels — the floor is level 0 and is not counted. `position` is the
    centre of the run on the floor; the aisle faces are ±Y. An upright frame
    (two posts, `upright` by `upright_depth`) stands between every bay and at
    both ends, and each level is a pair of `beam`-tall beams the pallets rest
    on, their tops at `beam_heights` (evenly spaced by default, the top one
    100 mm under the upright top).

    Adds the frame `<name>/bay{i}/level{j}` at the centre of every pallet
    seat — j = 0 on the floor, then each beam top upward — which is where a
    pallet is put and what a pick targets. Pins the racking: without a
    catalog one `structure.rack` line for the run; with `catalog=` — the id
    of a pallet rack spec pack, or a package directory — the dimensions and
    beam count are matched against what is sold, beam tops snap to the
    maker's adjustment pitch, and the run is bought as one 単体 unit plus
    (bays − 1) 連結 extensions, each on the BOM under its own part number."""
    spec = None
    params: dict = {}
    pitch_mm = None
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("pallet_rack")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if width is not None and "width_mm" in spec.params():
            params["width_mm"] = spec.choose("width_mm", round(width * 1000.0, 3))
        if depth is not None and "depth_mm" in spec.params():
            params["depth_mm"] = spec.choose("depth_mm", round(depth * 1000.0, 3))
        if height is not None and "height_mm" in spec.params():
            params["height_mm"] = spec.choose("height_mm", round(height * 1000.0, 3))
        if levels is not None and "levels" in spec.params():
            params["levels"] = spec.choose("levels", levels)
        width = _sized(params, "width_mm", width)
        depth = _sized(params, "depth_mm", depth)
        height = _sized(params, "height_mm", height)
        if params.get("levels") is not None:
            levels = int(round(float(params["levels"])))
        upright = upright if upright is not None else _mm(spec.dimension_mm("unit", "upright", 90.0))
        upright_depth = (upright_depth if upright_depth is not None
                         else _mm(spec.dimension_mm("unit", "upright_depth", 70.0)))
        beam = beam if beam is not None else _mm(spec.dimension_mm("unit", "beam", 100.0))
        pitch_mm = spec.rule("beam_pitch_mm")
        manufacturer = manufacturer or spec.manufacturer

    mode = _detail(detail, spec is not None)
    if width is None or depth is None or height is None:
        raise ValueError("pallet_rack: width, depth and height are required without a catalog")
    levels = 2 if levels is None else int(levels)
    upright = 0.09 if upright is None else float(upright)
    upright_depth = 0.07 if upright_depth is None else float(upright_depth)
    beam = 0.10 if beam is None else float(beam)
    bays = int(bays)
    if bays < 1 or levels < 0:
        raise ValueError("pallet_rack: bays must be at least one and levels not negative")
    w, d, h = float(width), float(depth), float(height)
    if min(w, d, h, upright, upright_depth, beam) <= 0:
        raise ValueError("pallet_rack: dimensions must be positive")

    # Beam tops: what was asked, else evenly spaced up to 100 mm under the
    # upright top; either way on the maker's adjustment pitch, and never
    # above the upright.
    if beam_heights is None:
        tops = [(h - 0.10) * (j + 1) / levels for j in range(levels)]
    else:
        tops = [float(v) for v in beam_heights]
        if len(tops) != levels:
            raise ValueError(
                f"pallet_rack: {len(tops)} beam heights given for {levels} levels"
            )
    if pitch_mm:
        pitch = float(pitch_mm) / 1000.0
        tops = [round(t / pitch) * pitch for t in tops]
    for t in tops:
        if t <= beam or t > h + 1e-6:
            raise ValueError(
                f"pallet_rack: a beam top at {t * 1000:.0f} mm does not fit a "
                f"{h * 1000:.0f} mm upright"
            )
    if any(b - a <= beam for a, b in zip(tops, tops[1:])):
        raise ValueError("pallet_rack: beam levels must be at least a beam apart")

    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    c, s_ = math.cos(yaw), math.sin(yaw)
    pitch_x = w + upright
    run = bays * pitch_x + upright
    py = d / 2 - upright_depth / 2
    built = Built(name)

    def world(dx: float, dy: float) -> tuple[float, float]:
        return x + c * dx - s_ * dy, y + s_ * dx + c * dy

    def group(i: int) -> str:
        return f"{name}/unit" if i == 0 else f"{name}/ext/{i}"

    def post(prefix: str, tag: str, fx: float) -> None:
        for face, sy in (("f", -1.0), ("b", 1.0)):
            px, py_ = world(fx, sy * py)
            built.obstacles.append(scene.add_box(
                f"{prefix}/post_{tag}{face}", size=(upright, upright_depth, h),
                position=(px, py_, z0 + h / 2), quaternion=q, color=color))

    hidden: list[str] = []
    for i in range(bays):
        prefix = group(i)
        x_near = -run / 2 + upright / 2 + i * pitch_x
        x_mid = x_near + upright / 2 + w / 2
        if i == 0:
            post(prefix, "0", x_near)
        post(prefix, str(i + 1), x_near + pitch_x)
        for j, top in enumerate(tops, start=1):
            for face, sy in (("f", -1.0), ("b", 1.0)):
                bx, by = world(x_mid, sy * py)
                built.obstacles.append(scene.add_box(
                    f"{prefix}/beam{j}{face}", size=(w, upright_depth * 0.7, beam),
                    position=(bx, by, z0 + top - beam / 2), quaternion=q, color=color))
        for j, top in enumerate([0.0, *tops]):
            fx, fy = world(x_mid, 0.0)
            fname = f"{name}/bay{i}/level{j}"
            scene.add_frame(fname, position=(fx, fy, z0 + top), quaternion=q)
            built.frames.append(fname)
        if mode == "full":
            role = "unit" if i == 0 else "extension"
            before = len(built.obstacles)
            bx, by = world(x_mid, 0.0)
            zs = {f"z{k + 1}": (tops[k] if k < len(tops) else 0.0) for k in range(3)}
            if _load_trim(scene, built, spec, role, f"{prefix}/trim", (bx, by, z0), q,
                          width=w, depth=d, height=h, upright=upright,
                          upright_depth=upright_depth, beam=beam,
                          first=1 if i == 0 else 0, **zs):
                hidden.extend(o for o in built.obstacles[:before] if o.startswith(prefix + "/"))
    for o in hidden:
        scene.set_obstacle_visible(o, False)

    if spec is None:
        scene.set_part(name, kind="group", category="structure.rack", qty=1,
                       **_identity(model, manufacturer, {
                           "bays": str(bays), "levels": str(levels), **attributes}))
        return built

    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    recorded["beam_tops_mm"] = "/".join(str(round(t * 1000)) for t in tops)
    scene.set_part(
        f"{name}/unit", kind="group", category=spec.category("unit", "structure.rack"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("unit", **params), description=spec.name,
        **{**recorded, **_kg(spec.mass_kg("unit", **params)), **attributes},
    )
    if bays > 1 and spec.has_component("extension"):
        scene.set_part(
            f"{name}/ext", kind="group", category=spec.category("extension", "structure.rack"),
            qty=bays - 1, catalog=spec.catalog_ref, manufacturer=manufacturer,
            model=spec.part_number("extension", **params), description=spec.name,
            **{**recorded, **_kg(spec.mass_kg("extension", **params))},
        )
    return built


# ------------------------------------------------------------- light curtain


def light_curtain(
    scene,
    name: str,
    frm: Point2,
    to: Point2,
    *,
    height: Optional[float] = None,
    beam_height: Optional[float] = None,
    column: float = 0.04,
    watch_robot: bool = True,
    watch: Optional[list[str]] = None,
    catalog: Optional["CatalogRef"] = None,
    resolution: Optional[float] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = FENCE_POST,
    **attributes,
) -> Built:
    """A light curtain between two floor points: two mounting columns
    `<name>/column_a|b` of `height` (1.2 m unless given), and a beam sensor
    `<name>` at `beam_height` (half the `height` by default) spanning the
    gap between their lens faces — pulled in off the column centres, so the
    curtain is not born tripped by its own housings. With the defaults it
    trips on anything that enters the field, robot links and objects alike;
    `watch=[...]` with `watch_robot=False` narrows it to the named objects,
    `watch=[]` to robot links alone. The part (`sensor.light_curtain`) is
    pinned on the sensor; the columns are its mounting geometry.

    With `catalog=` — the id of a light-curtain spec pack, or a package
    directory — a curtain you can order: `height` is the protective height
    and is matched against the ones sold, `resolution` (mm — the smallest
    object it must catch: 14 for a finger, 25 for a hand) picks the type,
    the columns take the maker's section, and the BOM row carries the model
    number of the emitter/receiver pair and its mass. A beam longer than the
    curtain's operating range is refused with the numbers — the same
    `range_mm` a requirement check would ask of it."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("light_curtain")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if height is not None and "protective_height_mm" in params:
            params["protective_height_mm"] = spec.choose(
                "protective_height_mm", round(height * 1000.0, 3))
        if resolution is not None and "resolution_mm" in params:
            params["resolution_mm"] = spec.choose("resolution_mm", resolution)
        height = _sized(params, "protective_height_mm", height)
        manufacturer = manufacturer or spec.manufacturer
    height = 1.2 if height is None else float(height)
    if height <= 0:
        raise ValueError("light_curtain: height must be positive")

    (xa, ya), (xb, yb) = (float(frm[0]), float(frm[1])), (float(to[0]), float(to[1]))
    span = math.hypot(xb - xa, yb - ya)
    reach: dict = {}
    if spec is not None:
        limit = _curtain_range_mm(spec, params)
        _within_range(spec, span, limit, "the curtain's operating range")
        if limit is not None:
            # The range of the type chosen, not the series figure — what a
            # `range_mm` requirement is checked against.
            reach = {"range_mm": limit}
    zb = beam_height if beam_height is not None else height / 2
    # The columns face each other across the beam: the maker's section is
    # `section_w` across it (the lens face) and `section_d` along it.
    section = (column, column)
    if spec is not None:
        across = _mm(spec.dimension_mm("curtain", "section_w"))
        along = _mm(spec.dimension_mm("curtain", "section_d"))
        section = (across or column, along or column)
    q = _yaw_quat(math.atan2(yb - ya, xb - xa))
    built = Built(name)
    for tag, (px, py) in (("a", (xa, ya)), ("b", (xb, yb))):
        built.obstacles.append(
            scene.add_box(f"{name}/column_{tag}", size=(section[1], section[0], height),
                          position=(px, py, height / 2), quaternion=q, color=color)
        )
    # The field spans the gap between the lens faces, not the column
    # centres: the sensor watches anything in the field — its own posts
    # included — and a beam threaded through them would read tripped
    # forever. The beam is a capsule whose cap reaches its radius past the
    # endpoint, so the pull-in is half the housing plus that radius.
    inset = section[1] / 2 + 0.005 + 1e-3
    if span <= 2 * inset:
        raise ValueError(
            f"light_curtain: the columns stand {span * 1e3:.0f} mm apart — inside "
            f"their own {section[1] * 1e3:.0f} mm housings, leaving no field between them"
        )
    ux, uy = (xb - xa) / span, (yb - ya) / span
    scene.add_beam_sensor(
        name, frm=(xa + ux * inset, ya + uy * inset, zb),
        to=(xb - ux * inset, yb - uy * inset, zb), watch=watch, watch_robot=watch_robot,
    )
    built.sensors.append(name)
    if spec is None:
        scene.set_part(name, kind="sensor", category="sensor.light_curtain", **_identity(model, manufacturer, attributes))
        return built
    scene.set_part(
        name, kind="sensor", category=spec.category("curtain", "sensor.light_curtain"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("curtain", **params), description=spec.name,
        **{**_recorded(spec, params), **reach, **_kg(spec.mass_kg("curtain", **params)), **attributes},
    )
    return built


def _curtain_range_mm(spec, params: dict) -> Optional[float]:
    """How far apart the pair may stand. A curtain's range goes with its
    resolution (the finger type reaches less far than the hand type), so a
    pack may carry it per resolution under `rules.range_mm_by_resolution`;
    otherwise the series figure in `specs.range_mm` applies."""
    table = spec.rule("range_mm_by_resolution")
    resolution = params.get("resolution_mm")
    if isinstance(table, dict) and resolution is not None:
        for key, value in table.items():
            try:
                if abs(float(key) - float(resolution)) < 1e-6:
                    return float(value)
            except (TypeError, ValueError):
                continue
    value = spec.specs().get("range_mm")
    return None if value is None or isinstance(value, str) else float(value)


def _within_range(spec, span: float, limit_mm: Optional[float], what: str) -> None:
    if limit_mm is not None and span * 1000.0 > limit_mm + 1e-6:
        raise ValueError(
            f"{spec.id}: the beam spans {span * 1000.0:.0f} mm but {what} is "
            f"{_plain(limit_mm)} mm"
        )


def _recorded(spec, params: dict) -> dict:
    """What the BOM row carries besides the model number: the datasheet
    figures and the axes as chosen — the chosen value wins over the series
    figure of the same name, so a 1 m diffuse sensor does not answer a
    requirement with the 30 m its through-beam sibling reaches. Numbers
    stay numbers, which is what a requirement check compares."""
    out: dict = {}
    for key, value in {**spec.specs(), **params}.items():
        out[key] = float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else str(value)
    return out


# ------------------------------------------------------------ photoelectric

# The pale acrylic of a corner-cube reflector.
REFLECTOR: Color = (0.86, 0.86, 0.80)


def photoelectric(
    scene,
    name: str,
    frm: Point3,
    to: Point3,
    *,
    body: Optional[Point3] = None,
    watch_robot: bool = False,
    watch: Optional[list[str]] = None,
    catalog: Optional["CatalogRef"] = None,
    sensing: Optional[str] = None,
    bracket=None,
    bracket_side: str = "left",
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = DARK_STEEL,
    **attributes,
) -> Built:
    """A photoelectric sensor: a beam `<name>` from the lens at `frm` to
    `to` (both in metres, 3D) that trips on the named objects (`watch` — a
    workpiece arriving on the belt) and/or on any robot link
    (`watch_robot`), and the sensor body `<name>/body` behind the lens —
    `body = (depth, width, height)`, the amplifier-in-head block sold by
    the million (20 x 11 x 31 mm unless given). The part
    (`sensor.photoelectric`) is pinned on the sensor.

    What stands at `to` follows the sensing method: a through-beam pair
    puts the receiver `<name>/receiver` there, a retroreflective sensor its
    reflector `<name>/reflector`, a diffuse one nothing — the beam ends on
    the target itself.

    With `catalog=` — the id of a photoelectric spec pack, or a package
    directory — a sensor you can order: `sensing` picks the method the pack
    sells (`through_beam` / `retroreflective` / `diffuse` / ...), the other
    axes (`sensing_range_mm`, `output`, ...) are chosen by name, the body
    takes the maker's dimensions, the BOM row carries the model number and
    mass, and a reflector the maker sells separately is a line of its own.
    A beam longer than the sensing range is refused with the numbers — the
    same `sensing_range_mm` a requirement check would ask of it.

    `bracket=` stands the sensor on its mounting bracket `<name>/bracket`
    — an angle: an upright the body is screwed to by its side
    (`bracket_side`, `"left"` or `"right"` of the beam) and a foot turned
    out from it, whose underside is the seat it is bolted down by — and
    puts the bracket on the bill: an `item` pack (an id, a directory, or
    a mapping with `catalog` and the pack's axes) with the maker's
    figures, or a mapping that names the article (`{"model": ...}`). A
    through-beam pair takes two, the second at the receiver
    (`<name>/receiver_bracket`). The angle's figures — `thickness_mm`,
    `bracket_length_mm` along the beam, `bracket_width_mm` of the foot,
    `bracket_height_mm`, and `axis_height_mm` from the seat up to the
    beam — are the pack's, the mapping's, or a plain angle's around the
    body."""
    if bracket_side not in ("left", "right"):
        raise ValueError(f"photoelectric: bracket_side is 'left' or 'right', not {bracket_side!r}")
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("photoelectric")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if sensing is not None and "sensing" in params:
            params["sensing"] = spec.choose("sensing", sensing)
        if body is None:
            sides = [spec.dimension_mm("sensor", key) for key in ("depth", "width", "height")]
            if all(side is not None for side in sides):
                body = (sides[0] / 1000.0, sides[1] / 1000.0, sides[2] / 1000.0)
        manufacturer = manufacturer or spec.manufacturer
    method = str(params.get("sensing") or sensing or "diffuse")
    depth, width, height = (0.02, 0.011, 0.031) if body is None else (float(v) for v in body)
    if min(depth, width, height) <= 0:
        raise ValueError("photoelectric: body must be positive")

    (xa, ya, za) = (float(frm[0]), float(frm[1]), float(frm[2]))
    (xb, yb, zb) = (float(to[0]), float(to[1]), float(to[2]))
    span = math.sqrt((xb - xa) ** 2 + (yb - ya) ** 2 + (zb - za) ** 2)
    if span <= 0:
        raise ValueError("photoelectric: frm and to must be different points")
    if spec is not None:
        limit = params.get("sensing_range_mm", spec.specs().get("sensing_range_mm"))
        limit = None if limit is None or isinstance(limit, str) else float(limit)
        _within_range(spec, span, limit, "the sensing range")
    # What it stands on is worked out before anything is built: a bracket
    # a pack does not sell is refused with the scene as it was.
    holder = _accessory("bracket", bracket, qty=1, parent=name, category="sensor.hardware", derived={},
                        who="photoelectric")
    # The body looks along the beam: its lens face is at `frm`, the block
    # behind it. On the floor plane, since a sensor is mounted level.
    yaw = math.atan2(yb - ya, xb - xa)
    q = _yaw_quat(yaw)
    ux, uy = math.cos(yaw), math.sin(yaw)
    built = Built(name)
    built.obstacles.append(
        scene.add_box(f"{name}/body", size=(depth, width, height),
                      position=(xa - ux * depth / 2, ya - uy * depth / 2, za), quaternion=q, color=color)
    )
    if method == "through_beam":
        # The receiver is the same block, looking back at the emitter.
        built.obstacles.append(
            scene.add_box(f"{name}/receiver", size=(depth, width, height),
                          position=(xb + ux * depth / 2, yb + uy * depth / 2, zb), quaternion=q, color=color)
        )
    if holder is not None:
        solids = _angle_bracket(holder, depth, width, height, 1.0 if bracket_side == "left" else -1.0)
        stands = [("bracket", (xa - ux * depth / 2, ya - uy * depth / 2, za))]
        if method == "through_beam":
            stands.append(("receiver_bracket", (xb + ux * depth / 2, yb + uy * depth / 2, zb)))
        for tag, centre in stands:
            made = compound(scene, f"{name}/{tag}", solids, centre, quaternion=q, color=ZINC, finish=_MACHINED_METAL)
            built.obstacles.append(made)
            scene.set_part(made, **holder)
    elif method == "retroreflective":
        plate = [None if spec is None else _mm(spec.dimension_mm("reflector", key))
                 for key in ("thickness", "width", "height")]
        thick, wide, tall = plate[0] or 0.008, plate[1] or 0.06, plate[2] or 0.06
        built.obstacles.append(
            scene.add_box(f"{name}/reflector", size=(thick, wide, tall),
                          position=(xb + ux * thick / 2, yb + uy * thick / 2, zb), quaternion=q, color=REFLECTOR)
        )
    scene.add_beam_sensor(name, frm=(xa, ya, za), to=(xb, yb, zb), watch=watch, watch_robot=watch_robot)
    built.sensors.append(name)
    if spec is None:
        scene.set_part(name, kind="sensor", category="sensor.photoelectric", **_identity(model, manufacturer, attributes))
        return built
    scene.set_part(
        name, kind="sensor", category=spec.category("sensor", "sensor.photoelectric"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("sensor", **params), description=spec.name,
        **{**_recorded(spec, params), **_kg(spec.mass_kg("sensor", **params)), **attributes},
    )
    if method == "retroreflective" and spec.has_component("reflector"):
        # Sold separately and required — a line of its own, like a
        # cabinet's plinth.
        scene.set_part(
            f"{name}/reflector", kind="obstacle",
            category=spec.category("reflector", "sensor.photoelectric"), qty=1,
            catalog=spec.catalog_ref, manufacturer=manufacturer,
            model=spec.part_number("reflector", **params),
            **_kg(spec.mass_kg("reflector", **params)),
        )
    return built


def _angle_bracket(part: dict, depth: float, width: float, height: float, side: float) -> list:
    """A sensor's angle bracket as solids about the body's centre (+X the
    beam, +Z up): an upright against the body's `side` and a foot turned
    out from it, away from the body. `part` is the bracket's line as
    `_accessory` made it — its figures where it has them, a plain angle
    around the body where not — and comes back as the part of the
    obstacle that carries it."""
    def figure(key: str, default: float) -> float:
        value = part.get(key)
        return default if value is None else float(value) / 1000.0

    thick = figure("thickness_mm", 0.0015)
    long = figure("bracket_length_mm", depth + 0.009)
    wide = figure("bracket_width_mm", 0.014)
    tall = figure("bracket_height_mm", height + 0.008)
    seat = figure("axis_height_mm", height / 2 + 0.006)
    if min(thick, long, wide, tall, seat) <= 0 or wide <= thick or tall <= thick:
        raise ValueError("bracket: its figures must be positive, wider and taller than it is thick")
    part.pop("parent", None)
    part["kind"] = "obstacle"
    inner = side * width / 2                # the face the body is screwed to
    return [
        Box((long, thick, tall), (0.0, inner + side * thick / 2, tall / 2 - seat)),
        Box((long, wide, thick), (0.0, inner + side * wide / 2, thick / 2 - seat)),
    ]


# ---------------------------------------------------------------- proximity


def proximity(
    scene,
    name: str,
    frm: Point3,
    direction: Point3 = (1.0, 0.0, 0.0),
    *,
    sensing_range: Optional[float] = None,
    body: Optional[tuple[float, float]] = None,
    watch: Optional[list[str]] = None,
    watch_robot: bool = False,
    catalog: Optional["CatalogRef"] = None,
    bracket=None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = STEEL,
    **attributes,
) -> Built:
    """An inductive proximity switch: a beam `<name>` from the sensing face
    at `frm`, `sensing_range` along `direction` — the few millimetres a
    metal target must come within (4 mm unless given) — and the threaded
    barrel `<name>/body` behind the face, `body = (diameter, length)` in
    metres (an M12 x 47 mm barrel unless given). The beam trips on the
    named objects (`watch`) and/or on any robot link. The part
    (`sensor.proximity`) is pinned on the sensor.

    With `catalog=` — the id of a proximity-switch spec pack, or a package
    directory — a switch you can order: the pack's axes (`size` M8/M12/M18/
    M30, `shield`, `output`, `contact`, `connection` …) are chosen by name,
    the sensing range is the model's (`sensing_range_mm`), the barrel takes
    the size the pack lists for the thread (`rules.body_mm_by_size`), and
    the BOM row carries the model number and mass.

    `bracket=` holds the barrel in a plate `<name>/bracket` it passes
    through — square to the barrel, `setback_mm` behind the sensing face
    (a third of the barrel unless given), reaching down to its seat (or
    out along +X under a barrel that looks up or down) — and puts it on
    the bill: an `item` pack or a mapping that names the article, as
    `photoelectric` takes one. Its figures are `thickness_mm`,
    `bracket_width_mm` and `bracket_height_mm`."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("proximity")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if sensing_range is not None and "sensing_range_mm" in params:
            params["sensing_range_mm"] = spec.choose(
                "sensing_range_mm", round(sensing_range * 1000.0, 3))
        sensing_range = _sized(params, "sensing_range_mm", sensing_range)
        if body is None:
            body = _body_by_size(spec, params.get("size"))
        manufacturer = manufacturer or spec.manufacturer
    sensing_range = 0.004 if sensing_range is None else float(sensing_range)
    diameter, length = (0.012, 0.047) if body is None else (float(body[0]), float(body[1]))
    if sensing_range <= 0 or min(diameter, length) <= 0:
        raise ValueError("proximity: sensing_range and body must be positive")

    dx, dy, dz = (float(direction[0]), float(direction[1]), float(direction[2]))
    norm = math.sqrt(dx * dx + dy * dy + dz * dz)
    if norm <= 0:
        raise ValueError("proximity: direction must not be zero")
    ux, uy, uz = dx / norm, dy / norm, dz / norm
    xa, ya, za = float(frm[0]), float(frm[1]), float(frm[2])
    to = (xa + ux * sensing_range, ya + uy * sensing_range, za + uz * sensing_range)
    holder = _accessory("bracket", bracket, qty=1, parent=name, category="sensor.hardware", derived={},
                        who="proximity")
    plate = None
    if holder is not None:
        def figure(key: str, default: float) -> float:
            value = holder.get(key)
            return default if value is None else float(value) / 1000.0

        plate = (figure("thickness_mm", 0.003), figure("bracket_width_mm", diameter + 0.018),
                 figure("bracket_height_mm", diameter + 0.022), figure("setback_mm", length / 3))
        if min(plate) <= 0:
            raise ValueError("proximity: the bracket's figures must be positive")
        holder.pop("parent", None)
        holder["kind"] = "obstacle"
    built = Built(name)
    centre = (xa - ux * length / 2, ya - uy * length / 2, za - uz * length / 2)
    if abs(uz) > 0.9:
        # Looking up or down: the barrel stands on end.
        size, q = (diameter, diameter, length), None
    else:
        size, q = (length, diameter, diameter), _yaw_quat(math.atan2(uy, ux))
    built.obstacles.append(
        scene.add_box(f"{name}/body", size=size, position=centre, quaternion=q, color=color)
    )
    if plate is not None:
        thick, wide, tall, setback = plate
        # The barrel passes through near one end; the rest reaches the seat.
        back, off = setback + thick / 2, tall / 2 - diameter / 2 - 0.006
        if abs(uz) > 0.9:
            sign = 1.0 if uz > 0 else -1.0
            made = scene.add_box(f"{name}/bracket", size=(tall, wide, thick),
                                 position=(xa + off, ya, za - sign * back), color=ZINC)
        else:
            made = scene.add_box(f"{name}/bracket", size=(thick, wide, tall),
                                 position=(xa - ux * back, ya - uy * back, za - off), quaternion=q, color=ZINC)
        _finish(scene, made, _MACHINED_METAL)
        built.obstacles.append(made)
        scene.set_part(made, **holder)
    scene.add_beam_sensor(name, frm=(xa, ya, za), to=to, watch=watch, watch_robot=watch_robot)
    built.sensors.append(name)
    if spec is None:
        scene.set_part(name, kind="sensor", category="sensor.proximity", **_identity(model, manufacturer, attributes))
        return built
    scene.set_part(
        name, kind="sensor", category=spec.category("sensor", "sensor.proximity"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("sensor", **params), description=spec.name,
        **{**_recorded(spec, params), **_kg(spec.mass_kg("sensor", **params)), **attributes},
    )
    return built


def _body_by_size(spec, size) -> Optional[tuple[float, float]]:
    """The barrel a thread size stands for — `rules.body_mm_by_size`
    (`{M12: [12, 47]}`, diameter and length), or the `sensor` component's
    fixed dimensions where a pack sells one size."""
    table = spec.rule("body_mm_by_size")
    if isinstance(table, dict) and size is not None:
        entry = table.get(str(size))
        if isinstance(entry, (list, tuple)) and len(entry) == 2:
            return float(entry[0]) / 1000.0, float(entry[1]) / 1000.0
    diameter = _mm(spec.dimension_mm("sensor", "diameter"))
    length = _mm(spec.dimension_mm("sensor", "length"))
    return (diameter, length) if diameter is not None and length is not None else None



def _door_leaves(scene, built: Built, name: str, w: float, d: float, h: float, plinth: float,
                 origin: Point3, yaw: float, color: Color) -> None:
    """The generic front of an enclosure nobody drew: door leaves a shade
    proud of the face and a flat handle on each — one door on a narrow
    body, a pair from a metre up (a pack's own drawing knows its real
    split). The handle shrinks with a low box."""
    x, y, z0 = (float(v) for v in origin)
    q = _yaw_quat(yaw)
    c, s = math.cos(yaw), math.sin(yaw)

    def world(dx: float, dy: float) -> tuple[float, float]:
        return x + c * dx - s * dy, y + s * dx + c * dy

    doors = 2 if w >= 1.0 else 1
    leaf_t, gap = 0.004, 0.01
    leaf_w = (w - gap * (doors + 1)) / doors
    zc = z0 + plinth + h / 2
    handle_h = min(0.14, max(0.04, h * 0.5))
    for i in range(doors):
        off = -w / 2 + gap + leaf_w / 2 + i * (leaf_w + gap)
        px, py = world(off, -(d / 2 + leaf_t / 2))
        _trim(scene, built, f"{name}/trim/door{i}", (leaf_w, leaf_t, h - 2 * gap),
              (px, py, zc), q, color)
        # The handle sits by the leaf's swinging edge: the meeting edge of
        # a pair, the lock side of a single door.
        edge = off + (leaf_w / 2 - 0.05) * (1 if doors == 1 or i == 0 else -1)
        hx, hy = world(edge, -(d / 2 + leaf_t + 0.008))
        _trim(scene, built, f"{name}/trim/handle{i}", (0.025, 0.016, handle_h),
              (hx, hy, zc), q, DARK_STEEL)


# ---------------------------------------------------------------- controller

# How a controller box is installed — recorded on its BOM line, and what a
# spec pack's `rules.mount` may restrict.
CONTROLLER_MOUNTS = ("floor", "wall", "rack", "cabinet", "under_table", "stacked")


def controller(
    scene,
    name: str,
    robots: Sequence[str],
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    size: Optional[Point3] = None,
    catalog: Optional["CatalogRef"] = None,
    variant: Optional[str] = None,
    detail: Optional[str] = None,
    yaw: float = 0.0,
    mount: str = "floor",
    channels: Optional[list] = None,
    programs: Optional[list] = None,
    uplink=None,
    cable_m: Optional[float] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = CABINET,
    **attributes,
) -> Built:
    """A robot controller box — the cabinet an arm cannot run without — as
    the three things it is at once: the box `<name>/body` (`size = (width,
    depth, height)`, standing on `position` — its footprint centre, x, y[,
    the level it sits at] — door face on -Y before `yaw`), the
    `robot_controller` I/O node `<name>` driving `robots` (its `place` is
    the box; `channels=`, `programs=`, `uplink=` as `add_io_node` takes
    them), and one BOM line (`robot_controller`) carrying `mount`, the
    robot cable length `cable_m` and whatever identity is given. The frame
    `<name>/front` sits at the centre of the door face at the box's level
    — where somebody stands to service it. Declaring the node here takes
    the arm's derived controller line off the bill: the box, the node and
    the line are one thing.

    A cell that wired the node first (`add_io_node(name, ...)` with its
    channels and bindings) keeps that wiring: the box adopts the node,
    which must drive the same `robots`; `channels=` / `programs=` /
    `uplink=` given here override what it had.

    With `catalog=` — the id of a controller spec pack, or a package
    directory — a cabinet you can order: `variant=` picks the enclosure
    the maker sells it in (A-cabinet, Mate, ...), the box takes that
    variant's size (`rules.size_mm_by_variant`, else the body's fixed
    dimensions, else the pack's footprint and height), the line its part
    number and mass, `cable_m` defaults to the standard robot cable
    (`electrical.cable.standard_m`; an option length must be one the pack
    lists), `channels` to the pack's own I/O table (`electrical.io`),
    `mount` is checked against `rules.mount`, and the service clearance
    the maker asks for in front (`rules.clearance_mm.front`) rides on the
    line as `service_clearance_mm`.

    `detail="full"` (the default with a catalog) draws the door and its
    handle — or the pack's own drawing (`trim:`) — as decoration that never
    collides; the massing stays the body."""
    robots = [str(r) for r in (robots or [])]
    if not robots:
        raise ValueError("controller: robots is required — the arm(s) this cabinet drives")
    if mount not in CONTROLLER_MOUNTS:
        raise ValueError(f"controller: mount must be one of {CONTROLLER_MOUNTS}, not {mount!r}")
    unknown = [r for r in robots if r not in scene.robots]
    if unknown:
        raise ValueError(f"controller: no robot named {', '.join(unknown)} in this scene")
    # A node the cell wired first is adopted — checked before anything is
    # built, so a refusal leaves the scene as it was.
    existing = _io_node(scene, name)
    if existing is not None:
        kind = existing.get("kind") or {}
        if kind.get("kind") != "robot_controller":
            raise ValueError(f"controller: I/O node {name!r} exists and is not a robot controller")
        declared = list(kind.get("robots") or [])
        if sorted(declared) != sorted(robots):
            raise ValueError(
                f"controller: I/O node {name!r} drives {', '.join(declared)} — "
                f"not {', '.join(robots)}"
            )
    spec = None
    params: dict = {}
    fitted: dict = {"mount": mount}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("controller")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if variant is not None:
            if "variant" not in params:
                raise ValueError(f"{spec.id}: this pack sells one enclosure — drop variant=")
            params["variant"] = spec.choose("variant", variant)
        allowed = spec.rule("mount")
        if isinstance(allowed, list) and allowed and mount not in allowed:
            raise ValueError(
                f"{spec.id}: {mount!r} is not a way this cabinet is installed — "
                f"the pack lists {', '.join(str(m) for m in allowed)}"
            )
        if size is None:
            size = _controller_size(spec, params)
        electrical = spec.manifest.get("electrical") or {}
        cable = electrical.get("cable") if isinstance(electrical.get("cable"), dict) else {}
        standard = cable.get("standard_m")
        options = [float(v) for v in (cable.get("options_m") or []) if isinstance(v, (int, float))]
        if cable_m is None:
            cable_m = float(standard) if isinstance(standard, (int, float)) else None
        elif isinstance(standard, (int, float)) or options:
            sold = ([float(standard)] if isinstance(standard, (int, float)) else []) + options
            if not any(abs(float(cable_m) - length) < 1e-6 for length in sold):
                raise ValueError(
                    f"{spec.id}: no {_plain(cable_m)} m robot cable is sold — "
                    f"the pack lists {', '.join(str(_plain(v)) for v in sold)} m"
                )
        io = electrical.get("io") if isinstance(electrical.get("io"), dict) else {}
        if channels is None and (io.get("channels") or io.get("standard")):
            from .io import from_catalog as _channels_from_catalog

            channels = _channels_from_catalog(spec.directory)
        clearance = spec.rule("clearance_mm")
        if isinstance(clearance, dict) and isinstance(clearance.get("front"), (int, float)):
            fitted["service_clearance_mm"] = float(clearance["front"])
        manufacturer = manufacturer or spec.manufacturer

    mode = _detail(detail, spec is not None)
    if size is None:
        raise ValueError("controller: size is required without a catalog")
    w, d, h = (float(v) for v in size)
    if min(w, d, h) <= 0:
        raise ValueError("controller: size must be positive")
    if cable_m is not None:
        if float(cable_m) <= 0:
            raise ValueError("controller: cable_m must be positive")
        fitted["cable_m"] = float(cable_m)

    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    built = Built(name)
    body = scene.add_box(f"{name}/body", size=(w, d, h), position=(x, y, z0 + h / 2),
                         quaternion=q, color=color)
    built.obstacles.append(body)
    fx, fy = x + s * (d / 2), y - c * (d / 2)
    scene.add_frame(f"{name}/front", position=(fx, fy, z0), quaternion=q)
    built.frames.append(f"{name}/front")
    if mode == "full":
        drawn = _load_trim(
            scene, built, spec, "body", f"{name}/trim/shell", (x, y, z0), q,
            width=w, depth=d, height=h, base=0.0, parameters=params,
        )
        if drawn:
            scene.set_obstacle_visible(body, False)
        else:
            _door_leaves(scene, built, name, w, d, h, 0.0, (x, y, z0), yaw, color)

    # The node: declared here, or adopted from the cell that wired it first.
    if existing is not None:
        if channels is None:
            channels = existing.get("channels") or None
        if programs is None:
            programs = existing.get("programs") or None
        if uplink is None and existing.get("uplink"):
            parent, bus = existing["uplink"].get("parent"), existing["uplink"].get("bus")
            uplink = (parent, bus) if bus else parent
    part_number = model or (spec.part_number("body", **params) if spec is not None else None)
    scene.add_io_node(name, kind="robot_controller", robots=robots, programs=programs,
                      uplink=uplink, channels=channels, place=body, model=part_number or None)
    built.nodes.append(name)

    if spec is None:
        scene.set_part(name, kind="io_node", category="robot_controller",
                       **{**fitted, **_identity(model, manufacturer, attributes)})
        return built
    scene.set_part(
        name, kind="io_node", category=spec.category("body", "robot_controller"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=part_number or None, description=spec.name,
        **{**_recorded(spec, params), **_kg(spec.mass_kg("body", **params)), **fitted, **attributes},
    )
    return built


def _controller_size(spec, params: dict) -> Optional[Point3]:
    """The enclosure a variant comes in — `rules.size_mm_by_variant`
    (`{A-cabinet: [600, 470, 500]}`, width / depth / height), else the
    body's fixed `dimensions_mm`, else the pack's `mechanical` footprint
    and height. None leaves it to `size=`."""
    table = spec.rule("size_mm_by_variant")
    variant = params.get("variant")
    if isinstance(table, dict) and variant is not None:
        entry = table.get(str(_plain(variant)))
        if isinstance(entry, (list, tuple)) and len(entry) == 3:
            return (float(entry[0]) / 1000.0, float(entry[1]) / 1000.0, float(entry[2]) / 1000.0)
    sides = [_mm(spec.dimension_mm("body", key)) for key in ("width", "depth", "height")]
    if all(side is not None for side in sides):
        return (sides[0], sides[1], sides[2])  # type: ignore[return-value]
    footprint = spec.mechanical.get("footprint_mm")
    height = spec.mechanical.get("height_mm")
    if (isinstance(footprint, (list, tuple)) and len(footprint) == 2
            and isinstance(height, (int, float))):
        return (float(footprint[0]) / 1000.0, float(footprint[1]) / 1000.0, float(height) / 1000.0)
    return None


def _io_node(scene, name: str) -> Optional[dict]:
    """The I/O node `name` as the map holds it, or None."""
    import json

    for node in json.loads(scene.io_map().to_json()).get("nodes") or []:
        if isinstance(node, dict) and node.get("name") == name:
            return node
    return None


# ------------------------------------------------------------- power supply


def power_supply(
    scene,
    name: str,
    position: Point3,
    *,
    size: Optional[Point3] = None,
    yaw: float = 0.0,
    catalog: Optional["CatalogRef"] = None,
    output_a: Optional[float] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = STEEL,
    **attributes,
) -> Built:
    """A DIN-rail power supply: the box `<name>/body`, `size = (width,
    depth, height)`, standing on `position` (the centre of its foot — on a
    rail inside a cabinet), turned by `yaw`. The part (`power_supply`)
    carries `output_v` / `output_a` — the rating `scene.requirements()`
    checks against the `current_a` of the parts at its voltage.

    With `catalog=` — the id of a power-supply spec pack, or a package
    directory — a unit you can order: `output_a` is matched against the
    ratings sold, the box takes the size the pack lists for that rating
    (`rules.size_mm_by_output_a`, width / depth / height), and the BOM row
    carries the model number, its mass and its rating."""
    spec = None
    params: dict = {}
    rating: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("power_supply")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if output_a is not None and "output_a" in params:
            params["output_a"] = spec.choose("output_a", output_a)
        if size is None:
            size = _size_by_rating(spec, params.get("output_a"))
        power = (spec.manifest.get("electrical") or {}).get("power") or {}
        for key in ("output_v", "output_a", "output_w"):
            if isinstance(power.get(key), (int, float)):
                rating[key] = float(power[key])
        manufacturer = manufacturer or spec.manufacturer
    if size is None:
        size = (0.04, 0.12, 0.12)
    w, d, h = (float(v) for v in size)
    if min(w, d, h) <= 0:
        raise ValueError("power_supply: size must be positive")
    if spec is None and output_a is not None:
        attributes["output_a"] = output_a
    x, y, z0 = float(position[0]), float(position[1]), float(position[2])
    built = Built(name)
    built.obstacles.append(
        scene.add_box(f"{name}/body", size=(w, d, h), position=(x, y, z0 + h / 2),
                      quaternion=_yaw_quat(yaw), color=color)
    )
    if spec is None:
        scene.set_part(name, kind="group", category="power_supply", **_identity(model, manufacturer, attributes))
        return built
    scene.set_part(
        name, kind="group", category=spec.category("unit", "power_supply"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("unit", **params), description=spec.name,
        **{**rating, **_recorded(spec, params), **_kg(spec.mass_kg("unit", **params)), **attributes},
    )
    return built


def _size_by_rating(spec, output_a) -> Optional[Point3]:
    """The box a rating comes in — `rules.size_mm_by_output_a` (`{10: [38,
    122, 124]}`, width / depth / height), or the `unit` component's fixed
    dimensions where a pack sells one size."""
    table = spec.rule("size_mm_by_output_a")
    if isinstance(table, dict) and output_a is not None:
        for key, entry in table.items():
            try:
                same = abs(float(key) - float(output_a)) < 1e-6
            except (TypeError, ValueError):
                same = False
            if same and isinstance(entry, (list, tuple)) and len(entry) == 3:
                return (float(entry[0]) / 1000.0, float(entry[1]) / 1000.0, float(entry[2]) / 1000.0)
    sides = [_mm(spec.dimension_mm("unit", key)) for key in ("width", "depth", "height")]
    if any(side is None for side in sides):
        return None
    return (sides[0], sides[1], sides[2])  # type: ignore[return-value]


# ---------------------------------------------------------------------- duct


def duct(
    scene,
    name: str,
    path,
    *,
    size: Optional[tuple[float, float]] = None,
    z: float = 0.0,
    wall: float = 0.0015,
    catalog: Optional["CatalogRef"] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = STEEL,
    **attributes,
) -> Built:
    """A floor duct or cable tray along `path` — floor points `(x, y)` (or
    `(x, y, z)`) of its centerline, in order — as a box per straight run
    under `<name>/run{i}` (runs overlap by half a width at the corners),
    `size = (width, height)` of the outer section, standing on `z`. The
    routing support `<name>` (`bt.routing`) has its centerline at mid
    height inside the duct and the inner section less the `wall`; a route
    passes it with `via=[name]` (or `bt.routing.through(name)`). The part
    (`cable.duct`) carries the run length and the section.

    Nothing is sized here: the duct is as wide as you say (100 x 60 mm when
    you say nothing), and a bundle that will not fit is the routing
    report's `duct_fill` to tell. With `catalog=` — a `cable.duct` spec pack,
    or a package directory — the inner section the pack states sets the
    size (plus the wall), and its maker and part number the part."""
    from . import routing

    pack = None
    catalog_ref = None
    if catalog is not None:
        pack, specs, catalog_ref = routing._pack(catalog, ("cable.duct",), "bt.parts.duct")
        inner_w, inner_h = specs.get("inner_width_mm"), specs.get("inner_height_mm")
        if size is None and inner_w is not None and inner_h is not None:
            size = (float(inner_w) / 1000.0 + 2 * wall, float(inner_h) / 1000.0 + wall)
        model = model or routing._pack_model(pack)
        manufacturer = manufacturer or pack.manufacturer
    if size is None:
        size = (0.1, 0.06)

    points = []
    for p in path:
        q = [float(v) for v in p]
        if len(q) == 2:
            q.append(float(z))
        elif len(q) == 3:
            q[2] = float(q[2])
        else:
            raise ValueError("duct: path points are (x, y) or (x, y, z)")
        points.append(q)
    if len(points) < 2:
        raise ValueError("duct: path needs two or more points")
    w, h = (float(v) for v in size)
    if min(w, h) <= 0 or wall < 0 or 2 * wall >= min(w, h):
        raise ValueError("duct: size must be positive and larger than twice the wall")
    built = Built(name)
    total = 0.0
    for i, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        run = math.hypot(dx, dy)
        if run <= 1e-9:
            continue
        total += run
        yaw = math.atan2(dy, dx)
        zb = (a[2] + b[2]) / 2
        built.obstacles.append(
            scene.add_box(
                f"{name}/run{i}", size=(run + w, w, h),
                position=((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, zb + h / 2),
                quaternion=_yaw_quat(yaw), color=color,
            )
        )
    if total <= 0:
        raise ValueError("duct: path has no length")
    routing.duct(
        scene, name, path=[(p[0], p[1], p[2] + h / 2) for p in points],
        inner_m=(w - 2 * wall, h - wall), manufacturer=manufacturer, model=model, catalog=catalog_ref,
    )
    scene.set_part(
        name, kind="group", category="cable.duct",
        **({"catalog": pack.catalog_ref} if pack is not None else {}),
        **_identity(model, manufacturer, {
            "length_m": round(total, 3), "width_mm": round(w * 1000, 1), "height_mm": round(h * 1000, 1),
            **attributes,
        }),
    )
    return built


# ---------------------------------------------------------------- remote I/O


def remote_io(
    scene,
    name: str,
    position: Point3,
    *,
    catalog: Optional["CatalogRef"] = None,
    di_units: Optional[int] = None,
    do_units: Optional[int] = None,
    points_per_unit: int = 16,
    uplink=None,
    place: Optional[str] = None,
    yaw: float = 0.0,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = DARK_STEEL,
    **attributes,
) -> Built:
    """A remote I/O station on a DIN rail: the bus coupler `<name>/coupler`
    and its DI / DO terminal units `<name>/di{i}` / `<name>/do{i}` side by
    side from `position` (the centre of the coupler's foot; the units run
    along local +X, turned by `yaw`), and the I/O node `<name>`
    (`kind="remote_io"`, hung off `uplink` the way `add_io_node` takes it)
    with a channel per point — `DI0…` and `DO0…`. The coupler is the part
    (`io.remote`); each unit is a BOM line of its own.

    With `catalog=` — the id of a remote-I/O spec pack, or a package
    directory — a station you can order: `di_units` / `do_units` are matched
    against what the pack sells, `logic` (PNP / NPN) picks the unit models,
    the coupler and the units take the maker's widths and point counts, and
    every line carries its model number and mass."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("remote_io")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        for given, key in ((di_units, "di_units"), (do_units, "do_units")):
            if given is not None and key in params:
                params[key] = spec.choose(key, given)
        di_units = int(params["di_units"]) if "di_units" in params else di_units
        do_units = int(params["do_units"]) if "do_units" in params else do_units
        manufacturer = manufacturer or spec.manufacturer
    di_units = 1 if di_units is None else int(di_units)
    do_units = 1 if do_units is None else int(do_units)
    if di_units < 0 or do_units < 0 or points_per_unit <= 0:
        raise ValueError("remote_io: unit counts must not be negative")

    def dims(role: str, default: tuple[float, float, float]) -> tuple[float, float, float]:
        if spec is None:
            return default
        sides = [_mm(spec.dimension_mm(role, key)) for key in ("width", "depth", "height")]
        return tuple(  # type: ignore[return-value]
            side if side is not None else fallback for side, fallback in zip(sides, default)
        )

    def points(role: str) -> int:
        if spec is None:
            return points_per_unit
        value = spec.dimension_mm(role, "points", points_per_unit)
        return int(value) if value else points_per_unit

    coupler = dims("coupler", (0.046, 0.071, 0.100))
    di_size = dims("di", (0.012, coupler[1], coupler[2]))
    do_size = dims("do", (0.012, coupler[1], coupler[2]))
    di_points, do_points = points("di"), points("do")

    x, y, z0 = float(position[0]), float(position[1]), float(position[2])
    q = _yaw_quat(yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    built = Built(name)
    cursor = 0.0  # along local +X from the coupler's left edge

    def place_box(label: str, size: tuple[float, float, float]) -> str:
        nonlocal cursor
        dx = cursor - coupler[0] / 2 + size[0] / 2
        made = scene.add_box(f"{name}/{label}", size=size,
                             position=(x + c * dx, y + s * dx, z0 + size[2] / 2), quaternion=q, color=color)
        built.obstacles.append(made)
        cursor += size[0]
        return made

    place_box("coupler", coupler)
    di_names = [place_box(f"di{i}", di_size) for i in range(di_units)]
    do_names = [place_box(f"do{i}", do_size) for i in range(do_units)]

    from .io import channels as _channels

    logic = str(params["logic"]).lower() if params.get("logic") is not None else None
    chans = (_channels("di", di_units * di_points, "DI", logic=logic)
             + _channels("do", do_units * do_points, "DO", logic=logic))
    coupler_model = model or (spec.part_number("coupler", **params) if spec is not None else None)
    scene.add_io_node(name, kind="remote_io", uplink=uplink, channels=chans, place=place, model=coupler_model)
    built.nodes.append(name)
    counts = {"di": float(di_units * di_points), "do": float(do_units * do_points)}
    if spec is None:
        scene.set_part(name, kind="io_node", category="io.remote",
                       **{**counts, **_identity(model, manufacturer, attributes)})
        return built
    scene.set_part(
        name, kind="io_node", category=spec.category("coupler", "io.remote"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=coupler_model, description=spec.name,
        **{**_recorded(spec, params), **counts, **_kg(spec.mass_kg("coupler", **params)), **attributes},
    )
    for role, names in (("di", di_names), ("do", do_names)):
        if not names or not spec.has_component(role):
            continue
        for unit in names:
            scene.set_part(
                unit, kind="obstacle", category=spec.category(role, "io.remote"), qty=1,
                catalog=spec.catalog_ref, manufacturer=manufacturer,
                model=spec.part_number(role, **params), **_kg(spec.mass_kg(role, **params)),
            )
    return built


__all__ = [
    "Built", "FramePlan", "FrameUnit", "Member", "cabinet", "charging_station", "controller",
    "conveyor", "fence", "frame_unit", "frame_unit_plan", "light_curtain", "pallet", "pallet_rack",
    "pallet_stand", "pedestal", "photoelectric", "power_supply", "proximity", "rack", "remote_io",
    "stairs", "table", "wall",
]


# -------------------------------------------------------------------- stairs


def stairs(
    scene,
    name: str,
    *,
    steps: Optional[int] = None,
    rise: Optional[float] = None,
    tread: Optional[float] = None,
    width: Optional[float] = None,
    position: Point2 | Point3 = (0.0, 0.0),
    yaw: float = 0.0,
    catalog: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    nosing: Optional[float] = None,
    rail_height: Optional[float] = None,
    rails: bool = True,
    legs: bool = True,
    model: Optional[str] = None,
    rail_model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = STEEL,
    tread_color: Color = CHECKER_PLATE,
    rail_color: Color = SAFETY_ORANGE,
    **attributes,
) -> Built:
    """A steel stair flight, the kind bolted against a mezzanine: `steps`
    checker-plate treads climbing `rise` per step along local +x from
    `position` (rotated by `yaw`), carried on a plate stringer each side and
    handed by a tubular rail in safety orange.

    Every tread is a *walkable* box, so a legged machine's footfalls snap
    onto it (see the legged guide); everything else —
    stringers, support legs, the handrail — is an ordinary obstacle, so an
    AGV driven into the flight fails its aisle check and an arm sweeping
    through the rail collides. Adds the frames `<name>/foot` (on the floor
    at the bottom) and `<name>/top` (the landing edge) — author the vehicle
    path's z between them — and pins the flight (`structure.stairs`).

    Each tread overhangs the one below by `nosing`, the way a real one does.
    That overlap is what a walking machine needs at the seam: **keep it at
    least twice the foot radius**, or a foothold lands in the gap between
    two treads and the bake refuses it by name.

    With `catalog=` — the id of a stair spec pack, or a package directory —
    the flight is one you can order: the rise, tread, width and number of
    steps are matched against what is sold, the sections come from the pack,
    the handrails are a line of their own on the BOM (one per side), and a
    combination the maker does not sell — too steep, too shallow for the
    walking rule `2 x rise + tread` — is refused with the numbers.

    `rails=False` drops the handrail (a flight against a wall);
    `legs=False` drops the support leg under the high end, which a flight
    slung between two landings — a storey of a building stair — does not
    have."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("stairs")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        for given, key in ((rise, "rise_mm"), (tread, "tread_mm"), (width, "width_mm")):
            if given is not None and key in spec.params():
                params[key] = spec.choose(key, round(float(given) * 1000.0, 3))
        if steps is not None and "steps" in spec.params():
            params["steps"] = spec.choose("steps", steps)
        rise = _sized(params, "rise_mm", rise)
        tread = _sized(params, "tread_mm", tread)
        width = _sized(params, "width_mm", width)
        if params.get("steps") is not None:
            steps = int(round(float(params["steps"])))
        manufacturer = manufacturer or spec.manufacturer

    rise = 0.175 if rise is None else float(rise)
    tread = 0.27 if tread is None else float(tread)
    width = 0.9 if width is None else float(width)
    if steps is None:
        raise ValueError("stairs: steps is required (a catalog pack defaults it)")
    steps = int(steps)
    if steps < 1:
        raise ValueError(f"stairs: steps must be >= 1, got {steps}")
    if rise <= 0 or tread <= 0 or width <= 0:
        raise ValueError("stairs: rise, tread and width must be positive")

    def dim(role: str, key: str, default_mm: float) -> float:
        """A drawn section: the pack's where it carries one, else the
        generator's own."""
        if spec is not None and spec.has_component(role):
            return float(_mm(spec.dimension_mm(role, key, default_mm)))
        return default_mm / 1000.0

    plate = dim("flight", "plate", 9.0)  # stringer plate
    stringer = dim("flight", "stringer", 250.0)  # its depth
    deck = dim("flight", "tread", 32.0)  # checker plate on its angle
    foot_plate = dim("flight", "foot", 90.0)  # levelling foot
    nose = nosing if nosing is not None else dim("flight", "nosing", 60.0)
    nose = min(float(nose), tread / 2.0)
    tube = dim("handrail", "tube", 42.7)
    post = dim("handrail", "post", 48.6)
    rail_h = rail_height if rail_height is not None else dim("handrail", "height", 900.0)
    ret = dim("handrail", "return", 450.0)

    # The rule the trade sizes stairs by — 2 x rise + tread, the pace of a
    # person on them. A pack that states it does not sell what falls outside.
    if spec is not None:
        low, high = spec.rule("walk_rule_min_mm"), spec.rule("walk_rule_max_mm")
        walk = 2.0 * rise * 1000.0 + tread * 1000.0
        if (low is not None and walk < float(low) - 1e-6) or (
            high is not None and walk > float(high) + 1e-6
        ):
            raise ValueError(
                f"{spec.id}: rise {rise * 1000:.0f} with tread {tread * 1000:.0f} gives "
                f"2R + T = {walk:.0f} mm, outside the "
                f"{float(low or 0):.0f}..{float(high or 0):.0f} mm this flight is sold "
                "in — take a deeper tread or a lower rise"
            )

    x0, y0 = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    c, s_ = math.cos(yaw), math.sin(yaw)

    def at(lx: float, ly: float, lz: float) -> tuple:
        return (x0 + c * lx - s_ * ly, y0 + s_ * lx + c * ly, z0 + lz)

    run, height = steps * tread, steps * rise
    pitch = math.atan2(rise, tread)
    cos_p, sin_p = math.cos(pitch), math.sin(pitch)

    def pitch_z(x: float) -> float:
        """The nosing line at `x` — what a stringer's top edge follows and
        what a handrail is measured from."""
        return rise * (x + nose) / tread + rise

    mode = _detail(detail, spec is not None)
    built = Built(name)

    # -- treads: checker plate, and the only walkable thing in the flight --
    for i in range(1, steps + 1):
        made = scene.add_box(
            f"{name}/tread{i:02d}",
            size=(tread + nose, width, deck),
            position=at((i - 0.5) * tread - nose / 2.0, 0.0, i * rise - deck / 2.0),
            quaternion=q,
            color=tread_color,
        )
        scene.set_obstacle_material(made, finish="checker_plate")
        scene.set_obstacle_walkable(made, True)
        built.obstacles.append(made)

    # -- stringers: a plate each side, top edge on the nosing line ---------
    # Cut where the plate would otherwise run under the floor, as a real
    # flight is cut to meet it.
    start = max(0.0, tread * (stringer * cos_p - rise) / rise - nose)
    span = max(run - start, tread)
    xc = (start + run) / 2.0
    slope_q = _mul_quat(q, _slope_quat(-pitch))
    y_side = (width + plate) / 2.0
    for side, uy in (("l", 1.0), ("r", -1.0)):
        built.obstacles.append(
            scene.add_box(
                f"{name}/stringer_{side}",
                size=(span / cos_p, plate, stringer),
                position=at(
                    xc + (stringer / 2.0) * sin_p,
                    uy * y_side,
                    pitch_z(xc) - (stringer / 2.0) * cos_p,
                ),
                quaternion=slope_q,
                color=color,
            )
        )

    # -- what stands it up: a leg under the high end, levelling feet -------
    leg_x = run - max(0.15, tread / 2.0)
    leg_top = pitch_z(leg_x) - stringer * cos_p
    for side, uy in (("l", 1.0), ("r", -1.0)):
        if legs and leg_top > 0.1:
            built.obstacles.append(
                scene.add_box(
                    f"{name}/leg_{side}",
                    size=(0.06, 0.06, leg_top),
                    position=at(leg_x, uy * y_side, leg_top / 2.0),
                    quaternion=q,
                    color=color,
                )
            )
        if mode == "full":
            for label, lx in (("a", start + 0.05), ("b", leg_x)):
                _trim(
                    scene, built, f"{name}/trim/foot_{side}{label}",
                    (foot_plate, foot_plate, 0.012),
                    at(lx, uy * y_side, 0.006), q, DARK_STEEL,
                )

    # -- the handrail: sloped run, level return over the landing, posts ----
    if rails:
        rail_q = _mul_quat(q, _slope_quat(math.pi / 2.0 - pitch))
        flat_q = _axis_quat(c, s_)
        x_top = max(run - tread - nose, 0.0)  # the last nosing
        x_end = x_top + ret
        y_rail = y_side + tube / 2.0 + 0.02
        for side, uy in (("l", 1.0), ("r", -1.0)):
            ys = uy * y_rail
            built.obstacles.append(
                scene.add_cylinder(
                    f"{name}/handrails/rail_{side}",
                    radius=tube / 2.0,
                    length=max(x_top / cos_p, tube),
                    position=at(
                        x_top / 2.0,
                        ys,
                        (pitch_z(0.0) + pitch_z(x_top)) / 2.0 + rail_h,
                    ),
                    quaternion=rail_q,
                    color=rail_color,
                )
            )
            built.obstacles.append(
                scene.add_cylinder(
                    f"{name}/handrails/return_{side}",
                    radius=tube / 2.0,
                    length=max(x_end - x_top, tube),
                    position=at((x_top + x_end) / 2.0, ys, height + rail_h),
                    quaternion=flat_q,
                    color=rail_color,
                )
            )
            for label, lx, base, top in (
                ("a", 0.0, 0.0, pitch_z(0.0) + rail_h),  # on the floor
                ("b", x_top, pitch_z(x_top) - 0.05, height + rail_h),  # on the flight
                ("c", x_end, height, height + rail_h),  # on the landing
            ):
                built.obstacles.append(
                    scene.add_cylinder(
                        f"{name}/handrails/post_{side}{label}",
                        radius=post / 2.0,
                        length=max(top - base, post),
                        position=at(lx, ys, (base + top) / 2.0),
                        quaternion=q,
                        color=rail_color,
                    )
                )
            if mode == "full":
                _trim(
                    scene, built, f"{name}/handrails/trim/foot_{side}",
                    (foot_plate, foot_plate, 0.012), at(0.0, ys, 0.006), q, DARK_STEEL,
                )

    scene.add_frame(f"{name}/foot", position=at(0.0, 0.0, 0.0), quaternion=q)
    scene.add_frame(f"{name}/top", position=at(run, 0.0, height), quaternion=q)
    built.frames.extend([f"{name}/foot", f"{name}/top"])

    if spec is None:
        scene.set_part(
            name, kind="group", category="structure.stairs", qty=1,
            **_identity(model, manufacturer, {
                "rise_mm": str(round(rise * 1000)),
                "tread_mm": str(round(tread * 1000)),
                "width_mm": str(round(width * 1000)),
                "steps": str(steps),
                **attributes,
            }),
        )
        return built

    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    scene.set_part(
        name, kind="group", category=spec.category("flight", "structure.stairs"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("flight", **params), description=spec.name,
        **{**recorded, **_kg(spec.mass_kg("flight", **params)), **attributes},
    )
    # The rail is bought by the side, the way the flight is bought by the
    # flight — two lines, because that is how the order goes out.
    if rails and spec.has_component("handrail"):
        scene.set_part(
            f"{name}/handrails", kind="group",
            category=spec.category("handrail", "structure.stairs.rail"),
            qty=2, catalog=spec.catalog_ref, manufacturer=manufacturer,
            model=rail_model or spec.part_number("handrail", **params),
            **_kg(spec.mass_kg("handrail", **params)),
        )
    return built


# ---------------------------------------------------------------------- wall


def _wall_openings(
    edge: int, openings: Sequence[Sequence[float]], length: float,
    head: float, height: float,
) -> list[tuple[float, float, float]]:
    """The openings on one edge as `(start, end, head)`, in order along it.

    Refused rather than clipped: an opening that runs off the end of its
    wall, or into the one beside it, is a floor plan that does not close,
    and a silently shortened door is a route that passes a wall that is
    not there."""
    out: list[tuple[float, float, float]] = []
    for spec in openings:
        values = [float(v) for v in spec]
        if len(values) < 3:
            raise ValueError(
                "wall: an opening is (edge, centre, width[, head]), "
                f"got {tuple(spec)!r}"
            )
        if int(values[0]) != edge:
            continue
        centre, width = values[1], values[2]
        clear = values[3] if len(values) > 3 else head
        if width <= 0 or clear <= 0:
            raise ValueError("wall: an opening's width and head must be positive")
        start, end = centre - width / 2.0, centre + width / 2.0
        if start < -1e-9 or end > length + 1e-9:
            raise ValueError(
                f"wall: the opening at {centre:.3f} m is {width:.3f} m wide, which "
                f"runs off edge {edge} ({length:.3f} m long)"
            )
        out.append((start, end, min(clear, height)))
    out.sort()
    for (_a0, a1, _ah), (b0, _b1, _bh) in zip(out, out[1:]):
        if b0 < a1 - 1e-9:
            raise ValueError(
                f"wall: two openings on edge {edge} overlap at {b0:.3f} m — "
                "one opening, or two with a pier between them"
            )
    return out


def wall(
    scene,
    name: str,
    path: Sequence[Point2],
    *,
    height: float = 2.7,
    thickness: float = 0.12,
    base_z: float = 0.0,
    closed: bool = False,
    openings: Sequence[Sequence[float]] = (),
    head: float = 2.1,
    detail: Optional[str] = None,
    color: Color = PLASTER,
    trim_color: Optional[Color] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    **attributes,
) -> Built:
    """A partition along `path` (floor corners, metres): `thickness` thick,
    `height` tall, standing off `base_z`. `closed` joins the last corner back
    to the first, so a four-corner path is a room.

    `openings=[(edge, centre, width), ...]` cuts a doorway `width` wide,
    centred `centre` metres along that edge, and spans the wall over it —
    the pier each side and the head above are ordinary obstacles, so a
    machine driven at the pier fails its aisle check while one sent through
    the opening passes. A fourth element sets that opening's clear height
    (`head` otherwise); at or above the wall's own height it is a gap
    through it, with nothing over. Each one adds the frame
    `<name>/opening{edge}_{i}` on the floor at its centre, facing along the
    wall — that is where a route is authored through it.

    Corners get a `thickness` square column so two runs meet square, and
    `detail="full"` adds a skirting to each face and a lining round each
    opening as decoration (drawn, never collided). Pins one part
    (`structure.wall`) carrying the run's length, height and thickness.

        bt.parts.wall(scene, "corridor/north", path=[(0, 2.4), (18, 2.4)],
                      height=2.7, openings=[(0, 6.0, 0.9), (0, 11.0, 0.9)])
    """
    pts = [(float(p[0]), float(p[1])) for p in path]
    if len(pts) < 2:
        raise ValueError("wall: path needs at least two corners")
    if height <= 0 or thickness <= 0:
        raise ValueError("wall: height and thickness must be positive")

    mode = _detail(detail, False)
    trim = trim_color if trim_color is not None else color
    edges = list(zip(pts, pts[1:] + ([pts[0]] if closed and len(pts) > 2 else [])))
    built = Built(name)
    run = 0.0

    # A column at every corner two runs share. Without it the two boxes
    # meet on a mitre and leave a notch you can see through — and, at an
    # acute corner, one a foot could fall into.
    corners = list(range(len(pts))) if closed and len(pts) > 2 else list(range(1, len(pts) - 1))
    for i in corners:
        x, y = pts[i]
        built.obstacles.append(
            scene.add_box(f"{name}/corner{i}", size=(thickness, thickness, height),
                          position=(x, y, base_z + height / 2.0), color=color)
        )

    for e, ((x0, y0), (x1, y1)) in enumerate(edges):
        length = math.hypot(x1 - x0, y1 - y0)
        if length < 1e-9:
            continue
        run += length
        yaw = math.atan2(y1 - y0, x1 - x0)
        q = _yaw_quat(yaw)
        ux, uy = (x1 - x0) / length, (y1 - y0) / length

        def at(along: float, across: float = 0.0, z: float = 0.0) -> Point3:
            return (x0 + ux * along - uy * across, y0 + uy * along + ux * across, z)

        holes = _wall_openings(e, openings, length, head, height)
        # The solid piers: what is left of the run once the openings are
        # taken out of it.
        piers = []
        cut = 0.0
        for start, end, _clear in holes:
            if start - cut > 1e-6:
                piers.append((cut, start))
            cut = end
        if length - cut > 1e-6:
            piers.append((cut, length))
        for i, (a, b) in enumerate(piers):
            built.obstacles.append(
                scene.add_box(f"{name}/e{e}_{i}", size=(b - a, thickness, height),
                              position=at((a + b) / 2.0, 0.0, base_z + height / 2.0),
                              quaternion=q, color=color)
            )
            if mode == "full":
                for side, across in (("i", (thickness + 0.012) / 2.0),
                                     ("o", -(thickness + 0.012) / 2.0)):
                    _trim(scene, built, f"{name}/trim/skirt_e{e}_{i}{side}",
                          (b - a, 0.012, 0.06), at((a + b) / 2.0, across, base_z + 0.03),
                          q, DARK_STEEL)
        for i, (start, end, clear) in enumerate(holes):
            centre = (start + end) / 2.0
            if height - clear > 1e-6:
                built.obstacles.append(
                    scene.add_box(f"{name}/head/e{e}_{i}", size=(end - start, thickness, height - clear),
                                  position=at(centre, 0.0, base_z + (height + clear) / 2.0),
                                  quaternion=q, color=color)
                )
            frame = f"{name}/opening{e}_{i}"
            scene.add_frame(frame, position=at(centre, 0.0, base_z), quaternion=q)
            built.frames.append(frame)
            if mode == "full":
                lining = thickness + 0.05
                for side, along in (("a", start), ("b", end)):
                    _trim(scene, built, f"{name}/trim/jamb_e{e}_{i}{side}",
                          (0.03, lining, clear), at(along, 0.0, base_z + clear / 2.0), q, trim)
                _trim(scene, built, f"{name}/trim/head_e{e}_{i}",
                      (end - start, lining, 0.03), at(centre, 0.0, base_z + clear),
                      q, trim)

    scene.set_part(
        name, kind="group", category="structure.wall", qty=1,
        **_identity(model, manufacturer, {
            "length_mm": str(round(run * 1000)),
            "height_mm": str(round(height * 1000)),
            "thickness_mm": str(round(thickness * 1000)),
            **attributes,
        }),
    )
    return built


# ------------------------------------------------------------- machine tool

# The two-tone a compact machining centre is painted: light enclosure,
# dark window glass, the maker's accent band, cast-iron bed and table.
MACHINE_SHELL: Color = (0.62, 0.63, 0.62)
MACHINE_WINDOW: Color = (0.05, 0.06, 0.07)
MACHINE_ACCENT: Color = (0.80, 0.55, 0.03)
MACHINE_BED: Color = (0.24, 0.25, 0.27)
TABLE_STEEL: Color = (0.46, 0.47, 0.49)

# 22 mm pushbutton caps in the IEC 60073 colours (linear RGB), and what a
# machine-tool panel's buttons are called.
BUTTON_COLORS: dict[str, Color] = {
    "green": (0.02, 0.35, 0.06),
    "red": (0.55, 0.02, 0.02),
    "yellow": (0.75, 0.55, 0.02),
    "blue": (0.02, 0.10, 0.45),
    "white": (0.80, 0.80, 0.78),
    "black": (0.02, 0.02, 0.02),
}
BUTTON_BY_NAME = {
    "cycle_start": "green", "start": "green",
    "feed_hold": "red", "stop": "red", "estop": "red",
    "reset": "blue", "clamp": "yellow", "unclamp": "yellow", "door": "white",
}
# The ISO 22 mm pushbutton: cap over the bezel, operating travel, actuating
# force — and the ø40 mushroom head of an emergency stop.
BUTTON_CAP = 0.0285
BUTTON_TRAVEL = 0.0026
BUTTON_FORCE_N = 3.8
ESTOP_CAP = 0.040
ESTOP_FORCE_N = 44.0
# The 22 mm pilot light: its lens, and the colour it shows lit (linear RGB,
# bright — what the studio's lamp effect paints while the signal is on).
LAMP_CAP = 0.0285
LAMP_LIT: dict[str, Color] = {
    "green": (0.10, 1.00, 0.20),
    "red": (1.00, 0.06, 0.04),
    "yellow": (1.00, 0.70, 0.05),
    "blue": (0.10, 0.30, 1.00),
    "white": (1.00, 1.00, 0.95),
}


# ---------------------------------------------------------------------------
# Pneumatics and signal towers: the vocabulary a PLC drives a cell with.

CYLINDER_BODY: Color = (0.68, 0.70, 0.72)
CYLINDER_ROD: Color = (0.82, 0.83, 0.85)
TOWER_POLE: Color = (0.30, 0.31, 0.33)
TOWER_LENS: dict[str, Color] = {
    "red": (0.80, 0.08, 0.06),
    "yellow": (0.85, 0.65, 0.05),
    "green": (0.05, 0.55, 0.12),
    "blue": (0.05, 0.15, 0.65),
    "white": (0.85, 0.85, 0.82),
}
SOLENOIDS = ("single", "double")


def item(
    scene,
    name: str,
    *,
    catalog: Optional["CatalogRef"] = None,
    qty: int = 1,
    parent: Optional[str] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    category: Optional[str] = None,
    description: Optional[str] = None,
    **attributes,
) -> str:
    """One bought article with **no body in the scene** — a speed
    controller, a valve, a fitting — as a line of the bill under `name`
    (an *item*, `set_part(kind="item")`: `parent` is the resident or the
    group it is bought for and leaves with). Returns `name`.

    With `catalog=` — the id of an `item` spec pack, or a package
    directory — an article you can order: the pack's axes are chosen by
    name (`port="R1/8"`, `tube_mm=6`), a combination it does not sell is
    refused, and the row carries the model number, the mass and the
    datasheet figures the pack states. Without it the article is what you
    say it is (`model=`, `manufacturer=`).

    [`cylinder`][botrail.parts.cylinder] calls this for the speed
    controllers and the valve a cylinder takes."""
    scene.set_part(name, **_item_part(catalog, qty, parent, model, manufacturer, category, description, attributes))
    return name


def _item_part(catalog, qty: int, parent: Optional[str], model: Optional[str], manufacturer: Optional[str],
               category: Optional[str], description: Optional[str], attributes: Mapping[str, Any]) -> dict:
    """What `item` pins, as `set_part` takes it — worked out before
    anything is written, so an article a pack does not sell is refused
    with the scene as it was."""
    if qty < 1:
        raise ValueError("item: qty must be at least 1")
    attributes = dict(attributes)
    if catalog is None:
        return {"kind": "item", "parent": parent, "qty": int(qty), "category": category,
                "description": description, **_identity(model, manufacturer, attributes)}
    from ._spec import Spec

    spec = Spec.load(catalog)
    spec.expect_generator("item")
    components = spec.components()
    if not components:
        raise ValueError(f"{spec.id}: an item pack needs a component")
    role = str(components[0].get("role"))
    params = {key: spec.default(key) for key in spec.params()}
    for key in [key for key in attributes if key in params]:
        params[key] = spec.choose(key, attributes.pop(key))
    return {
        "kind": "item", "parent": parent, "qty": int(qty),
        "category": category or spec.category(role, "item"), "catalog": spec.catalog_ref,
        "manufacturer": manufacturer or spec.manufacturer, "model": model or spec.part_number(role, **params),
        "description": description or spec.name,
        **_recorded(spec, params), **_figures_by(spec, params), **_kg(spec.mass_kg(role, **params)), **attributes,
    }


def _figures_by(spec, params: Mapping[str, Any]) -> dict:
    """The datasheet figures an axis's value changes (`rules.figures_by`:
    `{actuation: {single: {pressure_min_mpa: 0.15}, double: {…}}}`) — a
    valve's lowest pressure is its solenoids', not its series'."""
    out: dict = {}
    table = spec.rule("figures_by")
    if not isinstance(table, dict):
        return out
    for axis, by_value in table.items():
        if axis not in params or not isinstance(by_value, dict):
            continue
        for value, figures in by_value.items():
            if _same_value(value, params[axis]) and isinstance(figures, dict):
                out.update(figures)
    return out


def _same_value(a, b) -> bool:
    """A manifest's key against a chosen value: YAML through JSON turns
    the number 20 into the key "20"."""
    try:
        return abs(float(a) - float(b)) < 1e-6
    except (TypeError, ValueError):
        return str(a) == str(b)


def _accessory(what: str, given, *, qty: int, parent: str, category: str,
               derived: Mapping[str, Any], who: str = "cylinder") -> Optional[dict]:
    """One accessory line of a unit (`who`: a cylinder, an actuator, a
    sensor), as `set_part` takes it (`None` where none was asked for).
    `given` is an `item` pack — an id, a directory, an `(id, revision)`
    pair, or a mapping with `catalog` and the pack's own axes — or a
    mapping that names the article itself (`model`, `manufacturer`). What
    the unit decides (`derived`: the port's thread, the tube, the
    solenoids) is passed to a pack where it has that axis and the caller
    did not say otherwise."""
    if given is None:
        return None
    if isinstance(given, Mapping):
        options = dict(given)
        ref = options.pop("catalog", None)
    else:
        options, ref = {}, given
    known = {key: options.pop(key, None) for key in ("model", "manufacturer", "description")}
    if ref is None:
        if not known["model"]:
            raise ValueError(f"{who}: {what} is an item pack (catalog=) or a mapping with a model")
        return _item_part(None, qty, parent, known["model"], known["manufacturer"],
                          options.pop("category", category), known["description"], options)
    from ._spec import Spec

    axes = Spec.load(ref).params()
    for key, value in derived.items():
        if value is not None and key in axes:
            options.setdefault(key, value)
    return _item_part(ref, qty, parent, known["model"], known["manufacturer"], options.pop("category", None),
                      known["description"], options)


def _pinned(given):
    """An accessory as the cylinder's record keeps it: its pack by the
    revision it was read at, as the cylinder's own is, so the set made
    again is the set that was made."""
    if given is None:
        return None
    from ._spec import Spec

    if isinstance(given, Mapping):
        out = dict(given)
        if out.get("catalog") is not None:
            out["catalog"] = _pack_arg(Spec.load(out["catalog"]))
        return out
    return _pack_arg(Spec.load(given))


def _by_bore(spec, rule: str, bore) -> Any:
    """A rule a cylinder pack keeps per bore (`{20: …, 25: …}`), read for
    one — `None` where the pack has no such table."""
    table = spec.rule(rule)
    if not isinstance(table, dict) or bore is None:
        return None
    return next((value for key, value in table.items() if _same_value(key, bore)), None)


# The male thread that screws into a port: a taper into a taper.
_MALE_THREAD = {"Rc": "R", "NPT": "NPT", "G": "G"}


def cylinder(
    scene,
    name: str,
    position: Point3,
    *,
    axis: Point3 = (0.0, 0.0, 1.0),
    stroke: Optional[float] = None,
    time: float = 0.4,
    solenoid: str = "double",
    bore: Optional[float] = None,
    body_length: Optional[float] = None,
    pad: Optional[Point3] = None,
    stopper: bool = False,
    extended: bool = False,
    encoder: bool = False,
    catalog: Optional["CatalogRef"] = None,
    carries: Sequence[str] = (),
    stops: tuple[str, str] = ("retracted", "extended"),
    datum: str = "face",
    yaw: float = 0.0,
    lifts: Optional[Point3] = None,
    lifts_at: Optional[tuple[float, float]] = None,
    load_kg: Optional[float] = None,
    friction: Optional[float] = None,
    tube: Union[float, tuple[float, float, float], None] = None,
    speed_controller=None,
    valve=None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = CYLINDER_BODY,
    category: str = "actuator.cylinder",
    **attributes,
) -> Built:
    """A pneumatic cylinder: a barrel fixed behind `position` (the rod's
    exit on the front face), a rod of `stroke` metres (50 mm unless given)
    that runs out along `axis` in `time` seconds — a linear axis `<name>`
    with the stops `retracted` (0) and `extended` (`stroke`), each a
    limit-switch lane `<name>/retracted` / `<name>/extended` — and the
    valve's coils:

    - `solenoid="double"`: `<name>/extend` and `<name>/retract`, one per
      stop; a coil dropped holds the position.
    - `solenoid="single"`: `<name>/extend` alone; dropped, the spring
      returns the rod to `retracted`.

    `bt.seq.move_to(name, "extended")` drives it and `bt.seq.device_done(
    name)` waits for the switch; the I/O map derives exactly the coils and
    the two switches (no position word), the PLCopen / ST exports write the
    coil levels, and a PLC under test drives the cylinder through the same
    four points. `pad=(w, d, h)` puts a plate on the rod's tip — with
    `stopper=True` it is a stopper for conveyed parts (see
    `scene.set_obstacle_stopper`), which is what `stopper()` builds.
    `extended=True` authors it out; `encoder=True` records the rod's
    position as the word lane `<name>.encoder`. The rod and the pad ride
    the axis (never a belt), and so does what the rod `carries` — a
    shutter's leaf, a lifted plate. `stops=("closed", "open")` names the
    two ends by what they mean for the machine (the lanes are then
    `<name>/closed` and `<name>/open`). The cylinder is one article, and
    its part is on the device `<name>` (`actuator.cylinder`) — the barrel
    and the rod are its body, not a second line of the bill.

    A lift, a stopper or a clamp is set by its working face, not by its
    body: `datum="plate"` reads `position` as the working face when
    retracted — the outer face of the pad, of the series' own end plate
    where there is no pad, of the rod's end where there is neither —
    whatever the series' rod stands off its front face. `lifts=(x, y, z)`
    makes a cylinder that points up a lifter: a tray of that size whose
    floor is the working face (over the rod, or centred on `lifts_at=(x,
    y)`) takes up the loose part it meets and sets it down again where it
    took it, with what stands on that part
    (`scene.add_linear_axis(tray_position=, tray_size=)`) — so the plate
    may wait under a pallet on its belt.

    With `catalog=` — the id of a cylinder spec pack, or a package
    directory — a cylinder you can order: `bore` and `stroke` are matched
    against what the pack sells (its defaults when omitted; a stroke off
    its grid or over what the bore is made to is refused), the pack's
    other axes are chosen by name (`mounting="L"`, `cushion="air"`,
    `switch="M9BW"`), the barrel and the rod take the series' own
    dimensions — a guided cylinder its block of a body, its guide rods and
    its own end plate `<name>/plate` (a `pad` is then what is bolted on
    it), the body's width turned by `yaw` about a vertical axis — a
    piston speed (`stroke / time`) outside the series' range
    is refused, and the row carries the model number, the mass, the rod
    and the port. What comes with a cylinder is counted as it is built,
    each a line with no body under the cylinder's name:

    - the **auto switches** on its two ends and their mounting brackets
      (`<name>/switches`, `<name>/switch_brackets`) — the ones the pack
      lists for the series, so the cylinder itself is ordered with its
      magnet and without a switch;
    - `speed_controller=` — one per port (`<name>/speed_controllers`) —
      and `valve=` (`<name>/valve`): each an `item` pack
      ([`item`][botrail.parts.item]), or a mapping with `catalog` and
      the pack's own axes, or a mapping naming the article (`model`,
      `manufacturer`). A pack is asked for what the cylinder decides —
      the port's thread (`port`), the tube (`tube_mm`), the solenoids
      (`actuation`) — and refuses what it does not sell.

    `tube` is the tube from the valve to each port: its outside diameter
    in millimetres, or `(outside, inside, length_m)`, which also counts
    its volume in the air the cylinder uses. `load_kg` is what the rod
    moves and `friction` the coefficient it slides with where it does not
    hang: what [`bt.pneumatics`][botrail.pneumatics] rates the cylinder
    against, and nothing the motion reads. The call is recorded, so
    [`rebuild`][botrail.parts.rebuild] makes it again at another stroke."""
    call = {
        "position": position, "axis": axis, "stroke": stroke, "time": time, "solenoid": solenoid, "bore": bore,
        "body_length": body_length, "pad": pad, "stopper": stopper, "extended": extended, "encoder": encoder,
        "carries": list(carries), "stops": list(stops), "datum": datum, "yaw": yaw, "lifts": lifts,
        "lifts_at": lifts_at, "load_kg": load_kg, "friction": friction, "tube": tube,
        "speed_controller": speed_controller, "valve": valve, "model": model, "manufacturer": manufacturer,
        "color": color, "category": category, **attributes,
    }
    if solenoid not in SOLENOIDS:
        raise ValueError(f"cylinder: solenoid must be one of {SOLENOIDS}, not {solenoid!r}")
    if len(stops) != 2 or stops[0] == stops[1] or not all(isinstance(n, str) and n for n in stops):
        raise ValueError("cylinder: stops is the two ends' names, (retracted, extended)")
    if set(stops) & {"extend", "retract"}:
        raise ValueError("cylinder: `extend` and `retract` are the coils — name the ends something else")
    if load_kg is not None and load_kg < 0 or friction is not None and friction < 0:
        raise ValueError("cylinder: load_kg and friction must not be negative")
    if datum not in ("face", "plate"):
        raise ValueError(f"cylinder: datum is 'face' or 'plate', not {datum!r}")
    if lifts is not None and min(float(v) for v in lifts) <= 0:
        raise ValueError("cylinder: lifts is the tray's size (x, y, z), all positive")
    tube_od = tube_id = tube_m = None
    if tube is not None:
        if isinstance(tube, (int, float)):
            tube_od = float(tube)
        else:
            tube_od, tube_id, tube_m = (float(v) for v in tube)
            if not 0 < tube_id < tube_od or tube_m <= 0:
                raise ValueError("cylinder: tube is (outside, inside, length_m), inside under outside")
        if tube_od <= 0:
            raise ValueError("cylinder: tube diameter must be positive")

    spec = None
    params: dict = {}
    sold: dict = {}          # what the pack states about this bore
    recorded: dict = {}
    port = thread = None     # the port's size ("1/8") and its thread ("Rc")
    tip = 0.01               # the rod's end beyond the front face, retracted
    rod_r = None
    barrel_r = None
    block = None             # a guided cylinder's body section (width, height)
    own_plate = None         # ... its own end plate (width, height, thickness)
    guides = None            # ... and its guide rods (diameter, pitch)
    standard: list = []      # the strokes the bore is stocked in
    off_list = False         # the stroke is not one of them
    body_stroke_mm = None    # the standard body a spacer makes the stroke in
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("cylinder")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if bore is not None and "bore_mm" in params:
            params["bore_mm"] = spec.choose("bore_mm", round(bore * 1000.0, 3))
        if "bore_mm" in params:
            bore = float(params["bore_mm"]) / 1000.0
        # The stroke is the length the cylinder is ordered by.
        stroke_mm = spec.choose("length_mm", None if stroke is None else round(stroke * 1000.0, 3), role="cylinder")
        longest = _by_bore(spec, "stroke_max_mm_by_bore", params.get("bore_mm"))
        if longest is not None and stroke_mm > float(longest) + 1e-9:
            raise ValueError(
                f"{spec.id}: a {_plain(float(stroke_mm))} mm stroke is over the {_plain(float(longest))} mm "
                f"a {_plain(params['bore_mm'])} mm bore is made to")
        stroke = float(stroke_mm) / 1000.0
        sold = _by_bore(spec, "by_bore", params.get("bore_mm")) or {}
        # The strokes a bore is stocked in: one list, or one per bore.
        standard = spec.rule("standard_strokes_mm")
        if isinstance(standard, dict):
            standard = _by_bore(spec, "standard_strokes_mm", params.get("bore_mm"))
        standard = [float(v) for v in standard] if isinstance(standard, (list, tuple)) else []
        off_list = bool(standard) and not any(abs(v - float(stroke_mm)) < 1e-6 for v in standard)
        # A series that makes the strokes between with a spacer builds
        # them in the next standard body: that is the body's length and mass.
        if off_list and spec.rule("intermediate_stroke") == "spacer":
            longer = [v for v in standard if v > float(stroke_mm)]
            if longer:
                body_stroke_mm = min(longer)
        if sold.get("rod_mm") is not None:
            rod_r = float(sold["rod_mm"]) / 2000.0
        if sold.get("barrel_mm") is not None:
            barrel_r = float(sold["barrel_mm"]) / 2000.0
        if sold.get("rod_out_mm") is not None:
            tip = float(sold["rod_out_mm"]) / 1000.0
        if body_length is None and sold.get("body_mm") is not None:
            body_length = (float(sold["body_mm"]) + (body_stroke_mm or float(stroke_mm))) / 1000.0
        if sold.get("block_mm") is not None:
            block = tuple(float(v) / 1000.0 for v in sold["block_mm"])
        if sold.get("plate_mm") is not None:
            own_plate = tuple(float(v) / 1000.0 for v in sold["plate_mm"])
        guide = _picked(sold, "guide_mm", params.get("bearing"))
        if guide is not None and sold.get("guide_pitch_mm") is not None:
            guides = (guide / 1000.0, float(sold["guide_pitch_mm"]) / 1000.0)
        port = sold.get("port")
        # A small bore's port may be a plain machine thread, whatever the
        # series' pipe thread is.
        thread = sold["port_thread"] if "port_thread" in sold else params.get("port_thread")
        manufacturer = manufacturer or spec.manufacturer
        recorded = _recorded(spec, params)
    stroke = 0.05 if stroke is None else float(stroke)
    bore = 0.025 if bore is None else float(bore)
    if stroke <= 0 or time <= 0 or bore <= 0:
        raise ValueError("cylinder: stroke, time and bore must be positive")
    if spec is not None:
        speeds = spec.rule("piston_speed_mm_s")
        if isinstance(speeds, dict):
            speeds = speeds.get(str(params.get("cushion")), speeds.get("default"))
        if isinstance(speeds, (list, tuple)) and len(speeds) == 2:
            speed = stroke * 1000.0 / time
            if not float(speeds[0]) - 1e-9 <= speed <= float(speeds[1]) + 1e-9:
                raise ValueError(
                    f"{spec.id}: {_plain(round(stroke * 1000.0, 3))} mm in {time:g} s is {speed:.0f} mm/s — "
                    f"the piston runs at {_plain(float(speeds[0]))} to {_plain(float(speeds[1]))} mm/s")
        switch = params.get("switch")
        fitted = spec.has_component("switch") and switch not in (None, "none")
        shortest = spec.rule("switch_min_stroke_mm")
        if fitted and isinstance(shortest, dict) and switch in shortest:
            if stroke * 1000.0 < float(shortest[switch]) - 1e-9:
                raise ValueError(
                    f"{spec.id}: two {switch} switches need a stroke of {_plain(float(shortest[switch]))} mm "
                    f"or more, not {_plain(round(stroke * 1000.0, 3))}")
        # What the series allows of a cylinder parts run into: the
        # bearings that take the shock, and how far the rods may stand out.
        blocking = spec.rule("stopper")
        if stopper and isinstance(blocking, dict):
            for axis_name, allowed in blocking.items():
                if axis_name in params and isinstance(allowed, (list, tuple)):
                    if not any(_same_value(v, params[axis_name]) for v in allowed):
                        raise ValueError(
                            f"{spec.id}: {axis_name} {params[axis_name]} cannot be used as a stopper "
                            f"({', '.join(str(v) for v in allowed)} can)")
            longest_stop = blocking.get("stroke_max_mm_by_bore")
            if isinstance(longest_stop, dict):
                limit = next((v for k, v in longest_stop.items() if _same_value(k, params.get("bore_mm"))), None)
                if limit is not None and stroke * 1000.0 > float(limit) + 1e-9:
                    raise ValueError(
                        f"{spec.id}: a {_plain(params['bore_mm'])} mm bore stops parts with a stroke of "
                        f"{_plain(float(limit))} mm or less, not {_plain(round(stroke * 1000.0, 3))}")
    ax, ay, az = (float(v) for v in axis)
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm <= 0:
        raise ValueError("cylinder: axis must not be zero")
    if pad is not None and min(float(v) for v in pad) <= 0:
        raise ValueError("cylinder: pad sizes must be positive")
    if lifts is not None and az / norm < 0.999:
        raise ValueError("cylinder: lifts needs a cylinder that points up (a pusher is not a lifter)")
    for carried in carries:
        if carried not in scene.obstacle_names:
            raise ValueError(f"cylinder: carries {carried!r}, which is not an obstacle in the scene")
    # What the cylinder takes is worked out before anything is built: a
    # combination a pack does not sell is refused with the scene as it was.
    took: dict[str, dict] = {}
    figures: dict = {"bore_mm": round(bore * 1000.0, 1), "stroke_mm": round(stroke * 1000.0, 1), "solenoid": solenoid}
    identity: dict = {}
    if spec is not None:
        if sold.get("rod_mm") is not None:
            figures["rod_mm"] = float(sold["rod_mm"])
        if port is not None:
            figures["port"] = f"{thread or ''}{port}"
        # A stroke off the standard list is made to order — or, where the
        # series fits a spacer, made in the next standard body; over the
        # list, the series' figures are the maker's to confirm.
        if standard:
            figures["stroke_standard_max_mm"] = float(max(standard))
            if off_list:
                figures["stroke_order"] = "made to order" if body_stroke_mm is None else "spacer"
                if body_stroke_mm is not None:
                    figures["stroke_body_mm"] = body_stroke_mm
        identity = {
            "category": category if category != "actuator.cylinder" else spec.category("cylinder", category),
            "catalog": spec.catalog_ref, "manufacturer": manufacturer, "description": spec.name,
            "model": model or spec.part_number("cylinder", **params, length_mm=_plain(round(stroke * 1000.0, 3))),
            **recorded, **_figures_by(spec, params), **figures,
            **_kg(_cylinder_mass(spec, params, body_stroke_mm or stroke * 1000.0)), **attributes,
        }
        if fitted:
            # One switch on each end, and the bracket each sits in.
            took["switches"] = {
                "kind": "item", "parent": name, "qty": 2, "catalog": spec.catalog_ref, "manufacturer": manufacturer,
                "category": spec.category("switch", "sensor.cylinder_switch"),
                "model": spec.part_number("switch", **params), "description": f"auto switch of {name}",
            }
            if spec.has_component("switch_bracket"):
                took["switch_brackets"] = {
                    "kind": "item", "parent": name, "qty": 2, "catalog": spec.catalog_ref,
                    "manufacturer": manufacturer,
                    "category": spec.category("switch_bracket", "actuator.cylinder.hardware"),
                    "model": spec.part_number("switch_bracket", **params),
                    "description": f"auto switch mounting bracket of {name}",
                }
    # A double-acting cylinder has two ports whatever valve switches it.
    ports = 2 if spec is None else int(spec.rule("ports", 2))
    for key, part in (
        ("speed_controllers", _accessory(
            "speed_controller", speed_controller, qty=ports, parent=name, category="pneumatic.speed_controller",
            derived={"port": port, "thread": _MALE_THREAD.get(str(thread)), "tube_mm": tube_od})),
        ("valve", _accessory("valve", valve, qty=1, parent=name, category="pneumatic.valve",
                             derived={"actuation": solenoid, "tube_mm": tube_od})),
    ):
        if part is not None:
            took[key] = part
    # One article, one line: the part is the device's, as a conveyor's is.
    # (What it is asked to do — the load, the tube — is in the record,
    # not on the bill.)
    record = _record("cylinder", {**call, "catalog": _pack_arg(spec), "speed_controller": _pinned(speed_controller),
                                  "valve": _pinned(valve)})

    ux, uy, uz = ax / norm, ay / norm, az / norm
    x, y, z = (float(v) for v in position)
    length = float(body_length) if body_length is not None else stroke + 0.03
    rod_r = max(bore * 0.3, 0.004) if rod_r is None else rod_r
    barrel_r = bore / 2 + 0.004 if barrel_r is None else barrel_r
    at = stroke if extended else 0.0
    upright = abs(uz) > 0.999
    # What stands on the rod's end: the series' own end plate (a guided
    # cylinder), then the pad bolted on it. Their outer face is the
    # working face.
    plate_t = own_plate[2] if own_plate is not None else 0.0
    ph = float(pad[2]) if pad is not None else 0.0
    face = tip + plate_t + ph
    if datum == "plate":
        # `position` is the working face: step back to the front face.
        x, y, z = x - ux * face, y - uy * face, z - uz * face

    def along(d: float, across: float = 0.0) -> Point3:
        """A point `d` along the axis from the front face, `across` along the body's width."""
        return (x + ux * d + wx * across, y + uy * d + wy * across, z + uz * d)

    # A cylinder's +Z onto the axis direction; a box's width across it —
    # turned by `yaw` where the axis is vertical, level where it is not.
    if upright:
        q = (0.0, 0.0, 0.0, 1.0) if uz > 0 else (1.0, 0.0, 0.0, 0.0)
        turn, (wx, wy) = float(yaw), (math.cos(yaw), math.sin(yaw))
    else:
        q = _axis_quat(ux, uy) if abs(uz) < 1e-9 else _axis_quat(ux, uy)
        turn = math.atan2(uy, ux)
        wx, wy = -math.sin(turn), math.cos(turn)

    def slab(across: float, deep: float, thick: float) -> tuple[Point3, Optional[tuple]]:
        """A box `across` the body's width, `deep` the other way and `thick` along the axis."""
        if upright:
            return (across, deep, thick), (_yaw_quat(turn) if abs(turn) > 1e-12 else None)
        return (thick, across, deep), _yaw_quat(turn)

    built = Built(name)
    if block is None:
        barrel = scene.add_cylinder(f"{name}/barrel", radius=barrel_r, length=length,
                                    position=along(-length / 2), quaternion=q, color=color)
    else:
        size, bq = slab(block[0], block[1], length)
        barrel = scene.add_box(f"{name}/barrel", size=size, position=along(-length / 2), quaternion=bq, color=color)
    _finish(scene, barrel, _MACHINED_METAL)
    built.obstacles.append(barrel)
    rod = scene.add_cylinder(f"{name}/rod", radius=rod_r, length=stroke + tip,
                             position=along(at + (stroke + tip) / 2 - stroke), quaternion=q, color=CYLINDER_ROD)
    _finish(scene, rod, _MACHINED_METAL)
    built.obstacles.append(rod)
    objects = [rod]
    if guides is not None:
        # A guided cylinder's two guide rods, either side of the piston rod.
        for tag, side in (("a", -1.0), ("b", 1.0)):
            guide = scene.add_cylinder(
                f"{name}/guide_{tag}", radius=guides[0] / 2, length=stroke + tip,
                position=along(at + (stroke + tip) / 2 - stroke, side * guides[1] / 2), quaternion=q,
                color=CYLINDER_ROD)
            _finish(scene, guide, _MACHINED_METAL)
            built.obstacles.append(guide)
            objects.append(guide)
    working = None
    if own_plate is not None:
        size, pq = slab(own_plate[0], own_plate[1], plate_t)
        working = scene.add_box(f"{name}/plate", size=size, position=along(at + tip + plate_t / 2), quaternion=pq,
                                color=color)
        _finish(scene, working, _MACHINED_METAL)
        built.obstacles.append(working)
        objects.append(working)
    if pad is not None:
        size, pq = slab(float(pad[0]), float(pad[1]), ph)
        working = scene.add_box(f"{name}/pad", size=size, position=along(at + tip + plate_t + ph / 2),
                                quaternion=pq, color=DARK_STEEL)
        _finish(scene, working, _MACHINED_METAL)
        built.obstacles.append(working)
        objects.append(working)
    if stopper and working is not None:
        scene.set_obstacle_stopper(working, True)
    objects.extend(carries)
    inside, outside = stops
    coils = {"extend": outside, "retract": inside} if solenoid == "double" else {"extend": outside}
    tray: dict = {}
    if lifts is not None:
        # The tray's floor is the working face's top, where the rod is in.
        cx, cy = (x, y) if lifts_at is None else (float(lifts_at[0]), float(lifts_at[1]))
        sx, sy, sz = (float(v) for v in lifts)
        tray = {"tray_position": (cx, cy, z + face + sz / 2), "tray_size": (sx, sy, sz)}
    scene.add_linear_axis(name, objects=objects, axis=(ux, uy, uz), speed=stroke / time, range=(0.0, stroke),
                          position=at, stops={inside: 0.0, outside: stroke}, coils=coils, encoder=encoder, **tray)
    built.devices.append(name)
    if spec is None:
        scene.set_part(name, kind="device", category=category, generator=record,
                       **_identity(model, manufacturer, {**figures, **attributes}))
    else:
        scene.set_part(name, kind="device", qty=1, generator=record, **identity)
    for key, part in took.items():
        scene.set_part(f"{name}/{key}", **part)
    return built


def _cylinder_mass(spec, params: Mapping[str, Any], stroke_mm: float) -> Optional[float]:
    """A cylinder's mass the way its catalog tables it: a basic weight by
    mounting and bore (`rules.mass_basic_kg`) and so much for every 50 mm
    of stroke (`rules.mass_per_50mm_kg`, by bore) — or, where the catalog
    weighs every stroke, the row of its table (the component's
    `mass.table`); a stroke the table does not weigh has no mass."""
    if isinstance(spec.component("cylinder").get("mass"), dict):
        try:
            return spec.mass_kg("cylinder", **params, length_mm=_plain(round(stroke_mm, 3)))
        except ValueError:
            return None
    basic = spec.rule("mass_basic_kg")
    if isinstance(basic, dict) and "mounting" in params and isinstance(basic.get(str(params["mounting"])), dict):
        basic = basic[str(params["mounting"])]
    if not isinstance(basic, dict):
        return None
    base = None
    for key, value in basic.items():
        try:
            if abs(float(key) - float(params.get("bore_mm"))) < 1e-6:
                base = float(value)
        except (TypeError, ValueError):
            continue
    if base is None:
        return None
    per = _by_bore(spec, "mass_per_50mm_kg", params.get("bore_mm"))
    return round(base + (float(per) * stroke_mm / 50.0 if per is not None else 0.0), 3)


_REBUILD["cylinder"] = cylinder


# ------------------------------------------------------------ linear guides

def _by_size(spec, size) -> dict:
    """What a pack states about one nominal size (`rules.by_size`)."""
    table = spec.rule("by_size")
    if not isinstance(table, dict):
        return {}
    for key, row in table.items():
        if _same_value(key, size) and isinstance(row, dict):
            return row
    return {}


def _picked(row: Mapping[str, Any], key: str, choice) -> Optional[float]:
    """A figure of a size's row that one more axis decides: a number, or a
    table by that axis's value (`block_length_mm: {short: 32, long: 57}`)."""
    value = row.get(key)
    if isinstance(value, dict):
        value = next((v for k, v in value.items() if _same_value(k, choice)), None)
    return None if value is None else float(value)


def linear_guide(
    scene,
    name: str,
    position: Point3,
    *,
    axis: Point3 = (1.0, 0.0, 0.0),
    normal: Point3 = (0.0, 0.0, 1.0),
    length: Optional[float] = None,
    blocks: Optional[int] = None,
    spacing: Optional[float] = None,
    at: float = 0.0,
    catalog: Optional["CatalogRef"] = None,
    rail: Optional[tuple[float, float]] = None,
    block: Optional[Point3] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = DARK_STEEL,
    category: str = "linear_motion.guide",
    **attributes,
) -> Built:
    """A linear guide: a rail `<name>/rail`, `length` long, from `position`
    — the middle of its seat at the end the travel is counted from — along
    `axis`, standing off the seat along `normal`, and `blocks` slide blocks
    `<name>/block_1`… on it (one unless given), `spacing` apart centre to
    centre (two block lengths unless given), the first one `at` along the
    rail from that end.
    `rail = (width, height)` and `block = (width, length, height)` — the
    height of the whole, seat to the block's top — are a small 15 mm
    guide's unless given.

    A guide carries; it does not drive. The blocks are what a table is
    bolted to, so they go to the axis that moves the table (`cylinder(...,
    carries=[...])`, `actuator(..., carries=[...])`). How far they can run
    is the rail's to say: `travel = length - (the blocks' span)`, on the
    part as `travel_mm`, and `bt.assembly.check_guides(scene)` holds every
    axis that moves them against it. The guide is one article — a rail
    with its blocks is ordered as a set — pinned on the group `<name>`
    (`linear_motion.guide`).

    With `catalog=` — the id of a linear-guide spec pack, or a package
    directory — a guide you can order: `size` and the pack's other axes
    (`block_length`, `preload`, `accuracy` …) are chosen by name, the rail
    and the blocks take that size's sections, a rail longer than the size
    is made to is refused, a length off the standard list is noted as made
    to order, and the row carries the set's model number, its load
    ratings and its mass (blocks and rail by the metre)."""
    call = {
        "position": position, "axis": axis, "normal": normal, "length": length, "blocks": blocks,
        "spacing": spacing, "at": at, "rail": rail, "block": block, "model": model, "manufacturer": manufacturer,
        "color": color, "category": category, **attributes,
    }
    if blocks is not None and int(blocks) < 1:
        raise ValueError("linear_guide: at least one block")
    u = _unit(axis, "linear_guide: axis")
    n = _unit(normal, "linear_guide: normal")
    if abs(u[0] * n[0] + u[1] * n[1] + u[2] * n[2]) > 1e-6:
        raise ValueError("linear_guide: normal (seat to block) must be square to axis (the rail)")

    spec = None
    params: dict = {}
    row: dict = {}
    clearance = None         # the block's underside above the seat
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("linear_guide")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        # How many blocks a set is sold with is the pack's to say.
        if "blocks" in params:
            if blocks is not None:
                params["blocks"] = spec.choose("blocks", int(blocks))
            blocks = int(params["blocks"])
        row = _by_size(spec, params.get("size"))
        length_mm = spec.choose("length_mm", None if length is None else round(length * 1000.0, 3), role="guide")
        for bound, over in (("length_min_mm", False), ("length_max_mm", True)):
            limit = row.get(bound)
            if limit is not None and (length_mm > float(limit) + 1e-9 if over else length_mm < float(limit) - 1e-9):
                raise ValueError(
                    f"{spec.id}: a size {_plain(params.get('size'))} rail is made "
                    f"{'up to' if over else 'from'} {_plain(float(limit))} mm, not {_plain(float(length_mm))}")
        length = float(length_mm) / 1000.0
        if rail is None and row.get("rail_mm") is not None:
            rail = tuple(float(v) / 1000.0 for v in row["rail_mm"])
        long = _picked(row, "block_length_mm", params.get("block_length"))
        if block is None and None not in (row.get("block_width_mm"), long, row.get("height_mm")):
            block = (float(row["block_width_mm"]) / 1000.0, long / 1000.0, float(row["height_mm"]) / 1000.0)
        if row.get("clearance_mm") is not None:
            clearance = float(row["clearance_mm"]) / 1000.0
        manufacturer = manufacturer or spec.manufacturer
    blocks = 1 if blocks is None else int(blocks)
    length = 0.3 if length is None else float(length)
    rail_w, rail_h = (0.015, 0.010) if rail is None else (float(v) for v in rail)
    block_w, block_l, height = (0.032, 0.042, 0.016) if block is None else (float(v) for v in block)
    clearance = rail_h * 0.4 if clearance is None else clearance
    if min(length, rail_w, rail_h, block_w, block_l) <= 0 or not clearance < height:
        raise ValueError("linear_guide: length, rail and block must be positive, the block above the seat")
    spacing = 2.0 * block_l if spacing is None else float(spacing)
    if blocks > 1 and spacing < block_l - 1e-9:
        raise ValueError(
            f"linear_guide: blocks {_plain(round(block_l * 1000.0, 3))} mm long cannot stand "
            f"{_plain(round(spacing * 1000.0, 3))} mm apart")
    span = (blocks - 1) * spacing + block_l
    travel = length - span
    if travel < -1e-9:
        raise ValueError(
            f"linear_guide: {blocks} block(s) span {_plain(round(span * 1000.0, 3))} mm — "
            f"more than the {_plain(round(length * 1000.0, 3))} mm rail")
    at = float(at)
    if not -1e-9 <= at <= travel + 1e-9:
        raise ValueError(
            f"linear_guide: the blocks start {_plain(round(at * 1000.0, 3))} mm along a rail that lets them "
            f"run 0 to {_plain(round(travel * 1000.0, 3))} mm")

    figures: dict = {
        "rail_length_mm": round(length * 1000.0, 3), "blocks": blocks, "travel_mm": round(travel * 1000.0, 3),
    }
    if spec is None:
        part = {"category": category, **_identity(model, manufacturer, {**figures, **attributes})}
    else:
        choice = params.get("block_length")
        for key, figure in (("load_dynamic_n", "load_dynamic_n"), ("load_static_n", "load_static_n")):
            value = _picked(row, key, choice)
            if value is not None:
                figures[figure] = value
        standard = row.get("standard_lengths_mm")
        if isinstance(standard, (list, tuple)) and standard:
            if not any(abs(float(v) - length * 1000.0) < 1e-6 for v in standard):
                figures["length_order"] = "made to order"
        each, per_m = _picked(row, "block_kg", choice), row.get("rail_kg_per_m")
        mass = None if each is None or per_m is None else round(blocks * each + float(per_m) * length, 3)
        part = {
            "category": category if category != "linear_motion.guide" else spec.category("guide", category),
            "catalog": spec.catalog_ref, "manufacturer": manufacturer, "description": spec.name,
            "model": model or spec.part_number(
                "guide", **{"blocks": blocks, **params}, length_mm=_plain(round(length * 1000.0, 3))),
            **_recorded(spec, params), **figures, **_kg(mass), **attributes,
        }
    record = _record("linear_guide", {**call, "catalog": _pack_arg(spec)})

    x, y, z = (float(v) for v in position)
    q = _basis_quat(u, n)

    def point(along: float, up: float) -> Point3:
        return (x + u[0] * along + n[0] * up, y + u[1] * along + n[1] * up, z + u[2] * along + n[2] * up)

    built = Built(name)
    track = scene.add_box(f"{name}/rail", size=(length, rail_w, rail_h), position=point(length / 2, rail_h / 2),
                          quaternion=q, color=STEEL)
    _finish(scene, track, _MACHINED_METAL)
    built.obstacles.append(track)
    for i in range(blocks):
        slide = scene.add_box(
            f"{name}/block_{i + 1}", size=(block_l, block_w, height - clearance),
            position=point(at + i * spacing + block_l / 2, (height + clearance) / 2), quaternion=q, color=color)
        _finish(scene, slide, _MACHINED_METAL)
        built.obstacles.append(slide)
    scene.set_part(name, kind="group", qty=1, generator=record, **part)
    return built


_REBUILD["linear_guide"] = linear_guide


# ------------------------------------------------- single-axis actuators

ACTUATOR_BODY: Color = (0.70, 0.72, 0.74)


def _speed_band(table, stroke_mm: float) -> Optional[tuple[float, float]]:
    """The speed a lead runs at over a stroke: `[[stroke up to, min, max],
    …]` in mm and mm/s, the first band the stroke fits — a long screw
    whips, so the top speed falls as the stroke grows."""
    if not isinstance(table, (list, tuple)):
        return None
    for band in table:
        if isinstance(band, (list, tuple)) and len(band) == 3 and stroke_mm <= float(band[0]) + 1e-9:
            return float(band[1]), float(band[2])
    return None


def actuator(
    scene,
    name: str,
    position: Point3,
    *,
    axis: Point3 = (1.0, 0.0, 0.0),
    normal: Point3 = (0.0, 0.0, 1.0),
    stroke: Optional[float] = None,
    speed: Optional[float] = None,
    positions: Optional[Mapping[str, float]] = None,
    at: Union[str, float] = 0.0,
    datum: str = "seat",
    load_kg: Optional[float] = None,
    carries: Sequence[str] = (),
    encoder: bool = True,
    catalog: Optional["CatalogRef"] = None,
    body: Optional[tuple[float, float]] = None,
    table: Optional[Point3] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = ACTUATOR_BODY,
    category: str = "actuator.electric",
    **attributes,
) -> Built:
    """A single-axis electric actuator — a slider: guide, screw, motor and
    table in one body. It lies along `axis` on a seat that faces `normal`,
    the motor behind the origin; its table `<name>/table` runs `stroke`
    from the origin at `speed`, and the *device* `<name>` is that linear
    axis. `position` is the point of the seat under the table's centre at
    the origin (`datum="seat"`), or the centre of the table's top there
    (`datum="table"`) — the face a bracket is bolted to.

    `positions` names where it stops, in metres from the origin
    (`{"load": 0.0, "inspect": 0.12}`; `home` and `end` unless given):
    `bt.seq.move_to(name, "inspect")` drives there, `<name>/inspect` is
    the in-position signal a controller reads, and with `encoder` (the
    default) the position is the word `<name>.encoder`. It stands at `at`
    — a position's name, or metres. `carries` names what is bolted to the
    table and moves with it: a bracket, a camera, the blocks of a guide
    that shares the load. `body = (width, height)` and `table = (length,
    width, top height from the seat)` are a 58 mm slider's unless given.

    With `catalog=` — the id of an actuator spec pack, or a package
    directory — an actuator you can order: `size`, `lead` and the pack's
    other axes (`lock`, `cable`, `controller` …) are chosen by name, the
    stroke is one the size is made in, the body, motor and table take the
    size's dimensions, `speed` is held to what that lead runs at over that
    stroke (the top speed unless given), and a `load_kg` over what the
    lead carries — lying or standing, by `axis` — is refused with the
    numbers. More positions than the controller holds are refused too. The
    row carries the model number — the whole order, cable and controller
    included where the maker sells them as one — the lead, the speed
    range, the work load and the mass. One article, one line, on the
    device (`actuator.electric`)."""
    call = {
        "position": position, "axis": axis, "normal": normal, "stroke": stroke, "speed": speed,
        "positions": None if positions is None else dict(positions), "at": at, "datum": datum, "load_kg": load_kg,
        "carries": list(carries), "encoder": encoder, "body": body, "table": table, "model": model,
        "manufacturer": manufacturer, "color": color, "category": category, **attributes,
    }
    if datum not in ("seat", "table"):
        raise ValueError(f"actuator: datum is 'seat' or 'table', not {datum!r}")
    if load_kg is not None and load_kg < 0:
        raise ValueError("actuator: load_kg must not be negative")
    u = _unit(axis, "actuator: axis")
    n = _unit(normal, "actuator: normal")
    if abs(u[0] * n[0] + u[1] * n[1] + u[2] * n[2]) > 1e-6:
        raise ValueError("actuator: normal (seat to table) must be square to axis (the travel)")
    standing = abs(u[2]) > 0.1      # anything off level holds its load against gravity

    spec = None
    params: dict = {}
    row: dict = {}
    figures: dict = {}
    origin = None            # the motor-side end of the body to the table's centre at the origin
    extra = None             # the body's length beyond the stroke
    motor = None             # the motor section: (length, height from the seat)
    slowest = fastest = None
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("actuator")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        size, lead = params.get("size"), params.get("lead")
        row = _by_size(spec, size)
        stroke_mm = spec.choose("length_mm", None if stroke is None else round(stroke * 1000.0, 3), role="actuator")
        made = row.get("strokes_mm")
        if isinstance(made, (list, tuple)) and not any(abs(float(v) - float(stroke_mm)) < 1e-6 for v in made):
            raise ValueError(
                f"{spec.id}: size {_plain(size)} is made in strokes of "
                f"{', '.join(str(_plain(float(v))) for v in made)} mm, not {_plain(float(stroke_mm))}")
        stroke = float(stroke_mm) / 1000.0
        lead_mm = _picked(row, "lead_mm", lead)
        if isinstance(row.get("lead_mm"), dict) and lead_mm is None:
            raise ValueError(f"{spec.id}: size {_plain(size)} has no lead {lead} ({', '.join(row['lead_mm'])})")
        if lead_mm is not None:
            figures["lead_mm"] = lead_mm
        band = _speed_band((row.get("speed_mm_s") or {}).get(str(lead)), float(stroke_mm))
        if band is not None:
            slowest, fastest = band[0] / 1000.0, band[1] / 1000.0
            figures["speed_min_mm_s"], figures["speed_max_mm_s"] = band
        loads = (row.get("work_load_kg") or {}).get(str(lead))
        if isinstance(loads, dict):
            limit = loads.get("vertical" if standing else "horizontal")
            if limit is not None:
                figures["work_load_kg"] = float(limit)
                if load_kg is not None and load_kg > float(limit) + 1e-9:
                    raise ValueError(
                        f"{spec.id}: {load_kg:g} kg is over the {_plain(float(limit))} kg a size {_plain(size)} "
                        f"lead {lead} carries {'standing' if standing else 'lying'}")
        if body is None and row.get("body_mm") is not None:
            body = tuple(float(v) / 1000.0 for v in row["body_mm"])
        if table is None and row.get("table_mm") is not None:
            table = tuple(float(v) / 1000.0 for v in row["table_mm"])
        if row.get("origin_mm") is not None:
            origin = float(row["origin_mm"]) / 1000.0
        if row.get("body_extra_mm") is not None:
            extra = float(row["body_extra_mm"]) / 1000.0
        length = _picked(row, "motor_mm", params.get("lock"))
        if length is not None and row.get("height_mm") is not None:
            motor = (length / 1000.0, float(row["height_mm"]) / 1000.0)
        manufacturer = manufacturer or spec.manufacturer
    stroke = 0.2 if stroke is None else float(stroke)
    body_w, body_h = (0.058, 0.0385) if body is None else (float(v) for v in body)
    table_l, table_w, top = (0.102, 0.05, 0.048) if table is None else (float(v) for v in table)
    if min(stroke, body_w, body_h, table_l, table_w) <= 0 or top <= body_h:
        raise ValueError("actuator: stroke, body and table must be positive, the table's top above the body")
    origin = table_l / 2 + 0.005 if origin is None else origin
    extra = table_l + 0.01 if extra is None else extra
    motor = (0.115, max(top, body_h)) if motor is None else motor
    if speed is None:
        speed = fastest if fastest is not None else 0.2
    speed = float(speed)
    if speed <= 0:
        raise ValueError("actuator: speed must be positive")
    if fastest is not None and not slowest - 1e-9 <= speed <= fastest + 1e-9:
        raise ValueError(
            f"{spec.id}: {speed * 1000.0:g} mm/s — a size {_plain(params.get('size'))} lead {params.get('lead')} "
            f"runs {_plain(slowest * 1000.0)} to {_plain(fastest * 1000.0)} mm/s over "
            f"{_plain(round(stroke * 1000.0, 3))} mm")
    stops = {"home": 0.0, "end": stroke} if positions is None else {str(k): float(v) for k, v in positions.items()}
    if not stops:
        raise ValueError("actuator: at least one position")
    for stop, where in stops.items():
        if not stop or "/" in stop:
            raise ValueError(f"actuator: a position's name is not empty and has no `/` in it, not {stop!r}")
        if not -1e-9 <= where <= stroke + 1e-9:
            raise ValueError(
                f"actuator: position {stop!r} at {where * 1000.0:g} mm is off the "
                f"{_plain(round(stroke * 1000.0, 3))} mm stroke")
    held = None if spec is None else spec.rule("positions_max")
    if held is not None and len(stops) > int(held):
        raise ValueError(f"{spec.id}: {len(stops)} positions — its controller holds {int(held)}")
    if isinstance(at, str):
        if at not in stops:
            raise ValueError(f"actuator: at={at!r} is not one of its positions ({', '.join(stops)})")
        at = stops[at]
    at = float(at)
    if not -1e-9 <= at <= stroke + 1e-9:
        raise ValueError(f"actuator: at={at * 1000.0:g} mm is off the {_plain(round(stroke * 1000.0, 3))} mm stroke")
    for carried in carries:
        if carried not in scene.obstacle_names:
            raise ValueError(f"actuator: carries {carried!r}, which is not an obstacle in the scene")

    figures = {"stroke_mm": round(stroke * 1000.0, 3), **figures}
    if spec is None:
        part = {"category": category, **_identity(model, manufacturer, {**figures, **attributes})}
    else:
        try:
            mass = spec.mass_kg("actuator", **params, length_mm=_plain(round(stroke * 1000.0, 3)))
        except ValueError:
            mass = None         # a stroke the pack does not weigh has no mass
        added = _picked(row, "lock_kg", params.get("lock"))
        if mass is not None and added is not None:
            mass = round(mass + added, 3)
        part = {
            "category": category if category != "actuator.electric" else spec.category("actuator", category),
            "catalog": spec.catalog_ref, "manufacturer": manufacturer, "description": spec.name,
            "model": model or spec.part_number(
                "actuator", **params, length_mm=_plain(round(stroke * 1000.0, 3))),
            **_recorded(spec, params), **figures, **_kg(mass), **attributes,
        }
    record = _record("actuator", {**call, "catalog": _pack_arg(spec)})

    x, y, z = (float(v) for v in position)
    if datum == "table":
        x, y, z = x - n[0] * top, y - n[1] * top, z - n[2] * top
    q = _basis_quat(u, n)

    def point(along: float, up: float) -> Point3:
        return (x + u[0] * along + n[0] * up, y + u[1] * along + n[1] * up, z + u[2] * along + n[2] * up)

    built = Built(name)
    housing = scene.add_box(f"{name}/body", size=(stroke + extra, body_w, body_h),
                            position=point((stroke + extra) / 2 - origin, body_h / 2), quaternion=q, color=color)
    drive = scene.add_box(f"{name}/motor", size=(motor[0], body_w, motor[1]),
                          position=point(-origin - motor[0] / 2, motor[1] / 2), quaternion=q, color=MOTOR)
    slide = scene.add_box(f"{name}/table", size=(table_l, table_w, top - body_h),
                          position=point(at, (top + body_h) / 2), quaternion=q, color=DARK_STEEL)
    for made in (housing, drive, slide):
        _finish(scene, made, _MACHINED_METAL)
        built.obstacles.append(made)
    scene.add_linear_axis(name, objects=[slide, *carries], axis=u, speed=speed, range=(0.0, stroke), position=at,
                          stops=stops, encoder=encoder)
    built.devices.append(name)
    scene.set_part(name, kind="device", qty=1, generator=record, **part)
    return built


_REBUILD["actuator"] = actuator


def stopper(
    scene,
    name: str,
    position: Point3,
    *,
    stroke: float = 0.03,
    time: float = 0.3,
    blade: Point3 = (0.02, 0.12, 0.04),
    solenoid: str = "single",
    yaw: float = 0.0,
    raised: bool = False,
    **kw,
) -> Built:
    """A conveyor stopper: a vertical cylinder under the belt at `position`
    (the blade's top face when lowered) whose blade — `blade = (thickness
    along the belt, width across it, height)` turned by `yaw` — rises
    `stroke` into the parts' path and holds them there; parts queue behind
    it (`scene.set_obstacle_stopper`). Single-solenoid by default: the one
    coil `<name>/extend` raises it, dropped it falls back. `bt.seq.move_to(
    name, "extended")` raises, `"retracted"` lowers, and `<name>/extended` /
    `<name>/retracted` are its switches. `raised=True` authors it up. The
    rest is `cylinder()`'s (`bore`, `encoder`, `model`, …)."""
    kw.setdefault("category", "actuator.stopper")
    return cylinder(
        scene, name, position, axis=(0.0, 0.0, 1.0), stroke=stroke, time=time, solenoid=solenoid,
        pad=tuple(float(v) for v in blade), datum="plate", yaw=yaw, stopper=True, extended=raised, **kw,
    )


def tower_lamp(
    scene,
    name: str,
    position: Point3,
    *,
    tiers: Mapping[str, str],
    pole: float = 0.25,
    diameter: float = 0.05,
    tier_height: float = 0.045,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    **attributes,
) -> Built:
    """A signal tower (stack light) standing on `position`: a pole, then
    one lens per entry of `tiers` — `{"red": "fault", "yellow": "warning",
    "green": "running"}`, bottom to top in the order given — each lit in
    its colour while its signal (an internal signal or a sensor, defined
    before the tower) is on (`scene.add_lamp`), and pinned as an
    `hmi.tower_lamp`. Colours: red, yellow, green, blue, white."""
    lights = {str(k): str(v) for k, v in tiers.items()}
    if not lights:
        raise ValueError("tower_lamp: at least one tier")
    for colour in lights:
        if colour not in TOWER_LENS:
            raise ValueError(f"tower_lamp: colour {colour!r} is not one of {sorted(TOWER_LENS)}")
    if min(pole, diameter, tier_height) <= 0:
        raise ValueError("tower_lamp: sizes must be positive")
    x, y, z = (float(v) for v in position)
    built = Built(name)
    base = scene.add_cylinder(f"{name}/base", radius=diameter * 0.8, length=0.02,
                              position=(x, y, z + 0.01), color=TOWER_POLE)
    _finish(scene, base, _PAINT)
    built.obstacles.append(base)
    _trim_cylinder(scene, built, f"{name}/pole", diameter * 0.2, pole,
                   (x, y, z + 0.02 + pole / 2), None, TOWER_POLE, finish=_PAINT)
    top = z + 0.02 + pole
    for k, (colour, signal) in enumerate(lights.items()):
        lens = f"{name}/{colour}"
        _trim_cylinder(scene, built, lens, diameter / 2, tier_height * 0.9,
                       (x, y, top + tier_height * (k + 0.5)), None, TOWER_LENS[colour], finish=_PLASTIC)
        scene.add_lamp(f"{name}/{signal}", signal=signal, obstacle=lens, color=LAMP_LIT[colour])
    _trim_cylinder(scene, built, f"{name}/cap", diameter * 0.45, 0.01,
                   (x, y, top + tier_height * len(lights) + 0.005), None, TOWER_POLE, finish=_PAINT)
    scene.set_part(
        base, kind="obstacle", category="hmi.tower_lamp",
        **_identity(model, manufacturer, {"tiers": len(lights), "colors": "/".join(lights), **attributes}),
    )
    return built


# A CNC lathe as the envelopes a tending cell verifies against: the Haas
# ST-10 of the public spec pages is the default (machinetoolindex.com and
# dealers' listings, 2026-09: 6.5 in / 165 mm chuck, 44 mm bar, 419 mm
# swing, 200 x 406 mm travels, 3585 kg; overall 126 x 70 x 81 in — 3.20 x
# 1.78 x 2.06 m). What no public page prints — the front opening, the
# spindle's height and its depth behind the door — are design values
# (`LATHE_APERTURE`, `LATHE_SPINDLE`), the first to replace from a drawing.
LATHE_SIZE = (3.20, 1.78, 2.06)
LATHE_APERTURE = (0.90, 0.70, 0.80)     # the front door opening: width, height, sill
LATHE_SPINDLE = (-0.55, 0.50, 1.05)     # chuck face: x from the body centre, depth behind the front wall, height
LATHE_CHAMBER = 1.00                    # the work area's depth
LATHE_CHUCK = 0.165                     # 6.5 in
LATHE_TURRET = (0.40, 0.40, 0.45)       # the turret's envelope, right of the chuck

# The α-D21MiB5 Plus (FANUC ROBODRILL) figures the generator defaults to,
# transcribed from the public catalogue (design-machine-tending.md §3.2):
# body, the side auto-door opening of the X500 machine with its sill and
# stroke, table, the spindle nose to table at Z max, and the wide front
# door. The table height above the floor is not published — 0.90 m is an
# assumption, and the one figure to replace when the maker's drawing is
# at hand.
VMC_SIZE: Point3 = (1.615, 2.108, 2.137)
VMC_APERTURE: Point3 = (0.705, 0.869, 0.827)
VMC_FRONT_DOOR: Point3 = (0.730, 0.869, 0.827)
VMC_TABLE: Point3 = (0.650, 0.400, 0.900)
VMC_EXCHANGE: Point2 = (0.250, 0.0)
VMC_HEAD_CLEARANCE = 0.580
VMC_CHAMBER = 1.30
# A servo door runs an 800 mm stroke in 0.8 s where an air cylinder takes
# 2 s (FANUC's published comparison) — the speeds a drive defaults to.
DOOR_SPEED = {"servo": 1.0, "air": 0.4}
DOOR_DRIVES = ("manual", "air", "servo")
# "Not given": the generator's (or the pack's) own figure applies.
_DEFAULT = object()


def _rotate(q, v):
    """`v` turned by the quaternion `q` (x, y, z, w)."""
    qx, qy, qz, qw = q
    vx, vy, vz = v
    # t = 2 q × v ; v' = v + w t + q × t
    tx, ty, tz = 2 * (qy * vz - qz * vy), 2 * (qz * vx - qx * vz), 2 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


@dataclass(frozen=True)
class MachineAxes:
    """The three linear axes of a vertical machining centre, as figures.

    `travel = (X, Y, Z)` in metres. Machine coordinates read zero at home
    and run to the negative side, the way these machines are built: at
    home the head is at the top of Z and the table at one end of X and Y,
    its centre `home_table = (x, y)` from the spindle's axis (+x to the
    machine's right, +y to its rear). X and Y move the table — a positive
    command carries it left and toward the front, so the tool goes right
    and rearward over it — and Z the head.

    `rapid` is the axes' rapid rate (m/s, one figure or one per axis) and
    `max_feed` the greatest cutting feed (m/s). `acceleration` (m/s²) is
    rarely published and usually a design value; `tool_change_s` is the
    changer's tool-to-tool time."""

    travel: Point3
    home_table: Point2
    rapid: Union[float, Point3] = 0.40
    max_feed: float = 0.25
    acceleration: Union[float, Point3] = 5.0
    tool_change_s: float = 0.0
    spindle_max_rpm: Optional[float] = None


# Where the axes' joints point, in the machine's own frame: a joint's value
# is its axis's machine coordinate.
_AXIS_DIRECTIONS: tuple[Point3, Point3, Point3] = ((-1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0))


def _triple(value: Union[float, Sequence[float]]) -> Point3:
    if isinstance(value, (int, float)):
        return (float(value),) * 3
    x, y, z = (float(v) for v in value)
    return (x, y, z)


def _axes_urdf(name: str, links: Sequence[tuple], joints: Sequence[tuple]) -> str:
    """A tree of box links on prismatic joints, as URDF text. `links` are
    `(name, size | None, centre, colour)` — a link without a colour is
    collided and not drawn (something else is its picture), one without a
    size is a frame and nothing else — `joints`
    `(name, parent, child, origin, axis, lower, upper, velocity)`; a joint
    with no `lower` turns freely about its axis instead of sliding."""
    def vec(p: Sequence[float]) -> str:
        return " ".join(f"{float(v):.9f}" for v in p)

    out = [f'<?xml version="1.0"?>\n<robot name="{name}">', '  <link name="base"/>']
    for link, size, centre, colour in links:
        if size is None:
            out.append(f'  <link name="{link}"/>')
            continue
        geometry = f'<origin xyz="{vec(centre)}"/><geometry><box size="{vec(size)}"/></geometry>'
        visual = "" if colour is None else (
            f'<visual>{geometry}<material name="{link}_m"><color rgba="{vec(colour)} 1"/></material></visual>'
        )
        out.append(f'  <link name="{link}">{visual}<collision>{geometry}</collision></link>')
    for joint, parent, child, origin, axis, lower, upper, velocity in joints:
        kind, stops = ("continuous", "") if lower is None else (
            "prismatic", f'lower="{lower:.9f}" upper="{upper:.9f}" ')
        out.append(
            f'  <joint name="{joint}" type="{kind}"><parent link="{parent}"/><child link="{child}"/>'
            f'<origin xyz="{vec(origin)}"/><axis xyz="{vec(axis)}"/>'
            f'<limit {stops}velocity="{velocity:.9f}" effort="0"/></joint>'
        )
    out.append("</robot>\n")
    return "\n".join(out)


def _placed(transform: Sequence[float], quaternion, offset: Point3) -> tuple[float, ...]:
    """A column-major `transform` turned by `quaternion` (x, y, z, w) and
    then moved by `offset`."""
    columns = tuple(_rotate(quaternion, transform[i:i + 3]) for i in (0, 4, 8))
    at = _rotate(quaternion, transform[12:15])
    return _transform(columns, (at[0] + offset[0], at[1] + offset[1], at[2] + offset[2]))


#: The links of a machine's geometry package that ride the mechanism's.
_SHAPE_AXES = ("saddle", "table", "head")
#: The links of a package that draws an umbrella tool changer: the shuttle,
#: and the carousel of pockets it carries to the spindle.
_SHAPE_CHANGER = ("tool_shuttle", "tool_carousel")


class _MachineShape:
    """A machine's geometry as a model of it: a catalog model package (a
    reference model, or one built from the maker's CAD) whose root frame
    is the machine's own —
    the middle of its footprint on the floor, front on -Y — standing at
    machine home, and whose links are named for what they are: `saddle`,
    `table` and `head` move with the axes, `side_door` (or
    `side_door_left` / `side_door_right`) is the side door's leaf, and
    everything else stands still. `pictures` are the gprims by link, each
    with where it stands in that frame."""

    def __init__(self, ref, who: str = "machine_tool") -> None:
        from ._core import Robot
        from ._spec import _snapshot_revision, package

        directory, manifest, revision = package(ref)
        self.id = str(manifest.get("id") or directory)
        self.manifest = manifest
        # A directory of the download cache (what `catalog_package` returns)
        # is the catalog's package too, at the revision it stands under.
        revision = revision or _snapshot_revision(directory)
        try:
            # A package out of the catalog is read as the catalog's — at the
            # revision it was resolved to; its files stand in the download
            # cache as links, which a local package may not be. Any other
            # directory is a local build.
            if revision is None:
                self.robot = Robot.from_package(str(directory), format="usd")
            else:
                self.robot = Robot.from_catalog(self.id, revision=revision, format="usd")
        except (ValueError, OSError) as exc:
            raise ValueError(f"{who}: shape {self.id} cannot be read as a model package: {exc}") from exc
        self.home = self.robot.link_poses()
        self.pictures: dict[str, list[dict]] = {}
        for shot in self.robot.visuals():
            if shot["asset"] is None:
                raise ValueError(
                    f"{who}: shape {self.id} draws link {shot['link']!r} from something "
                    "other than a USD prim"
                )
            self.pictures.setdefault(shot["link"].rsplit("/", 1)[-1], []).append(shot)
        if not self.pictures:
            raise ValueError(f"{who}: shape {self.id} draws nothing")

    def opened(self, role: str, along: Point3) -> float:
        """How far `role` stands open in the file, `along` the way the
        door opens: the file draws a door wherever its author left it (a
        VF-2's side window is drawn lifted), and its joint's range says
        which way shut is — the end of it that lies against `along`.
        Zero for a link nothing moves: it is drawn as it stands."""
        link = next((name for name in self.home if name.rsplit("/", 1)[-1] == role), None)
        if link is None:
            return 0.0
        here = self.home[link][0]
        for index, limits in enumerate(self.robot.joint_limits):
            step = [0.0] * self.robot.dof
            step[index] = 1.0
            there = self.robot.link_poses(step)[link][0]
            run = sum((b - a) * d for a, b, d in zip(here, there, along))
            if abs(run) < 1e-6 or limits is None:
                continue
            lower, upper = limits
            return max(0.0, -lower * run if run > 0 else upper * -run)
        return 0.0

    def changer(self) -> Optional[dict]:
        """The umbrella tool changer the package draws, if it draws one:
        links `tool_shuttle` and `tool_carousel` — the shuttle on a
        sliding joint of its name, drawn at rest and at the spindle at the
        joint's upper limit; the carousel on a joint of its name that
        turns freely, its frame on its axis; and `specs.tool_capacity` in
        the manifest for the pockets. Returned as what the mechanism needs
        to move the same way, in the machine's own frame: `origin` (a
        point on the carousel's axis, at rest), the shuttle's `axis` and
        `limits`, the carousel's `turn` axis, and `pockets`."""
        def named(names, role):
            return next((i for i, name in enumerate(names) if name.rsplit("/", 1)[-1] == role), None)

        links = [next((name for name in self.home if name.rsplit("/", 1)[-1] == role), None)
                 for role in _SHAPE_CHANGER]
        if None in links:
            return None
        slide, turn = (named(self.robot.joint_names, role) for role in _SHAPE_CHANGER)
        limits = None if slide is None else self.robot.joint_limits[slide]
        if slide is None or turn is None or limits is None or self.robot.joint_limits[turn] is not None:
            raise ValueError(
                f"machine_tool: shape {self.id} draws a tool changer the control cannot work — its "
                "`tool_shuttle` slides between two limits on a joint of that name, and its "
                "`tool_carousel` turns freely on one of its name"
            )

        def moved(joint: int) -> dict:
            step = [0.0] * self.robot.dof
            step[joint] = 1.0
            return self.robot.link_poses(step)

        (rest, level), carried = self.home[links[1]], moved(slide)[links[1]][0]
        axis = tuple(b - a for a, b in zip(rest, carried))
        # The carousel a radian round: its frame stays on the axis, and how
        # it has turned from where it stood says which way the axis points.
        at, turned = moved(turn)[links[1]]
        x, y, z, w = _mul_quat(turned, (-level[0], -level[1], -level[2], level[3]))
        about = tuple(v / math.sin(0.5) * (1.0 if w >= 0.0 else -1.0) for v in (x, y, z))
        if (abs(math.hypot(*axis) - 1.0) > 1e-6 or abs(math.hypot(*about) - 1.0) > 1e-6
                or math.dist(at, rest) > 1e-6):
            raise ValueError(
                f"machine_tool: shape {self.id} draws a tool changer the control cannot work — its "
                "`tool_carousel` is carried by the shuttle's slide, with its frame on the axis it "
                "turns about"
            )
        pockets = (self.manifest.get("specs") or {}).get("tool_capacity")
        if not isinstance(pockets, int) or pockets < 2:
            raise ValueError(
                f"machine_tool: shape {self.id} draws a tool changer and does not say how many "
                "pockets its carousel has (`specs.tool_capacity` in its manifest)"
            )
        return {"origin": tuple(rest), "axis": axis, "limits": tuple(limits), "turn": about,
                "pockets": pockets}


@dataclass
class MachineTool(Built):
    """What `machine_tool` built, plus the names a tending program
    addresses: the side door's axis (`door`, `None` for a manual door or
    none), what rides on that door (`door_objects` — the leaf and its
    trim, for a robot that slides it by hand), its end-of-travel lanes
    (`door_lanes` = closed, open — the axis's stop lanes, or two zone
    sensors on a loose leaf), the stroke and the world direction it opens
    along (`door_travel`, `door_axis`), the front door's closed switch and
    the E-stop lane the machine's program is guarded by (`front_door_lane`,
    `estop`), the operator panel's `Built` and the button sensors on it."""

    door: Optional[str] = None
    door_travel: float = 0.0
    door_axis: Point3 = (0.0, 1.0, 0.0)
    door_objects: list[str] = field(default_factory=list)
    door_lanes: Optional[tuple[str, str]] = None
    #: The front door's closed switch (`<name>/front_door/closed`), `None`
    #: without a front door — the lane the side door's opening is guarded
    #: by (the two doors are never open together). On a driven front door
    #: it is the first of `front_closed`.
    front_door_lane: Optional[str] = None
    #: A driven front door (`front_drive=`): the axes of its leaves — two,
    #: parting from the middle — each with the stops `closed` and `open`.
    #: Empty where the front door stands closed.
    front_doors: tuple[str, ...] = ()
    #: Every lane that is on while the front door is shut — the closed
    #: switch of a door that stands closed, each leaf's closed end on a
    #: driven one — and every lane that is on while it stands open (none
    #: on a door that never opens). What a guard reads.
    front_closed: tuple[str, ...] = ()
    front_open: tuple[str, ...] = ()
    #: What rides the driven front door's leaves, leaf by leaf — for a
    #: teach that has to stand them open — with how far each travels and
    #: the world direction it opens along.
    front_door_objects: tuple[tuple[str, ...], ...] = ()
    front_door_travel: float = 0.0
    front_door_axes: tuple[Point3, ...] = ()
    #: The panel's E-stop lane (`<name>/panel/estop`), `None` without one —
    #: what every start is guarded by.
    estop: Optional[str] = None
    panel: Optional[Built] = None
    buttons: list[str] = field(default_factory=list)
    #: The control interface the catalog pack states (`template` and a
    #: signal table) — what `bt.tending` checks its template against.
    interface: Optional[dict] = None
    #: The mechanism of a machine built with its axes (`axes=`): the name
    #: of the robot whose joints `x`, `y`, `z` are the machine coordinates
    #: — an NC machine, what `bt.seq.run_program` runs a part program on —
    #: `None` for the envelope with its table standing still. Its link
    #: `table_link` has its frame on the centre of the table top (what a
    #: fixture is attached to, so it rides the table), `head_link` on the
    #: spindle nose.
    axes: Optional[str] = None
    table_link: str = "table"
    head_link: str = "head"
    #: Where the axes were built standing, in machine coordinates — the
    #: table at its exchange position, the head at the top.
    park: Optional[Point3] = None
    #: The tool changer's two joints on `axes` — the shuttle and the
    #: carousel — where the machine's picture (`shape=`) draws one: the
    #: control works them at each tool change. `None` without one.
    changer: Optional[tuple[str, str]] = None


def operator_panel(
    scene,
    name: str,
    position: Point3,
    *,
    yaw: float = 0.0,
    tilt: float = 0.0,
    size: Point2 = (0.30, 0.22),
    thickness: float = 0.03,
    buttons: Sequence[str] = ("cycle_start", "feed_hold", "reset", "estop"),
    columns: Optional[int] = None,
    pitch: float = 0.045,
    cap: float = BUTTON_CAP,
    travel: float = BUTTON_TRAVEL,
    proud: float = 0.010,
    watch_robots: Optional[list[str]] = None,
    lamps: Optional[Mapping[str, str]] = None,
    catalog: Optional["CatalogRef"] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    button_model: Union[str, Mapping[str, str], None] = None,
    color: Color = DARK_STEEL,
    detail: Optional[str] = None,
    **attributes,
) -> Built:
    """An operator panel: a plate `size = (width, height)` centred at
    `position`, its face toward -Y before `yaw`, tilted up toward the
    operator by `tilt`, with a grid of 22 mm pushbuttons on it — and, with
    `lamps={"fault": "red", "running": "green"}`, a row of 22 mm pilot
    lights above them, one per signal named (an internal signal or a
    sensor, defined before the panel), each lit in its colour while the
    signal is on (`scene.add_lamp`) and pinned as an `hmi.lamp`.

    A button is three things. A cap (decoration — drawn, never collided),
    a **zone sensor** `<name>/<button>` the size of the cap and as deep as
    the button's operating travel, sitting *inside* the cap face — so a
    tool that touches the cap reads nothing and one that pushes it in the
    2.6 mm a 22 mm actuator travels turns the input on, for as long as it
    is held — and two frames: `<name>/<button>` on the cap face and
    `<name>/<button>/press` the travel below it, both with +Z pointing
    into the panel, which is where a pressing tool aims its approach axis.
    Nothing moves: the stroke is a depth, and the input is the meaning.
    A neighbouring button's zone is the check that a wide tool did not
    press two.

    Cap colours follow the name (`cycle_start` green, `feed_hold` red,
    `reset` blue, …) and `estop` is drawn as the ø40 mushroom head with
    its collar; each button's sensor is pinned as an `hmi.button` with the
    head size, travel and actuating force, the panel itself as an
    `hmi.panel`. By default any robot link trips a button;
    `watch_robots=[...]` narrows it to the arms named.

    With `catalog=` — the id of a pushbutton-box spec pack, or a package
    directory — a box you can order: the number of buttons is matched
    against the sizes sold (the box's face follows), the pitch, the cap
    and the travel come from the pack, and the box, its buttons and the
    E-stop land on the bill with their article numbers. An operator the
    pack sells no article for comes with the box (a complete station) and
    is listed as included, not bought again; a pack's `box` trim draws the
    enclosure in place of the plate."""
    names = [str(b) for b in buttons]
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("operator_panel")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if "positions" in params:
            params["positions"] = spec.choose("positions", len(names))
            faces = spec.rule("size_mm_by_positions") or {}
            face = faces.get(str(params["positions"])) or faces.get(params["positions"])
            if face:
                size = (float(face[0]) / 1000.0, float(face[1]) / 1000.0)
        thickness = _mm(spec.dimension_mm("box", "thickness", thickness * 1000.0)) or thickness
        pitch = _mm(spec.dimension_mm("box", "pitch", pitch * 1000.0)) or pitch
        proud = _mm(spec.dimension_mm("box", "proud", proud * 1000.0)) or proud
        cap = _mm(spec.dimension_mm("button", "cap", cap * 1000.0)) or cap
        travel = _mm(spec.dimension_mm("button", "travel", travel * 1000.0)) or travel
        manufacturer = manufacturer or spec.manufacturer
    if len(set(names)) != len(names):
        raise ValueError("operator_panel: button names must be distinct")
    if not names:
        raise ValueError("operator_panel: at least one button")
    w, h = float(size[0]), float(size[1])
    if min(w, h, thickness, pitch, cap, travel, proud) <= 0:
        raise ValueError("operator_panel: sizes must be positive")
    cols = int(columns) if columns is not None else min(len(names), 4)
    rows_ = -(-len(names) // cols)
    lights = {str(k): str(v) for k, v in (lamps or {}).items()}
    for signal, colour in lights.items():
        if colour not in LAMP_LIT:
            raise ValueError(
                f"operator_panel: lamp {signal!r} colour {colour!r} is not one of {sorted(LAMP_LIT)}"
            )
    lamp_rows = 1 if lights else 0
    if (cols - 1) * pitch + cap > w + 1e-9 or (rows_ + lamp_rows - 1) * pitch + cap > h + 1e-9:
        raise ValueError(
            f"operator_panel: {len(names)} buttons{' and a lamp row' if lights else ''} at {pitch * 1e3:.0f} mm "
            f"pitch need a face {((cols - 1) * pitch + cap) * 1e3:.0f} x "
            f"{((rows_ + lamp_rows - 1) * pitch + cap) * 1e3:.0f} mm; the panel is {w * 1e3:.0f} x {h * 1e3:.0f}"
        )
    if (len(lights) - 1) * pitch + LAMP_CAP > w + 1e-9:
        raise ValueError(f"operator_panel: {len(lights)} lamps do not fit a {w * 1e3:.0f} mm face")

    x, y, z = (float(v) for v in position)
    # Local: the face is the -Y side of the plate; tilt turns it upward
    # about the plate's own X (`_mul_quat(outer, inner)` — the inner
    # rotation is about the outer's rotated axes).
    q = _mul_quat(_yaw_quat(yaw), _pitch_quat(-float(tilt)))
    q_press = _mul_quat(q, _pitch_quat(-math.pi / 2))   # +Z into the panel
    q_cap = _mul_quat(q, _pitch_quat(math.pi / 2))      # a cylinder's +Z out of it

    def world(lx: float, ly: float, lz: float) -> Point3:
        dx, dy, dz = _rotate(q, (lx, ly, lz))
        return (x + dx, y + dy, z + dz)

    built = Built(name)
    built.obstacles.append(
        scene.add_box(f"{name}/plate", size=(w, thickness, h), position=(x, y, z), quaternion=q, color=color)
    )
    _finish(scene, f"{name}/plate", _PAINT)
    face = -thickness / 2
    scene.add_frame(name, position=world(0.0, face, 0.0), quaternion=q_press)
    built.frames.append(name)

    if _detail(detail, spec is not None) == "full" and spec is not None and _load_trim(
        scene, built, spec, "box", f"{name}/trim/box", (x, y, z), q,
        parameters=params, width=w, height=h, thickness=thickness,
    ):
        # The pack draws its own enclosure; the plate stays the collision.
        scene.set_obstacle_visible(f"{name}/plate", False)
    elif _detail(detail, spec is not None) == "full":
        # A thin face bezel and captive screws. Button frames and travel stay
        # on the original face, so a visual refinement cannot change a press.
        rim = min(0.006, min(w, h) / 12)
        for i, sign in enumerate((-1, 1)):
            _trim(scene, built, f"{name}/trim/vertical{i}", (rim, 0.002, h),
                  world(sign * (w - rim) / 2, face - 0.001, 0), q, TABLE_STEEL, finish=_MACHINED_METAL)
            _trim(scene, built, f"{name}/trim/horizontal{i}", (w - 2 * rim, 0.002, rim),
                  world(0, face - 0.001, sign * (h - rim) / 2), q, TABLE_STEEL, finish=_MACHINED_METAL)
        for i, (u, v) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
            _trim_cylinder(scene, built, f"{name}/trim/screw{i}", rim * 0.6, 0.0015,
                           world(u * (w / 2 - 2 * rim), face - 0.00075, v * (h / 2 - 2 * rim)),
                           q_cap, TABLE_STEEL, finish=_MACHINED_METAL)

    if watch_robots is None:
        watch: dict = {"watch": [], "watch_robot": True}
    else:
        watch = {"watch": [], "watch_robots": list(watch_robots)}
    models = (
        {b: button_model for b in names} if isinstance(button_model, str)
        else dict(button_model or {})
    )
    if spec is not None:
        # The pack's articles: one for the buttons of the box, one for the
        # E-stop — so identical buttons merge into a line with a count.
        for button in names:
            role = "estop" if button == "estop" else "button"
            if spec.has_component(role):
                models.setdefault(button, spec.part_number(role, **params))
    # The lamp row sits above the buttons; the whole grid stays centred.
    v_shift = -lamp_rows * pitch / 2
    for j, (signal, colour) in enumerate(lights.items()):
        u = (j - (len(lights) - 1) / 2) * pitch
        v = ((rows_ - 1) / 2 + 1) * pitch + v_shift
        lens = f"{name}/{signal}/lens"
        _trim_cylinder(scene, built, lens, LAMP_CAP / 2, proud * 0.6,
                       world(u, face - proud * 0.3, v), q_cap, BUTTON_COLORS[colour], finish=_PLASTIC)
        scene.add_lamp(f"{name}/{signal}", signal=signal, obstacle=lens, color=LAMP_LIT[colour])
        scene.set_part(lens, kind="obstacle", category="hmi.lamp",
                       **_identity(None, None, {"head_mm": 22.0, "color": colour}))
    for i, button in enumerate(names):
        col, row = i % cols, i // cols
        u = (col - (cols - 1) / 2) * pitch
        v = ((rows_ - 1) / 2 - row) * pitch + v_shift
        estop = button == "estop"
        radius = (ESTOP_CAP if estop else cap) / 2
        height = proud * 2.5 if estop else proud
        colour = BUTTON_COLORS[BUTTON_BY_NAME.get(button, "black")]
        if estop:
            _trim_cylinder(scene, built, f"{name}/{button}/collar", 0.030, 0.003,
                           world(u, face - 0.0015, v), q_cap, BUTTON_COLORS["yellow"], finish=_PLASTIC)
        _trim_cylinder(scene, built, f"{name}/{button}/cap", radius, height,
                       world(u, face - height / 2, v), q_cap, colour, finish=_PLASTIC)
        # The zone sits behind the cap face, as deep as the stroke.
        zone = f"{name}/{button}"
        scene.add_zone_sensor(
            zone, position=world(u, face - height + travel / 2, v),
            size=(2 * radius, travel, 2 * radius), quaternion=q, **watch,
        )
        built.sensors.append(zone)
        scene.add_frame(zone, position=world(u, face - height, v), quaternion=q_press)
        scene.add_frame(f"{zone}/press", position=world(u, face - height + travel, v), quaternion=q_press)
        built.frames.extend([zone, f"{zone}/press"])
        figures = {
            "head_mm": 40.0 if estop else 22.0,
            "cap_mm": round(2 * radius * 1e3, 1),
            "travel_mm": round(travel * 1e3, 2),
            "force_n": ESTOP_FORCE_N if estop else BUTTON_FORCE_N,
            "actuator": "mushroom" if estop else "flush",
            "color": BUTTON_BY_NAME.get(button, "black"),
        }
        role = "estop" if estop else "button"
        if spec is not None and spec.has_component(role):
            scene.set_part(
                zone, kind="sensor", category=spec.category(role, "hmi.button"), qty=1,
                catalog=spec.catalog_ref, manufacturer=manufacturer, model=models.get(button),
                **{**figures, **_kg(spec.mass_kg(role, positions=1))},
            )
        elif spec is not None and spec.has_component("box"):
            # A pack that sells no such article ships the operator with the
            # box (a complete station): named after it, not bought again.
            scene.set_part(
                zone, kind="sensor", category="hmi.button", qty=1, catalog=spec.catalog_ref,
                manufacturer=manufacturer, model=f"{spec.part_number('box', **params)} operator (included)",
                description="comes with the station, not a separate purchase", **figures,
            )
        else:
            scene.set_part(
                zone, kind="sensor", category="hmi.button",
                **_identity(models.get(button), manufacturer if models.get(button) else None, figures),
            )
    if spec is None or not spec.has_component("box"):
        scene.set_part(
            name, kind="group", category="hmi.panel",
            **_identity(model, manufacturer, {"buttons": float(len(names)), **attributes}),
        )
        return built
    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    scene.set_part(
        name, kind="group", category=spec.category("box", "hmi.panel"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("box", **params), description=spec.name,
        **{**recorded, "buttons": float(len(names)), **_kg(spec.mass_kg("box", **params)), **attributes},
    )
    return built


def vise(
    scene,
    name: str,
    position: Point2 | Point3,
    *,
    yaw: float = 0.0,
    jaw_width: float = 0.125,
    opening: float = 0.060,
    max_opening: float = 0.150,
    jaw_height: float = 0.040,
    jaw_thickness: float = 0.030,
    body_height: float = 0.060,
    body_length: float = 0.360,
    catalog: Optional["CatalogRef"] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = TABLE_STEEL,
    **attributes,
) -> Built:
    """A machine vise standing on a table top at `position` (x, y[, the
    table's top z]): the body, a fixed jaw and a moving jaw set `opening`
    apart, the jaws clamping along local Y (the fixed jaw on +Y, the
    screw end trailing off to -Y) before `yaw`. Adds the frame
    `<name>/jaw` at the centre of the jaw floor between the jaws — where
    the workpiece sits, `jaw_width` wide along X and `opening` across — and
    pins the vise (`fixture.vise`).

    Clamping is a signal, not a motion: the jaws stand where the part
    goes and the cell's program says when it is held (a machine-tending
    handshake's `clamp` — see `bt.tending`). An `opening` beyond
    `max_opening` is refused with the numbers, the way a size nobody
    sells is.

    With `catalog=` — the id of a vise spec pack, or a package directory —
    a vise you can order: `jaw_width` is matched against the ones sold,
    the jaw and body figures and the maximum opening come from the pack,
    and the BOM row carries its article number and mass."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("vise")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if "jaw_width_mm" in params:
            params["jaw_width_mm"] = spec.choose("jaw_width_mm", round(jaw_width * 1000.0, 3))
            jaw_width = params["jaw_width_mm"] / 1000.0
            limits = spec.rule("max_opening_mm_by_jaw") or {}
            limit = limits.get(str(_plain(params["jaw_width_mm"]))) or limits.get(params["jaw_width_mm"])
            if limit is not None:
                max_opening = float(limit) / 1000.0
        jaw_height = _mm(spec.dimension_mm("vise", "jaw_height", jaw_height * 1000.0)) or jaw_height
        jaw_thickness = _mm(spec.dimension_mm("vise", "jaw_thickness", jaw_thickness * 1000.0)) or jaw_thickness
        body_height = _mm(spec.dimension_mm("vise", "body_height", body_height * 1000.0)) or body_height
        body_length = _mm(spec.dimension_mm("vise", "body_length", body_length * 1000.0)) or body_length
        manufacturer = manufacturer or spec.manufacturer
    if not 0 < opening <= max_opening + 1e-9:
        raise ValueError(
            f"vise: a {jaw_width * 1e3:.0f} mm vise opens {max_opening * 1e3:.0f} mm at most, "
            f"not {opening * 1e3:.0f}"
        )
    if min(jaw_width, jaw_height, jaw_thickness, body_height, body_length) <= 0:
        raise ValueError("vise: sizes must be positive")
    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    c, s = math.cos(yaw), math.sin(yaw)

    def world(dx: float, dy: float) -> tuple[float, float]:
        return x + c * dx - s * dy, y + s * dx + c * dy

    built = Built(name)
    back = opening / 2 + jaw_thickness + 0.02        # the body's +Y end
    bx, by = world(0.0, back - body_length / 2)
    built.obstacles.append(
        scene.add_box(f"{name}/body", size=(jaw_width + 0.02, body_length, body_height),
                      position=(bx, by, z0 + body_height / 2), quaternion=q, color=color)
    )
    _finish(scene, f"{name}/body", _CAST_METAL)
    for tag, sign in (("fixed", 1.0), ("moving", -1.0)):
        jx, jy = world(0.0, sign * (opening / 2 + jaw_thickness / 2))
        built.obstacles.append(
            scene.add_box(f"{name}/jaw_{tag}", size=(jaw_width, jaw_thickness, jaw_height),
                          position=(jx, jy, z0 + body_height + jaw_height / 2), quaternion=q,
                          color=DARK_STEEL)
        )
        _finish(scene, f"{name}/jaw_{tag}", _MACHINED_METAL)
    scene.add_frame(f"{name}/jaw", position=(x, y, z0 + body_height), quaternion=q)
    built.frames.append(f"{name}/jaw")
    figures = {
        "jaw_width_mm": round(jaw_width * 1e3, 1),
        "opening_mm": round(opening * 1e3, 1),
        "max_opening_mm": round(max_opening * 1e3, 1),
    }
    if spec is None:
        scene.set_part(
            name, kind="group", category="fixture.vise",
            **_identity(model, manufacturer, {**figures, **attributes}),
        )
        return built
    scene.set_part(
        name, kind="group", category=spec.category("vise", "fixture.vise"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("vise", **params), description=spec.name,
        **{**_recorded(spec, params), **figures, **_kg(spec.mass_kg("vise", **params)), **attributes},
    )
    return built



def chuck(
    scene,
    name: str,
    position: Point3,
    quaternion: Optional[tuple[float, float, float, float]] = None,
    *,
    diameter: float = LATHE_CHUCK,
    length: float = 0.085,
    jaws: int = 3,
    jaw_height: float = 0.030,
    jaw_width: float = 0.025,
    opening: float = 0.050,
    max_opening: Optional[float] = None,
    catalog: Optional["CatalogRef"] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = DARK_STEEL,
    **attributes,
) -> Built:
    """A lathe chuck: a `diameter` body `length` long with its face at
    `position`, its axis the +Z of `quaternion` (pass a lathe's
    `<name>/spindle` frame — `bt.parts.chuck(scene, "chuck",
    *scene.frame("lathe/spindle"))`), and `jaws` jaw blocks standing
    `jaw_height` off the face around a part of `opening` diameter — the
    gripping diameter, so a robot loading a part along the axis meets
    the jaws where they are. Frame `<name>/face`: the face centre, +Z out
    along the spindle axis (a load comes in along -Z). Part: `fixture.chuck`
    with the diameter, the opening and the jaw count; with `catalog=` the
    diameter is matched against the ones sold and the maximum opening
    comes from the pack."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("chuck")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if "diameter_mm" in params:
            params["diameter_mm"] = spec.choose("diameter_mm", round(diameter * 1000.0, 3))
            diameter = float(params["diameter_mm"]) / 1000.0
        by_diameter = spec.rule("max_opening_mm_by_diameter") or {}
        if max_opening is None and by_diameter:
            key = str(_plain(params.get("diameter_mm", round(diameter * 1000.0, 3))))
            if key in by_diameter:
                max_opening = float(by_diameter[key]) / 1000.0
        manufacturer = manufacturer or spec.manufacturer
    if min(diameter, length, jaw_height, jaw_width, opening) <= 0 or jaws < 2:
        raise ValueError("chuck: sizes must be positive and jaws at least 2")
    if opening + 2 * jaw_width > diameter + 1e-9:
        raise ValueError(
            f"chuck: a {opening * 1e3:.0f} mm opening with {jaw_width * 1e3:.0f} mm jaws does not fit a "
            f"{diameter * 1e3:.0f} mm chuck"
        )
    if max_opening is not None and opening > max_opening + 1e-9:
        raise ValueError(f"chuck: {opening * 1e3:.0f} mm is past the {max_opening * 1e3:.0f} mm maximum opening")
    q = quaternion or (0.0, 0.0, 0.0, 1.0)
    px, py, pz = (float(v) for v in position)
    axis = _rotate(q, (0.0, 0.0, 1.0))
    built = Built(name)
    # The body, its face at `position`, behind it along the axis.
    bx, by, bz = (px - axis[i] * length / 2 for i in range(3))
    body = scene.add_cylinder(f"{name}/body", radius=diameter / 2, length=length, position=(bx, by, bz),
                              quaternion=q, color=color)
    built.obstacles.append(body)
    # The jaws around the opening, `jaw_height` proud of the face.
    r = opening / 2 + jaw_width / 2
    for k in range(jaws):
        theta = math.pi / 2 + 2 * math.pi * k / jaws
        local = (r * math.cos(theta), r * math.sin(theta), jaw_height / 2)
        wx, wy, wz = _rotate(q, local)
        spin = (0.0, 0.0, math.sin(theta / 2), math.cos(theta / 2))
        jaw = scene.add_box(f"{name}/jaw{k}", size=(jaw_width, jaw_width, jaw_height),
                            position=(px + wx, py + wy, pz + wz), quaternion=_mul_quat(q, spin), color=color)
        built.obstacles.append(jaw)
    scene.add_frame(f"{name}/face", position=(px, py, pz), quaternion=q)
    built.frames.append(f"{name}/face")
    figures = {"diameter_mm": round(diameter * 1000.0, 1), "opening_mm": round(opening * 1000.0, 1),
               "jaws": float(jaws)}
    if max_opening is not None:
        figures["max_opening_mm"] = round(max_opening * 1000.0, 1)
    if spec is None:
        scene.set_part(name, kind="group", category="fixture.chuck", qty=1,
                       **_identity(model, manufacturer, {**figures, **attributes}))
        return built
    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    scene.set_part(
        name, kind="group", category=spec.category("body", "fixture.chuck"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("body", **params), description=spec.name,
        **{**recorded, **figures, **_kg(spec.mass_kg("body", **params)), **attributes},
    )
    return built

def machine_tool(
    scene,
    name: str,
    size: Optional[Point3] = None,
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    yaw: float = 0.0,
    aperture: Optional[Point3] = None,
    door: Union[str, None, object] = _DEFAULT,
    door_side: Union[str, object] = _DEFAULT,
    door_travel: Optional[float] = None,
    door_speed: Optional[float] = None,
    door_slide: Union[str, object] = _DEFAULT,
    door_offset: Optional[float] = None,
    front_door: Union[Point3, None, object] = _DEFAULT,
    front_drive: Optional[str] = None,
    front_speed: Optional[float] = None,
    chamber: Optional[float] = None,
    enclosure_height: Optional[float] = None,
    table: Optional[Point3] = None,
    exchange: Optional[Point2] = None,
    head_clearance: Optional[float] = None,
    head_offset: Optional[float] = None,
    axes: Union[bool, MachineAxes, None] = None,
    panel: Optional[str] = "front",
    buttons: Optional[Sequence[str]] = None,
    panel_pitch: float = 0.045,
    wall: float = 0.06,
    catalog: Optional["CatalogRef"] = None,
    shape: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = MACHINE_SHELL,
    **attributes,
) -> MachineTool:
    """A vertical machining centre as the envelopes a tending cell
    verifies against — not its shape. `size = (width, depth, height)`
    stands at `position` (its centre, x, y[, floor z]), front face on -Y
    before `yaw`. Without arguments it is the FANUC ROBODRILL
    α-D21MiB5 Plus of the public catalogue (`VMC_*` above): change any
    figure and the envelopes, the frames and the BOM line change together.

    What it puts in the scene, all of it collision-checked:

    * the enclosure — bed, side walls, roof, the rear column block (the
      last `depth - chamber` of the body), and a front wall around the
      front door opening (`front_door = (width, height, sill)`), with its
      leaf standing closed — or, with `front_drive="air"` / `"servo"`, an
      **automatic front door**: two leaves that part from the middle, each
      half the opening's travel, on the axes `<name>/front_door/left` and
      `<name>/front_door/right` (stops `closed` and `open`; the speed
      comes from the drive, `front_speed` overrides). They are checked
      against every robot each tick like the side door, and
      `front_doors`, `front_closed` and `front_open` name the axes and
      their end lanes. `enclosure_height` is a machine whose
      enclosure is lower than the machine and open on top: the walls stop
      there and no roof is built, while the column block and the spindle
      head rise to the body's height;
    * the **table** `table = (width, depth, top height)` at the exchange
      position (`exchange = (x, y)` offset from the chamber centre, x
      toward the door side — a table that traverses to the door is what
      a tending robot reaches), and the spindle head above it from
      `head_clearance` (nose to table at Z max) to the roof, on the
      chamber's centre or `head_offset` toward the rear of it;
    * the **side door**: an opening `aperture = (width, height, sill)` in
      the `door_side` wall — centred on the chamber, or `door_offset`
      toward the rear of that — and a leaf that slides toward the rear by
      `door_travel`. `door_slide="up"` is a window that lifts instead: the
      leaf rests on the sill and rises by `door_travel`, and where that
      is less than the opening's height the raised leaf's lower edge is
      what an arm passes under. `door="servo"` / `"air"` make it a linear axis
      `<name>/side_door` with the stops `closed` and `open`
      (`bt.seq.move_to(door, "open")` opens it, `move_to(door, "closed")`
      closes; the speed comes from the drive — `door_speed` overrides),
      and the rollout checks the leaf against every robot each tick: a
      door closing on an arm is a `DeviceCollision` by name.
      `door="manual"` leaves the leaf loose, for a robot that takes the
      handle (`bt.seq.attach` the `door_objects` and run a
      `cartesian_line`); `door=None` builds a plain wall. Either way the
      lanes `<name>/side_door/closed` and `/open` read the leaf at its
      ends of travel — the axis's stop lanes, or two zone sensors on a
      loose leaf — the limit switches a door interlock is written from;
    * an **operator panel** (`operator_panel`) with `buttons` at
      `panel_pitch`, on the front face (`panel="front"`) or on the
      door-side wall ahead of the opening (`panel="door"`, where a robot
      at the door reaches it); `panel=None` leaves it off.

    With `axes=` — a `MachineAxes`, or `True` to take the catalog pack's
    — the table and the head **move**: the saddle, the table and the head
    become the links of a mechanism `<name>/axes` (a robot of three
    prismatic joints `x`, `y`, `z` whose values are the machine
    coordinates), declared as an NC machine so that a part program runs
    on it (`bt.seq.run_program`, `bt.nc`). It is built standing at
    `exchange`, which must lie inside the travels; what machine
    coordinates that is comes back as `park`. Attach a fixture to the
    link `table` and it rides the table. The mechanism is checked against
    every arm each tick, like any two robots.

    Frames: `<name>/table` (centre of the table top), `<name>/entry` (the
    centre of what the open door leaves clear, 150 mm outside the door
    leaf — where a robot waits), `<name>/door/side/handle` (the leaf's handle, +Z into the
    leaf), and the panel's `<name>/panel/<button>[/press]`.

    Refused rather than clipped, like a wall plan that does not close: an
    opening that does not fit its wall, a leaf whose stroke runs off the
    body (a lifting leaf rises clear of it), a spindle head that would
    stand through the roof.

    `detail="full"` adds framed transparent windows, the enclosure skirt,
    the accent band and the stack light.
    These are authored visual details, not measured manufacturer CAD.
    Door leaves keep their solid collision envelopes behind the drawn
    panels and glazing. The part is pinned on the
    group (`machine_tool.vmc`), the side door as `<name>/side_door`
    (`machine_tool.door`, with its drive and stroke), the panel and its
    buttons by `operator_panel`.

    With `catalog=` — the id of a machine-tool spec pack, or a package
    directory — a machine you can order: the body, the openings, the
    table and the head come from the pack's `mechanical.envelope` (with
    the side door's `kind: lift` and `offset_mm`, and the
    `enclosure_height_mm` of an open-topped enclosure, the spindle's
    `offset_mm` and the `axes`' travels and rates), the
    options it sells (`column_mm`, `side_door`, `door_side`) are chosen
    by name and refused when nobody sells them, the door's speed follows
    the drive's published time, every article lands on the bill with its
    number, and the pack's `interface` (its handshake template and
    signal table) rides on the returned `MachineTool` for `bt.tending`.
    A pack that sells an automatic front door (an option `front_door`: a
    machine an arm loads from the front, like a parts washer) stands with
    it: `front_drive` picks among what it sells — `"manual"` the leaf
    somebody slides — and the leaves land on the bill under its number.

    With `shape=` — a model package of the machine's geometry (a
    catalog id or a package directory: a reference model drawn from
    published dimensions, or one built from the maker's CAD, which is
    usually yours to build and not anyone's to redistribute) — the
    machine is **drawn** as that and still
    **verified** as the envelopes: every box above stays where it is,
    collided and unseen, and the package's links are their picture. Its
    `saddle`, `table` and `head` ride the mechanism's links of the same
    name, so the picture runs the part program with the axes; its
    `side_door` (or `side_door_<left|right>`, the one on `door_side`)
    rides the door, shut where the door is shut whatever pose the file
    drew it in; its `front_door_left` and `front_door_right` ride the
    leaves of a driven front door; its `tool_shuttle` and `tool_carousel`
    — an umbrella tool changer — become two more joints of the mechanism
    (`MachineTool.changer`) that the control works at each tool change,
    drawn and not collided; everything else stands still. The package's
    root frame is
    the machine's — the middle of the footprint on the floor, front on
    -Y — and it stands at machine home, which is what the picture is
    placed from: `shape` needs the machine's `axes`. The pictures are
    `<name>/shape/<link>`, out of collision — the first that stands still
    (the body's) on a box the size of the machine, so a plan view keeps
    the footprint — and the generator's own trim is left out."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("machine_tool")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        # The door and its side are options the pack sells: the caller's
        # choice is matched against them, the pack's default stands otherwise.
        if "side_door" in params:
            sold = [str(_plain(v)) for v in (spec.params()["side_door"].get("values") or [])]
            if door is None:
                # No side door at all — outside what the pack sells, so
                # the option is simply not ordered.
                params.pop("side_door")
            elif door == "manual" and "manual" not in sold:
                # The leaf without a drive: the pack's opening, sill and
                # stroke stand, and no door drive is ordered — a robot
                # that takes the handle is the drive.
                params.pop("side_door")
            else:
                if door is not _DEFAULT:
                    params["side_door"] = spec.choose("side_door", str(door))
                chosen = params["side_door"]
                door = None if chosen in (None, "none") else str(chosen)
        if "door_side" in params:
            if door_side is not _DEFAULT:
                params["door_side"] = spec.choose("door_side", door_side)
            door_side = str(params["door_side"])
        if "front_door" in params:
            # The automatic front door is an option the pack sells too: the
            # caller's drive is matched against it, the pack's default
            # stands otherwise (`manual`: the leaf somebody slides).
            if front_drive is not None:
                params["front_door"] = spec.choose("front_door", str(front_drive))
            chosen = params["front_door"]
            front_drive = None if chosen in (None, "none", "manual") else str(chosen)
        column = float(params.get("column_mm") or 0.0) / 1000.0
        mech = spec.mechanical
        if size is None and mech.get("footprint_mm") and mech.get("height_mm"):
            fp = mech["footprint_mm"]
            size = (float(fp[0]) / 1000.0, float(fp[1]) / 1000.0, float(mech["height_mm"]) / 1000.0 + column)
        side = spec.envelope("doors", "side")
        if aperture is None and isinstance(side, dict):
            aperture = (side["width_mm"] / 1000.0, side["height_mm"] / 1000.0, side["sill_mm"] / 1000.0)
            if door_travel is None and side.get("travel_mm") is not None:
                door_travel = float(side["travel_mm"]) / 1000.0
        if isinstance(side, dict):
            # How the leaf opens and where the opening stands along the
            # wall are the machine's, not an option: the caller's word
            # still wins.
            if door_slide is _DEFAULT and side.get("kind") == "lift":
                door_slide = "up"
            if door_offset is None and side.get("offset_mm") is not None:
                door_offset = float(side["offset_mm"]) / 1000.0
        front = spec.envelope("doors", "front")
        if front_door is _DEFAULT and isinstance(front, dict):
            front_door = (front["width_mm"] / 1000.0, front["height_mm"] / 1000.0, front["sill_mm"] / 1000.0)
        table_env = spec.envelope("table")
        if table is None and isinstance(table_env, dict) and table_env.get("size_mm"):
            tw_mm, td_mm = table_env["size_mm"]
            table = (float(tw_mm) / 1000.0, float(td_mm) / 1000.0,
                     float(table_env.get("height_mm") or VMC_TABLE[2] * 1000.0) / 1000.0)
        nose = spec.envelope("head", "nose_to_table_mm")
        if head_clearance is None and isinstance(nose, (list, tuple)) and len(nose) == 2:
            head_clearance = float(nose[1]) / 1000.0
        if head_offset is None and spec.envelope("head", "offset_mm") is not None:
            head_offset = float(spec.envelope("head", "offset_mm")) / 1000.0
        if axes is True:
            stated = spec.envelope("axes")
            if not isinstance(stated, dict):
                raise ValueError(
                    f"machine_tool: {spec.id} states no axes — pass axes=bt.parts.MachineAxes(...)"
                )
            rapid = stated["rapid_m_min"]
            axes = MachineAxes(
                travel=tuple(float(v) / 1000.0 for v in stated["travel_mm"]),
                home_table=tuple(float(v) / 1000.0 for v in stated["home_table_mm"]),
                rapid=(float(rapid) / 60.0 if isinstance(rapid, (int, float))
                       else tuple(float(v) / 60.0 for v in rapid)),
                max_feed=float(stated["max_feed_m_min"]) / 60.0,
                **({"acceleration": float(stated["accel_m_s2"])} if stated.get("accel_m_s2") else {}),
                tool_change_s=float(stated.get("tool_change_s") or 0.0),
                spindle_max_rpm=(float(stated["spindle_max_rpm"])
                                 if stated.get("spindle_max_rpm") else None),
            )
        if chamber is None and spec.envelope("chamber_mm") is not None:
            chamber = float(spec.envelope("chamber_mm")) / 1000.0
        if enclosure_height is None and spec.envelope("enclosure_height_mm") is not None:
            enclosure_height = float(spec.envelope("enclosure_height_mm")) / 1000.0
        if door_speed is None and door in ("air", "servo"):
            open_s = spec.behavior(f"door_open_s_{door}")
            if isinstance(open_s, (int, float)) and open_s > 0 and door_travel is not None:
                door_speed = float(door_travel) / float(open_s)
        manufacturer = manufacturer or spec.manufacturer
    if front_door is _DEFAULT:
        front_door = VMC_FRONT_DOOR
    if door is _DEFAULT:
        door = "servo"
    if door_side is _DEFAULT:
        door_side = "right"
    if door is not None and door not in DOOR_DRIVES:
        raise ValueError(f"machine_tool: door must be one of {DOOR_DRIVES} or None, not {door!r}")
    if door_side not in ("left", "right"):
        raise ValueError(f"machine_tool: door_side is 'left' or 'right', not {door_side!r}")
    if axes is True:
        raise ValueError("machine_tool: axes=True takes a catalog pack's axes — pass a MachineAxes")
    if axes is False:
        axes = None
    if door_slide is _DEFAULT:
        door_slide = "rear"
    if door_slide not in ("rear", "up"):
        raise ValueError(f"machine_tool: door_slide is 'rear' or 'up', not {door_slide!r}")
    lift = door_slide == "up"
    if panel not in (None, "front", "door"):
        raise ValueError(f"machine_tool: panel is 'front', 'door' or None, not {panel!r}")
    mode = _detail(detail, spec is not None)
    drawn = None
    if shape is not None:
        if axes is None:
            raise ValueError(
                "machine_tool: shape is the machine drawn at machine home — build it with its "
                "axes (axes=True from a catalog pack, or a MachineAxes), which say where home is"
            )
        drawn = _MachineShape(shape)
        mode = "plain"   # the maker's drawing is the detail
    w, d, h = (float(v) for v in (size or VMC_SIZE))
    aw, ah, sill = (float(v) for v in (aperture or VMC_APERTURE))
    tw, td, th = (float(v) for v in (table or VMC_TABLE))
    ex, ey = (float(v) for v in (exchange or VMC_EXCHANGE))
    hc = VMC_HEAD_CLEARANCE if head_clearance is None else float(head_clearance)
    cd = VMC_CHAMBER if chamber is None else float(chamber)
    t = float(wall)
    if door is not None and aw < min(tw, td) - 1e-9:
        raise ValueError(
            f"machine_tool: a {aw * 1e3:.0f} mm side opening is narrower than the table's "
            f"{min(tw, td) * 1e3:.0f} mm short side — nothing on the table passes it"
        )
    if min(w, d, h, aw, ah, sill, tw, td, th, hc, cd, t) <= 0:
        raise ValueError("machine_tool: sizes must be positive")
    if cd + 2 * t > d:
        raise ValueError(
            f"machine_tool: a {cd:.2f} m chamber does not fit a {d:.2f} m deep body"
        )
    # A lifting leaf clears its opening by default; a sliding one runs a
    # little past it.
    travel = (ah if lift else aw + 0.055) if door_travel is None else float(door_travel)
    speed = door_speed if door_speed is not None else DOOR_SPEED.get(door or "", 0.0)
    if travel <= 0:
        raise ValueError("machine_tool: door_travel must be positive")
    # An enclosure lower than the machine is open on top: its walls stop
    # at `eh`, and an opening may run right up to their edge (under a roof
    # it stops a wall's thickness short).
    eh = h if enclosure_height is None else float(enclosure_height)
    if eh <= 0 or eh > h + 1e-9:
        raise ValueError(
            f"machine_tool: a {eh * 1e3:.0f} mm enclosure does not fit a {h * 1e3:.0f} mm machine"
        )
    open_top = eh < h - 1e-9
    lintel = eh if open_top else h - t
    head_top = h if open_top else h - t

    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    sx = 1.0 if door_side == "right" else -1.0
    y0 = -d / 2                       # the front face
    y_r = y0 + t + cd                 # where the rear column block begins
    ls = t + cd                       # the side walls' length
    yc_wall = (y0 + y_r) / 2
    y_c = y0 + t + cd / 2             # the chamber's centre
    y_a = y_c + (0.0 if door_offset is None else float(door_offset))   # the side opening's
    inner = w / 2 - t
    leaf_t, over = 0.04, 0.05
    half = aw / 2 + over
    plate = 0.05

    # Refused before anything is placed: a plan that does not fit is not
    # a smaller machine.
    if door is not None:
        if sill + ah > lintel + 1e-9:
            raise ValueError(
                f"machine_tool: the side opening tops out at {(sill + ah) * 1e3:.0f} mm, "
                f"through a {eh * 1e3:.0f} mm body"
            )
        if (y_a - aw / 2) - y0 < t or y_r - (y_a + aw / 2) < 0:
            raise ValueError(
                f"machine_tool: a {aw * 1e3:.0f} mm side opening does not fit the "
                f"{cd * 1e3:.0f} mm chamber"
            )
        if not lift and y_a + half + travel > d / 2 + 1e-9:
            raise ValueError(
                f"machine_tool: a {travel * 1e3:.0f} mm door stroke runs the leaf off the "
                f"{d * 1e3:.0f} mm body"
            )
        if door != "manual" and speed <= 0:
            raise ValueError("machine_tool: door_speed must be positive")
    elif panel == "door":
        raise ValueError("machine_tool: panel='door' needs a side door to stand beside")
    if front_door is not None:
        fw, fh, fs = (float(v) for v in front_door)
        if fw > w - 2 * t + 1e-9 or fs + fh > lintel + 1e-9:
            raise ValueError(
                f"machine_tool: a {fw * 1e3:.0f} x {fh * 1e3:.0f} mm front opening on a "
                f"{fs * 1e3:.0f} mm sill does not fit a {w * 1e3:.0f} x {eh * 1e3:.0f} mm front"
            )
    if front_drive is not None:
        if front_drive not in ("air", "servo"):
            raise ValueError(f"machine_tool: front_drive is 'air', 'servo' or None, not {front_drive!r}")
        if front_door is None:
            raise ValueError("machine_tool: front_drive needs a front door to drive (front_door=...)")
        # Two leaves parting from the middle: each travels half the
        # opening, and must stay on the machine's front as it does.
        if fw + 0.05 > w / 2 + 1e-9:
            raise ValueError(
                f"machine_tool: the leaves of a {fw * 1e3:.0f} mm front door part off the "
                f"{w * 1e3:.0f} mm front"
            )
        front_rate = float(front_speed) if front_speed is not None else DOOR_SPEED[front_drive]
        if front_rate <= 0:
            raise ValueError("machine_tool: front_speed must be positive")
    tx_, ty_ = sx * ex, y_c + ey
    if abs(tx_) + tw / 2 > inner + 1e-9 or ty_ - td / 2 < y0 + t - 1e-9 or ty_ + td / 2 > y_r + 1e-9:
        raise ValueError(
            f"machine_tool: the table ({tw * 1e3:.0f} x {td * 1e3:.0f} mm) at the exchange "
            f"offset ({ex * 1e3:.0f}, {ey * 1e3:.0f}) stands into the enclosure"
        )
    y_sp = y_c + (0.0 if head_offset is None else float(head_offset))   # the spindle's axis
    park = None
    if axes is not None:
        strokes = _triple(axes.travel)
        if min(strokes) <= 0 or min(_triple(axes.rapid)) <= 0 or min(_triple(axes.acceleration)) <= 0:
            raise ValueError("machine_tool: the axes' travels, rapid rates and accelerations must be positive")
        # Home, and where the exchange offset stands from it: the table
        # goes the other way from its axis's command.
        x_home, y_home = float(axes.home_table[0]), y_sp + float(axes.home_table[1])
        park = (x_home - tx_, y_home - ty_, 0.0)
        for letter, at, reach in zip("XY", park, strokes):
            if at > 1e-9 or at < -reach - 1e-9:
                raise ValueError(
                    f"machine_tool: the exchange offset ({ex * 1e3:.0f}, {ey * 1e3:.0f}) puts the table at "
                    f"{letter}{at * 1e3:.1f} in machine coordinates, outside the {letter} travel "
                    f"({-reach * 1e3:.0f} to 0 mm)"
                )
        if hc - strokes[2] <= 0:
            raise ValueError(
                f"machine_tool: a {strokes[2] * 1e3:.0f} mm Z travel takes the spindle nose "
                f"through the table from {hc * 1e3:.0f} mm above it"
            )
    if th + hc > head_top - 1e-9:
        raise ValueError(
            f"machine_tool: the spindle head retracted to {(th + hc) * 1e3:.0f} mm stands "
            f"through a {h * 1e3:.0f} mm roof"
        )

    def world(dx: float, dy: float) -> tuple[float, float]:
        return x + c * dx - s * dy, y + s * dx + c * dy

    def box(tag: str, sz: Point3, at: Point3, colour: Color = color, group: str = "shell",
            *, finish: _Finish = _PAINT) -> str:
        px, py = world(at[0], at[1])
        made = scene.add_box(f"{name}/{group}/{tag}" if group else f"{name}/{tag}",
                             size=sz, position=(px, py, z0 + at[2]), quaternion=q, color=colour)
        _finish(scene, made, finish)
        built.obstacles.append(made)
        return made

    built = MachineTool(name)

    def trim(tag, sz, at, colour=color, finish=_PAINT):
        px, py = world(at[0], at[1])
        return _trim(scene, built, f"{name}/{tag}", sz,
                     (px, py, z0 + at[2]), q, colour, finish=finish)

    pictured: set[str] = set()

    def picture(tag, shot, shift=(0.0, 0.0, 0.0), onto=None):
        """One gprim of the shape package, where the file has it moved by
        `shift` (the machine's own frame): bound to `onto` — a box
        `(name, centre)` that is already what it draws — or to a carrier
        of its own standing on it, out of collision."""
        at = tuple(p + s for p, s in zip(shot["position"], shift))
        if onto is None:
            px, py = world(at[0], at[1])
            made, centre = _trim(scene, built, f"{name}/shape/{tag}", (0.01, 0.01, 0.01),
                                 (px, py, z0 + at[2]), q), at
        else:
            made, centre = onto
        path, prim, transform = shot["asset"]
        scene.set_obstacle_visual_asset(
            made, path, prim,
            _placed(transform, shot["quaternion"], tuple(a - b for a, b in zip(at, centre))),
        )
        scene.set_obstacle_material(made)
        pictured.add(made)
        return made

    # The links of the shape package that ride a driven front door's leaves.
    front_roles: set[str] = set()
    # The way a side door opens in the machine's own frame, and the links
    # of the shape package that are side doors: the one on the door's side
    # rides the door, any other stands shut.
    opens = (0.0, 0.0, 1.0) if lift else (0.0, 1.0, 0.0)
    door_role = None
    if drawn is not None:
        door_role = next((role for role in (f"side_door_{door_side}", "side_door")
                          if role in drawn.pictures), None)

    def shut(role):
        """What moves `role`'s picture from where the file drew it to shut."""
        back = drawn.opened(role, opens)
        return tuple(-back * v for v in opens)

    def glazed_leaf(group, leaf, width, height, at, side=False):
        # All dimensions derive from this leaf, including small custom doors.
        # The original full box stays enabled for collision and switch sensing.
        scene.set_obstacle_visible(leaf, False)
        made = []

        def panel(tag, u, v, du, dv, colour=color, finish=_PAINT, depth=leaf_t):
            sz = (depth, du, dv) if side else (du, depth, dv)
            pos = (at[0], at[1] + u, at[2] + v) if side else (at[0] + u, at[1], at[2] + v)
            obj = trim(f"{group}/{tag}", sz, pos, colour, finish)
            made.append(obj)
            return obj

        rim = min(0.10, width * 0.14)
        bottom, top = height * 0.22, height * 0.10
        clear_w, clear_h = width - 2 * rim, height - bottom - top
        vc = (bottom - top) / 2
        for tag, sign in (("left", -1), ("right", 1)):
            panel(tag, sign * (width - rim) / 2, 0, rim, height)
        panel("lower", 0, -(height - bottom) / 2, clear_w, bottom)
        panel("upper", 0, (height - top) / 2, clear_w, top)
        pane = panel("window", 0, vc, clear_w, clear_h,
                     (0.28, 0.36, 0.37), _GLOSS, depth=0.004)
        scene.set_obstacle_material(pane, metalness=0.0, roughness=0.16, opacity=0.24)
        return made

    # ---- the enclosure --------------------------------------------------
    bed_h = min(0.60, th - 0.10)
    box("bed", (w - 2 * t, cd, bed_h), (0.0, y_c, bed_h / 2), MACHINE_BED, group="", finish=_CAST_METAL)
    box("column", (w, d - ls, h), (0.0, (y_r + d / 2) / 2, h / 2), color, group="")
    if not open_top:
        box("top", (w, ls, t), (0.0, yc_wall, h - t / 2))
    box("far", (t, ls, eh), (-sx * (w / 2 - t / 2), yc_wall, eh / 2))
    # The door-side wall, around the opening (or solid, without a door).
    if door is None:
        box("near", (t, ls, eh), (sx * (w / 2 - t / 2), yc_wall, eh / 2))
    else:
        front_pier = (y_a - aw / 2) - y0
        rear_pier = y_r - (y_a + aw / 2)
        xw = sx * (w / 2 - t / 2)
        box("near_sill", (t, ls, sill), (xw, yc_wall, sill / 2))
        if eh - sill - ah > 1e-9:
            box("near_head", (t, ls, eh - sill - ah), (xw, yc_wall, (sill + ah + eh) / 2))
        box("near_front", (t, front_pier, ah), (xw, y0 + front_pier / 2, sill + ah / 2))
        if rear_pier > 1e-9:
            box("near_rear", (t, rear_pier, ah), (xw, y_r - rear_pier / 2, sill + ah / 2))
    # The front wall, around the front door opening (or solid).
    if front_door is None:
        box("front", (w, t, eh), (0.0, y0 + t / 2, eh / 2))
    else:
        yf = y0 + t / 2
        box("front_sill", (w, t, fs), (0.0, yf, fs / 2))
        if eh - fs - fh > 1e-9:
            box("front_head", (w, t, eh - fs - fh), (0.0, yf, (fs + fh + eh) / 2))
        pier = (w - fw) / 2
        for tag, sign in (("front_left", -1.0), ("front_right", 1.0)):
            box(tag, (pier, t, fh), (sign * (w / 2 - pier / 2), yf, fs + fh / 2))
        yl_front = y0 - 0.01 - leaf_t / 2
        if front_drive is None:
            front_leaf = box("leaf", (fw + 0.10, leaf_t, fh + 0.10), (0.0, yl_front, fs + fh / 2),
                             color, group="front_door")
            # The front door's closed switch: a sliver the shut leaf overlaps
            # by 5 mm at its left edge — the confirmation the machine's program
            # reads before it opens the side door (never both at once).
            lx, ly = world(-(fw + 0.10) / 2 - 0.005, yl_front)
            lane = f"{name}/front_door/closed"
            scene.add_zone_sensor(lane, position=(lx, ly, z0 + fs + 0.10), size=(0.02, leaf_t + 0.02, 0.20),
                                  quaternion=q, watch=[front_leaf])
            built.sensors.append(lane)
            built.front_door_lane = lane
            built.front_closed = (lane,)
            scene.set_part(lane, kind="sensor", category="sensor.limit_switch", end="closed")
            if mode == "full":
                glazed_leaf("front_door", front_leaf, fw + 0.10, fh + 0.10,
                            (0.0, yl_front, fs + fh / 2))
                trim("front_door/handle", (0.016, 0.030, fh * 0.32),
                     (fw / 2, y0 - 0.01 - leaf_t - 0.015, fs + fh / 2), DARK_STEEL, _PLASTIC)
        else:
            # An automatic front door: two leaves that meet in the middle
            # and part, each on an axis of its own with two named stops —
            # their lanes are the limit switches, and what each drives is
            # checked against every robot each tick.
            leaf_w = (fw + 0.10) / 2
            riders, slides, axes_made = [], [], []
            for tag, sign in (("left", -1.0), ("right", 1.0)):
                xl_front = sign * leaf_w / 2
                leaf = box(f"leaf_{tag}", (leaf_w, leaf_t, fh + 0.10), (xl_front, yl_front, fs + fh / 2),
                           color, group="front_door")
                rides = [leaf]
                role = f"front_door_{tag}"
                if drawn is not None and role in drawn.pictures:
                    # The leaf is what the package's door draws, shut where
                    # the leaf stands shut whatever pose the file drew it in.
                    back = drawn.opened(role, (sign, 0.0, 0.0))
                    for i, shot in enumerate(drawn.pictures[role]):
                        if i == 0:
                            picture(role, shot, (-sign * back, 0.0, 0.0),
                                    onto=(leaf, (xl_front, yl_front, fs + fh / 2)))
                        else:
                            rides.append(picture(f"{role}_{i}", shot, (-sign * back, 0.0, 0.0)))
                    front_roles.add(role)
                if mode == "full":
                    rides.extend(glazed_leaf(f"front_door/{tag}", leaf, leaf_w, fh + 0.10,
                                             (xl_front, yl_front, fs + fh / 2)))
                slide = (sign * c, sign * s, 0.0)
                axis = f"{name}/front_door/{tag}"
                scene.add_linear_axis(axis, objects=rides, axis=slide, speed=front_rate,
                                      range=(0.0, fw / 2), position=0.0,
                                      stops={"closed": 0.0, "open": fw / 2})
                built.devices.append(axis)
                riders.append(tuple(rides))
                slides.append(slide)
                axes_made.append(axis)
            built.front_doors = tuple(axes_made)
            built.front_door_objects = tuple(riders)
            built.front_door_axes = tuple(slides)
            built.front_door_travel = fw / 2
            built.front_closed = tuple(f"{axis}/closed" for axis in axes_made)
            built.front_open = tuple(f"{axis}/open" for axis in axes_made)
            built.front_door_lane = built.front_closed[0]
            # Where a robot waits at the open front door: the centre of
            # the opening, 150 mm outside the leaves.
            fx_, fy_ = world(0.0, y0 - 0.01 - leaf_t - 0.15)
            scene.add_frame(f"{name}/front_entry", position=(fx_, fy_, z0 + fs + fh / 2),
                            quaternion=_mul_quat(q, _yaw_quat(-math.pi / 2)))
            built.frames.append(f"{name}/front_entry")

    # ---- the table at the exchange position, and the head over it -------
    if axes is None:
        box("saddle", (min(tw * 0.7, 0.45), min(td * 1.4, 0.55), th - plate - bed_h),
            (tx_, ty_, (bed_h + th - plate) / 2), MACHINE_BED, group="", finish=_CAST_METAL)
        box("table", (tw, td, plate), (tx_, ty_, th - plate / 2), TABLE_STEEL, group="", finish=_MACHINED_METAL)
        box("head", (0.32, 0.42, head_top - th - hc), (0.0, y_sp, (th + hc + head_top) / 2),
            MACHINE_BED, group="", finish=_CAST_METAL)
    else:
        # The same three boxes as the links of a mechanism: the saddle on
        # Y, the table on X over it, the head on Z — each frame where the
        # link's work is done (the table's on its top, the head's on the
        # spindle nose), each joint's value its axis's machine coordinate.
        from ._core import Robot

        rapid = _triple(axes.rapid)
        saddle_h = th - plate - bed_h
        head_h = head_top - th - hc
        # A tool changer the picture draws is two more links of the
        # mechanism, for the control to work at a tool change: the shuttle
        # that slides to the spindle and the carousel that turns on it.
        # Frames only — the changer is drawn, not checked.
        changer = None if drawn is None else drawn.changer()
        changing = [] if changer is None else [
            ("tool_shuttle", "base", "tool_shuttle", changer["origin"], changer["axis"],
             *changer["limits"], 0.3),
            ("tool_carousel", "tool_shuttle", "tool_carousel", (0.0, 0.0, 0.0), changer["turn"],
             None, None, 3.0),
        ]
        urdf = _axes_urdf(
            f"{name}_axes".replace("/", "_"),
            links=[
                (link, size_, centre, None if drawn is not None and link in drawn.pictures else colour)
                for link, size_, centre, colour in (
                    ("saddle", (min(tw * 0.7, 0.45), min(td * 1.4, 0.55), saddle_h),
                     (0.0, 0.0, bed_h + saddle_h / 2), MACHINE_BED),
                    ("table", (tw, td, plate), (0.0, 0.0, -plate / 2), TABLE_STEEL),
                    ("head", (0.32, 0.42, head_h), (0.0, 0.0, head_h / 2), MACHINE_BED),
                )
            ] + [(joint[2], None, None, None) for joint in changing],
            joints=[
                ("y", "base", "saddle", (0.0, y_home, 0.0), _AXIS_DIRECTIONS[1], -strokes[1], 0.0, rapid[1]),
                ("x", "saddle", "table", (x_home, 0.0, th), _AXIS_DIRECTIONS[0], -strokes[0], 0.0, rapid[0]),
                ("z", "base", "head", (0.0, y_sp, th + hc), _AXIS_DIRECTIONS[2], -strokes[2], 0.0, rapid[2]),
                *changing,
            ],
        )
        mechanism = scene.add_robot(Robot.from_urdf_string(urdf), name=f"{name}/axes",
                                    base_position=(x, y, z0), base_quaternion=q)
        order = scene.robot_of(mechanism).joint_names
        scene.set_joint_positions([dict(zip("xyz", park)).get(joint, 0.0) for joint in order], robot=mechanism)
        # The saddle rides the bed, and under a roof the head stands up to
        # it at home: contacts by construction, declared rather than found.
        scene.allow_link_obstacle_contact("saddle", f"{name}/bed", robot=mechanism)
        if not open_top:
            scene.allow_link_obstacle_contact("head", f"{name}/shell/top", robot=mechanism)
        scene.define_nc_machine(
            mechanism, axes=("x", "y", "z"), max_feed=float(axes.max_feed),
            acceleration=_triple(axes.acceleration), tool_change_s=float(axes.tool_change_s),
            spindle_max_rpm=axes.spindle_max_rpm,
            changer=None if changer is None else (*_SHAPE_CHANGER, changer["pockets"]),
        )
        built.axes = mechanism
        built.park = park
        built.changer = None if changer is None else _SHAPE_CHANGER
    tx, ty = world(tx_, ty_)
    scene.add_frame(f"{name}/table", position=(tx, ty, z0 + th), quaternion=q)
    built.frames.append(f"{name}/table")

    # ---- the side door ----------------------------------------------------
    if door is not None:
        xl = sx * (w / 2 + 0.01 + leaf_t / 2)
        # A sliding leaf laps the opening all round; a lifting one rests
        # on the sill, so what it leaves clear starts at the sill.
        leaf_h = ah + over if lift else ah + 2 * over
        zl = sill + leaf_h / 2 if lift else sill + ah / 2
        leaf = box("leaf", (leaf_t, 2 * half, leaf_h), (xl, y_a, zl), color, group="side_door")
        built.door_objects.append(leaf)
        if door_role is not None:
            # The leaf is what the package's door draws: the first gprim
            # is bound to it, any more ride beside it.
            for i, shot in enumerate(drawn.pictures[door_role]):
                if i == 0:
                    picture(door_role, shot, shut(door_role), onto=(leaf, (xl, y_a, zl)))
                else:
                    built.door_objects.append(picture(f"{door_role}_{i}", shot, shut(door_role)))
        # The handle: a vertical bar standing 90 mm off the leaf's outer
        # face at its front edge, 200 mm above the sill — decoration a
        # gripper closes on (never collided), and far enough out for one
        # to close on it with its knuckles clear of the leaf. The frame
        # is the bar's centre, +Z into the leaf.
        xh = xl + sx * (leaf_t / 2 + 0.090)
        yh = y_a - aw / 2
        zh = sill + 0.20
        hx, hy = world(xh, yh)
        built.door_objects.append(
            _trim(scene, built, f"{name}/side_door/handle", (0.02, 0.02, 0.14),
                  (hx, hy, z0 + zh), q, DARK_STEEL, finish=_PAINT)
        )
        for i, dz in enumerate((-0.05, 0.05)):
            px, py = world(xl + sx * (leaf_t / 2 + 0.045), yh)
            built.door_objects.append(
                _trim(scene, built, f"{name}/side_door/stub{i}", (0.090, 0.016, 0.016),
                      (px, py, z0 + zh + dz), q, DARK_STEEL, finish=_PAINT)
            )
        q_handle = _mul_quat(q, _slope_quat(-sx * math.pi / 2))
        scene.add_frame(f"{name}/door/side/handle", position=(hx, hy, z0 + zh), quaternion=q_handle)
        built.frames.append(f"{name}/door/side/handle")
        if mode == "full":
            built.door_objects.extend(glazed_leaf("side_door", leaf, 2 * half, leaf_h,
                                                  (xl, y_a, zl), side=True))
            if lift:
                # The guides a lifting leaf runs in, either side of it.
                for tag, dy in (("rail_front", -(half + 0.02)), ("rail_rear", half + 0.02)):
                    rx, ry = world(xl, y_a + dy)
                    _trim(scene, built, f"{name}/side_door/{tag}", (0.015, 0.03, leaf_h + travel),
                          (rx, ry, z0 + zl + travel / 2), q, DARK_STEEL, finish=_MACHINED_METAL)
            else:
                for tag, dz in (("rail_top", ah / 2 + over + 0.02), ("rail_bottom", -(ah / 2 + over + 0.02))):
                    rx, ry = world(xl, y_a + travel / 2)
                    _trim(scene, built, f"{name}/side_door/{tag}", (0.015, 2 * half + travel, 0.03),
                          (rx, ry, z0 + zl + dz), q, DARK_STEEL, finish=_MACHINED_METAL)
        slide = (0.0, 0.0, 1.0) if lift else (-s, c, 0.0)
        built.door_travel = travel
        built.door_axis = slide
        if door != "manual":
            # A driven door is an axis with two named stops: their lanes
            # `<axis>/closed` and `<axis>/open` are the limit switches an
            # interlock waits on, and what the axis drives is checked
            # against every robot each tick.
            axis = f"{name}/side_door"
            scene.add_linear_axis(axis, objects=list(built.door_objects), axis=slide,
                                  speed=float(speed), range=(0.0, travel), position=0.0,
                                  stops={"closed": 0.0, "open": travel})
            built.devices.append(axis)
            built.door = axis
            built.door_lanes = (f"{axis}/closed", f"{axis}/open")
        else:
            # A loose leaf has no axis to read: two zone sensors, a sliver
            # the leaf overlaps by 5 mm at each end of its stroke, are the
            # closed and open limit switches.
            lanes = []
            for tag, end in (("closed", -1.0), ("open", 1.0)):
                # 5 mm past the leaf's trailing edge where it stands shut,
                # and past its leading edge where it stands open.
                reach = (leaf_h if lift else 2 * half) / 2 + 0.005 + (travel if end > 0 else 0.0)
                if lift:
                    zx, zy = world(xl, y_a)
                    at, size = (zx, zy, z0 + zl + end * reach), (leaf_t + 0.02, 0.20, 0.02)
                else:
                    zx, zy = world(xl, y_a + end * reach)
                    at, size = (zx, zy, z0 + zl), (leaf_t + 0.02, 0.02, 0.20)
                lane = f"{name}/side_door/{tag}"
                scene.add_zone_sensor(lane, position=at, size=size,
                                      quaternion=q, watch=[leaf])
                built.sensors.append(lane)
                lanes.append(lane)
                scene.set_part(lane, kind="sensor", category="sensor.limit_switch", end=tag)
            built.door_lanes = (lanes[0], lanes[1])
        ex_, ey_ = world(sx * (w / 2 + 0.01 + leaf_t + 0.15), y_a)
        # What the open door leaves clear: the whole opening, or the part
        # of it under a leaf that lifts less than the opening is tall.
        clear = min(ah, travel) if lift else ah
        scene.add_frame(f"{name}/entry", position=(ex_, ey_, z0 + sill + clear / 2), quaternion=q)
        built.frames.append(f"{name}/entry")

    # ---- the operator panel -------------------------------------------------
    if panel is not None:
        keys = tuple(buttons) if buttons is not None else ("cycle_start", "feed_hold", "reset", "estop")
        # A pack that names its panel's switches names the buttons too.
        button_models = {}
        if spec is not None:
            for button in keys:
                role = "estop" if button == "estop" else "button"
                if spec.has_component(role):
                    button_models[button] = spec.part_number(role, **params)
        if panel == "front":
            px, py = world(sx * (w / 2 - 0.35), y0 - 0.015 - 0.005)
            made = operator_panel(scene, f"{name}/panel", (px, py, z0 + 1.35), yaw=yaw, tilt=0.35,
                                  buttons=keys, pitch=panel_pitch, button_model=button_models or None,
                                  manufacturer=manufacturer if button_models else None, detail=mode)
        else:
            gap = (y_a - aw / 2) - y0
            width = min(0.24, gap - 0.04)
            px, py = world(sx * (w / 2 + 0.015 + 0.005), y0 + gap / 2)
            made = operator_panel(scene, f"{name}/panel", (px, py, z0 + 1.30), yaw=yaw + sx * math.pi / 2,
                                  size=(width, 0.22), buttons=keys, columns=2, pitch=panel_pitch,
                                  button_model=button_models or None,
                                  manufacturer=manufacturer if button_models else None, detail=mode)
        built.panel = made
        built.buttons = list(made.sensors)
        if f"{name}/panel/estop" in built.buttons:
            built.estop = f"{name}/panel/estop"
        built.obstacles.extend(made.obstacles)
        built.frames.extend(made.frames)
        built.sensors.extend(made.sensors)
        if spec is not None and button_models:
            # The switches are the machine's own articles: their rows
            # link to the machine's pack, like the panel's.
            for button in made.sensors:
                part = scene.part(button) or {}
                scene.set_part(
                    button, kind="sensor", category=part.get("category") or "hmi.button",
                    catalog=spec.catalog_ref, manufacturer=part.get("manufacturer"),
                    model=part.get("model"), qty=int(part.get("qty") or 1),
                    attributes=dict(part.get("attributes") or {}),
                )

    if mode == "full":
        # Shallow overlays on the verified walls: the dark skirt along the
        # floor, the accent band and the stack light — what reads from
        # across the cell. Finer trim would only crowd the scene tree.
        seam = min(0.003, t / 10)
        skirt = min(0.16, bed_h / 3)
        trim("trim/front_skirt", (w, seam, skirt), (0, y0 - seam / 2, skirt / 2), DARK_STEEL)
        for tag, sign in (("left", -1), ("right", 1)):
            xs = sign * (w / 2 + seam / 2)
            trim(f"trim/{tag}_skirt", (seam, d, skirt), (xs, 0, skirt / 2), DARK_STEEL)
        bx, by = world(0.0, y0 - 0.005)
        _trim(scene, built, f"{name}/trim/band", (w, 0.01, 0.06), (bx, by, z0 + eh - 0.10),
              q, MACHINE_ACCENT, finish=_PAINT)
        mx, my = world(sx * (w / 2 - 0.15), y0 + 0.15)
        _trim_cylinder(scene, built, f"{name}/trim/mast", 0.012, 0.10,
                       (mx, my, z0 + eh + 0.05), q, DARK_STEEL, finish=_PAINT)
        for i, (tag, colour) in enumerate((("green", (0.023, 0.332, 0.061)), ("amber", (0.686, 0.323, 0.005)),
                                           ("red", (0.578, 0.018, 0.012)))):
            _trim_cylinder(scene, built, f"{name}/trim/light_{tag}", 0.03, 0.06,
                           (mx, my, z0 + eh + 0.13 + 0.06 * i), q, colour, finish=_GLOSS)

    # ---- the maker's geometry over the envelopes ---------------------------------
    if drawn is not None:
        # Everything built above is what the cell is verified against and
        # stays collided; what is seen from here on is the package.
        for made in built.obstacles:
            if made not in pictured:
                scene.set_obstacle_visible(made, False)
        # The file stands at machine home: the table's picture goes with
        # the table to the exchange position, the saddle's with its Y.
        ride = {"table": (tx_ - x_home, ty_ - y_home, 0.0), "saddle": (0.0, ty_ - y_home, 0.0)}
        footprint = False
        for role, shots in drawn.pictures.items():
            if (role == door_role and door is not None) or role in front_roles:
                continue   # on the leaf already
            for i, shot in enumerate(shots):
                tag = role if i == 0 else f"{role}_{i}"
                if role in _SHAPE_AXES or (role in _SHAPE_CHANGER and built.changer):
                    made = picture(tag, shot, ride.get(role, (0.0, 0.0, 0.0)))
                    scene.attach(made, link=role, robot=built.axes)
                elif role.startswith("side_door"):
                    picture(tag, shot, shut(role))
                elif not footprint:
                    # The first picture that stands still — the body's — is
                    # bound to a box the size of the machine, so a plan
                    # view still shows the footprint.
                    footprint = True
                    bx, by = world(0.0, 0.0)
                    carrier = _trim(scene, built, f"{name}/shape/{tag}", (w, d, h), (bx, by, z0 + h / 2), q)
                    picture(tag, shot, onto=(carrier, (0.0, 0.0, h / 2)))
                else:
                    picture(tag, shot)

    # ---- the identity ---------------------------------------------------------
    figures = {
        "footprint_mm": f"{w * 1e3:.0f}x{d * 1e3:.0f}",
        "height_mm": round(h * 1e3, 1),
        "table_mm": f"{tw * 1e3:.0f}x{td * 1e3:.0f}",
    }
    door_figures = {
        "drive": door,
        "opening_mm": f"{aw * 1e3:.0f}x{ah * 1e3:.0f}",
        "stroke_mm": round(travel * 1e3, 1),
        **({"slide": "up"} if lift else {}),
        **({"open_s": round(travel / speed, 3)} if built.door else {}),
    }

    def front_article() -> None:
        """The automatic front door on the bill: each leaf's axis is a
        door row. A pack that sells the door (a `front_door` component)
        names the rows; without one it is an option to order with no
        number here to order it by, and the rows stand unidentified until
        somebody pins one."""
        sold = spec is not None and spec.has_component("front_door")
        named = {"category": "machine_tool.door"}
        if sold:
            named = {"category": spec.category("front_door", "machine_tool.door"), "catalog": spec.catalog_ref,
                     "manufacturer": manufacturer, "model": spec.part_number("front_door", **params)}
        for axis, tag in zip(built.front_doors, ("left", "right")):
            scene.set_part(
                axis, kind="device", **named,
                description=f"automatic front door, {tag} leaf",
                drive=front_drive, opening_mm=f"{fw * 1e3:.0f}x{fh * 1e3:.0f}",
                stroke_mm=round(fw / 2 * 1e3, 1), open_s=round(fw / 2 / front_rate, 3),
            )
    if spec is None:
        scene.set_part(
            name, kind="group", category="machine_tool.vmc",
            **_identity(model, manufacturer, {**figures, **attributes}),
        )
        if door is not None:
            # The door is one article — the axis where it is driven (so
            # the device row *is* the door on the bill), the leaf group
            # when it is pulled by hand.
            scene.set_part(
                built.door or f"{name}/side_door",
                kind="device" if built.door else "group", category="machine_tool.door",
                **door_figures,
            )
        front_article()
        return built
    built.interface = spec.interface
    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    scene.set_part(
        name, kind="group", category=spec.category("body", "machine_tool.vmc"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("body", **params), description=spec.name,
        **{**recorded, **figures, **_kg(spec.mass_kg("body", **params)), **attributes},
    )
    if door is not None and spec.has_component("side_door"):
        if "side_door" in params:
            ordered = dict(model=spec.part_number("side_door", **params),
                           **_kg(spec.mass_kg("side_door", **params)))
        else:
            ordered = {}  # the leaf, loose: no drive on the bill
        scene.set_part(
            built.door or f"{name}/side_door",
            kind="device" if built.door else "group",
            category=spec.category("side_door", "machine_tool.door"), qty=1,
            catalog=spec.catalog_ref, manufacturer=manufacturer,
            **{**door_figures, **ordered},
        )
    if built.panel is not None and spec.has_component("panel"):
        scene.set_part(
            f"{name}/panel", kind="group", category=spec.category("panel", "hmi.panel"), qty=1,
            catalog=spec.catalog_ref, manufacturer=manufacturer,
            model=spec.part_number("panel", **params), buttons=float(len(built.buttons)),
        )
    if spec.has_component("door_switch"):
        # The doors' limit switches are the machine's own articles, like
        # the panel's buttons: a pack that names them names their rows.
        for lane in built.sensors:
            part = scene.part(lane) or {}
            if part.get("category") != "sensor.limit_switch":
                continue
            scene.set_part(
                lane, kind="sensor", category=spec.category("door_switch", "sensor.limit_switch"),
                catalog=spec.catalog_ref, manufacturer=manufacturer,
                model=spec.part_number("door_switch", **params), qty=int(part.get("qty") or 1),
                attributes=dict(part.get("attributes") or {}),
            )
    front_article()
    return built


def lathe(
    scene,
    name: str,
    size: Optional[Point3] = None,
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    yaw: float = 0.0,
    aperture: Optional[Point3] = None,
    door: Union[str, None, object] = _DEFAULT,
    door_travel: Optional[float] = None,
    door_speed: Optional[float] = None,
    spindle: Optional[Point3] = None,
    chamber: Optional[float] = None,
    turret: Optional[Point3] = None,
    tailstock: bool = False,
    panel: Optional[str] = "front",
    buttons: Optional[Sequence[str]] = None,
    panel_pitch: float = 0.045,
    wall: float = 0.06,
    catalog: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = MACHINE_SHELL,
    **attributes,
) -> MachineTool:
    """A CNC lathe as the envelopes a tending cell verifies against —
    the turning counterpart of `machine_tool`. `size = (length, depth,
    height)` stands at `position`, front face on -Y before `yaw`, the
    spindle axis along the length (+X toward the tailstock). Without
    arguments it is the Haas ST-10 of the public spec pages (`LATHE_*`
    above); the front opening, the spindle's height and depth are design
    values, the first to replace when the drawing is at hand.

    What it puts in the scene, all of it collision-checked:

    * the enclosure — bed, the rear block behind the `chamber`, roof, end
      walls, and the **front wall around the door opening**
      `aperture = (width, height, sill)`, centred on the spindle;
    * the **headstock** and the **spindle nose** at
      `spindle = (x from the body centre, depth behind the front wall's
      inner face, height)`, the **turret** envelope `turret = (x, y, z
      size)` right of it at spindle height, and a tailstock block at the
      far end when `tailstock=True` — the chuck is a part of its own
      (`bt.parts.chuck(scene, "chuck", *scene.frame("<name>/spindle"))`);
    * the **front door**: a leaf that slides toward the tailstock end by
      `door_travel`. `door="servo"` / `"air"` make it a linear axis
      `<name>/front_door` with the stops `closed` and `open`, checked
      against every robot each tick; `door="manual"` (the default) leaves
      the leaf loose for a robot that takes the handle; `door=None`
      builds a solid front. Either way the lanes `<name>/front_door/closed`
      and `/open` read the leaf at its ends of travel;
    * an **operator panel** on the front face, right of the opening
      (`panel="front"`; `None` leaves it off).

    Frames: `<name>/spindle` (the spindle nose centre, +Z out along the
    axis toward the tailstock — a load comes in along -Z),
    `<name>/entry` (the opening's centre, 150 mm outside the leaf),
    `<name>/door/front/handle` (+Z into the leaf), the panel's.

    The returned `MachineTool` names the door axis, its lanes, the stroke
    and its world direction, the panel and its buttons, the E-stop lane —
    what `bt.tending` and a teach read. A lathe has the one door, so its
    `front_door_lane` is `None` and no door-exclusivity guard applies.
    Refused rather than clipped: an opening that does not fit the front,
    a stroke that runs the leaf off the body, a spindle outside the
    chamber.

    With `catalog=` a lathe spec pack's `mechanical.envelope`
    (`doors.front`, `spindle`, `turret`, `chamber_depth_mm`) and the door
    drive it sells (`front_door`) stand in for the figures, its articles
    land on the bill, and its `interface` rides on the result."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("lathe")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if "front_door" in params:
            sold = [str(_plain(v)) for v in (spec.params()["front_door"].get("values") or [])]
            if door is None:
                params.pop("front_door")
            elif door == "manual" and "manual" not in sold:
                params.pop("front_door")
            else:
                if door is not _DEFAULT:
                    params["front_door"] = spec.choose("front_door", str(door))
                chosen = params["front_door"]
                door = None if chosen in (None, "none") else str(chosen)
        mech = spec.mechanical
        if size is None and mech.get("footprint_mm") and mech.get("height_mm"):
            fp = mech["footprint_mm"]
            size = (float(fp[0]) / 1000.0, float(fp[1]) / 1000.0, float(mech["height_mm"]) / 1000.0)
        front = spec.envelope("doors", "front")
        if aperture is None and isinstance(front, dict):
            aperture = (front["width_mm"] / 1000.0, front["height_mm"] / 1000.0, front["sill_mm"] / 1000.0)
        if door_travel is None and isinstance(front, dict) and front.get("travel_mm"):
            door_travel = float(front["travel_mm"]) / 1000.0
        sp = spec.envelope("spindle")
        if spindle is None and isinstance(sp, dict):
            spindle = (sp["x_mm"] / 1000.0, sp["depth_mm"] / 1000.0, sp["height_mm"] / 1000.0)
        tr = spec.envelope("turret")
        if turret is None and isinstance(tr, dict):
            turret = (tr["x_mm"] / 1000.0, tr["y_mm"] / 1000.0, tr["z_mm"] / 1000.0)
        if chamber is None and spec.envelope("chamber_depth_mm") is not None:
            chamber = float(spec.envelope("chamber_depth_mm")) / 1000.0
        if door not in (None, _DEFAULT, "manual") and door_speed is None:
            open_s = spec.behavior(f"door_open_s_{door}")
            if isinstance(open_s, (int, float)) and open_s > 0 and door_travel is not None:
                door_speed = float(door_travel) / float(open_s)
        manufacturer = manufacturer or spec.manufacturer
    if door is _DEFAULT:
        door = "manual"
    if door is not None and door not in DOOR_DRIVES:
        raise ValueError(f"lathe: door must be one of {DOOR_DRIVES} or None, not {door!r}")
    if panel not in (None, "front"):
        raise ValueError(f"lathe: panel is 'front' or None, not {panel!r}")
    mode = _detail(detail, spec is not None)
    w, d, h = (float(v) for v in (size or LATHE_SIZE))
    aw, ah, sill = (float(v) for v in (aperture or LATHE_APERTURE))
    sx_, sd, sz_ = (float(v) for v in (spindle or LATHE_SPINDLE))
    tw, td, th = (float(v) for v in (turret or LATHE_TURRET))
    cd = LATHE_CHAMBER if chamber is None else float(chamber)
    t = float(wall)
    if min(w, d, h, aw, ah, sill, sd, sz_, tw, td, th, cd, t) <= 0:
        raise ValueError("lathe: sizes must be positive")
    if cd + 2 * t > d:
        raise ValueError(f"lathe: a {cd:.2f} m chamber does not fit a {d:.2f} m deep body")
    travel = aw + 0.055 if door_travel is None else float(door_travel)
    speed = door_speed if door_speed is not None else DOOR_SPEED.get(door or "", 0.0)

    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    y0 = -d / 2                       # the front face
    y_r = y0 + t + cd                 # where the rear block begins
    y_c = y0 + t + cd / 2             # the chamber's centre (depth)
    y_s = y0 + t + sd                 # the spindle nose's depth
    leaf_t, over = 0.04, 0.05
    half = aw / 2 + over
    x_c = sx_                         # the opening is centred on the spindle

    # Refused before anything is placed: a plan that does not fit is not
    # a smaller machine.
    if door is not None:
        if sill + ah > h - t + 1e-9:
            raise ValueError(
                f"lathe: the front opening tops out at {(sill + ah) * 1e3:.0f} mm, through a {h * 1e3:.0f} mm body"
            )
        if x_c - aw / 2 < -w / 2 + t - 1e-9 or x_c + aw / 2 > w / 2 - t + 1e-9:
            raise ValueError(
                f"lathe: a {aw * 1e3:.0f} mm front opening centred at x = {x_c * 1e3:.0f} mm does not fit "
                f"the {w * 1e3:.0f} mm front"
            )
        if x_c + half + travel > w / 2 + 1e-9:
            raise ValueError(
                f"lathe: a {travel * 1e3:.0f} mm door stroke runs the leaf off the {w * 1e3:.0f} mm body"
            )
        if door != "manual" and speed <= 0:
            raise ValueError("lathe: door_speed must be positive")
    if abs(sx_) > w / 2 - t - 1e-9 or sd > cd - 1e-9 or sz_ > h - t - 1e-9:
        raise ValueError(
            f"lathe: the spindle at ({sx_ * 1e3:.0f}, {sd * 1e3:.0f}, {sz_ * 1e3:.0f}) mm stands outside the chamber"
        )

    def world(dx: float, dy: float) -> tuple[float, float]:
        return x + c * dx - s * dy, y + s * dx + c * dy

    def box(tag: str, sz: Point3, at: Point3, colour: Color = color, group: str = "shell") -> str:
        px, py = world(at[0], at[1])
        made = scene.add_box(f"{name}/{group}/{tag}" if group else f"{name}/{tag}",
                             size=sz, position=(px, py, z0 + at[2]), quaternion=q, color=colour)
        built.obstacles.append(made)
        return made

    built = MachineTool(name)

    # ---- the enclosure ----------------------------------------------------
    bed_h = min(0.60, sz_ - 0.25)
    box("bed", (w - 2 * t, cd, bed_h), (0.0, y_c, bed_h / 2), MACHINE_BED, group="")
    box("rear", (w, d - t - cd, h), (0.0, (y_r + d / 2) / 2, h / 2), color, group="")
    box("top", (w, t + cd, t), (0.0, (y0 + y_r) / 2, h - t / 2))
    for tag, sign in (("left", -1.0), ("right", 1.0)):
        box(tag, (t, t + cd, h), (sign * (w / 2 - t / 2), (y0 + y_r) / 2, h / 2))
    # The front wall, around the door opening (or solid).
    if door is None:
        box("front", (w, t, h), (0.0, y0 + t / 2, h / 2))
    else:
        yf = y0 + t / 2
        box("front_sill", (w, t, sill), (0.0, yf, sill / 2))
        box("front_head", (w, t, h - sill - ah), (0.0, yf, (sill + ah + h) / 2))
        left_pier = (x_c - aw / 2) + w / 2
        right_pier = w / 2 - (x_c + aw / 2)
        if left_pier > 1e-9:
            box("front_left", (left_pier, t, ah), (-w / 2 + left_pier / 2, yf, sill + ah / 2))
        if right_pier > 1e-9:
            box("front_right", (right_pier, t, ah), (w / 2 - right_pier / 2, yf, sill + ah / 2))

    # ---- the spindle, the turret, the tailstock ----------------------------
    head_w = min(0.45, (w / 2 + x_c) - t - 0.05)
    box("headstock", (head_w, cd * 0.6, sz_ + 0.30 - bed_h),
        (x_c - head_w / 2 - 0.02, y_s + cd * 0.1, (bed_h + sz_ + 0.30) / 2), MACHINE_BED, group="")
    box("turret", (tw, td, th), (x_c + 0.20 + tw / 2, y_s + 0.15, sz_), MACHINE_BED, group="")
    if tailstock:
        box("tailstock", (0.25, 0.30, 0.35), (w / 2 - t - 0.25, y_s, sz_ - 0.05), MACHINE_BED, group="")
    spx, spy = world(x_c, y_s)
    # +Z of the spindle frame along the axis toward the tailstock (+X
    # before yaw): a quarter turn about Y, then the machine's yaw.
    spin_q = _mul_quat(q, (0.0, math.sin(math.pi / 4), 0.0, math.cos(math.pi / 4)))
    scene.add_frame(f"{name}/spindle", position=(spx, spy, z0 + sz_), quaternion=spin_q)
    built.frames.append(f"{name}/spindle")

    # ---- the front door -----------------------------------------------------
    if door is not None:
        yl = y0 - 0.01 - leaf_t / 2
        zl = sill + ah / 2
        leaf = box("leaf", (2 * half, leaf_t, ah + 2 * over), (x_c, yl, zl), color, group="front_door")
        built.door_objects.append(leaf)
        # The handle: a bar 90 mm off the leaf at its tailstock-side edge,
        # sill + 200 — where a hand (or a fork) takes it. +Z into the leaf
        # is +Y before yaw: a quarter turn about X the other way.
        hx_, hy_ = x_c + half - 0.10, yl - leaf_t / 2 - 0.09
        handle_q = _mul_quat(q, (-math.sin(math.pi / 4), 0.0, 0.0, math.cos(math.pi / 4)))
        wx, wy = world(hx_, hy_)
        scene.add_frame(f"{name}/door/front/handle", position=(wx, wy, z0 + sill + 0.20), quaternion=handle_q)
        built.frames.append(f"{name}/door/front/handle")
        if mode == "full":
            _trim(scene, built, f"{name}/front_door/handle", (0.02, 0.02, 0.14), (wx, wy, z0 + sill + 0.20), q, DARK_STEEL)
            for i, dz in enumerate((-0.06, 0.06)):
                sx2, sy2 = world(hx_, yl - leaf_t / 2 - 0.045)
                _trim(scene, built, f"{name}/front_door/stub{i}", (0.016, 0.090, 0.016),
                      (sx2, sy2, z0 + sill + 0.20 + dz), q, DARK_STEEL)
            wx2, wy2 = world(x_c, yl - leaf_t / 2 - 0.0025)
            _trim(scene, built, f"{name}/front_door/window", (aw - 0.10, 0.005, ah - 0.30),
                  (wx2, wy2, z0 + zl + 0.05), q, MACHINE_WINDOW)
            for tag, dz in (("rail_top", ah / 2 + over + 0.02), ("rail_bottom", -(ah / 2 + over + 0.02))):
                rx, ry = world(x_c + travel / 2, yl)
                _trim(scene, built, f"{name}/front_door/{tag}", (2 * half + travel, 0.015, 0.03),
                      (rx, ry, z0 + zl + dz), q, DARK_STEEL)
        built.door_travel = travel
        built.door_axis = (c, s, 0.0)
        if door != "manual":
            axis = f"{name}/front_door"
            scene.add_linear_axis(axis, objects=list(built.door_objects), axis=(c, s, 0.0),
                                  speed=float(speed), range=(0.0, travel), position=0.0,
                                  stops={"closed": 0.0, "open": travel})
            built.devices.append(axis)
            built.door = axis
            built.door_lanes = (f"{axis}/closed", f"{axis}/open")
        else:
            lanes = []
            for tag, xz in (("closed", x_c - half - 0.005), ("open", x_c + travel + half + 0.005)):
                zx, zy = world(xz, yl)
                lane = f"{name}/front_door/{tag}"
                scene.add_zone_sensor(lane, position=(zx, zy, z0 + zl), size=(0.02, leaf_t + 0.02, 0.20),
                                      quaternion=q, watch=[leaf])
                built.sensors.append(lane)
                lanes.append(lane)
                scene.set_part(lane, kind="sensor", category="sensor.limit_switch", end=tag)
            built.door_lanes = (lanes[0], lanes[1])
        ex_, ey_ = world(x_c, y0 - 0.01 - leaf_t - 0.15)
        scene.add_frame(f"{name}/entry", position=(ex_, ey_, z0 + zl), quaternion=q)
        built.frames.append(f"{name}/entry")

    # ---- the operator panel ------------------------------------------------
    if panel is not None:
        keys = tuple(buttons) if buttons is not None else ("cycle_start", "feed_hold", "reset", "estop")
        button_models = {}
        if spec is not None:
            for button in keys:
                role = "estop" if button == "estop" else "button"
                if spec.has_component(role):
                    button_models[button] = spec.part_number(role, **params)
        # Right of the opening, clear of the leaf's travel — the pendant's
        # place on a slant-bed lathe.
        clear = x_c + half + (travel if door is not None else 0.0) + 0.25
        px_ = min(w / 2 - 0.25, clear)
        px, py = world(px_, y0 - 0.015 - 0.005)
        made = operator_panel(scene, f"{name}/panel", (px, py, z0 + 1.35), yaw=yaw, tilt=0.35,
                              buttons=keys, columns=2 if len(keys) >= 4 else None, pitch=panel_pitch,
                              button_model=button_models or None,
                              manufacturer=manufacturer if button_models else None)
        built.panel = made
        built.buttons = list(made.sensors)
        if f"{name}/panel/estop" in built.buttons:
            built.estop = f"{name}/panel/estop"
        built.obstacles.extend(made.obstacles)
        built.frames.extend(made.frames)
        built.sensors.extend(made.sensors)
        if spec is not None and button_models:
            for button in made.sensors:
                part = scene.part(button) or {}
                scene.set_part(
                    button, kind="sensor", category=part.get("category") or "hmi.button",
                    catalog=spec.catalog_ref, manufacturer=part.get("manufacturer"),
                    model=part.get("model"), qty=int(part.get("qty") or 1),
                    attributes=dict(part.get("attributes") or {}),
                )

    if mode == "full":
        # The accent band along the roof edge, as on the machining centre.
        bx_, by_ = world(0.0, y0 - 0.0025)
        _trim(scene, built, f"{name}/trim/band", (w, 0.005, 0.06), (bx_, by_, z0 + h - 0.10), q, MACHINE_ACCENT)

    figures = {
        "length_mm": round(w * 1000.0, 1), "depth_mm": round(d * 1000.0, 1), "height_mm": round(h * 1000.0, 1),
        "opening_w_mm": round(aw * 1000.0, 1), "opening_h_mm": round(ah * 1000.0, 1),
        "spindle_height_mm": round(sz_ * 1000.0, 1),
    }
    door_figures = {"drive": door or "none", "stroke_mm": round(travel * 1000.0, 1)}
    if door not in (None, "manual"):
        door_figures["open_s"] = round(travel / speed, 3)
    if spec is None:
        scene.set_part(
            name, kind="group", category="machine_tool.lathe", qty=1,
            **_identity(model, manufacturer, {**figures, **attributes}),
        )
        if door is not None:
            scene.set_part(built.door or f"{name}/front_door", kind="device" if built.door else "group",
                           category="machine_tool.door", **door_figures)
        return built
    built.interface = spec.interface
    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    scene.set_part(
        name, kind="group", category=spec.category("body", "machine_tool.lathe"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or spec.part_number("body", **params), description=spec.name,
        **{**recorded, **figures, **_kg(spec.mass_kg("body", **params)), **attributes},
    )
    if door is not None and spec.has_component("front_door"):
        ordered = (dict(model=spec.part_number("front_door", **params), **_kg(spec.mass_kg("front_door", **params)))
                   if "front_door" in params else {})
        scene.set_part(built.door or f"{name}/front_door", kind="device" if built.door else "group",
                       category=spec.category("front_door", "machine_tool.door"), qty=1,
                       catalog=spec.catalog_ref, manufacturer=manufacturer, **{**door_figures, **ordered})
    if built.panel is not None and spec.has_component("panel"):
        scene.set_part(f"{name}/panel", kind="group", category=spec.category("panel", "hmi.panel"), qty=1,
                       catalog=spec.catalog_ref, manufacturer=manufacturer,
                       model=spec.part_number("panel", **params), buttons=float(len(built.buttons)))
    return built


# ------------------------------------------------------ die casting machine

# A cold-chamber die casting machine of the public catalogue: UBE Machinery's
# UB850iS2 (8,500 kN) — its main specifications, its dimension table (A to N)
# and its die-mounting drawing. All in metres, in the machine's own frame:
# origin on the floor under the centre of the fixed platen's die face, +X the
# way the die opens, -Y the operator's side, +Y the helper's.
DCM_CLAMP_KN = 8500.0
DCM_PLATEN_FIXED = (1.485, 1.4405)   # the fixed platen's face, wide x high (die-mounting drawing)
DCM_PLATEN_MOVING = (1.452, 1.400)
DCM_TIE_BAR_PITCH = 1.111            # centre to centre, both ways
DCM_TIE_BAR_D = 0.180                # the pitch less the 931 mm between the bars
DCM_DIE_STROKE = 0.760
DCM_DIE_THICKNESS = (0.400, 0.950)
DCM_MIN_DIE = (0.620, 0.620)
DCM_EJECTOR_STROKE = 0.125
DCM_PLUNGER_STROKE = 0.750
DCM_TIP_PROJECTION = 0.355           # how much of that stroke lies past the fixed platen's die face
DCM_SHOT_POSITION = -0.250           # the sleeve's axis from the machine centre
DCM_TIPS = (0.080, 0.090, 0.100)     # plunger tips it takes (0.090 the standard one)
DCM_CENTRE_HEIGHT = 1.650            # E draws the shot cylinder's centre at 1,400 mm; the machine's is 250 above
DCM_LENGTH = (3.609, 5.450)          # from the die face to the injection end (C) and to the far end (B - C)
DCM_ACCUMULATOR_TOP = 4.135          # F
DCM_COVER_HELPER = 1.372             # N: machine centre to the helper-side cover
DCM_PANEL = (0.906, 1.600, 0.540)    # M: centre to the control panel's face; its length and its depth
DCM_POUR_KG = 8.0                    # the USL-05 ladle the catalogue pairs with it
DCM_MASS_KG = 35000.0
# What the catalogue does not dimension: read off its drawings' scale, or design values.
DCM_PLATEN_THICKNESS = (0.250, 0.515)   # the fixed platen (at the sleeve, behind which the ladle pours) and the moving one
DCM_BED = (1.600, 0.730)                # the base's width and the height of its top
DCM_CLAMP_SPEED = 0.40                  # m/s the moving platen traverses at (no dry cycle is published)
DCM_PLATEN: Color = (0.56, 0.60, 0.64)
DCM_DOOR: Color = (0.86, 0.80, 0.30)


@dataclass
class DieCastingMachine(Built):
    """What `die_casting_machine` built, and the names a casting cell
    addresses.

    `axes` is the mechanism — a robot of three prismatic joints: `clamp`
    (the moving platen from die closed, 0, to the die stroke), `eject`
    (the ejector plate out of the moving half) and `shot` (the plunger tip
    from rest toward the die) — with the links `platen_link` (what the
    die's moving half is attached to), `ejector_link` (what a casting
    rides while it is pushed off) and `plunger_link`.

    `die` is the die's two thicknesses (fixed, moving) the machine was set
    up for; `sleeve` the sleeve's working length that follows from it —
    the plunger tip at rest to the parting plane — and `shot_end` the
    plunger stroke at which the tip stands in the parting plane. `tip` is
    the plunger tip fitted. `door` is the operator-side safety door's axis
    (`None` without a drive) and `door_lanes` its closed and open ends;
    `estop` the E-stop lane.

    Frames: `parting` (the centre of the parting plane on the machine's
    centre line, +Z the way the die opens, +Y up, +X toward the helper's
    side — where a die drawn in its part's frame is placed), `pour` (the
    sleeve's pour hole, +Z up) and `centre` (the machine centre at the
    fixed platen's die face)."""

    axes: str = ""
    platen_link: str = "moving_platen"
    ejector_link: str = "ejector"
    plunger_link: str = "plunger"
    die: Point2 = (0.0, 0.0)
    die_stroke: float = 0.0
    ejector_stroke: float = 0.0
    plunger_stroke: float = 0.0
    clamp_kn: float = 0.0
    tip: float = 0.0
    sleeve: float = 0.0
    shot_end: float = 0.0
    pour_kg: Optional[float] = None
    centre_height: float = 0.0
    shot_height: float = 0.0
    tie_bars: tuple[str, ...] = ()
    door: Optional[str] = None
    door_lanes: Optional[tuple[str, str]] = None
    door_objects: list[str] = field(default_factory=list)
    estop: Optional[str] = None
    parting: str = ""
    pour: str = ""
    centre: str = ""


def die_casting_machine(
    scene,
    name: str,
    position: Point2 | Point3 = (0.0, 0.0),
    *,
    yaw: float = 0.0,
    die: Point2 = (0.20, 0.20),
    die_size: Optional[Point2] = None,
    tip: Optional[float] = None,
    door: Union[str, None, object] = _DEFAULT,
    door_speed: Optional[float] = None,
    catalog: Optional["CatalogRef"] = None,
    shape: Optional["CatalogRef"] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = MACHINE_SHELL,
    **attributes,
) -> DieCastingMachine:
    """A cold-chamber die casting machine as the envelopes a casting cell
    verifies against, and as a mechanism its program moves. It stands at
    `position` — the floor point under the centre of the fixed platen's
    die face (x, y[, floor z]) — opening its die along +X before `yaw`,
    the operator's side on -Y and the helper's on +Y. Without a `catalog`
    pack it is UBE Machinery's UB850iS2 of the public catalogue (`DCM_*`
    above); with one, the pack's figures.

    `die = (fixed, moving)` is the thickness of the die's two halves: it
    sets where the moving platen stands with the die shut, and how long
    the sleeve is — the plunger's rest to the parting plane — which is
    what a ladle pours into. `die_size = (wide, high)` is checked against
    the tie bars and the least die the platens take. `tip` is the plunger
    tip fitted, one of those the machine takes (its standard one by
    default).

    What it puts in the scene, all of it collision-checked:

    * the base, the fixed platen, the four **tie bars**, the toggle end
      under its covers (out to the helper-side cover and the control
      panel on the operator's side), the injection end with its
      accumulator, and the shot sleeve behind the fixed platen;
    * a **mechanism** `<name>/axes`: the moving platen on `clamp` (0 with
      the die shut, up to the die stroke), the ejector plate on `eject`
      and the plunger tip on `shot` (0 at rest behind the pour hole; at
      `shot_end` the tip stands in the parting plane). A casting cell's
      own program ramps them (`bt.casting.sequence` writes it from the
      casting conditions), and the mechanism is checked against every
      arm each tick. Attach the die's moving half to `platen_link`;
    * the operator-side **safety door** — `door="servo"` / `"air"` make it
      a linear axis `<name>/door` with the stops `closed` and `open`, the
      lanes a die-close is guarded by; `door=None` leaves it out. A pack
      that sells the automatic door (`door` among its options) says which
      drive, and names its line on the bill. The helper's side is left
      open: that is where an arm goes in, and the cell's fence is the
      guard there.

    Frames: `<name>/parting`, `<name>/pour` and `<name>/centre` (see
    `DieCastingMachine`). The die itself is the cell's: place its halves
    at `parting`, the fixed one standing still, the moving one attached.

    With `shape=` — a model package of the machine's geometry (a
    reference model: `ube_machinery/ub-is2/ub850is2-reference`) — the
    machine is drawn as that model draws it. The package's root frame is
    the machine's own, and its links are named for what they are:
    `moving_platen`, `ejector` and `plunger` ride the mechanism's links
    of the same names — the platen where this die puts it, whatever die
    the file was drawn with — `door` is the safety door's leaf, and
    everything else stands still. The envelopes go on being what is
    collided and verified against; they are no longer what is seen — a
    plan view (`scene.export_layout`) still draws the bed, the toggle and
    injection ends and the control panel where they stand.

    Refused rather than clipped: a die thicker or thinner than the
    platens open to, wider than the tie bars leave or smaller than the
    platens take, and a plunger tip the machine does not take."""
    spec = None
    figures = {
        "clamp_kn": DCM_CLAMP_KN, "fixed": DCM_PLATEN_FIXED, "moving": DCM_PLATEN_MOVING,
        "pitch": DCM_TIE_BAR_PITCH, "bar": DCM_TIE_BAR_D, "stroke": DCM_DIE_STROKE,
        "thickness": DCM_DIE_THICKNESS, "min_die": DCM_MIN_DIE, "eject": DCM_EJECTOR_STROKE,
        "plunger": DCM_PLUNGER_STROKE, "projection": DCM_TIP_PROJECTION, "shot": DCM_SHOT_POSITION,
        "tips": DCM_TIPS, "tip": DCM_TIPS[1], "centre": DCM_CENTRE_HEIGHT, "length": DCM_LENGTH,
        "accumulator": DCM_ACCUMULATOR_TOP, "cover": DCM_COVER_HELPER, "panel": DCM_PANEL,
        "pour_kg": DCM_POUR_KG, "mass_kg": DCM_MASS_KG, "platens": DCM_PLATEN_THICKNESS,
    }
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        if spec.generator != "catalog_only":      # a pack of figures alone (r1) is read the same way
            spec.expect_generator("die_casting_machine")
        # The whole table: a machine's figures are pairs and ranges
        # (`spec.specs()` keeps the plain numbers a bill carries).
        s = dict(spec.manifest.get("specs") or {})
        # The automatic door is an option the pack sells: the caller's
        # drive is matched against it, the pack's default stands otherwise.
        if "door" in spec.params():
            if door is _DEFAULT:
                door = spec.default("door")
            elif door is not None:
                door = spec.choose("door", str(door))
            door = None if door in (None, "none") else str(door)

        def mm(key: str, default):
            value = s.get(key)
            if value is None:
                return default
            if isinstance(value, (list, tuple)):
                return tuple(float(v) / 1000.0 for v in value)
            return float(value) / 1000.0

        layout = s.get("layout_mm") or {}
        between = mm("tie_bar_clear_mm", None)
        bar = mm("tie_bar_diameter_mm", figures["bar"])
        panel = layout.get("control_panel") or (DCM_PANEL[1] * 1e3, DCM_PANEL[2] * 1e3)
        figures.update({
            "clamp_kn": float(s.get("clamp_force_kn", figures["clamp_kn"])),
            "fixed": mm("fixed_platen_mm", figures["fixed"]),
            "moving": mm("moving_platen_mm", figures["moving"]),
            "bar": bar,
            "pitch": between[0] + bar if between else figures["pitch"],
            "stroke": mm("die_stroke_mm", figures["stroke"]),
            "thickness": mm("die_thickness_mm", figures["thickness"]),
            "min_die": mm("min_die_mm", figures["min_die"]),
            "eject": (mm("ejector_stroke_mm", (0.0, figures["eject"])) or (0.0, figures["eject"]))[-1],
            "plunger": mm("plunger_stroke_mm", figures["plunger"]),
            "projection": mm("tip_projection_stroke_mm", figures["projection"]),
            "shot": mm("shot_position_mm", figures["shot"]),
            "tips": mm("tip_diameters_mm", figures["tips"]),
            "tip": mm("tip_diameter_mm", figures["tip"]),
            "centre": mm("machine_center_height_mm", figures["centre"]),
            "length": ((float(layout["C"]) / 1e3, (float(layout["B"]) - float(layout["C"])) / 1e3)
                       if "B" in layout and "C" in layout else figures["length"]),
            "accumulator": float(layout["F"]) / 1e3 if "F" in layout else figures["accumulator"],
            "cover": float(layout["N"]) / 1e3 if "N" in layout else figures["cover"],
            "panel": (float(layout["M"]) / 1e3 if "M" in layout else DCM_PANEL[0],
                      float(panel[0]) / 1e3, float(panel[1]) / 1e3),
            "pour_kg": (s.get("ladle") or {}).get("max_pour_kg", figures["pour_kg"]),
            "mass_kg": float(s.get("mass_kg", figures["mass_kg"])),
            "platens": mm("platen_thickness_mm", figures["platens"]),
        })
        manufacturer = manufacturer or spec.manufacturer
        model = model or spec.name
    f = figures
    t_fixed, t_moving = (float(v) for v in f["platens"])
    die_fixed, die_moving = (float(v) for v in die)
    lo, hi = f["thickness"]
    if not lo - 1e-9 <= die_fixed + die_moving <= hi + 1e-9:
        raise ValueError(
            f"die_casting_machine: a die {(die_fixed + die_moving) * 1e3:.0f} mm thick "
            f"({die_fixed * 1e3:.0f} + {die_moving * 1e3:.0f}) is outside what the platens close on "
            f"({lo * 1e3:.0f} to {hi * 1e3:.0f} mm)"
        )
    between = f["pitch"] - f["bar"]
    if die_size is not None:
        dw, dh = (float(v) for v in die_size)
        if dw > between + 1e-9 or dh > between + 1e-9:
            raise ValueError(
                f"die_casting_machine: a die {dw * 1e3:.0f} x {dh * 1e3:.0f} mm does not pass between the "
                f"tie bars ({between * 1e3:.0f} mm apart)"
            )
        if dw < f["min_die"][0] - 1e-9 or dh < f["min_die"][1] - 1e-9:
            raise ValueError(
                f"die_casting_machine: a die {dw * 1e3:.0f} x {dh * 1e3:.0f} mm is smaller than the platens "
                f"take ({f['min_die'][0] * 1e3:.0f} x {f['min_die'][1] * 1e3:.0f} mm at least)"
            )
    tip = float(f["tip"] if tip is None else tip)
    if not any(abs(tip - t) < 1e-9 for t in f["tips"]):
        raise ValueError(
            f"die_casting_machine: a {tip * 1e3:.0f} mm plunger tip is not one the machine takes "
            f"({', '.join(f'{t * 1e3:.0f}' for t in f['tips'])} mm)"
        )
    if door is _DEFAULT:
        door = "servo"
    if door is not None and door not in DOOR_SPEED:
        raise ValueError(f"die_casting_machine: door is one of {sorted(DOOR_SPEED)} or None, not {door!r}")
    rate = float(door_speed) if door_speed is not None else (DOOR_SPEED[door] if door else 0.0)
    if door is not None and rate <= 0:
        raise ValueError("die_casting_machine: door_speed must be positive")

    drawn = None if shape is None else _MachineShape(shape, "die_casting_machine")
    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    c, s_ = math.cos(yaw), math.sin(yaw)
    q = _yaw_quat(yaw)
    built = DieCastingMachine(name)

    def world(dx: float, dy: float) -> tuple[float, float]:
        return x + c * dx - s_ * dy, y + s_ * dx + c * dy

    pictured: set[str] = set()

    def picture(tag: str, shot: dict, shift: Point3 = (0.0, 0.0, 0.0), onto=None) -> str:
        """One gprim of the shape package, where the file has it moved
        by `shift` (the machine's own frame): bound to `onto` — a box
        `(name, centre)` — or to a carrier of its own, out of collision."""
        at = tuple(p + d for p, d in zip(shot["position"], shift))
        if onto is None:
            px, py = world(at[0], at[1])
            made, centre = _trim(scene, built, f"{name}/shape/{tag}", (0.01, 0.01, 0.01),
                                 (px, py, z0 + at[2]), q), at
        else:
            made, centre = onto
        path, prim, transform = shot["asset"]
        scene.set_obstacle_visual_asset(
            made, path, prim,
            _placed(transform, shot["quaternion"], tuple(a - b for a, b in zip(at, centre))),
        )
        scene.set_obstacle_material(made)
        pictured.add(made)
        return made

    def stands(role: str) -> Point3:
        return next(pose[0] for link, pose in drawn.home.items() if link.rsplit("/", 1)[-1] == role)

    # What a plan view shows of the machine — the envelopes that stand on
    # the floor, and the tallest of the rest — each as (size, centre) in
    # the machine's own frame.
    outline: list[tuple[Point3, Point3]] = []

    def box(tag: str, sz: Point3, at: Point3, colour: Color = color, *, finish: _Finish = _PAINT,
            plan: bool = False) -> str:
        px, py = world(at[0], at[1])
        made = scene.add_box(f"{name}/{tag}", size=sz, position=(px, py, z0 + at[2]), quaternion=q, color=colour)
        _finish(scene, made, finish)
        built.obstacles.append(made)
        if plan:
            outline.append((sz, at))
        return made

    def bar(tag: str, radius: float, x0: float, x1: float, dy: float, dz: float, colour: Color,
            finish: _Finish = _MACHINED_METAL) -> str:
        """A cylinder along the machine's X from `x0` to `x1`."""
        px, py = world((x0 + x1) / 2, dy)
        made = scene.add_cylinder(f"{name}/{tag}", radius=radius, length=x1 - x0,
                                  position=(px, py, z0 + dz), quaternion=_axis_quat(c, s_), color=colour)
        _finish(scene, made, finish)
        built.obstacles.append(made)
        return made

    centre, shot_z = f["centre"], f["centre"] + f["shot"]
    to_injection, to_far = f["length"]
    bed_w, bed_top = DCM_BED
    fw, fh = f["fixed"]
    mw, mh = f["moving"]
    half = f["pitch"] / 2
    # The toggle end starts behind where the moving platen can ever stand.
    housing = hi + f["stroke"] + t_moving + 0.10
    if housing > to_far - 0.5:
        raise ValueError("die_casting_machine: the die stroke and thickness leave no room for the toggle end")
    rest = -(f["plunger"] - f["projection"])           # the plunger tip at rest, from the die face
    sleeve = die_fixed - rest                            # ... to the parting plane
    if sleeve <= 0 or die_fixed > f["projection"] + 1e-9:
        raise ValueError(
            f"die_casting_machine: the plunger reaches {f['projection'] * 1e3:.0f} mm past the platen's face; "
            f"a fixed half {die_fixed * 1e3:.0f} mm thick puts the parting plane beyond it"
        )

    # -- what stands still -------------------------------------------------
    box("bed", (housing + 1.0, bed_w, bed_top), ((housing - 1.0) / 2, 0.0, bed_top / 2), MACHINE_BED,
        finish=_CAST_METAL, plan=True)
    top = centre + fh / 2
    box("fixed_platen", (t_fixed, fw, top - bed_top), (-t_fixed / 2, 0.0, (top + bed_top) / 2), DCM_PLATEN,
        finish=_CAST_METAL)
    bars = []
    for tag, sy, sz in (("ul", 1, 1), ("ur", -1, 1), ("ll", 1, -1), ("lr", -1, -1)):
        bars.append(bar(f"tie_bar/{tag}", f["bar"] / 2, -t_fixed - 0.22, housing + 0.6,
                        sy * half, centre + sz * half, TABLE_STEEL))
    built.tie_bars = tuple(bars)
    panel_y, panel_l, panel_d = f["panel"]
    cover_top = centre + mh / 2 + 0.10
    # The toggle end: from the control panel's face on the operator's side
    # to the cover on the helper's.
    box("toggle", (to_far - housing, panel_y + f["cover"], cover_top),
        ((to_far + housing) / 2, (f["cover"] - panel_y) / 2, cover_top / 2), plan=True)
    box("control_panel", (panel_l, panel_d, 1.95), (to_far - panel_l / 2, -(panel_y + panel_d / 2), 0.975), plan=True)
    # The injection end: the shot cylinder on its frame, the accumulator
    # standing on it, and the sleeve running into the fixed platen.
    inj_top = shot_z + 0.35
    box("injection", (to_injection - 1.0, 0.90, inj_top), (-(to_injection + 1.0) / 2, 0.0, inj_top / 2), plan=True)
    ax, ay = world(-to_injection + 0.75, 0.30)
    made = scene.add_cylinder(f"{name}/accumulator", radius=0.22, length=f["accumulator"] - inj_top,
                              position=(ax, ay, z0 + (f["accumulator"] + inj_top) / 2), color=DCM_PLATEN)
    _finish(scene, made, _PAINT)
    built.obstacles.append(made)
    outline.append(((0.44, 0.44, f["accumulator"] - inj_top), (-to_injection + 0.75, 0.30,
                                                               (f["accumulator"] + inj_top) / 2)))
    bar("sleeve", 0.075, -1.0, -t_fixed, 0.0, shot_z, TABLE_STEEL)

    # -- the mechanism -----------------------------------------------------
    from ._core import Robot

    urdf = _axes_urdf(
        f"{name}_axes".replace("/", "_"),
        links=[
            ("moving_platen", (t_moving, mw, mh), (t_moving / 2, 0.0, 0.0),
             None if drawn is not None and "moving_platen" in drawn.pictures else DCM_PLATEN),
            ("ejector", None, None, None),
            ("plunger", None, None, None),
        ],
        joints=[
            ("clamp", "base", "moving_platen", (die_fixed + die_moving, 0.0, centre), (1.0, 0.0, 0.0),
             0.0, f["stroke"], DCM_CLAMP_SPEED),
            ("eject", "moving_platen", "ejector", (0.0, 0.0, 0.0), (-1.0, 0.0, 0.0), 0.0, f["eject"], 0.30),
            ("shot", "base", "plunger", (rest, 0.0, shot_z), (1.0, 0.0, 0.0), 0.0, f["plunger"], 7.0),
        ],
    )
    mechanism = scene.add_robot(Robot.from_urdf_string(urdf), name=f"{name}/axes",
                                base_position=(x, y, z0), base_quaternion=q)
    # The platen slides on the tie bars: contact by construction.
    for tie in bars:
        scene.allow_link_obstacle_contact("moving_platen", tie, robot=mechanism)
    built.axes = mechanism
    built.die = (die_fixed, die_moving)
    built.die_stroke, built.ejector_stroke, built.plunger_stroke = f["stroke"], f["eject"], f["plunger"]
    built.clamp_kn, built.tip, built.sleeve, built.shot_end = f["clamp_kn"], tip, sleeve, sleeve
    built.pour_kg = None if f["pour_kg"] is None else float(f["pour_kg"])
    built.centre_height, built.shot_height = centre, shot_z

    # -- the operator-side safety door -------------------------------------
    door_y = -(mw / 2 + 0.22)
    leaf_l, leaf_h = housing + 0.15, cover_top - bed_top
    if door is not None:
        leaf = box("door/leaf", (leaf_l, 0.04, leaf_h), (leaf_l / 2 - 0.15, door_y, bed_top + leaf_h / 2), DCM_DOOR)
        # A mesh guard: seen through, as the picture of what stands behind it.
        scene.set_obstacle_material(leaf, metalness=0.0, roughness=0.5, opacity=0.30)
        rides = [leaf]
        if drawn is not None and "door" in drawn.pictures:
            # The leaf is what the package's door draws — shut where the
            # leaf stands shut, whatever pose the file drew it in.
            back = drawn.opened("door", (1.0, 0.0, 0.0))
            middle = (leaf_l / 2 - 0.15, door_y, bed_top + leaf_h / 2)
            for i, shot in enumerate(drawn.pictures["door"]):
                if i == 0:
                    picture("door", shot, (-back, 0.0, 0.0), onto=(leaf, middle))
                else:
                    rides.append(picture(f"door_{i}", shot, (-back, 0.0, 0.0)))
        axis = f"{name}/door"
        travel = leaf_l - 0.10
        scene.add_linear_axis(axis, objects=rides, axis=(c, s_, 0.0), speed=rate, range=(0.0, travel),
                              stops={"closed": 0.0, "open": travel})
        built.devices.append(axis)
        built.door, built.door_objects = axis, rides
        built.door_lanes = (f"{axis}/closed", f"{axis}/open")
    built.estop = f"{name}/estop"
    scene.define_signal(built.estop)

    # -- frames --------------------------------------------------------------
    px, py = world(die_fixed, 0.0)
    built.parting = f"{name}/parting"
    scene.add_frame(built.parting, position=(px, py, z0 + centre), quaternion=_mul_quat(q, (0.5, 0.5, 0.5, 0.5)))
    px, py = world(rest + 0.06, 0.0)
    built.pour = f"{name}/pour"
    scene.add_frame(built.pour, position=(px, py, z0 + shot_z + 0.075), quaternion=q)
    built.centre = f"{name}/centre"
    scene.add_frame(built.centre, position=(x, y, z0 + centre), quaternion=q)
    built.frames += [built.parting, built.pour, built.centre]

    # -- the picture ----------------------------------------------------------
    if drawn is not None:
        # The file stands as its author left it: the platen wherever the
        # die it was drawn for put it, the plunger wherever it rested.
        # Each moving link's picture goes to where this machine has that
        # link — the die shut on this die, the plunger at rest.
        here = {"moving_platen": (die_fixed + die_moving, 0.0, centre), "ejector": (die_fixed + die_moving, 0.0, centre),
                "plunger": (rest, 0.0, shot_z)}
        # The first pictures that stand still are bound to boxes the size
        # of the envelopes in `outline` — out of collision — so a plan view
        # shows the machine as it does without the package; a package that
        # draws fewer than there are takes one box round the rest.
        still = sum(len(shots) for role, shots in drawn.pictures.items() if role not in here and role != "door")
        slabs = outline[:still]
        if 0 < still < len(outline):
            others = outline[still - 1:]
            near = [min(mid[k] - size_[k] / 2 for size_, mid in others) for k in range(3)]
            far = [max(mid[k] + size_[k] / 2 for size_, mid in others) for k in range(3)]
            slabs[-1] = (tuple(b - a for a, b in zip(near, far)), tuple((a + b) / 2 for a, b in zip(near, far)))
        slabs.reverse()
        for role, shots in drawn.pictures.items():
            for i, shot in enumerate(shots):
                tag = role if i == 0 else f"{role}_{i}"
                if role in here:
                    there = stands(role)
                    made = picture(tag, shot, tuple(a - b for a, b in zip(here[role], there)))
                    scene.attach(made, link=role, robot=mechanism)
                elif role == "door":
                    continue       # on the leaf already — or this machine stands without the door the file draws
                elif slabs:
                    size_, mid = slabs.pop()
                    px, py = world(mid[0], mid[1])
                    carrier = _trim(scene, built, f"{name}/shape/{tag}", size_, (px, py, z0 + mid[2]), q)
                    picture(tag, shot, onto=(carrier, mid))
                else:
                    picture(tag, shot)
        # The envelopes stay collided; what is seen from here on is the package.
        for made in built.obstacles:
            if made not in pictured:
                scene.set_obstacle_visible(made, False)

    # -- the bill ------------------------------------------------------------
    recorded = {
        "clamp_kn": f["clamp_kn"], "die_stroke_mm": round(f["stroke"] * 1e3, 1),
        "die_thickness_mm": f"{lo * 1e3:.0f}-{hi * 1e3:.0f}", "tie_bars_mm": round(between * 1e3, 1),
        "plunger_stroke_mm": round(f["plunger"] * 1e3, 1), "ejector_stroke_mm": round(f["eject"] * 1e3, 1),
        "tip_mm": round(tip * 1e3, 1), "die_mm": f"{die_fixed * 1e3:.0f}+{die_moving * 1e3:.0f}",
        "sleeve_mm": round(sleeve * 1e3, 1), **_kg(f["mass_kg"]),
    }
    if spec is None:
        scene.set_part(name, kind="group", category="machine.die_casting", qty=1,
                       **_identity(model, manufacturer, {**recorded, **attributes}))
    else:
        scene.set_part(name, kind="group", category=spec.category("product", "machine.die_casting"), qty=1,
                       catalog=spec.catalog_ref, manufacturer=manufacturer, model=model,
                       description=spec.name, **{**recorded, **attributes})
    if built.door is not None:
        figures = {"drive": door, "stroke_mm": round((leaf_l - 0.10) * 1e3, 1),
                   "open_s": round((leaf_l - 0.10) / rate, 3)}
        if spec is not None and spec.has_component("door"):
            # The door the maker sells with the machine: its own line, by its name.
            scene.set_part(built.door, kind="device", category=spec.category("door", "machine.die_casting.door"),
                           qty=1, catalog=spec.catalog_ref, manufacturer=manufacturer,
                           model=spec.part_number("door", door=door), description="operator-side safety door",
                           **figures, **_kg(spec.mass_kg("door", door=door)))
        else:
            scene.set_part(built.door, kind="device", category="machine.die_casting.door",
                           description="operator-side safety door", **figures)
    return built


# ---------------------------------------------------------- compound solids

# Zinc-plated steel: the finish a machine screw ships in (linear RGB).
ZINC: Color = (0.62, 0.63, 0.66)


@dataclass(frozen=True)
class Box:
    """A box `size = (x, y, z)` centred at `at`, in the compound's frame."""

    size: Point3
    at: Point3 = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Cylinder:
    """A cylinder of `radius` and `length` standing on `at` — the centre of
    its bottom face — and rising along the compound's +Z."""

    radius: float
    length: float
    at: Point3 = (0.0, 0.0, 0.0)


Solid = Union[Box, Cylinder]


def _cache_dir(sub: str):
    """`BOTRAIL_CACHE_DIR` override, else `~/.cache/botrail` — the same root
    the collision cache uses — with a subdirectory for what is written."""
    import os
    from pathlib import Path

    base = os.environ.get("BOTRAIL_CACHE_DIR")
    root = Path(base) if base else Path.home() / ".cache" / "botrail"
    out = root / sub
    out.mkdir(parents=True, exist_ok=True)
    return out


def _obj_text(solids: Sequence[Solid], segments: int) -> str:
    """The solids as one OBJ: closed shells, one per solid, outward faces."""
    lines: list[str] = ["# botrail compound"]
    faces: list[str] = []
    offset = 0

    def vert(x: float, y: float, z: float) -> None:
        lines.append(f"v {x:.7f} {y:.7f} {z:.7f}")

    for solid in solids:
        if isinstance(solid, Box):
            (sx, sy, sz), (cx, cy, cz) = solid.size, solid.at
            hx, hy, hz = sx / 2, sy / 2, sz / 2
            corners = [(cx + dx * hx, cy + dy * hy, cz + dz * hz)
                       for dz in (-1, 1) for dy in (-1, 1) for dx in (-1, 1)]
            # Corner index bits: x = 1, y = 2, z = 4; each face two triangles,
            # counter-clockwise seen from outside. Separate face vertices keep
            # the box edges hard when a viewer computes vertex normals. Shared
            # corners make a machined plate shade like a rounded cushion.
            quads = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
            for quad in quads:
                for corner in quad:
                    vert(*corners[corner])
                faces.append(f"f {offset + 1} {offset + 2} {offset + 3}")
                faces.append(f"f {offset + 1} {offset + 3} {offset + 4}")
                offset += 4
        else:
            r, (cx, cy, cz) = solid.radius, solid.at
            n = segments
            # Side rings followed by independent cap rings. The sides stay
            # smooth while the end faces retain their axial normals.
            for z in (cz, cz + solid.length, cz, cz + solid.length):
                for i in range(n):
                    a = 2 * math.pi * i / n
                    vert(cx + r * math.cos(a), cy + r * math.sin(a), z)
            vert(cx, cy, cz)
            vert(cx, cy, cz + solid.length)
            bottom, top = offset + 1, offset + 1 + n
            cap_bottom, cap_top = offset + 1 + 2 * n, offset + 1 + 3 * n
            cb, ct = offset + 4 * n + 1, offset + 4 * n + 2
            for i in range(n):
                j = (i + 1) % n
                faces.append(f"f {bottom + i} {bottom + j} {top + j}")
                faces.append(f"f {bottom + i} {top + j} {top + i}")
                faces.append(f"f {cb} {cap_bottom + j} {cap_bottom + i}")
                faces.append(f"f {ct} {cap_top + i} {cap_top + j}")
            offset += 4 * n + 2
    return "\n".join(lines + faces) + "\n"


def compound(
    scene,
    name: str,
    solids: Sequence[Solid],
    position: Point3,
    *,
    quaternion=None,
    color: Color = STEEL,
    finish: Optional[_Finish] = None,
    segments: int = 32,
) -> str:
    """One obstacle made of several primitives — a plate with a boss, a
    screw's shank and head — where `add_box` and `add_cylinder` would make
    one obstacle each and a thing the cell hands around (attaches, feeds,
    tracks) has to be *one* resident.

    The `solids` (`Box`, `Cylinder`) are written as a mesh into botrail's
    cache (`~/.cache/botrail/parts`, or `BOTRAIL_CACHE_DIR`), keyed by
    their figures so the same shape is one file, and loaded with
    `add_mesh` at `position` / `quaternion` — collision is the mesh's
    convex decomposition, like any mesh. Returns the obstacle's name."""
    import hashlib

    if not solids:
        raise ValueError("compound: at least one solid")
    for solid in solids:
        if isinstance(solid, Box):
            if min(solid.size) <= 0:
                raise ValueError(f"compound: a box needs positive sides, not {solid.size}")
        elif isinstance(solid, Cylinder):
            if solid.radius <= 0 or solid.length <= 0:
                raise ValueError("compound: a cylinder needs a positive radius and length")
        else:
            raise TypeError(f"compound: {solid!r} is not a Box or a Cylinder")
    if segments < 6:
        raise ValueError("compound: at least 6 segments round a cylinder")
    text = _obj_text(solids, int(segments))
    key = hashlib.sha1(text.encode("utf-8")).hexdigest()[:16]
    path = _cache_dir("parts") / f"compound-{key}.obj"
    if not path.exists():
        path.write_text(text, encoding="utf-8")
    made = scene.add_mesh(name, path, position=position, quaternion=quaternion, color=color)
    if finish is not None:
        _finish(scene, made, finish)
    return made


# ---------------------------------------------------------------- shapes
# The forms a box cannot draw, as unit-box USD layers — one mesh at
# `/Shapes/<name>` with its finishes as material subsets — vendored from
# botrail-assets/workshop-shapes by scripts/sync_shapes.py.
SHAPES: tuple[str, ...] = (
    "adjuster", "basket", "bracket", "carton", "handle", "highbay", "hose", "orikon", "panel", "person", "person_pick",
    "person_reach", "pod", "rim", "roll_cage", "tote", "tray", "tslot", "tslot_2", "waste_bin", "workpiece",
)
_SHAPES_DIR = Path(__file__).resolve().parent / "_shapes"


def shape_path(shape: str) -> Path:
    """The USD layer a library shape is drawn from — its mesh is the prim
    `/Shapes/<shape>` — for the names in `SHAPES`."""
    if shape not in SHAPES:
        raise ValueError(f"unknown shape {shape!r}; one of {', '.join(SHAPES)}")
    return _SHAPES_DIR / f"{shape}.usda"


def appearance(
    scene,
    name: str,
    shape: str,
    size: Point3,
    *,
    offset: Point3 = (0.0, 0.0, 0.0),
    tint: bool = False,
) -> str:
    """Draws the obstacle `name` as the library shape `shape`, scaled to
    `size` — the box the shape fills, normally the obstacle's own — so the
    picture moves, attaches, saves and exports with the resident while its
    collision stays the box the cell was taught against. `offset` shifts
    the picture inside that box (a basket floor sitting on an insert);
    `tint` paints the whole shape the obstacle's colour instead of the
    layer's finishes (a laminate `panel` in the bench's colour). The layer's
    finishes replace any `set_obstacle_material` override. Returns `name`."""
    x, y, z = size
    if min(size) <= 0:
        raise ValueError(f"appearance: a shape needs a box with positive sides, not {size}")
    scene.set_obstacle_visual_asset(
        name, shape_path(shape), f"/Shapes/{shape}",
        (x, 0.0, 0.0, 0.0, 0.0, y, 0.0, 0.0, 0.0, 0.0, z, 0.0, *offset, 1.0), color_override=tint,
    )
    scene.set_obstacle_material(name)
    return name


def shaped_box(
    scene,
    name: str,
    shape: str,
    size: Point3,
    position: Point3,
    *,
    quaternion=None,
    color: Color | None = None,
    offset: Point3 = (0.0, 0.0, 0.0),
) -> str:
    """A decoration drawn as a library shape — the picture of a handle, a
    hose, an adjuster foot beside a resident that keeps its own massing:
    `add_box` out of collision, then `appearance`. With `color` the shape
    is tinted that colour; without, it keeps the layer's finishes. Returns
    the obstacle's name."""
    made = scene.add_box(name, size=size, position=position, quaternion=quaternion, color=color)
    scene.set_obstacle_enabled(made, False)
    appearance(scene, made, shape, size, offset=offset, tint=color is not None)
    return made


# ------------------------------------------------------------------- props
# The generic things a cell is full of and nobody orders by part number:
# the tray a part waits in, the carton, the stock on a pallet, the paint on
# the floor, the person a scenario stands in the gate, the portal a camera
# hangs from. Dimension-driven like every generator — what the cell
# verifies stays in the arguments — and drawn from the shape library where
# a box cannot draw the thing.
CARDBOARD: Color = (0.62, 0.45, 0.26)
LABEL_PAPER: Color = (0.86, 0.84, 0.76)
PACKING_TAPE: Color = (0.34, 0.22, 0.10)
STRETCH_FILM: Color = (0.78, 0.80, 0.84)
LINE_YELLOW: Color = (0.85, 0.62, 0.05)
LINE_GREEN: Color = (0.10, 0.45, 0.20)
HI_VIS: Color = (0.85, 0.75, 0.30)
TRAY_STEEL: Color = (0.55, 0.57, 0.60)
FOAM: Color = (0.82, 0.80, 0.74)
# The blue a VDA small-load container (KLT) is moulded in, RAL 5003-ish.
KLT_BLUE: Color = (0.10, 0.25, 0.60)
# One lot of cartons is one board colour; the timber of a pallet varies plank by plank.
_CARDBOARD_LOTS: tuple[Color, ...] = ((0.48, 0.31, 0.16), (0.60, 0.43, 0.25), (0.68, 0.51, 0.32), (0.42, 0.28, 0.16))
_TIMBER: tuple[Color, ...] = ((0.39, 0.27, 0.14), (0.52, 0.38, 0.21), (0.60, 0.45, 0.27))
_BARCODE_INK: Color = (0.22, 0.24, 0.27)
_KRAFT: _Finish = (0.0, 0.95)
_TUBE_STEEL: _Finish = (0.8, 0.3)
_INSERT_INSET = 0.01


def _prop_detail(detail: str | None) -> str:
    """A prop has no catalog to be plain without: it is drawn in full unless
    asked otherwise."""
    if detail is None:
        return "full"
    if detail not in DETAIL_MODES:
        raise ValueError(f"detail must be one of {DETAIL_MODES}, not {detail!r}")
    return detail


def _floor_point(position) -> tuple[float, float, float]:
    """`(x, y)` or `(x, y, z)`: where a thing stands, on the floor by default."""
    x, y = float(position[0]), float(position[1])
    return x, y, (float(position[2]) if len(position) > 2 else 0.0)


def _turned(x: float, y: float, yaw: float, local_x: float, local_y: float) -> tuple[float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * local_x - s * local_y, y + s * local_x + c * local_y


def _riser(scene, built: Built, name: str, size: Point3, position, yaw: float, seat: float,
           color: Color, insert_color: Color) -> str:
    """A block with a foam insert on top: the block collides, the insert is
    a picture `seat` thick, and the frame `<name>/seat` — the insert's top
    centre — is where a part sets down. Returns the insert's name."""
    lx, ly, h = size
    if min(size) <= 0 or seat <= 0:
        raise ValueError(f"{name}: needs positive sides and seat, not {size} / {seat}")
    x, y, z0 = _floor_point(position)
    q = _yaw_quat(yaw)
    built.obstacles.append(
        scene.add_box(name, size=(lx, ly, h), position=(x, y, z0 + h / 2), quaternion=q, color=color)
    )
    insert = scene.add_box(f"{name}/insert", size=(lx - 2 * _INSERT_INSET, ly - 2 * _INSERT_INSET, seat),
                           position=(x, y, z0 + h + seat / 2), quaternion=q, color=insert_color)
    scene.set_obstacle_enabled(insert, False)
    built.obstacles.append(insert)
    scene.add_frame(f"{name}/seat", position=(x, y, z0 + h + seat), quaternion=q)
    built.frames.append(f"{name}/seat")
    return insert


def tray(
    scene,
    name: str,
    size: Point3,
    position,
    *,
    yaw: float = 0.0,
    seat: float = 0.018,
    grips: bool = True,
    detail: str | None = None,
    color: Color = TRAY_STEEL,
    insert_color: Color = FOAM,
    model: str | None = None,
    manufacturer: str | None = None,
    **attributes,
) -> Built:
    """A parts tray: a pressed steel tray `size = (length, width, height)`
    standing at `position` — the centre of its underside, a bench top —
    turned by `yaw`, with a foam insert `seat` thick on it. The tray is the
    box the planner checks; the insert is a picture (a set-down is refused
    closer than a few millimetres to a thing the planner sees, and the
    insert is what the part visibly rests on); the frame `<name>/seat` is
    the insert's top centre, where a part sets down. Full detail draws the
    tray and the insert from the shape library and a bent grip on each side
    (`grips`), out of collision, under `<name>/trim/`. Pins one part
    (`tray`) on the group."""
    mode = _prop_detail(detail)
    built = Built(name)
    insert = _riser(scene, built, name, size, position, yaw, seat, color, insert_color)
    lx, ly, h = size
    x, y, z0 = _floor_point(position)
    if mode == "full":
        appearance(scene, name, "tray", (lx, ly, h))
        appearance(scene, insert, "panel", (lx - 2 * _INSERT_INSET, ly - 2 * _INSERT_INSET, seat), tint=True)
        if grips:
            for i, side in enumerate((-1, 1)):
                px, py = _turned(x, y, yaw, 0.0, side * (ly / 2 + 0.006))
                built.obstacles.append(
                    shaped_box(scene, f"{name}/trim/grip{i}", "handle", (0.09, 0.012, 0.045),
                               (px, py, z0 + h - 0.06), quaternion=_yaw_quat(yaw))
                )
    identity = _identity(model, manufacturer, attributes)
    scene.set_part(name, kind="group", category=identity.pop("category", "tray"), **identity)
    return built


def stage(
    scene,
    name: str,
    size: Point3,
    position,
    *,
    yaw: float = 0.0,
    seat: float = 0.018,
    plate: float = 0.016,
    leg: float = 0.012,
    inset: float = 0.03,
    detail: str | None = None,
    color: Color = DARK_STEEL,
    plate_color: Color = (0.12, 0.15, 0.16),
    insert_color: Color = FOAM,
    model: str | None = None,
    manufacturer: str | None = None,
    **attributes,
) -> Built:
    """A presentation stage — the fixture a part is set on under a camera:
    a top plate `plate` thick on four round legs of radius `leg`, `inset`
    in from the corners, the whole `size = (length, width, height)` at
    `position` (its underside centre) turned by `yaw`, with a foam insert
    `seat` thick on the plate. The block collides as one box; in full
    detail it is hidden and the plate and legs are drawn under
    `<name>/trim/`. The frame `<name>/seat` is the insert's top centre.
    Pins one part (`fixture`) on the group."""
    mode = _prop_detail(detail)
    lx, ly, h = size
    if not 0 < plate < h or leg <= 0 or inset <= 0:
        raise ValueError(f"{name}: the plate must be thinner than the stage and the legs real")
    built = Built(name)
    insert = _riser(scene, built, name, size, position, yaw, seat, color, insert_color)
    x, y, z0 = _floor_point(position)
    if mode == "full":
        scene.set_obstacle_visible(name, False)
        q = _yaw_quat(yaw)
        built.obstacles.append(
            shaped_box(scene, f"{name}/trim/top", "panel", (lx, ly, plate), (x, y, z0 + h - plate / 2),
                       quaternion=q, color=plate_color)
        )
        for i, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
            px, py = _turned(x, y, yaw, sx * (lx / 2 - inset), sy * (ly / 2 - inset))
            _trim_cylinder(scene, built, f"{name}/trim/leg{i}", leg, h - plate, (px, py, z0 + (h - plate) / 2),
                           None, TRAY_STEEL, finish=_TUBE_STEEL)
        appearance(scene, insert, "panel", (lx - 2 * _INSERT_INSET, ly - 2 * _INSERT_INSET, seat), tint=True)
    identity = _identity(model, manufacturer, attributes)
    scene.set_part(name, kind="group", category=identity.pop("category", "fixture"), **identity)
    return built


def carton(
    scene,
    name: str,
    size: Point3,
    position,
    *,
    yaw: float = 0.0,
    color: Color = CARDBOARD,
    mass_kg: float | None = None,
    model: str | None = None,
    manufacturer: str | None = None,
    detail: str | None = None,
    **attributes,
) -> str:
    """A shipping carton `size = (length, width, height)` standing at
    `position` — the centre of its bottom face — turned by `yaw`: one
    obstacle, so it attaches, tracks and saves as one thing, drawn in full
    detail as the library's folded, taped and labelled box. Pins one part
    (`workpiece`), its model the RSC size in millimetres unless given, with
    `mass_kg` when known — what a payload check reads. Stock that is only
    scenery: `scene.remove_part(name)` after. Returns the name."""
    mode = _prop_detail(detail)
    lx, ly, h = size
    if min(size) <= 0:
        raise ValueError(f"{name}: a carton needs positive sides, not {size}")
    x, y, z0 = _floor_point(position)
    made = scene.add_box(name, size=(lx, ly, h), position=(x, y, z0 + h / 2), quaternion=_yaw_quat(yaw), color=color)
    if mode == "full":
        appearance(scene, made, "carton", (lx, ly, h))
    else:
        _finish(scene, made, _KRAFT)
    rsc = f"RSC-{round(lx * 1000)}x{round(ly * 1000)}x{round(h * 1000)}"
    identity = _identity(model or rsc, manufacturer, attributes)
    if mass_kg is not None:
        identity["mass_kg"] = mass_kg
    scene.set_part(made, kind="obstacle", category=identity.pop("category", "workpiece"), **identity)
    return made


# The tote sleeve is drawn this much (of each side) past the boxes it
# wraps: its skin then stands just outside their faces and its ribs stand
# proud of that, whatever the bin's size (the sleeve's depths are fractions
# of the side — see botrail-assets workshop-shapes `tote`).
_TOTE_OVERHANG = 0.015
# The sleeves a bin can wear (library shapes, open inside and below).
_BIN_SLEEVES = ("tote", "orikon")


def bin(
    scene,
    name: str,
    size: Optional[Point3] = None,
    position=(0.0, 0.0),
    *,
    catalog: Optional["CatalogRef"] = None,
    wall: float | tuple[float, float] | None = None,
    floor: Optional[float] = None,
    yaw: float = 0.0,
    detail: str | None = None,
    color: Color | None = None,
    sleeve: str | None = None,
    mass_kg: float | None = None,
    model: str | None = None,
    manufacturer: str | None = None,
    **attributes,
) -> Built:
    """A small-load container — a KLT, a tote, a folding container: `size = (length, width,
    height)` outside, standing at `position` (the centre of its underside;
    a bench top) turned by `yaw`. Four walls `wall` thick (one figure, or
    `(across the length, across the width)`) stand under `<name>/wall0..3`
    with the floor `floor` thick between them as `<name>/floor`, every one
    a box the planner and the engine see — a thing set down inside lands
    on the floor and stops at a wall — and the frame `<name>/floor` is the
    floor's top centre, where a part sets down. Pinned as one part (`bin`)
    on the group, so a physics bake keeps the five boxes one rigid unit
    that rests, slides and is carried whole; `mass_kg` is what that unit
    weighs. Full detail draws the library's sleeve round the boxes under
    `<name>/trim/`, out of collision, in the bin's colour: `sleeve` names
    it — "tote" (a KLT's ribs, stacking rim, grips and card pocket, the
    default) or "orikon" (a folding container's walls with their hinge
    bead, rib frame and hand holes) — or the pack does.

    With `catalog=` — a bin spec pack such as `botrail/bin/klt-vda4500` — a
    container you can order: `size` (or `length_mm` / `width_mm` /
    `height_mm`) is matched against the sizes sold and a combination nobody
    sells is refused, the walls and floor are as thick as the pack's inside
    dimensions say, and the BOM row carries the type number and the mass."""
    spec = None
    params: dict = {}
    part_number = None
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("bin")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        size = _sized_box(spec, params, size, ("length_mm", "width_mm", "height_mm"))
        part_number = spec.part_number("bin", **params)  # refuses a combination nobody sells
        inner = (spec.rule("inner_mm") or {}).get(part_number)
        if inner is not None:
            il, iw, ih = (float(v) / 1000.0 for v in inner)
            wall = wall if wall is not None else ((size[0] - il) / 2, (size[1] - iw) / 2)
            floor = floor if floor is not None else size[2] - ih
        manufacturer = manufacturer or spec.manufacturer
        albedo = (spec.manifest.get("specs") or {}).get("albedo_rgb")
        if color is None and isinstance(albedo, (list, tuple)) and len(albedo) == 3:
            color = (float(albedo[0]), float(albedo[1]), float(albedo[2]))
        sleeve = sleeve or (spec.manifest.get("specs") or {}).get("sleeve")
    sleeve = sleeve or "tote"
    if sleeve not in _BIN_SLEEVES:
        raise ValueError(f"{name}: sleeve must be one of {', '.join(_BIN_SLEEVES)}, not {sleeve!r}")
    mode = _prop_detail(detail)
    if size is None:
        raise ValueError("bin: size is required without a catalog")
    lx, ly, h = (float(v) for v in size)
    color = KLT_BLUE if color is None else color
    wall = 0.012 if wall is None else wall
    wx, wy = (float(wall[0]), float(wall[1])) if isinstance(wall, (tuple, list)) else (float(wall), float(wall))
    floor = 0.012 if floor is None else float(floor)
    if min(lx, ly, h) <= 0 or not (0 < wx < lx / 2 and 0 < wy < ly / 2 and 0 < floor < h):
        raise ValueError(f"{name}: a bin needs positive sides, walls thinner than half a side and a floor "
                         f"lower than its height, not {size} / walls {wx * 1e3:.0f}x{wy * 1e3:.0f} mm / floor {floor * 1e3:.0f} mm")

    x, y, z0 = _floor_point(position)
    q = _yaw_quat(yaw)
    built = Built(name)
    made = scene.add_box(f"{name}/floor", size=(lx - 2 * wx, ly - 2 * wy, floor),
                         position=(x, y, z0 + floor / 2), quaternion=q, color=color)
    scene.set_obstacle_material(made, finish="plastic")
    built.obstacles.append(made)
    # The end walls span the width; the side walls stand between them.
    ends = [(-(lx - wx) / 2, 0.0, wx, ly), ((lx - wx) / 2, 0.0, wx, ly)]
    sides = [(0.0, -(ly - wy) / 2, lx - 2 * wx, wy), (0.0, (ly - wy) / 2, lx - 2 * wx, wy)]
    for k, (dx, dy, sx, sy) in enumerate(ends + sides):
        px, py = _turned(x, y, yaw, dx, dy)
        made = scene.add_box(f"{name}/wall{k}", size=(sx, sy, h), position=(px, py, z0 + h / 2), quaternion=q, color=color)
        scene.set_obstacle_material(made, finish="plastic")
        built.obstacles.append(made)
    scene.add_frame(f"{name}/floor", position=(x, y, z0 + floor), quaternion=q)
    built.frames.append(f"{name}/floor")
    if mode == "full":
        g = 1.0 + 2.0 * _TOTE_OVERHANG
        built.obstacles.append(
            shaped_box(scene, f"{name}/trim/sleeve", sleeve, (lx * g, ly * g, h), (x, y, z0 + h / 2),
                       quaternion=q, color=color)
        )

    if spec is None:
        identity = _identity(model or f"BIN-{round(lx * 1000)}x{round(ly * 1000)}x{round(h * 1000)}", manufacturer, attributes)
        if mass_kg is not None:
            identity["mass_kg"] = mass_kg
        scene.set_part(name, kind="group", category=identity.pop("category", "bin"), **identity)
        return built
    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    weighed = mass_kg if mass_kg is not None else spec.mass_kg("bin", **params)
    scene.set_part(
        name, kind="group", category=spec.category("bin", "bin"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or part_number, description=spec.name,
        **{**recorded, **_kg(weighed), **attributes},
    )
    return built


def _rpy_quat(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """URDF `rpy` (fixed-axis X, then Y, then Z) as a quaternion (x, y, z, w)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _urdf_origin(element) -> tuple[Point3, tuple[float, float, float, float]]:
    if element is None:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)
    xyz = tuple(float(v) for v in (element.get("xyz") or "0 0 0").split())
    rpy = tuple(float(v) for v in (element.get("rpy") or "0 0 0").split())
    return xyz, _rpy_quat(*rpy)


def _prop_model(directory: Path, manifest: dict, pid: str):
    """The one visual mesh a rigid catalog model draws with: its file (kept
    lexical — a hub snapshot's files are symlinks to extension-less blobs),
    its scale, and its pose in the model's root frame (the fixed joints down
    to its link and the visual's own origin, composed)."""
    import os
    import xml.etree.ElementTree as ET

    rel = (manifest.get("assets") or {}).get("urdf")
    if not rel:
        raise ValueError(f"{pid}: the package ships no model (assets.urdf) to place")
    urdf = directory / rel
    root = ET.parse(urdf).getroot()
    for joint in root.findall("joint"):
        if joint.get("type") != "fixed":
            raise ValueError(f"{pid}: a prop is one rigid body — joint {joint.get('name')!r} moves ({joint.get('type')})")
    meshes = [
        (link.get("name"), visual, mesh)
        for link in root.findall("link")
        for visual in link.findall("visual")
        if (mesh := visual.find("geometry/mesh")) is not None
    ]
    if len(meshes) != 1:
        raise ValueError(f"{pid}: a prop draws with one mesh — the model has {len(meshes)} visual meshes")
    link, visual, mesh = meshes[0]
    parent_of = {j.find("child").get("link"): j for j in root.findall("joint")}
    position, quaternion = _urdf_origin(visual.find("origin"))
    while link in parent_of:
        joint = parent_of[link]
        offset, turn = _urdf_origin(joint.find("origin"))
        moved = _rotate(turn, position)
        position = (offset[0] + moved[0], offset[1] + moved[1], offset[2] + moved[2])
        quaternion = _mul_quat(turn, quaternion)
        link = joint.find("parent").get("link")
    path = Path(os.path.normpath(urdf.parent / mesh.get("filename")))
    scale = tuple(float(v) for v in mesh.get("scale").split()) if mesh.get("scale") else None
    return path, scale, position, quaternion


# The library's roll cage is drawn 1.70 tall with its deck's top at 0.243
# (150 mm casters under a 40 mm frame): a cage the cell builds without a
# pack keeps that proportion, so the picture's deck is the one it collides on.
_CAGE_DECK_FRACTION = 0.243 / 1.70
_CAGE_FRAME = 0.03


def roll_container(
    scene,
    name: str,
    size: Optional[Point3] = None,
    position=(0.0, 0.0),
    *,
    catalog: Optional["CatalogRef"] = None,
    yaw: float = 0.0,
    detail: str | None = None,
    color: Color | None = None,
    mass_kg: float | None = None,
    model: str | None = None,
    manufacturer: str | None = None,
    **attributes,
) -> Built:
    """A roll cage — the two-sided roll box pallet (カゴ台車) cartons are
    loaded into by hand: `size = (width, depth, height)` outside, standing
    at `position` (the floor point under its centre) turned by `yaw`. Its
    two long faces (along x, the width) are open; a mesh frame stands at
    each end. What collides: the base `<name>/base` from the floor to the
    deck's top (casters and frame as one block) and the two end frames
    `<name>/side0` / `<name>/side1`, thin slabs up to the full height. The
    frame `<name>/deck` is the deck's top centre — where the first layer
    sets down. Pinned as one part (`vehicle.cart`) on the group. Full detail
    hides the boxes inside the library's zinc-plated cage (`<name>/trim/cage`).

    With `catalog=` — a roll-cage spec pack such as
    `makitech/roll-box-pallet/mrc-s` — a cart you can order: `size` (or
    `width_mm` / `depth_mm`) is matched against the sizes sold and a size
    nobody sells is refused, the deck's height comes from the pack, and the
    BOM row carries the type number, the mass and the load. Without one the
    deck is at the library cage's proportion (0.243 of a 1.70 cage)."""
    spec = None
    params: dict = {}
    part_number = None
    deck = None
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("roll_container")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        size = _sized_box(spec, params, size, ("width_mm", "depth_mm", "height_mm"))
        part_number = spec.part_number("cart", **params)  # refuses a combination nobody sells
        deck_mm = (spec.manifest.get("specs") or {}).get("deck_height_mm")
        deck = float(deck_mm) / 1000.0 if deck_mm is not None else None
        manufacturer = manufacturer or spec.manufacturer
        albedo = (spec.manifest.get("specs") or {}).get("albedo_rgb")
        if color is None and isinstance(albedo, (list, tuple)) and len(albedo) == 3:
            color = (float(albedo[0]), float(albedo[1]), float(albedo[2]))
    mode = _prop_detail(detail)
    if size is None:
        raise ValueError("roll_container: size is required without a catalog")
    w, d, h = (float(v) for v in size)
    deck = h * _CAGE_DECK_FRACTION if deck is None else deck
    if min(w, d, h) <= 0 or not 0 < deck < h or w <= 2 * _CAGE_FRAME:
        raise ValueError(f"{name}: a roll cage needs positive sides wider than its end frames and a deck below "
                         f"its top, not {size} / deck {deck * 1e3:.0f} mm")
    color = ZINC if color is None else color

    x, y, z0 = _floor_point(position)
    q = _yaw_quat(yaw)
    built = Built(name)
    made = scene.add_box(f"{name}/base", size=(w, d, deck), position=(x, y, z0 + deck / 2), quaternion=q, color=color)
    built.obstacles.append(made)
    for k, side in enumerate((-1.0, 1.0)):
        px, py = _turned(x, y, yaw, side * (w - _CAGE_FRAME) / 2, 0.0)
        made = scene.add_box(f"{name}/side{k}", size=(_CAGE_FRAME, d, h - deck), position=(px, py, z0 + (deck + h) / 2),
                             quaternion=q, color=color)
        built.obstacles.append(made)
    for made in built.obstacles:
        _finish(scene, made, _TUBE_STEEL)
    scene.add_frame(f"{name}/deck", position=(x, y, z0 + deck), quaternion=q)
    built.frames.append(f"{name}/deck")
    if mode == "full":
        for made in built.obstacles:
            scene.set_obstacle_visible(made, False)
        built.obstacles.append(shaped_box(scene, f"{name}/trim/cage", "roll_cage", (w, d, h), (x, y, z0 + h / 2), quaternion=q))

    if spec is None:
        identity = _identity(model or f"CART-{round(w * 1000)}x{round(d * 1000)}x{round(h * 1000)}", manufacturer, attributes)
        if mass_kg is not None:
            identity["mass_kg"] = mass_kg
        scene.set_part(name, kind="group", category=identity.pop("category", "vehicle.cart"), **identity)
        return built
    recorded = {key: str(_plain(value)) for key, value in {**params, **spec.specs()}.items()}
    weighed = mass_kg if mass_kg is not None else spec.mass_kg("cart", **params)
    scene.set_part(
        name, kind="group", category=spec.category("cart", "vehicle.cart"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer,
        model=model or part_number, description=spec.name,
        **{**recorded, **_kg(weighed), **attributes},
    )
    return built



# A goods-to-person rack stands on 40 mm uprights; its base frame — what a
# drive unit lifts it by — and the frame round its top are 60 mm deep. An
# open rack's deck is the frame and plate with a pressed tray on them.
_MOBILE_UPRIGHT = 0.04
_MOBILE_BAND = 0.06
_MOBILE_DECK = 0.085
_MOBILE_TRAY = 0.045
POD_YELLOW: Color = (0.36, 0.46, 0.0)
_POD_SILVER: Color = (0.62, 0.64, 0.67)
_POD_TUBE: _Finish = (0.35, 0.42)       # a pod's frame: brushed, not chrome
_RACK_TRAY: Color = (0.20, 0.22, 0.23)  # the grey polypropylene tray on a case rack's deck


def mobile_rack(
    scene,
    name: str,
    size: Point3,
    position=(0.0, 0.0),
    *,
    clearance: float = 0.40,
    style: str = "bins",
    lift: float = 0.0,
    yaw: float = 0.0,
    collide: bool = True,
    detail: str | None = None,
    color: Color | None = None,
    model: str | None = None,
    manufacturer: str | None = None,
    **attributes,
) -> Built:
    """A rack a drive unit carries — the shelf of a goods-to-person (GTP)
    system: `size = (width, depth, height)` on four corner uprights, standing
    at `position` (the floor point under its centre) turned by `yaw`, its
    underside `clearance` above the floor — the room a drive unit drives into
    to lift it. `lift` raises the whole rack that far: one a drive unit
    carries, its feet off the floor.

    `style="bins"` is the inventory pod: the storage from the base frame to
    the top collides as one block (`<name>/storage`) and is drawn as the
    library's fabric bins on all four faces. `style="open"` is a case rack:
    a deck with a tray on it (`<name>/deck`), a rail round the top of three
    sides (`<name>/rail_*`) and the face at +x open — what stands on the deck
    comes out that way; the frame `<name>/deck` is the tray's top centre,
    where a load sits. The uprights (`<name>/upright0..3`) collide in both,
    floor to top.

    Full detail draws the base frame and the top frame (or the deck's frame,
    plate and tray, and a mid rail), out of collision under `<name>/trim/`; `collide=False` takes the whole rack
    out of collision (a field of pods nothing drives past). Pins one part
    (`structure.rack`) on the group."""
    if style not in ("bins", "open"):
        raise ValueError(f"{name}: style must be 'bins' or 'open', not {style!r}")
    mode = _prop_detail(detail)
    w, d, h = (float(v) for v in size)
    u, band = _MOBILE_UPRIGHT, _MOBILE_BAND
    floor = clearance + (band if style == "bins" else _MOBILE_DECK)
    if min(w, d) <= 2 * u or clearance < 0 or lift < 0 or h <= floor + band:
        raise ValueError(f"{name}: a mobile rack needs sides wider than two uprights and its top above the base, "
                         f"not {size} with clearance {clearance}")
    x, y, z0 = _floor_point(position)
    z0 += lift
    q = _yaw_quat(yaw)
    frame = color if color is not None else (_POD_SILVER if style == "bins" else DARK_STEEL)
    tube = _POD_TUBE if style == "bins" else _TUBE_STEEL
    built = Built(name)

    def box(tag, dims, local, z, colour, *, trim=False, finish=None):
        finish = tube if finish is None else finish
        px, py = _turned(x, y, yaw, local[0], local[1])
        if trim:
            return _trim(scene, built, f"{name}/trim/{tag}", dims, (px, py, z0 + z), q, colour, finish=finish)
        made = scene.add_box(f"{name}/{tag}", size=dims, position=(px, py, z0 + z), quaternion=q, color=colour)
        _finish(scene, made, finish)
        built.obstacles.append(made)
        return made

    for i, (sx, sy) in enumerate(((-1, -1), (1, -1), (1, 1), (-1, 1))):
        box(f"upright{i}", (u, u, h), (sx * (w - u) / 2, sy * (d - u) / 2), h / 2, frame)
    if style == "bins":
        made = box("storage", (w, d, h - clearance), (0.0, 0.0), (clearance + h) / 2, POD_YELLOW, finish=_PAINT)
    else:
        made = box("deck", (w, d, _MOBILE_DECK), (0.0, 0.0), clearance + _MOBILE_DECK / 2, DARK_STEEL)
        rail = h - 0.01 - u / 2
        box("rail_back", (u, d - 2 * u, u), (-(w - u) / 2, 0.0), rail, frame)
        for k, side in enumerate((-1.0, 1.0)):
            box(f"rail_side{k}", (w - 2 * u, u, u), (0.0, side * (d - u) / 2), rail, frame)
        scene.add_frame(f"{name}/deck", position=(x, y, z0 + floor), quaternion=q)
        built.frames.append(f"{name}/deck")
    if mode == "full":
        scene.set_obstacle_visible(made, False)
        base = DARK_STEEL if style == "open" else (0.037, 0.040, 0.045)
        # the band a drive unit lifts by (an open rack's deck frame); what is
        # under it — the plate it docks against — the drive unit and the floor hide
        for k, side in enumerate((-1.0, 1.0)):
            box(f"band_x{k}", (w - 2 * u, 0.05, band), (0.0, side * (d / 2 - 0.025)), clearance + band / 2, base, trim=True)
            box(f"band_y{k}", (0.05, d - 2 * u, band), (side * (w / 2 - 0.025), 0.0), clearance + band / 2, base, trim=True)
        if style == "bins":
            top = band
            for k, side in enumerate((-1.0, 1.0)):
                box(f"top_x{k}", (w, u, top), (0.0, side * (d - u) / 2), h - top / 2, frame, trim=True)
                box(f"top_y{k}", (u, d, top), (side * (w - u) / 2, 0.0), h - top / 2, frame, trim=True)
            px, py = _turned(x, y, yaw, 0.0, 0.0)
            built.obstacles.append(
                shaped_box(scene, f"{name}/trim/bins", "pod", (w - 0.044, d - 0.044, h - top - floor),
                           (px, py, z0 + (floor + h - top) / 2), quaternion=q)
            )
        else:
            plate = clearance + band
            box("plate", (w - 2 * u, d - 2 * u, 0.008), (0.0, 0.0), plate + 0.004, base, trim=True)
            # the tray: a moulded floor inside a low rim
            tl, td, rim = w - 0.06, d - 0.06, 0.008
            tray0 = floor - _MOBILE_TRAY
            box("tray", (tl, td, 0.01), (0.0, 0.0), tray0 + 0.005, _RACK_TRAY, trim=True, finish=_PLASTIC)
            for k, side in enumerate((-1.0, 1.0)):
                box(f"tray_x{k}", (tl, rim, _MOBILE_TRAY), (0.0, side * (td - rim) / 2), floor - _MOBILE_TRAY / 2,
                    _RACK_TRAY, trim=True, finish=_PLASTIC)
                box(f"tray_y{k}", (rim, td - 2 * rim, _MOBILE_TRAY), (side * (tl - rim) / 2, 0.0), floor - _MOBILE_TRAY / 2,
                    _RACK_TRAY, trim=True, finish=_PLASTIC)
            mid = (floor + h - 0.01 - u / 2) / 2
            box("mid_back", (0.03, d - 2 * u, 0.03), (-(w / 2 - u / 2), 0.0), mid, frame, trim=True)
            for k, side in enumerate((-1.0, 1.0)):
                box(f"mid_side{k}", (w - 2 * u, 0.03, 0.03), (0.0, side * (d / 2 - u / 2)), mid, frame, trim=True)
    if not collide:
        for made in built.obstacles:
            scene.set_obstacle_enabled(made, False)
    identity = _identity(model or f"GTP-RACK-{round(w * 1000)}x{round(d * 1000)}x{round(h * 1000)}", manufacturer,
                         attributes)
    scene.set_part(name, kind="group", category=identity.pop("category", "structure.rack"), **identity)
    return built

def prop(
    scene,
    name: str,
    position,
    *,
    catalog: "CatalogRef",
    yaw: float = 0.0,
    dynamic: bool = True,
    mass_kg: float | None = None,
    friction: float | None = None,
    color: Optional[Color] = None,
    **attributes,
) -> str:
    """A catalog object — a scanned mug, a cracker box, a clamp — standing
    at `position` (x, y[, the z of the face it stands on]) turned by `yaw`:
    the package's model as one obstacle, drawn as it ships (its textures
    included) and colliding as the convex decomposition of that mesh, a
    dynamic body of the pack's mass (`mass_kg` overrides) under physics
    (`dynamic=False` for scenery). The model's frame need not sit in its
    footprint — a scan's origin is wherever the scanner put it: the mesh is
    placed so the middle of its footprint lands on (x, y) and its underside
    on the face. `catalog` is a catalog id, an `(id, revision)` pair or a
    package directory (a local build).

    Pins one part (the catalog id and revision, the pack's category, name
    and maker, the mass) and colours the obstacle with the pack's
    `albedo_rgb` unless `color` is given — the flat colour the consumers
    that draw no texture use (the rollout's colour pictures, a USD
    without materials); the studio keeps the texture. Returns the name."""
    from ._spec import package

    directory, manifest, revision = package(catalog)
    pid = str(manifest.get("id", directory))
    mesh, scale, offset, turn = _prop_model(directory, manifest, pid)
    specs = manifest.get("specs") or {}
    if color is None and specs.get("albedo_rgb") is not None:
        color = tuple(float(v) for v in specs["albedo_rgb"][:3])
    made = scene.add_mesh(name, str(mesh), position=offset, scale=scale, quaternion=turn, color=color)
    # The footprint in the model's root frame (Z up): where the mesh stands
    # with the root at the origin.
    (lo, hi) = scene.obstacle_bounds(made)
    centre = (-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2])
    x, y, z0 = _floor_point(position)
    q = _yaw_quat(yaw)
    moved = _rotate(q, (centre[0] + offset[0], centre[1] + offset[1], centre[2] + offset[2]))
    scene.set_obstacle_pose(made, (x + moved[0], y + moved[1], z0 + moved[2]), _mul_quat(q, turn))
    mass = mass_kg if mass_kg is not None else specs.get("mass_kg")
    physics: dict = {"dynamic": dynamic}
    if mass is not None:
        physics["mass"] = float(mass)
    if friction is not None:
        physics["friction"] = friction
    scene.set_physics(made, **physics)
    maker = manifest.get("manufacturer") or {}
    identity = dict(attributes)
    identity.setdefault("model", manifest.get("name") or pid)
    if isinstance(maker, dict) and maker.get("name"):
        identity.setdefault("manufacturer", maker["name"])
    if mass is not None:
        identity.setdefault("mass_kg", float(mass))
    category = identity.pop("category", manifest.get("category") or "workpiece")
    scene.set_part(made, kind="obstacle", category=category, catalog=(pid, revision), **identity)
    return made


def simready(
    scene,
    name: str,
    position,
    ref,
    *,
    yaw: float = 0.0,
    dynamic: bool = False,
    mass_kg: float | None = None,
    friction: float | None = None,
    category: str = "prop",
    **attributes,
) -> str:
    """A SimReady Central asset — a cardboard box, a crate, a drum, a cart —
    standing at `position` (x, y[, the z of the face it stands on]) turned
    by `yaw`: the package's stage as obstacles under `name/` (one per
    visible prim, drawn as it ships — textures and MDL included — and
    colliding as each prim's convex decomposition; doors and drawers that
    are joints in the package stay as authored), placed so the middle of
    its footprint lands on (x, y) and its underside on the face. The
    package's own frames (an empty `Grasp` scope, a mount point) move with
    it. `ref` is what :func:`botrail.simready.fetch` takes: the library's
    URL at its commit, a `(repo, asset, commit)` triple, or a package
    folder on disk.

    Physics: `dynamic=True` makes every obstacle a dynamic body; the mass
    and the friction are what the package authored (`PhysicsMassAPI` and
    the bound physics material, read by `load_usd`) unless `mass_kg` or
    `friction` is given — the mass shared evenly when the asset is several
    prims. One part is
    pinned on the group (`category`, the publisher as the maker, the asset
    name as the model, `source` = the URL at its commit, `license`, and the
    mass as `mass_kg` when it is known), so the BOM names where the thing
    came from. SimReady assets are not catalog products: there is no part
    number to order, and nothing the cell verifies should be frozen in one.
    Returns `name`."""
    from . import simready as _simready

    package = _simready.fetch(ref)
    # A prop's doors and drawers are joints (a kitchen cabinet, a
    # microwave): they come in shut, as the package authored them.
    names = scene.load_usd(package.root, prefix=name, articulated="scenery")
    if not names:
        raise ValueError(f"{name}: {package.root} has no visible geometry to place")
    lo = [math.inf] * 3
    hi = [-math.inf] * 3
    for made in names:
        a, b = scene.obstacle_bounds(made)
        lo = [min(lo[i], a[i]) for i in range(3)]
        hi = [max(hi[i], b[i]) for i in range(3)]
    centre = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2])
    x, y, z0 = _floor_point(position)
    q = _yaw_quat(yaw)

    def placed(pos, quat):
        moved = _rotate(q, (pos[0] - centre[0], pos[1] - centre[1], pos[2] - centre[2]))
        return (x + moved[0], y + moved[1], z0 + moved[2]), _mul_quat(q, quat)

    for made in names:
        pos, quat = scene.obstacle_pose(made)
        scene.set_obstacle_pose(made, *placed(pos, quat))
    for frame in [f for f in scene.frames if _under(f, name)]:
        pos, quat = scene.frame(frame)
        scene.remove_frame(frame)
        scene.add_frame(frame, *placed(pos, quat))

    for made in names:
        physics: dict = {"dynamic": dynamic}
        if friction is not None:
            physics["friction"] = friction
        if mass_kg is not None:
            physics["mass"] = float(mass_kg) / len(names)
        scene.set_physics(made, **physics)
    masses = [(scene.obstacle_physics(made) or {}).get("mass") for made in names]
    total = sum(masses) if all(m is not None for m in masses) else None

    identity = dict(attributes)
    identity.setdefault("model", package.asset)
    if package.publisher:
        identity.setdefault("manufacturer", package.publisher)
    identity.setdefault("source", package.source)
    if package.license:
        identity.setdefault("license", package.license)
    if total is not None:
        identity.setdefault("mass_kg", float(total))
    if isinstance(ref, _simready.Hit):
        # What the library knows about the thing beyond the package: its
        # Wikidata class and code, the words it was found by.
        for key, value in (("label", ref.label), ("qcode", ref.qcode), ("caption", ref.caption)):
            if value:
                identity.setdefault(key, value)
    scene.set_part(name, kind="group", category=category, **identity)
    return name


def unit_load(
    scene,
    name: str,
    position,
    *,
    yaw: float = 0.0,
    pallet: Point3 = (1.2, 0.8, 0.144),
    height: float = 0.9,
    collide: bool = True,
    detail: str | None = None,
) -> Built:
    """Stock on a pallet: `pallet = (length, width, height)` at `position`
    (the floor point under its centre) turned by `yaw`, a load `height`
    tall on it. Two envelopes are what the aisle check meets — the pallet's
    and the load's, both hidden in full detail; `collide=False` for stock on
    a level nothing drives past. Full detail draws the timber, the courses
    of cartons with their tape, a stretch-film skin and a label with its
    barcode on each long side, all out of collision and inside the
    envelope; the courses and the lot's colour follow from `name`, so a
    replay draws the same stock. Stock is not a purchase: nothing is
    pinned."""
    mode = _prop_detail(detail)
    plx, ply, plh = pallet
    if min(pallet) <= 0 or height <= 0:
        raise ValueError(f"{name}: needs a positive pallet and load height")
    x, y, z0 = _floor_point(position)
    q = _yaw_quat(yaw)
    built = Built(name)
    slab = scene.add_box(f"{name}/pallet", size=(plx, ply, plh), position=(x, y, z0 + plh / 2), quaternion=q, color=WOOD)
    stack = scene.add_box(f"{name}/load", size=(plx - 0.04, ply - 0.04, height),
                          position=(x, y, z0 + plh + height / 2), quaternion=q, color=STRETCH_FILM)
    for envelope in (slab, stack):
        scene.set_obstacle_enabled(envelope, collide)
        built.obstacles.append(envelope)
    if mode != "full":
        return built
    for envelope in (slab, stack):
        scene.set_obstacle_visible(envelope, False)
    for piece in _pallet_boards(scene, f"{name}/visual/timber", x, y, z0, pallet, yaw, _TIMBER):
        scene.set_obstacle_enabled(piece, False)
        scene.set_obstacle_material(piece, metalness=0.0, roughness=0.92)
        built.obstacles.append(piece)
    seed = sum(name.encode("utf-8"))
    courses = max(2, round(height / 0.28))
    lx, ly = plx - 0.04, ply - 0.04
    course_h = height / courses

    def piece(tag: str, size: Point3, local: Point3, color: Color, roughness: float = 0.8, opacity: float = 1.0) -> None:
        px, py = _turned(x, y, yaw, local[0], local[1])
        made = scene.add_box(f"{name}/visual/{tag}", size=size, position=(px, py, z0 + plh + local[2]), quaternion=q,
                             color=color)
        scene.set_obstacle_enabled(made, False)
        scene.set_obstacle_material(made, metalness=0.0, roughness=roughness, opacity=opacity)
        built.obstacles.append(made)

    # A pallet is one batch: the board varies subtly within it, not a
    # checkerboard of unrelated colours; different lots have different
    # case formats.
    nx, ny = 2, (3 if seed % 3 == 1 else 2)
    base = LABEL_PAPER if seed % 5 == 0 else _CARDBOARD_LOTS[seed % len(_CARDBOARD_LOTS)]
    for course in range(courses):
        for ix in range(nx):
            for iy in range(ny):
                shade = 0.98 + 0.01 * ((seed + course + ix + iy) % 5)
                color = (base[0] * shade, base[1] * shade, base[2] * shade)
                px, py = (ix + 0.5) * lx / nx - lx / 2, (iy + 0.5) * ly / ny - ly / 2
                tape_depth = 0.002 if course == courses - 1 else 0.0
                piece(f"case{course}{ix}{iy}", (lx / nx - 0.009, ly / ny - 0.009, course_h - tape_depth),
                      (px, py, (course + 0.5) * course_h - tape_depth / 2), color, roughness=0.95)
                if course == courses - 1:
                    piece(f"tape{ix}{iy}", (0.045, ly / ny - 0.012, 0.002), (px, py, height - 0.001), PACKING_TAPE,
                          roughness=0.5)
    # A thin film skin on four sides: low opacity lets the case joints show.
    for edge in (-1, 1):
        piece(f"film_x{edge}", (0.001, ly - 0.002, height - 0.014), (edge * (lx / 2 - 0.001), 0.0, height / 2),
              STRETCH_FILM, roughness=0.26, opacity=0.10)
        piece(f"film_y{edge}", (lx - 0.002, 0.001, height - 0.014), (0.0, edge * (ly / 2 - 0.001), height / 2),
              STRETCH_FILM, roughness=0.26, opacity=0.10)
    # A shipping label on each long side, with a restrained barcode.
    for edge in (-1, 1):
        face = edge * (lx / 2 - 0.001)
        piece(f"label{edge}", (0.0006, 0.23, 0.16), (face, 0.12, height * 0.62), LABEL_PAPER)
        for k, width in enumerate((0.006, 0.012, 0.005, 0.009, 0.014, 0.006)):
            piece(f"barcode{edge}_{k}", (0.0004, width, 0.065),
                  (face + edge * 0.0005, 0.047 + k * 0.027, height * 0.62 - 0.025), _BARCODE_INK)
    return built


def marking(
    scene,
    name: str,
    *,
    rect: tuple[float, float, float, float] | None = None,
    line: tuple[Point2, Point2] | None = None,
    dash: tuple[float, float] | None = None,
    width: float = 0.08,
    color: Color = LINE_YELLOW,
    floor: float = 0.0,
    thickness: float = 0.003,
) -> Built:
    """Paint on the floor. `rect = (x0, y0, x1, y1)` outlines an area with
    four strips `<name>/0` … `<name>/3`; `line = ((ax, ay), (bx, by))` is
    one stripe `<name>`, or the dashes `<name>/0` … with `dash = (on, off)`.
    Each is `width` wide and `thickness` thick, lying on `floor` (a slab's
    top). Out of collision and under the layout sheet's `ground_z`, so the
    drawing shows them on its ground layer and nothing else notices them."""
    if (rect is None) == (line is None):
        raise ValueError(f"{name}: give a rect or a line, not both")
    if width <= 0 or thickness <= 0:
        raise ValueError(f"{name}: a marking needs a positive width and thickness")
    built = Built(name)
    z = floor + thickness / 2

    def strip(tag: str, size: Point3, at: Point3, quaternion=None) -> None:
        made = scene.add_box(tag, size=size, position=at, quaternion=quaternion, color=color)
        scene.set_obstacle_enabled(made, False)
        built.obstacles.append(made)

    if rect is not None:
        x0, y0, x1, y1 = rect
        if x1 <= x0 or y1 <= y0:
            raise ValueError(f"{name}: rect is (x0, y0, x1, y1) with x1 > x0 and y1 > y0")
        strip(f"{name}/0", (x1 - x0, width, thickness), ((x0 + x1) / 2, y0, z))
        strip(f"{name}/1", (x1 - x0, width, thickness), ((x0 + x1) / 2, y1, z))
        strip(f"{name}/2", (width, y1 - y0, thickness), (x0, (y0 + y1) / 2, z))
        strip(f"{name}/3", (width, y1 - y0, thickness), (x1, (y0 + y1) / 2, z))
        return built
    (ax, ay), (bx, by) = line
    length = math.hypot(bx - ax, by - ay)
    if length <= 0:
        raise ValueError(f"{name}: a line needs two different points")
    yaw = math.atan2(by - ay, bx - ax)
    q = _yaw_quat(yaw)
    if dash is None:
        strip(name, (length, width, thickness), ((ax + bx) / 2, (ay + by) / 2, z), q)
        return built
    on, off = dash
    if on <= 0 or off < 0:
        raise ValueError(f"{name}: dash is (on, off) with a positive dash")
    start, i = 0.0, 0
    while start + on <= length + 1e-9:
        cx, cy = _turned(ax, ay, yaw, start + on / 2, 0.0)
        strip(f"{name}/{i}", (on, width, thickness), (cx, cy, z), q)
        start += on + off
        i += 1
    return built


# The postures the shape library draws a person in (botrail-assets
# workshop-shapes `person`, `person_reach`, `person_pick`): the shape, its
# bounds at the height it was drawn at (x the way the figure faces, y its
# left, z up) and their centre from the floor point between its feet. A figure is
# scaled by its own proportions, never stretched to a box.
_PERSON_POSES: dict[str, tuple[str, Point3, Point3]] = {
    "stand": ("person", (0.3859, 0.5344, 1.7407), (0.0564, 0.0, 0.8702)),
    "reach": ("person_reach", (0.5146, 0.5487, 1.7373), (0.1208, 0.0045, 0.8685)),
    "pick": ("person_pick", (0.8349, 0.5581, 1.7319), (0.2778, 0.0411, 0.8658)),
}


def person(
    scene,
    name: str,
    position,
    *,
    height: float = 1.7,
    footprint: Point2 = (0.4, 0.4),
    yaw: float = 0.0,
    color: Color = HI_VIS,
    pose: str = "stand",
    detail: str | None = None,
) -> str:
    """A person, as the safety scenarios need one: a box `footprint` by
    `height` standing at `position` (the floor point between the feet),
    facing `yaw`, in collision — a walk into it is refused, a light curtain
    or a zone reads it, a scenario moves it into the gate. Full detail draws
    the library's figure in it, scaled to `height` by its own proportions:
    `pose` "stand" (at ease), "reach" (handling something before the hips
    with both hands) or "pick" (reaching into a bin at chest height half a
    metre ahead — the arm out of the box, which stays the body). `color` is
    the box's, for what draws no figure (a colour picture, a USD without
    materials). Nothing is pinned. Returns the name."""
    fx, fy = footprint
    if height <= 0 or fx <= 0 or fy <= 0:
        raise ValueError(f"{name}: a person needs a positive height and footprint")
    if pose not in _PERSON_POSES:
        raise ValueError(f"{name}: pose must be one of {', '.join(_PERSON_POSES)}, not {pose!r}")
    mode = _prop_detail(detail)
    x, y, z0 = _floor_point(position)
    made = scene.add_box(name, size=(fx, fy, height), position=(x, y, z0 + height / 2), quaternion=_yaw_quat(yaw),
                         color=color)
    if mode == "full":
        shape, (sx, sy, sz), (cx, cy, cz) = _PERSON_POSES[pose]
        k = height / sz
        appearance(scene, made, shape, (sx * k, sy * k, height), offset=(cx * k, cy * k, cz * k - height / 2))
    return made


def gantry(
    scene,
    name: str,
    span: float,
    height: float,
    position,
    *,
    yaw: float = 0.0,
    section: float = 0.05,
    overhang: float = 0.03,
    color: Color = DARK_STEEL,
    model: str | None = None,
    manufacturer: str | None = None,
    **attributes,
) -> Built:
    """A portal over a station — the beam a camera or a light hangs from:
    two square posts `section` wide, `span` apart along the local X (turned
    by `yaw`) either side of `position` (the floor point between them),
    `height` tall, and the beam across their tops overhanging each post by
    `overhang` — `<name>/post_l`, `<name>/post_r`, `<name>/beam`, all in
    collision. The frame `<name>/beam` is the beam's centre underside, the
    mount. Pins one part (`structure.gantry`) on the group."""
    if span <= 0 or height <= section or section <= 0 or overhang < 0:
        raise ValueError(f"{name}: a gantry needs a positive span and a height above its section")
    x, y, z0 = _floor_point(position)
    q = _yaw_quat(yaw)
    built = Built(name)
    for tag, side in (("post_l", -1), ("post_r", 1)):
        px, py = _turned(x, y, yaw, side * span / 2, 0.0)
        built.obstacles.append(
            scene.add_box(f"{name}/{tag}", size=(section, section, height), position=(px, py, z0 + height / 2),
                          quaternion=q, color=color)
        )
    built.obstacles.append(
        scene.add_box(f"{name}/beam", size=(span + 2 * overhang, section, section), position=(x, y, z0 + height),
                      quaternion=q, color=color)
    )
    scene.add_frame(f"{name}/beam", position=(x, y, z0 + height - section / 2), quaternion=q)
    built.frames.append(f"{name}/beam")
    identity = _identity(model, manufacturer, attributes)
    scene.set_part(name, kind="group", category=identity.pop("category", "structure.gantry"), **identity)
    return built


def bolt(
    scene,
    name: str,
    *,
    position: Point3,
    thread: Optional[float] = None,
    length: Optional[float] = None,
    head_diameter: Optional[float] = None,
    head_height: Optional[float] = None,
    catalog: Optional["CatalogRef"] = None,
    quaternion=None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    standard: Optional[str] = None,
    property_class: Optional[str] = None,
    mass_kg: Optional[float] = None,
    color: Color = ZINC,
    **attributes,
) -> str:
    """One screw as one obstacle: a shank `thread` wide and `length` long
    with its **tip at the origin** and +Z up the shank, and a cylindrical
    head `head_diameter` × `head_height` on top of it — the envelope a
    bit picks, a feeder presents and a hole receives. Pinned as a
    `fastener` with its figures, so a magazine of the same screw lands on
    the bill as one line with a count. `bt.assembly.Fastener.place` calls
    this with a standard's figures.

    With `catalog=` — the id of a fastener spec pack, or a package
    directory — a screw you can order: the thread, pitch, head and drive
    come from the pack, `length` (metres) and `property_class` are matched
    against what it sells (its defaults when omitted), and the row carries
    the article number and the mass the pack states."""
    thread, length, head_diameter, head_height, identity = _screw(
        "bolt", catalog, thread, length, head_diameter, head_height, model, manufacturer, standard,
        property_class, mass_kg, attributes,
    )
    made = compound(
        scene, name,
        [Cylinder(thread / 2, length), Cylinder(head_diameter / 2, head_height, at=(0.0, 0.0, length))],
        position, quaternion=quaternion, color=color, finish=_MACHINED_METAL, segments=24,
    )
    scene.set_part(made, kind="obstacle", **identity)
    return made


def screws(
    scene,
    name: str,
    qty: int,
    *,
    parent: Optional[str] = None,
    thread: Optional[float] = None,
    length: Optional[float] = None,
    head_diameter: Optional[float] = None,
    head_height: Optional[float] = None,
    catalog: Optional["CatalogRef"] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    standard: Optional[str] = None,
    property_class: Optional[str] = None,
    mass_kg: Optional[float] = None,
    generator: Optional[tuple[str, dict]] = None,
    **attributes,
) -> str:
    """`qty` screws as one line of the bill and **no body in the scene** —
    the screws a cell is built with (the arm's on its plate, a fixture's
    on the table), which nobody picks and nothing collides with. The
    identity is the one [`bolt`][botrail.parts.bolt] gives a screw that
    stands in the scene — the same figures, or the same `catalog=` pack —
    so both merge into one line. An *item* (`set_part(kind="item")`):
    `parent` is the unit it is bought for and leaves with.

    [`bt.assembly.bolt_on`][botrail.assembly.bolt_on] calls this for the
    joint it declares."""
    if qty < 1:
        raise ValueError("screws: qty must be at least 1")
    *_envelope, identity = _screw(
        "screws", catalog, thread, length, head_diameter, head_height, model, manufacturer, standard,
        property_class, mass_kg, attributes,
    )
    return scene.set_part(name, kind="item", parent=parent, qty=int(qty), generator=generator, **identity)


def _screw(what, catalog, thread, length, head_diameter, head_height, model, manufacturer, standard,
           property_class, mass_kg, attributes: dict) -> tuple[float, float, float, float, dict]:
    """A screw's envelope (metres) and the identity it goes on the bill
    with: from the figures given or, with `catalog`, from a fastener pack."""
    attributes = dict(attributes)
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("bolt")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if length is not None and "length_mm" in spec.params():
            params["length_mm"] = spec.choose("length_mm", round(length * 1000.0, 3))
        if property_class is not None and "property_class" in spec.params():
            params["property_class"] = spec.choose("property_class", property_class)
        length = _sized(params, "length_mm", length)
        property_class = property_class or (
            str(params["property_class"]) if "property_class" in params else None
        )
        thread = thread if thread is not None else _mm(spec.dimension_mm("screw", "thread"))
        head_diameter = head_diameter if head_diameter is not None else _mm(spec.dimension_mm("screw", "head_dk"))
        head_height = head_height if head_height is not None else _mm(spec.dimension_mm("screw", "head_k"))
        for key, source in (("pitch_mm", "pitch"), ("drive_s_mm", "drive_s")):
            value = spec.dimension_mm("screw", source)
            if value is not None:
                attributes.setdefault(key, float(value))
        standard = standard or spec.specs().get("head_standard")
        manufacturer = manufacturer or spec.manufacturer
        mass_kg = mass_kg if mass_kg is not None else spec.mass_kg("screw", **params)
        model = model or spec.part_number("screw", **params)
    if None in (thread, length, head_diameter, head_height):
        raise ValueError(f"{what}: thread, length, head_diameter and head_height are needed (or a catalog= that sizes them)")
    if min(thread, length, head_diameter, head_height) <= 0:
        raise ValueError(f"{what}: thread, length, head_diameter and head_height must be positive")
    figures: dict = {
        "thread_mm": round(thread * 1e3, 2),
        "length_mm": round(length * 1e3, 2),
        "head_dk_mm": round(head_diameter * 1e3, 2),
        "head_k_mm": round(head_height * 1e3, 2),
    }
    if standard is not None:
        figures["standard"] = standard
    if property_class is not None:
        figures["property_class"] = property_class
    if spec is None:
        identity = {"category": "fastener",
                    **_identity(model, manufacturer, {**figures, **_kg(mass_kg), **attributes})}
    else:
        identity = {
            "category": spec.category("screw", "fastener"), "catalog": spec.catalog_ref,
            "manufacturer": manufacturer, "model": model, "description": spec.name,
            **figures, **_kg(mass_kg), **attributes,
        }
    return thread, length, head_diameter, head_height, identity


@dataclass
class ScrewFeeder(Built):
    """What `screw_feeder` built, plus what a fastening program addresses:
    the `device` (an indexing source — `start` it for the next screw), the
    `present` lane (a zone sensor over the pick point, on while a screw
    stands there), the `pick` frame at the presented screw's tip (+Z up
    the screw) and the `screws` in the order the feeder hands them out."""

    device: str = ""
    present: str = ""
    pick: str = ""
    screws: list[str] = field(default_factory=list)


def screw_feeder(
    scene,
    name: str,
    position: Point2 | Point3,
    *,
    screws: Union[Sequence[str], int],
    fastener=None,
    yaw: float = 0.0,
    size: Optional[Point3] = None,
    pick: Optional[Point2] = None,
    proud: float = 0.001,
    catalog: Optional["CatalogRef"] = None,
    detail: Optional[str] = None,
    model: Optional[str] = None,
    manufacturer: Optional[str] = None,
    color: Color = DARK_STEEL,
    **attributes,
) -> ScrewFeeder:
    """A screw presenter: a box `size = (length, width, height)` standing
    at `position` (x, y[, the z of its foot]), turned by `yaw`, that hands
    out the `screws` — obstacles made with `bt.parts.bolt` — one at a
    time at a pick point on its top face.

    The feeder is an indexing `Source`: the screws are moved into a
    magazine row inside the body (its parking slots), and each
    `bt.seq.start(<name>)` releases the next one to the pick point,
    standing on its tip `proud` of the top face — so a program that
    names the screw each step takes gets exactly one per request. The
    zone sensor `<name>/present` over the pick point reads while a screw
    stands there (the input a program waits on before picking, and that
    drops when the bit lifts it away). `pick` is the pick point on the top
    face in the body's frame (x along its length, y across), by default
    centred and toward the -Y edge. The frame `<name>/pick` marks the
    presented screw's tip, +Z up the screw.

    Pinned on the device as a `feeder.screw`. A vibratory bowl's mechanics,
    the rail, the escapement are not modelled: supply is a request and a
    place.

    `screws` may also be a count: the feeder then makes that many screws
    itself (`<name>/screw<i>`) from `fastener` — a `bt.assembly.Fastener`,
    or the pack's own thread as an ISO 4762 M<d>×20 when none is given.

    With `catalog=` — the id of a screw-feeder spec pack, or a package
    directory — a presenter you can order: the rail size (`thread_mm`) is
    matched against the ones sold, the body and the pick point come from
    the pack, its `present_s` is what the bill records, and the row
    carries the article number. `detail="full"` (the default with a
    catalog) draws the body from the pack's `feeder` trim where it ships
    one; the box underneath stays the collision."""
    spec = None
    params: dict = {}
    if catalog is not None:
        from ._spec import Spec

        spec = Spec.load(catalog)
        spec.expect_generator("screw_feeder")
        params = {key: spec.default(key) for key in spec.params()}
        for key in [key for key in attributes if key in params]:
            params[key] = spec.choose(key, attributes.pop(key))
        if fastener is not None and "thread_mm" in spec.params():
            params["thread_mm"] = spec.choose("thread_mm", round(float(fastener.thread_mm), 3))
        if size is None:
            size = (
                _mm(spec.dimension_mm("feeder", "length", 220.0)) or 0.22,
                _mm(spec.dimension_mm("feeder", "width", 160.0)) or 0.16,
                _mm(spec.dimension_mm("feeder", "height", 150.0)) or 0.15,
            )
        if pick is None:
            px_mm, py_mm = spec.dimension_mm("feeder", "pick_x"), spec.dimension_mm("feeder", "pick_y")
            if px_mm is not None and py_mm is not None:
                pick = (float(px_mm) / 1000.0, float(py_mm) / 1000.0)
        manufacturer = manufacturer or spec.manufacturer
    if size is None:
        size = (0.22, 0.16, 0.15)
    if isinstance(screws, int):
        if screws < 1:
            raise ValueError("screw_feeder: at least one screw")
        if fastener is None:
            from .assembly import iso4762

            thread = params.get("thread_mm", 5)
            fastener = iso4762(round(float(thread)) if float(thread).is_integer() else 5, 20)
        x0, y0 = float(position[0]), float(position[1])
        z00 = float(position[2]) if len(position) > 2 else 0.0
        names = [
            fastener.place(scene, f"{name}/screw{i}", (x0, y0, z00), manufacturer=manufacturer)
            for i in range(screws)
        ]
    else:
        names = [str(s) for s in screws]
    if not names or len(set(names)) != len(names):
        raise ValueError("screw_feeder: name the screws it hands out, each once")
    for screw in names:
        if screw not in scene.obstacle_names:
            raise ValueError(f"screw_feeder: no obstacle {screw!r} to feed — make it with bt.parts.bolt first")
    length, width, height = (float(v) for v in size)
    if min(length, width, height) <= 0 or proud < 0:
        raise ValueError("screw_feeder: sizes must be positive")
    pitch = 0.012
    row = (len(names) - 1) * pitch
    if row > length - 0.06:
        raise ValueError(
            f"screw_feeder: {len(names)} screws need a {row * 1e3 + 60:.0f} mm magazine; the body is {length * 1e3:.0f} mm long"
        )
    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)
    if pick is None:
        pick = (0.0, -(width / 2 - 0.03))
    px, py = float(pick[0]), float(pick[1])
    if abs(px) > length / 2 - 0.01 or abs(py) > width / 2 - 0.01:
        raise ValueError("screw_feeder: the pick point must lie on the top face")

    def world(lx: float, ly: float, lz: float) -> Point3:
        dx, dy, dz = _rotate(q, (lx, ly, lz))
        return (x + dx, y + dy, z0 + dz)

    built = ScrewFeeder(name, screws=names)
    built.obstacles.append(
        scene.add_box(f"{name}/body", size=(length, width, height), position=world(0.0, 0.0, height / 2),
                      quaternion=q, color=color)
    )
    _finish(scene, f"{name}/body", _PAINT)
    # The rail the screws queue along and the nest the presented one stands
    # in: decoration, the way a machine's sheet metal is.
    _trim(scene, built, f"{name}/rail", (length - 0.04, 0.012, 0.004),
          world(0.0, py + 0.03, height + 0.002), q, TABLE_STEEL, finish=_MACHINED_METAL)
    _trim(scene, built, f"{name}/nest", (0.03, 0.03, 0.006),
          world(px, py, height + 0.003), q, (0.12, 0.12, 0.13), finish=_PLASTIC)
    if _detail(detail, spec is not None) == "full" and spec is not None and _load_trim(
        scene, built, spec, "feeder", f"{name}/trim/body", (x, y, z0), q,
        parameters=params, length=length, width=width, height=height, pick_x=px, pick_y=py,
    ):
        scene.set_obstacle_visible(f"{name}/body", False)

    # The magazine: a row inside the body, along its length.
    park = world(-row / 2, 0.02, height / 2)
    step = _rotate(q, (pitch, 0.0, 0.0))
    for i, screw in enumerate(names):
        _, sq = scene.obstacle_pose(screw)
        scene.set_obstacle_pose(screw, (park[0] + step[0] * i, park[1] + step[1] * i, park[2] + step[2] * i), sq)
    tip = world(px, py, height + proud)
    scene.add_source(name, pool=names, park=park, position=tip, pitch=step, interval=0.0, running=False)
    built.devices.append(name)
    built.device = name
    # The presence zone: round the shank and the head of a standing screw.
    zone = f"{name}/present"
    scene.add_zone_sensor(zone, position=(tip[0], tip[1], tip[2] + 0.02), size=(0.02, 0.02, 0.04),
                          quaternion=q, watch=names)
    built.sensors.append(zone)
    built.present = zone
    scene.add_frame(f"{name}/pick", position=tip, quaternion=q)
    built.frames.append(f"{name}/pick")
    built.pick = f"{name}/pick"
    figures = {"screws": float(len(names)), "length_mm": round(length * 1e3, 1),
               "width_mm": round(width * 1e3, 1), "height_mm": round(height * 1e3, 1)}
    if spec is None:
        scene.set_part(name, kind="device", category="feeder.screw",
                       **_identity(model, manufacturer, {**figures, **attributes}))
        if model is not None:
            scene.set_part(zone, kind="sensor", category="sensor.area", model=f"{model} presence sensor",
                           manufacturer=manufacturer, description="built into the presenter, not a separate purchase")
        return built
    number = model or spec.part_number("feeder", **params)
    scene.set_part(
        name, kind="device", category=spec.category("feeder", "feeder.screw"), qty=1,
        catalog=spec.catalog_ref, manufacturer=manufacturer, model=number, description=spec.name,
        **{**_recorded(spec, params), **spec.behaviors(), **figures,
           **_kg(spec.mass_kg("feeder", **params)), **attributes},
    )
    # The presence sensor over the pick point is the presenter's own — it
    # is named after it on the bill, not bought separately.
    scene.set_part(zone, kind="sensor", category="sensor.area", catalog=spec.catalog_ref,
                   manufacturer=manufacturer, model=f"{number} presence sensor",
                   description="built into the presenter, not a separate purchase")
    return built


@dataclass
class Workpiece(Built):
    """What `workpiece` built: the `housing` and `cover` obstacles, the
    `dowels` on the housing, the `seat` (the mating plane's centre, +Z out
    of the housing — where the cover's underside lands) and the pack's
    `mounting` data the joint is read from."""

    housing: str = ""
    cover: str = ""
    dowels: list[str] = field(default_factory=list)
    seat: Optional[tuple] = None
    mounting: Optional[dict] = None
    catalog: Optional[tuple] = None


def workpiece(
    scene,
    name: str,
    position: Point2 | Point3,
    *,
    catalog: "CatalogRef",
    yaw: float = 0.0,
    cover_at: Optional[Point2 | Point3] = None,
    detail: Optional[str] = None,
    color: Color = (0.50, 0.51, 0.53),
    cover_color: Color = (0.62, 0.63, 0.66),
    **attributes,
) -> Workpiece:
    """A two-part assembly from a workpiece spec pack — a housing on its
    fixture at `position` (x, y[, the z of its underside]) turned by `yaw`,
    and its cover waiting at `cover_at` (the same point when omitted:
    seated). The pack's components size them (`housing`: length, width,
    height; `cover`: length, width, thickness, boss_diameter, boss_height;
    `dowel`: diameter, proud) and its `mounting` declares the joint: the
    housing's `flange` face with its threaded holes and dowel pins, the
    cover's `mount` face with its clearance holes, the screws. The pins
    stand on the housing where the flange face's locators say. Frames:
    `<name>/seat` (the housing's top face centre, +Z up — the mating
    plane) and `<name>/stock` (where the cover waits). Everything is
    pinned to the pack, dowels included (two lines with a count).
    `bt.assembly.joint(catalog=...)` reads the same pack for the holes.
    `detail="full"` (the default) draws the housing and the cover as the
    prims the pack ships for them (`components[].visual`) — the casting
    and the machined cover — bound to the parts, so they travel with them;
    the boxes underneath stay what the cell checks."""
    from ._spec import Spec

    spec = Spec.load(catalog)
    spec.expect_generator("workpiece")
    mode = _detail(detail, True)
    params = {key: spec.default(key) for key in spec.params()}
    for key in [key for key in attributes if key in params]:
        params[key] = spec.choose(key, attributes.pop(key))
    for role in ("housing", "cover"):
        if not spec.has_component(role):
            raise ValueError(f"{spec.id}: a workpiece set needs a `{role}` component")
    hl, hw, hh = (_mm(spec.dimension_mm("housing", key)) for key in ("length", "width", "height"))
    cl, cw, ct = (_mm(spec.dimension_mm("cover", key)) for key in ("length", "width", "thickness"))
    if None in (hl, hw, hh, cl, cw, ct):
        raise ValueError(f"{spec.id}: the housing needs length/width/height and the cover length/width/thickness (mm)")
    boss_d = _mm(spec.dimension_mm("cover", "boss_diameter"))
    boss_h = _mm(spec.dimension_mm("cover", "boss_height"))
    x, y = float(position[0]), float(position[1])
    z0 = float(position[2]) if len(position) > 2 else 0.0
    q = _yaw_quat(yaw)

    def world(lx: float, ly: float, lz: float) -> Point3:
        dx, dy, dz = _rotate(q, (lx, ly, lz))
        return (x + dx, y + dy, z0 + dz)

    built = Workpiece(name, catalog=spec.catalog_ref, mounting=spec.mounting())
    housing = scene.add_box(f"{name}/housing", size=(hl, hw, hh), position=world(0.0, 0.0, hh / 2),
                            quaternion=q, color=color)
    _finish(scene, housing, _CAST_METAL)
    if mode == "full":
        _load_visual(scene, spec, "housing", housing)
    built.obstacles.append(housing)
    built.housing = housing
    scene.set_part(
        housing, kind="obstacle", category=spec.category("housing", "workpiece"), qty=1,
        catalog=spec.catalog_ref, manufacturer=spec.manufacturer,
        model=spec.part_number("housing", **params), description=spec.name,
        **_kg(spec.mass_kg("housing", **params)),
    )
    seat = world(0.0, 0.0, hh)
    built.seat = (seat, q)
    scene.add_frame(f"{name}/seat", position=seat, quaternion=q)
    built.frames.append(f"{name}/seat")
    # The dowels: pins the flange face declares, standing proud of it.
    mounting = spec.mounting() or {}
    flange = next((i for i in mounting.get("interfaces", []) if i.get("role") == "flange"), None)
    pins = [loc for loc in ((flange or {}).get("geometry") or {}).get("locators", []) if loc.get("kind") in ("pin", "boss")]
    if pins and spec.has_component("dowel"):
        d = _mm(spec.dimension_mm("dowel", "diameter", 6.0)) or 0.006
        proud = _mm(spec.dimension_mm("dowel", "proud", 8.0)) or 0.008
        for loc in pins:
            lx, ly = (float(v) / 1000.0 for v in loc["position_mm"])
            dia = loc.get("diameter_mm")
            radius = (float(dia["min"]) if isinstance(dia, dict) else float(dia)) / 2000.0 if dia else d / 2
            height = float(loc["depth_mm"]["min"]) / 1000.0 if isinstance(loc.get("depth_mm"), dict) else proud
            pin = scene.add_cylinder(f"{name}/dowel/{loc['id']}", radius, height,
                                     world(lx, ly, hh + height / 2), quaternion=q, color=DARK_STEEL)
            _finish(scene, pin, _MACHINED_METAL)
            built.obstacles.append(pin)
            built.dowels.append(pin)
            scene.set_part(
                pin, kind="obstacle", category=spec.category("dowel", "fastener"), qty=1,
                catalog=spec.catalog_ref, manufacturer=spec.manufacturer,
                model=spec.part_number("dowel", **params), **_kg(spec.mass_kg("dowel", **params)),
            )
    # The cover, at its stock (or seated), its underside at the origin.
    if cover_at is None:
        cx, cy, cz = seat
    else:
        cx, cy = float(cover_at[0]), float(cover_at[1])
        cz = float(cover_at[2]) if len(cover_at) > 2 else z0
    solids: list[Solid] = [Box((cl, cw, ct), at=(0.0, 0.0, ct / 2))]
    if boss_d and boss_h:
        solids.append(Cylinder(boss_d / 2, boss_h, at=(0.0, 0.0, ct)))
    cover = compound(scene, f"{name}/cover", solids, (cx, cy, cz), quaternion=q, color=cover_color,
                     finish=(0.0, 0.45))
    if mode == "full":
        _load_visual(scene, spec, "cover", cover)
    built.obstacles.append(cover)
    built.cover = cover
    scene.set_part(
        cover, kind="obstacle", category=spec.category("cover", "workpiece"), qty=1,
        catalog=spec.catalog_ref, manufacturer=spec.manufacturer,
        model=spec.part_number("cover", **params), description=spec.name,
        **_kg(spec.mass_kg("cover", **params)),
    )
    scene.add_frame(f"{name}/stock", position=(cx, cy, cz), quaternion=q)
    built.frames.append(f"{name}/stock")
    return built
