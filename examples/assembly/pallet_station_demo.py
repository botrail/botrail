"""A pallet station built from parts: stop, lift, locate, inspect, release.

A belt conveyor (a product, ordered by its length) carries a pallet with a
workpiece on it. Everything the builder adds around that belt is assembled
from parts that are ordered or made:

- a **stopper** — a guided cylinder (SMC MGP, slide bearing) beside the
  frame, the block on its plate rising under the pallet's overhang;
- two **lifters** — the same series with ball bushings, one under each
  overhang, whose plates wait under the pallet, take it up off the belt and
  set it down again, each with a locating pin (round and diamond) the
  pallet's bores drop over;
- a **through-beam sensor** on its brackets, each on a post, that sees the
  pallet in position;
- a **gantry**: a single-axis electric actuator (SMC LEFS) on one side
  plate and a linear guide (IKO LWL) on the other, a beam between them and
  the inspection camera on the beam — the actuator's stroke, speed and
  positions come from its model number, and the guide's travel from its
  rail;
- the base they all stand on: a frame of MISUMI profiles on plate
  adjusters, with a plate — its ring rated against the frame maker's
  deflection guide under what stands on it.

The belt and what is ordered whole stay what they are; the rest is the
station's own bill, unit by unit, with the cylinders' switches, speed
controllers and valves counted as they are built.

One source gives the motion and the documents: the pallet arrives, the
sensor sees it, the lifters raise it 22 mm onto the pins, the camera visits
three positions, the lifters set it down, the stopper drops, the pallet
leaves and the stopper comes back up. The PLC program is that sequence, the
I/O list is its coils, switches and position word, and each line of the
acceptance test is a fault the cycle has to refuse: the sensor that never
sees the pallet (nothing lifts), a lifter whose upper switch never makes
(nothing is inspected), a stopper that is not up (nothing is fed).

The station is checked as it is built and as it runs (`problems`,
`located`, `swept_clashes`): the cylinders at the supply pressure, the
guide against the actuator's stroke, the base's rails against what they
carry, every unit against the others and
against the line — the conveyor's drive unit hangs under the middle of the
belt, so the station stands upstream of it — the pallet's bores over the
pins when it is lifted, and nothing in anything's way while it moves.

    python examples/assembly/pallet_station_demo.py [out.usdc] [--studio]
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import botrail as bt

HERE = Path(__file__).resolve().parent
S = bt.seq

# -- what is ordered ----------------------------------------------------------
CONVEYOR = "makitech/belgotch/type34-s1"    # a 200 mm belt on a 240 mm frame, its drive unit under the middle
FRAME = "misumi/hfs/6-series/r4"            # the revision that sells bracket sets and feet
GUIDED = "smc/mgp/z"                        # MGP-Z compact guide cylinder
SPEED_CONTROLLER = "smc/as-fs/as2-elbow"
VALVE = "smc/sy/body-ported"
SLIDER = "smc/lefs/f"                       # LEFS-F electric slider
GUIDE = "iko/lwl/b"                         # Linear Way L
SENSOR = "omron/e3z/standard"
BRACKET = "omron/e39-l/e3z"

# -- the line -----------------------------------------------------------------
BELT = (2.0, 0.2, 0.75)         # length, belt width, height of the belt's surface
LINE_SPEED = 0.15               # m/s
FRAME_HALF = 0.12               # the conveyor's frame: the belt and a 20 mm side plate each side

# -- what the line carries ----------------------------------------------------
PALLET = (0.30, 0.34, 0.012)    # along the line, across it, thick: it overhangs the frame 50 mm a side
WORK = (0.12, 0.20, 0.020)
MATERIAL = "A5052"
BORE_Y = 0.145                  # the pallet's two locating bores, either side of its middle
START_X = -0.85                 # where the pallet comes onto the belt: its back edge at the infeed end

# -- the station --------------------------------------------------------------
STATION_X = -0.50               # where the pallet's middle stops: between the infeed stand and the drive unit
SIDE = 0.145                    # the cylinders' axes: 25 mm outside the frame, under the overhang
BORE = 0.020
SUPPLY_MPA = 0.5
TUBE = (6.0, 4.0, 1.5)          # outside, inside (mm), metres from the valve to each port
STOP_STROKE = 0.020
BLADE = (0.081, 0.03, 0.013)    # along the line, across it, high: a block that covers the cylinder's own plate,
                                # which stands 2 mm over the pallet's underside when the stopper is up
UNDER = 0.005                   # the blade's top under the pallet when it is down
CLEAR = 0.005                   # the pallet's tail runs this far past the blade before it comes back up
LIFT_STROKE = 0.030
GAP = 0.008                     # the lifters' plates wait this far under the pallet
PIN = (0.008, 0.006)            # the locating pins: diameter, height above the plate (under GAP)
BEAM_X = PALLET[0] / 2 - 0.005  # the sensor's beam: 5 mm behind the front edge of a pallet at the blade
SENSOR_Y = 0.25

# -- the gantry ---------------------------------------------------------------
WALL = (0.40, 0.015)            # the side plates: along the line, thick
WALL_Y = 0.30                   # their inner faces
SCAN_Z = 0.975                  # the height of the actuator's and the guide's centre lines
SCAN = {"size": 16, "lead": "A", "stroke": 0.150, "speed": 0.30}
SHOTS = {"p1": 0.035, "p2": 0.075, "p3": 0.115}     # along the stroke, over the workpiece
RAIL = 0.200
BLOCK_AT = 0.008                # the guide's block, this far along its rail at the origin
BEAM = 0.030                    # the beam's section
CAMERA = (0.03, 0.03, 0.05)
PLATE = 0.012
FOOT_H = 0.050                  # the base's adjusters hold its legs this far off the floor
ON_THE_PLATE = 25.0             # kg, taken generously: the plate, the three cylinders, a pallet lifted off the belt


def pallet_stop_x() -> float:
    """Where the blade's back face has to stand for the pallet to stop on the pins."""
    return STATION_X + PALLET[0] / 2


def build():
    """The station, programmed. Returns the scene."""
    scene = bt.Scene()
    belt_l, belt_w, belt_z = BELT

    # -- the line: a product, placed -------------------------------------------
    bt.parts.conveyor(scene, "line", belt_l, belt_w, (0.0, 0.0), catalog=CONVEYOR, height_mm=belt_z * 1000.0,
                      speed=LINE_SPEED, running=True)

    # -- what it carries: a made pallet and the workpiece on it ---------------
    bt.parts.plate(scene, "pallet", PALLET, (START_X, 0.0, belt_z + PALLET[2] / 2), material=MATERIAL,
                   description=f"pallet, two Ø{PIN[0] * 1e3:g} H7 locating bores {2 * BORE_Y * 1e3:g} mm apart")
    bt.parts.plate(scene, "pallet/work", WORK, (START_X, 0.0, belt_z + PALLET[2] + WORK[2] / 2), material=MATERIAL,
                   description="the workpiece (a stand-in block)", color=(0.80, 0.55, 0.25))
    carried_kg = sum(float(scene.part(n)["attributes"]["mass_kg"]) for n in ("pallet", "pallet/work"))

    # -- the stopper: its blade's back face is where the pallet's front stops --
    air = {"catalog": GUIDED, "bore": BORE, "switch": "M9BW", "switch_lead_m": 3, "tube": TUBE,
           "speed_controller": SPEED_CONTROLLER}
    bt.parts.stopper(scene, "stopper", (pallet_stop_x() + BLADE[0] / 2, SIDE, belt_z - UNDER), stroke=STOP_STROKE,
                     blade=BLADE, raised=True, bearing="M", valve={"catalog": VALVE, "port": f"C{TUBE[0]:.0f}"},
                     **air)

    # -- the lifters: a plate under each overhang, a pin on each --------------
    seat = belt_z - GAP
    for side, y, pin in (("left", SIDE, "round"), ("right", -SIDE, "diamond")):
        name = f"lift/{side}"
        made = bt.parts.compound(scene, f"{name}/pin_{pin}", [bt.parts.Cylinder(PIN[0] / 2, PIN[1])],
                                 (STATION_X, math.copysign(BORE_Y, y), seat), color=bt.parts.STEEL)
        bt.parts.fabricate(scene, made, material="S45C", finish="hardened and ground",
                           description=f"locating pin, {pin}, Ø{PIN[0] * 1e3:g} x {PIN[1] * 1e3:g}")
        bt.parts.cylinder(scene, name, (STATION_X, y, seat), stroke=LIFT_STROKE, time=0.3, datum="plate",
                          bearing="L", stops=("down", "up"), carries=[made], load_kg=round(carried_kg / 2, 2),
                          lifts=(PALLET[0], PALLET[1], 0.08), lifts_at=(STATION_X, 0.0),
                          valve={"catalog": VALVE, "port": f"C{TUBE[0]:.0f}"}, **air)

    # -- the base: the cylinders stand on its plate ---------------------------
    feet = {round(scene.obstacle_bounds(f"{n}/barrel")[0][2], 6) for n in ("stopper", "lift/left", "lift/right")}
    if len(feet) != 1:
        raise ValueError(f"the cylinders do not stand on one plate: their feet are at {sorted(feet)}")
    top = feet.pop()
    base_x = (STATION_X - WALL[0] / 2 - 0.07, pallet_stop_x() + BLADE[0] + 0.06)
    # Rated as if its two long rails carried everything that stands on it.
    carried = {"kg": ON_THE_PLATE / 2, "spread": True}
    bt.parts.frame_unit(scene, "base", (base_x[1] - base_x[0], 2 * (WALL_Y + WALL[1]) + 0.03, top - PLATE),
                        ((base_x[0] + base_x[1]) / 2, 0.0), catalog=FRAME, top=PLATE, finish="black", foot=FOOT_H,
                        loads={"rail_top_x0": carried, "rail_top_x1": carried})
    bt.parts.fabricate(scene, "base/top", material=MATERIAL, description="the station's plate")

    # -- the sensor: a through-beam pair across the line, each on a post ------
    beam_z = belt_z + PALLET[2] / 2
    built = bt.parts.photoelectric(
        scene, "present", (STATION_X + BEAM_X, SENSOR_Y, beam_z), (STATION_X + BEAM_X, -SENSOR_Y, beam_z),
        catalog=SENSOR, sensing="through_beam", sensing_range_mm=10000, watch=["pallet"], bracket=BRACKET)
    for bracket in (n for n in built.obstacles if n.endswith("bracket")):
        (lo, hi) = scene.obstacle_bounds(bracket)
        # The foot is the bracket's lowest 1.2 mm; the post stands under it.
        foot_x = hi[0] - 0.007
        bt.parts.plate(scene, bracket.replace("bracket", "post"), (0.02, 0.02, lo[2] - top),
                       (foot_x, (lo[1] + hi[1]) / 2, (lo[2] + top) / 2), material=MATERIAL, description="sensor post")

    # -- the gantry: actuator on one side plate, guide on the other -----------
    wall_x = STATION_X - 0.05
    height = SCAN_Z + 0.045 - top
    for side, sign in (("left", 1.0), ("right", -1.0)):
        bt.parts.plate(scene, f"gantry/wall_{side}", (WALL[0], WALL[1], height),
                       (wall_x, sign * (WALL_Y + WALL[1] / 2), top + height / 2), material=MATERIAL,
                       description="gantry side plate")
    origin = STATION_X - SCAN["stroke"] / 2
    guide = bt.parts.linear_guide(scene, "gantry/guide", (origin - BLOCK_AT - 0.017, -WALL_Y, SCAN_Z),
                                  axis=(1.0, 0.0, 0.0), normal=(0.0, 1.0, 0.0), catalog=GUIDE, size=12, length=RAIL,
                                  at=BLOCK_AT)
    block = guide.obstacles[1]
    reach = (scene.obstacle_bounds(block)[1][1], WALL_Y - 0.040)     # the block's face to the table's (40 mm up)
    bt.parts.plate(scene, "gantry/beam", (BEAM, reach[1] - reach[0], BEAM),
                   (origin, (reach[0] + reach[1]) / 2, SCAN_Z), material="A6061", description="gantry beam")
    camera = scene.add_box("gantry/camera", size=CAMERA, position=(origin, 0.0, SCAN_Z - BEAM / 2 - CAMERA[2] / 2),
                           color=(0.12, 0.12, 0.14))
    scene.set_part(camera, kind="obstacle", category="sensor.camera",
                   description="inspection camera — to be selected")
    moving_kg = float(scene.part("gantry/beam")["attributes"]["mass_kg"]) + 0.3
    bt.parts.actuator(scene, "gantry/scan", (origin, WALL_Y, SCAN_Z), axis=(1.0, 0.0, 0.0), normal=(0.0, -1.0, 0.0),
                      catalog=SLIDER, size=SCAN["size"], lead=SCAN["lead"], stroke=SCAN["stroke"],
                      speed=SCAN["speed"], positions={"home": 0.0, **SHOTS}, load_kg=round(moving_kg, 2),
                      carries=["gantry/beam", camera, block], cable="S3", controller="parallel_npn")

    # -- the controller and its program ---------------------------------------
    scene.define_signal("inspect/trigger")
    program(scene)
    scene.add_io_node("plc", kind="plc", programs=["station"],
                      channels=bt.io.channels("di", 16, "X") + bt.io.channels("do", 8, "Y")
                      + bt.io.channels("word", 4, "D", unit="0.01mm"))
    wiring = scene.auto_assign_io(["station"])
    if wiring.errors():
        raise ValueError("wiring: " + "; ".join(f.message for f in wiring.errors()))

    found = [f for f in problems(scene) if f.severity == "error"]
    if found:
        raise ValueError("; ".join(f.message for f in found))

    # -- the acceptance test: each fault a cycle that must be refused ---------
    scene.add_scenario("sensor_dead", faults=[bt.io.stuck("present", False)])
    scene.add_scenario("lift_switch_dead", faults=[bt.io.stuck("lift/left/up", False)])
    scene.add_scenario("stopper_not_up", faults=[bt.io.stuck("stopper/extended", False)])
    return scene


def program(scene: bt.Scene) -> None:
    """The station's cycle, as its controller runs it."""
    lifters = ("lift/left", "lift/right")

    def both(stop: str):
        return S.all_of(*(S.signal(f"{name}/{stop}") for name in lifters))

    sq = scene.sequence("station")
    # Nothing is fed onto a station whose stopper is not up.
    sq.step("ready", actions=[S.move_to("stopper", "extended")], transition=S.signal("stopper/extended"))
    sq.step("arrive", transition=S.signal("present"))
    sq.step("settle", transition=S.elapsed(0.2))
    sq.step("lift", actions=[S.move_to(name, "up") for name in lifters], transition=both("up"))
    for shot in SHOTS:
        sq.step(f"to_{shot}", actions=[S.move_to("gantry/scan", shot)], transition=S.device_done("gantry/scan"))
        sq.step(f"shoot_{shot}", actions=[S.set_signal("inspect/trigger", True)], transition=S.elapsed(0.15))
        sq.step(f"shot_{shot}", actions=[S.set_signal("inspect/trigger", False)], transition=S.elapsed(0.05))
    sq.step("home", actions=[S.move_to("gantry/scan", "home")], transition=S.device_done("gantry/scan"))
    sq.step("lower", actions=[S.move_to(name, "down") for name in lifters], transition=both("down"))
    sq.step("release", actions=[S.move_to("stopper", "retracted")], transition=S.signal("stopper/retracted"))
    sq.step("leave", transition=S.falling("present"))
    # The beam clears while the pallet's tail is still over the blade: it has the blade's length to run.
    tail = (PALLET[0] / 2 - BEAM_X + BLADE[0] + CLEAR) / LINE_SPEED
    sq.step("clear", transition=S.elapsed(round(tail, 2)))
    sq.step("close", actions=[S.move_to("stopper", "extended")], transition=S.signal("stopper/extended"))


def clashes(scene: bt.Scene, tolerance: float = 0.0005) -> list:
    """Where two units stand in each other: obstacles of different units
    (the first part of the name) whose bounds overlap by more than
    `tolerance` — a lifter in the conveyor's drive unit, a post in a side
    plate. Standing on something is touching it; that is not a clash."""
    boxes = {name: scene.obstacle_bounds(name) for name in sorted(scene.obstacle_names)}
    found = []
    names = list(boxes)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if a.split("/")[0] == b.split("/")[0]:
                continue
            (alo, ahi), (blo, bhi) = boxes[a], boxes[b]
            depth = min(min(ahi[k], bhi[k]) - max(alo[k], blo[k]) for k in range(3))
            if depth > tolerance:
                found.append((depth, a, b))
    # The deepest first: that is the one to look at.
    return [bt.select.Finding("error", "units_overlap", f"{a} stands {depth * 1e3:.1f} mm into {b}", a)
            for depth, a, b in sorted(found, key=lambda hit: -hit[0])]


# What is meant to meet: each pin enters its bore in the pallet (a plain box here).
FITS = {("lift/left/pin_round", "pallet"), ("lift/right/pin_diamond", "pallet")}


def swept_clashes(scene: bt.Scene, tl: bt.SequenceTimeline, step: float = 0.02, tolerance: float = 0.0005) -> list:
    """The same over the baked cycle: everything that moves — it only
    travels here, on the belt and on the axes — held where it is at each
    instant against the other units. A blade that comes up under a
    pallet's tail and a pallet that rides onto a raised plate are found
    here and nowhere else: nothing is in anything's way while the cycle
    stands still."""
    bounds = {name: scene.obstacle_bounds(name) for name in sorted(scene.obstacle_names)}
    start: dict[str, tuple] = {}
    for name in bounds:
        try:
            start[name] = tl.object_pose(name, 0.0)[0]
        except ValueError:
            continue                                # it stands still: the timeline has no track for it
    worst: dict[tuple[str, str], tuple[float, float]] = {}
    count = int(tl.duration / step) + 1
    for k in range(count + 1):
        t = min(tl.duration, k * step)
        now = dict(bounds)
        for name, origin in start.items():
            at = tl.object_pose(name, t)[0]
            lo, hi = bounds[name]
            now[name] = tuple(tuple(v[i] + at[i] - origin[i] for i in range(3)) for v in (lo, hi))
        for a in start:
            alo, ahi = now[a]
            for b, (blo, bhi) in now.items():
                if a.split("/")[0] == b.split("/")[0] or (b in start and b < a) or (a, b) in FITS or (b, a) in FITS:
                    continue
                depth = min(min(ahi[i], bhi[i]) - max(alo[i], blo[i]) for i in range(3))
                if depth > tolerance and depth > worst.get((a, b), (0.0, 0.0))[0]:
                    worst[(a, b)] = (depth, t)
    return [bt.select.Finding("error", "units_collide",
                              f"{a} runs {depth * 1e3:.1f} mm into {b} at {t:.2f} s", a)
            for (a, b), (depth, t) in sorted(worst.items(), key=lambda item: -item[1][0])]


def problems(scene: bt.Scene) -> list:
    """What does not add up in the station as it stands: the cylinders at
    the supply pressure, the guide against the actuator's stroke, the
    base's loaded rails against the frame maker's deflection guide, the
    units against each other and against the line, and the pins against
    the bores of a pallet that stands at the stopper."""
    found = [*bt.pneumatics.check(scene, supply_mpa=SUPPLY_MPA), *bt.assembly.check_guides(scene),
             *bt.assembly.check_frames(scene), *clashes(scene)]
    blade_back = scene.obstacle_bounds("stopper/pad")[0][0]
    stands = blade_back - PALLET[0] / 2             # the pallet's middle, stopped
    for pin, y in (("lift/left/pin_round", BORE_Y), ("lift/right/pin_diamond", -BORE_Y)):
        (px, py, _z), _ = scene.obstacle_pose(pin)
        off = math.hypot(px - stands, py - y)
        if off > 0.0003:
            found.append(bt.select.Finding(
                "error", "pin_off_bore",
                f"{pin} stands {off * 1e3:.1f} mm off the bore of a pallet stopped at the blade", pin))
    return found


def located(scene: bt.Scene, tl: bt.SequenceTimeline) -> dict[str, float]:
    """How far each pin stands off its bore when the lifters are up (m) —
    from the baked cycle, so a pallet lifted before it has reached the
    blade shows as what it is: off its pins."""
    up = tl.signal("lift/left/up").high_spans()
    if not up:
        return {}
    t = up[0][0]
    (x, y, _z), _ = tl.object_pose("pallet", t)
    out = {}
    for pin, bore_y in (("lift/left/pin_round", BORE_Y), ("lift/right/pin_diamond", -BORE_Y)):
        (px, py, _pz), _ = tl.object_pose(pin, t)
        out[pin] = math.hypot(px - x, py - (y + bore_y))
    return out


def bake():
    scene = build()
    tl = scene.simulate_sequence("station")
    off = {pin: d for pin, d in located(scene, tl).items() if d > 0.0003}
    if off:
        raise ValueError("the pallet is lifted off its pins: "
                         + ", ".join(f"{pin} {d * 1e3:.1f} mm off its bore" for pin, d in off.items()))
    hit = swept_clashes(scene, tl)
    if hit:
        raise ValueError("; ".join(f.message for f in hit))
    return scene, tl


def motion_list(scene: bt.Scene) -> list[str]:
    """The linear units: what each is and how far it runs."""
    out = []
    for part in scene.parts():
        record = part.get("generator") or {}
        figures = part["attributes"]
        if record.get("name") == "cylinder":
            out.append(f"  {part['target']:<12} {part['model']:<22} stroke {figures['stroke_mm']:g} mm, "
                       f"bore {figures['bore_mm']:g} mm, {figures.get('mass_kg', 0):.2f} kg")
        elif record.get("name") == "actuator":
            out.append(f"  {part['target']:<12} {part['model']:<22} stroke {figures['stroke_mm']:g} mm, lead "
                       f"{figures['lead_mm']:g} mm, {figures['speed_min_mm_s']:g} to {figures['speed_max_mm_s']:g} mm/s, "
                       f"carries {figures['work_load_kg']:g} kg, {figures['mass_kg']:.2f} kg")
        elif record.get("name") == "linear_guide":
            out.append(f"  {part['target']:<12} {part['model']:<22} rail {figures['rail_length_mm']:g} mm, travel "
                       f"{figures['travel_mm']:g} mm, C {figures['load_dynamic_n']:g} N, {figures['mass_kg']:.2f} kg")
    return out


def air_list(scene: bt.Scene, tl: bt.SequenceTimeline) -> list[str]:
    """Each cylinder's load ratio at the supply pressure and the air a cycle uses."""
    section = bt.pneumatics.report_section(scene, tl, supply_mpa=SUPPLY_MPA)["json"]
    out = []
    for c, air in zip(section["cylinders"], section["air"]["rows"]):
        ratio = "no load declared" if c["ratio_out"] is None else f"load ratio {c['ratio_out']:.2f} (to {c['limit']:g})"
        out.append(f"  {c['name']:<12} {ratio}; {air['out']} out, {air['back']} back: {air['total_l']:.2f} L (ANR)")
    out.append(f"  a cycle uses {section['air']['total_l']:.2f} L (ANR), {section['air']['average_l_min']:.1f} L/min "
               f"on average at {SUPPLY_MPA:g} MPa")
    out += [f"  {f['severity']}: {f['message']}" for f in section["findings"]]
    return out


def unit_bill(scene: bt.Scene) -> list[str]:
    """The bill by unit — the first part of each name: what is ordered or
    made for the stopper, for the lifters, for the gantry …"""
    units: dict[str, list[str]] = {}
    for row in scene.bom(group_by="unit").rows:
        label = row["model"] or row["description"] or row["category"]
        units.setdefault(row["unit"], []).append(f"{label} x{row['qty']}")
    return [f"  {unit:<8} {', '.join(lines)}" for unit, lines in units.items()]


def deliver(scene: bt.Scene, tl: bt.SequenceTimeline, out: Path):
    """The document set, written into `out` from the one source, and the
    report that hashes it. Returns `(report, runs)`."""
    out.mkdir(parents=True, exist_ok=True)
    files: list[Path] = []
    stem = "pallet_station"

    def write(name: str, fn) -> Path:
        path = out / f"{stem}{name}"
        fn(path)
        files.append(path)
        return path

    write(".botrail", scene.save_project)
    write(".py", lambda p: p.write_text(scene.generate_python()))
    write("_bom.csv", scene.export_bom)
    write("_bom.md", scene.export_bom)
    write("_bom_by_unit.md", lambda p: scene.export_bom(p, group_by="unit"))
    write("_io.csv", scene.export_io_list)
    write("_topology.mmd", scene.export_topology)
    write("_handshake.md", tl.export_handshake_spec)
    write(".plcopen.xml", lambda p: scene.export_plcopen(p, name="pallet station"))
    write("_interlocks.md", scene.export_interlocks)
    write("_layout.svg", lambda p: scene.export_layout(p, scale=200, frames=False, title="pallet station"))
    write("_layout.dxf", lambda p: scene.export_layout(p, frames=False, title="pallet station"))
    runs = scene.simulate_scenarios(["station"], max_duration=round(tl.duration + 20.0, 2))
    report = scene.cell_report({"baseline": tl}, scenarios=runs, deliverables=files, title="pallet station",
                               sections=[bt.pneumatics.report_section(scene, tl, supply_mpa=SUPPLY_MPA),
                                         bt.assembly.fabrication_section(scene)])
    report.save(out / f"{stem}_report.md")
    report.save(out / f"{stem}_report.json")
    return report, runs


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("out", nargs="?", default=str(HERE / "pallet_station.usdc"))
    parser.add_argument("--studio", action="store_true")
    args = parser.parse_args()

    scene, tl = bake()
    lifted = max(tl.object_pose("pallet", t / 50.0)[0][2] for t in range(int(tl.duration * 50))) - (
        BELT[2] + PALLET[2] / 2)
    off = max(located(scene, tl).values())
    print(f"pallet station: cycle {tl.duration:.2f}s, the pallet lifted {lifted * 1e3:.1f} mm, "
          f"its bores {off * 1e3:.2f} mm off the pins")
    for lane in ("present", "lift/left/up", "lift/right/up", "inspect/trigger", "stopper/extended"):
        spans = ", ".join(f"{a:.2f}-{b:.2f}" for a, b in tl.signal(lane).high_spans())
        print(f"  {lane:<16} on: {spans or '-'}")
    print("linear units:")
    print("\n".join(motion_list(scene)))
    print("air:")
    print("\n".join(air_list(scene, tl)))
    print("bill by unit:")
    print("\n".join(unit_bill(scene)))
    io = scene.io_points()
    print(f"controller: {sum(p.kind == 'DI' for p in io)} DI, {sum(p.kind == 'DO' for p in io)} DO, "
          f"{sum(p.kind == 'Word' for p in io)} words")

    warnings = tl.export_usd(args.out, fps=60)
    print(f"wrote {args.out}" + (f" ({warnings})" if warnings else ""))
    out_dir = Path(args.out).with_name("pallet_station_deliverables")
    report, runs = deliver(scene, tl, out_dir)
    for name in ("baseline", *scene.scenario_names):
        verdict = runs.errors.get(name)
        print(f"  scenario {name:<17} {'ok' if verdict is None else 'refused — ' + verdict}")
    print(f"wrote the document set to {out_dir}/ ({len(report.deliverables)} files hashed in the report)")
    if args.studio:
        # The scenario matrix was the last thing baked; open on the nominal cycle.
        scene.show_timeline(tl)
        bt.studio(scene)


if __name__ == "__main__":
    main()
