"""What a cell's air cylinders are rated by: the load each moves against
the thrust its bore gives at the supply pressure, and the air the cycle
uses.

Nothing here is authored. A cylinder built by
[`bt.parts.cylinder`][botrail.parts.cylinder] leaves its call on its part
— the bore and the stroke it was matched to, the load it was said to move
(`load_kg`, `friction`), the tube to its ports — and a baked timeline has
the switch at each end of its stroke as a lane. This module reads the two:

    bt.parts.cylinder(scene, "lift", (0.4, 0.0, 0.3), stroke=0.2, time=0.8,
                      catalog="smc/cm2/z1", load_kg=3.0, tube=(6, 4, 1.5))
    ...
    tl = scene.simulate_sequence("cycle")
    for finding in bt.pneumatics.check(scene, supply_mpa=0.5):
        print(finding.severity, finding.message)
    air = bt.pneumatics.air_consumption(scene, tl, supply_mpa=0.5)
    print(air["total_l"], "L (ANR) a cycle")

**Load ratio.** The thrust is the piston's area times the supply pressure
— the full bore going out, the bore less the rod coming back — and the
load ratio is the force the load needs over that thrust. What it is held
to is the selection practice cylinder makers publish (`LOAD_RATIO`): 0.5
for a load the cylinder moves, 1.0 where the load rides a guide and the
stroke is horizontal, so the cylinder only overcomes friction. The load is
its weight along the stroke — all of it on a vertical axis, none on a
horizontal one — and `friction` times its weight across it.

**Air.** One stroke fills the swept volume to the supply pressure, and
the tube between the valve and the port with it: in litres of free air
(ANR), `area x stroke x (P + 0.1) / 0.1` for the cylinder and
`area x length x P / 0.1` for the tube, `P` in MPa gauge. The strokes are
counted where the timeline has them — each arrival at an end switch — so
the figure is the cycle's own, not a duty assumed.

Not rated here: the kinetic energy the cushion takes, buckling and side
load on a long rod, and whether the valve and the speed controllers pass
the flow the stroke time asks for.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

from .select import Finding

__all__ = ["LOAD_RATIO", "Cylinder", "air_consumption", "check", "cylinders", "report_section"]

G = 9.80665

#: The load ratio a cylinder is selected to stay under: holding a load at
#: rest, moving one, and moving one that rides a guide on a horizontal
#: stroke (SMC, Air Cylinders Model Selection, Technical Data 1).
LOAD_RATIO = {"static": 0.7, "dynamic": 0.5, "guided": 1.0}

# How far off level a stroke still counts as horizontal (the sine of ~1 degree).
_LEVEL = 0.02


@dataclass
class Cylinder:
    """One cylinder as its generator left it on the scene: the `name` of
    its device, what it is (`model`), its `bore_mm`, `rod_mm` (unknown for
    a cylinder not taken from a pack) and `stroke_mm`, the `axis` its rod
    runs out along, the seconds a stroke takes (`time_s`), the lanes of
    its two end switches (`retracted`, `extended`), the load it was said
    to move (`load_kg`, `friction`), the tube to each port (`tube_mm`:
    outside and inside diameter; `tube_m`: its length) and the pressures
    its own datasheet and its accessories' allow (`pressure`: name ->
    (lowest, highest), in MPa)."""

    name: str
    model: Optional[str]
    bore_mm: float
    rod_mm: Optional[float]
    stroke_mm: float
    axis: tuple[float, float, float]
    time_s: float
    retracted: str
    extended: str
    load_kg: Optional[float] = None
    friction: Optional[float] = None
    tube_mm: Optional[tuple[float, float]] = None
    tube_m: Optional[float] = None
    pressure: dict = field(default_factory=dict)
    figures: dict = field(default_factory=dict)

    def areas_mm2(self) -> tuple[float, float]:
        """The piston's area going out and coming back. A rod that is not
        known is not taken off: the way back is then rated at the full
        bore, which overstates its air and its thrust alike."""
        out = math.pi / 4.0 * self.bore_mm ** 2
        back = out - math.pi / 4.0 * (self.rod_mm or 0.0) ** 2
        return out, back

    def thrust_n(self, supply_mpa: float) -> tuple[float, float]:
        """The theoretical thrust out and back at `supply_mpa`, in newtons."""
        out, back = self.areas_mm2()
        return out * supply_mpa, back * supply_mpa

    def load_n(self) -> Optional[tuple[float, float]]:
        """The force the load asks for out and back: its weight along the
        stroke where the stroke lifts it, and its friction across it.
        `None` where no load was declared."""
        if self.load_kg is None:
            return None
        ux, uy, uz = self.axis
        level = math.hypot(ux, uy)
        weight = self.load_kg * G
        slide = (self.friction or 0.0) * weight * level
        return weight * max(uz, 0.0) + slide, weight * max(-uz, 0.0) + slide

    def horizontal(self) -> bool:
        return abs(self.axis[2]) < _LEVEL

    def load_ratio(self, supply_mpa: float) -> Optional[tuple[float, float]]:
        """The load ratio out and back at `supply_mpa`, or `None` where no
        load was declared."""
        load = self.load_n()
        if load is None:
            return None
        thrust = self.thrust_n(supply_mpa)
        return load[0] / thrust[0], load[1] / thrust[1]

    def limit(self) -> float:
        """What the load ratio is held to: a horizontal stroke's load rides
        a guide; any other is moved by the cylinder."""
        return LOAD_RATIO["guided" if self.horizontal() else "dynamic"]

    def stroke_l(self, supply_mpa: float) -> tuple[float, float]:
        """The free air one stroke out and one back take, tube included,
        in litres (ANR)."""
        out, back = self.areas_mm2()
        fill = (supply_mpa + 0.1) / 0.1 * 1e-6
        tube = 0.0
        if self.tube_mm is not None and self.tube_m is not None:
            tube = math.pi / 4.0 * self.tube_mm[1] ** 2 * self.tube_m * 1000.0 * supply_mpa / 0.1 * 1e-6
        return out * self.stroke_mm * fill + tube, back * self.stroke_mm * fill + tube


def _number(value) -> Optional[float]:
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else None


def _range(attributes: dict) -> Optional[tuple[Optional[float], Optional[float]]]:
    low, high = _number(attributes.get("pressure_min_mpa")), _number(attributes.get("pressure_max_mpa"))
    return None if low is None and high is None else (low, high)


def cylinders(scene) -> list[Cylinder]:
    """The scene's cylinders — every device
    [`bt.parts.cylinder`][botrail.parts.cylinder] (or `stopper`) built and
    recorded — in the order they were built."""
    entries = scene.parts()
    out = []
    for entry in entries:
        record = entry.get("generator")
        if not record or record.get("name") != "cylinder":
            continue
        args, attributes, name = record["args"], entry.get("attributes") or {}, entry["target"]
        bore, stroke = _number(attributes.get("bore_mm")), _number(attributes.get("stroke_mm"))
        if bore is None or stroke is None:
            continue
        axis = [float(v) for v in args.get("axis") or (0.0, 0.0, 1.0)]
        norm = math.sqrt(sum(v * v for v in axis)) or 1.0
        inside, outside = args.get("stops") or ("retracted", "extended")
        tube = args.get("tube")
        cylinder = Cylinder(
            name=name, model=entry.get("model"), bore_mm=bore, rod_mm=_number(attributes.get("rod_mm")),
            stroke_mm=stroke, axis=(axis[0] / norm, axis[1] / norm, axis[2] / norm),
            time_s=float(args.get("time") or 0.4), retracted=f"{name}/{inside}", extended=f"{name}/{outside}",
            load_kg=_number(args.get("load_kg")), friction=_number(args.get("friction")),
            figures={key: attributes[key] for key in ("stroke_order", "stroke_standard_max_mm") if key in attributes},
        )
        if isinstance(tube, (list, tuple)) and len(tube) == 3:
            cylinder.tube_mm, cylinder.tube_m = (float(tube[0]), float(tube[1])), float(tube[2])
        own = _range(attributes)
        if own is not None:
            cylinder.pressure[name] = own
        for item in entries:
            if item.get("parent") == name and _range(item.get("attributes") or {}) is not None:
                cylinder.pressure[item["target"]] = _range(item["attributes"])
        out.append(cylinder)
    return out


def _mm(value: float) -> str:
    return f"{value:g}"


def check(scene, *, supply_mpa: float = 0.5) -> list[Finding]:
    """Rates every cylinder of the scene at `supply_mpa` (MPa gauge at the
    valve):

    - `load_over_thrust` (error): the load asks for more than the bore
      gives — the cylinder does not move it;
    - `load_ratio_high` (warning): it moves, over the ratio cylinders are
      selected to (`LOAD_RATIO`);
    - `supply_out_of_range` (error): the supply is outside what the
      cylinder, its valve or its speed controllers are made for;
    - `stroke_over_standard` (warning): the stroke is longer than the
      series' standard strokes — made to order, and the maker's to confirm
      against deflection; `stroke_made_to_order` (info): between them;
    - `load_unknown`, `friction_unknown` (info): nothing was declared to
      rate (`load_kg=`, and `friction=` where the stroke is not vertical).
    """
    if supply_mpa <= 0:
        raise ValueError("check: supply_mpa must be positive")
    out: list[Finding] = []
    for c in cylinders(scene):
        for target, (low, high) in c.pressure.items():
            if (low is not None and supply_mpa < low - 1e-9) or (high is not None and supply_mpa > high + 1e-9):
                span = f"{low if low is not None else '-'} to {high if high is not None else '-'} MPa"
                out.append(Finding("error", "supply_out_of_range",
                                   f"{target}: {supply_mpa:g} MPa is outside its {span}", target))
        longest = _number(c.figures.get("stroke_standard_max_mm"))
        if longest is not None and c.stroke_mm > longest + 1e-9:
            out.append(Finding("warning", "stroke_over_standard",
                               f"{c.name}: a {_mm(c.stroke_mm)} mm stroke is over the series' standard strokes "
                               f"(to {_mm(longest)} mm) — made to order, deflection to be confirmed with the maker",
                               c.name))
        elif c.figures.get("stroke_order") == "made to order":
            out.append(Finding("info", "stroke_made_to_order",
                               f"{c.name}: a {_mm(c.stroke_mm)} mm stroke is not a standard stroke — made to order",
                               c.name))
        ratio = c.load_ratio(supply_mpa)
        if ratio is None:
            out.append(Finding("info", "load_unknown",
                               f"{c.name}: no load declared (load_kg=) — its load ratio is not rated", c.name))
            continue
        if c.friction is None and math.hypot(c.axis[0], c.axis[1]) > _LEVEL:
            out.append(Finding("info", "friction_unknown",
                               f"{c.name}: the stroke is not vertical and no friction was declared (friction=) — "
                               "only the load's weight along the stroke is rated", c.name))
        limit, thrust, load = c.limit(), c.thrust_n(supply_mpa), c.load_n()
        for way, eta, force, push in (("out", ratio[0], load[0], thrust[0]), ("back", ratio[1], load[1], thrust[1])):
            what = (f"{c.name}: {force:.1f} N going {way} against {push:.1f} N of thrust "
                    f"(bore {_mm(c.bore_mm)} mm at {supply_mpa:g} MPa)")
            if eta > 1.0 + 1e-9:
                out.append(Finding("error", "load_over_thrust", f"{what} — the cylinder does not move the load",
                                   c.name))
            elif eta > limit + 1e-9:
                out.append(Finding("warning", "load_ratio_high",
                                   f"{what}: a load ratio of {eta:.2f}, over the {limit:g} a cylinder is selected to",
                                   c.name))
    return out


def air_consumption(scene, tl, *, supply_mpa: float = 0.5) -> dict:
    """The free air the cylinders use over the timeline `tl`, at
    `supply_mpa`. Returns `supply_mpa`, `duration_s`, `total_l` (litres,
    ANR), `average_l_min` (the total over the timeline's duration) and
    `rows`, one per cylinder: its `name` and `model`, `bore_mm`, `rod_mm`,
    `stroke_mm`, the strokes counted `out` and `back`, the litres one
    stroke takes each way (`out_l`, `back_l`, the tube's share in
    `tube_l`), `total_l`, and `required_l_min` — the flow the faster of
    its two strokes draws while it runs, which is what the valve and the
    supply ahead of it must pass.

    A stroke is counted where the timeline has the rod arrive: a rising
    edge of the switch at that end. A cylinder whose tube was not given
    with its bore and length (`tube=(outside, inside, length_m)`) is
    counted without it."""
    if supply_mpa <= 0:
        raise ValueError("air_consumption: supply_mpa must be positive")
    rows = []
    for c in cylinders(scene):
        out = len(tl.signal(c.extended).rising_edges())
        back = len(tl.signal(c.retracted).rising_edges())
        out_l, back_l = c.stroke_l(supply_mpa)
        tube_l = 0.0
        if c.tube_mm is not None and c.tube_m is not None:
            tube_l = math.pi / 4.0 * c.tube_mm[1] ** 2 * c.tube_m * 1000.0 * supply_mpa / 0.1 * 1e-6
        rows.append({
            "name": c.name, "model": c.model, "bore_mm": c.bore_mm, "rod_mm": c.rod_mm, "stroke_mm": c.stroke_mm,
            "out": out, "back": back, "out_l": round(out_l, 4), "back_l": round(back_l, 4),
            "tube_l": round(tube_l, 4), "total_l": round(out * out_l + back * back_l, 4),
            "required_l_min": round(max(out_l, back_l) / c.time_s * 60.0, 2),
        })
    total = sum(row["total_l"] for row in rows)
    duration = float(tl.duration)
    return {
        "supply_mpa": float(supply_mpa), "duration_s": duration, "rows": rows, "total_l": round(total, 4),
        "average_l_min": round(total / duration * 60.0, 3) if duration > 0 else 0.0,
    }


def _ratings(scene, supply_mpa: float) -> list[dict]:
    rows = []
    for c in cylinders(scene):
        thrust, load, ratio = c.thrust_n(supply_mpa), c.load_n(), c.load_ratio(supply_mpa)
        rows.append({
            "name": c.name, "model": c.model, "bore_mm": c.bore_mm, "rod_mm": c.rod_mm, "stroke_mm": c.stroke_mm,
            "time_s": c.time_s, "speed_mm_s": round(c.stroke_mm / c.time_s, 1),
            "load_kg": c.load_kg, "friction": c.friction,
            "thrust_out_n": round(thrust[0], 1), "thrust_back_n": round(thrust[1], 1),
            "load_out_n": None if load is None else round(load[0], 1),
            "load_back_n": None if load is None else round(load[1], 1),
            "ratio_out": None if ratio is None else round(ratio[0], 3),
            "ratio_back": None if ratio is None else round(ratio[1], 3),
            "limit": c.limit(),
        })
    return rows


def _cell(value, form: str = "g") -> str:
    return "—" if value is None else format(value, form)


def report_section(scene, tl=None, *, supply_mpa: float = 0.5, title: str = "Pneumatics") -> dict:
    """The cylinders as a section of a cell report
    (`scene.cell_report(..., sections=[...])`): each one's thrust, load
    and load ratio at `supply_mpa` with what `check` finds, and — given
    the baked timeline `tl` — the air the cycle uses. Markdown and JSON."""
    ratings = _ratings(scene, supply_mpa)
    findings = check(scene, supply_mpa=supply_mpa)
    air = air_consumption(scene, tl, supply_mpa=supply_mpa) if tl is not None else None
    lines = [f"Supply {supply_mpa:g} MPa. Load ratio = load / (piston area x supply pressure); "
             "selected to 0.5 for a moved load, 1.0 on a guided horizontal stroke.", ""]
    if not ratings:
        lines.append("No cylinders.")
    else:
        lines += ["| cylinder | model | bore x stroke mm | stroke s | load kg | thrust out / back N | "
                  "load out / back N | ratio out / back | limit |",
                  "|---|---|---|---|---|---|---|---|---|"]
        for r in ratings:
            lines.append(
                f"| {r['name']} | {r['model'] or '—'} | {_cell(r['bore_mm'])} x {_cell(r['stroke_mm'])} | "
                f"{_cell(r['time_s'])} | {_cell(r['load_kg'])} | {r['thrust_out_n']:.1f} / {r['thrust_back_n']:.1f} | "
                f"{_cell(r['load_out_n'], '.1f')} / {_cell(r['load_back_n'], '.1f')} | "
                f"{_cell(r['ratio_out'], '.2f')} / {_cell(r['ratio_back'], '.2f')} | {r['limit']:g} |")
    if air is not None and air["rows"]:
        lines += ["", f"Air over the {air['duration_s']:.2f} s timeline: **{air['total_l']:.2f} L (ANR)**, "
                      f"{air['average_l_min']:.2f} L/min (ANR) on average.", "",
                  "| cylinder | strokes out / back | L a stroke out / back | of which tube L | total L | "
                  "required L/min |",
                  "|---|---|---|---|---|---|"]
        for r in air["rows"]:
            lines.append(f"| {r['name']} | {r['out']} / {r['back']} | {r['out_l']:.3f} / {r['back_l']:.3f} | "
                         f"{r['tube_l']:.3f} | {r['total_l']:.2f} | {r['required_l_min']:.1f} |")
    if findings:
        lines += ["", "| severity | code | finding |", "|---|---|---|"]
        lines += [f"| {f.severity} | {f.code} | {f.message} |" for f in findings]
    data = {"supply_mpa": float(supply_mpa), "cylinders": ratings, "findings": [f.to_dict() for f in findings]}
    if air is not None:
        data["air"] = air
    return {"title": title, "markdown": "\n".join(lines), "json": data}
