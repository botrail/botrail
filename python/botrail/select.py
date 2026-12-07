"""Requirements derived from the cell, and the selection check.

botrail does not choose parts. It derives what every bill-of-materials line
must be able to do — from the cell the part sits in — compares that with what
the chosen part says it can do, and reports where the two disagree or where
it does not know. Choosing stays with the person, the agent or the vendor;
:mod:`botrail.catalog` finds the real candidates to choose from.

    req = scene.requirements()          # one row per BOM line
    print(req.to_markdown())
    req["tool"].minimum                 # {"payload_kg": 2.3, "stroke_mm": 150.0}
    report = scene.check()              # I/O lint + sequences + parts + requirements
    assert report.ok, report.to_markdown()

**Vocabulary.** A requirement names a spec the catalog names too, so a value
read from a catalog package (`Robot.from_catalog`, `bt.parts.*(catalog=...)`,
`bt.catalog.Product.identify`) or typed by hand on `set_part(...)` lands in the
same column. The keys, and the attribute names that answer them
(:data:`ALIASES`):

| requirement            | derived from                                               | answered by                                  |
|------------------------|------------------------------------------------------------|----------------------------------------------|
| `payload_kg`           | tool mass + the heaviest part the robot grasps (a dual-arm product: its most loaded arm — that arm's tools and grasps); parts riding a vehicle's deck at start; a formation platform's share of the load it carries | `payload_kg`                                 |
| `cooperative_units`    | the platforms of a formation (`add_formation`) under one load | `cooperative_units`                          |
| `cooperative_payload_kg` | the load a formation carries                              | `cooperative_payload_kg`                     |
| `reach_mm`             | the farthest taught target from the base, plus a margin; the table of a machining centre (or the spindle of a lathe) in the cell, through its opening | `reach_mm`                                   |
| `stroke_mm`            | the smallest side of the grasped parts (parallel gripper)  | `stroke_mm`, `opening_mm`                    |
| `sensing_range_mm`     | a beam sensor's span                                       | `sensing_range_mm`, `range_mm`, `max_range_mm` |
| `range_mm`             | a light curtain's span / an area sensor's half-diagonal    | `range_mm`, `max_range_mm`, `sensing_range_mm` |
| `protective_height_mm` | a light curtain's post height                              | `protective_height_mm`, `height_mm`          |
| `scan_fov_deg`         | a lidar's authored sweep angle                             | `scan_fov_deg`                               |
| `length_mm`, `width_mm`| a conveyor's zone along and across its belt                | `length_mm` / `width_mm`, `belt_width_mm`    |
| `speed_mps`            | a conveyor's belt speed, an axis speed                     | `max_speed_mps`, `speed_max_mps`, `speed_mps`|
| `max_speed_mps`        | a vehicle's travel speed                                   | the same                                     |
| `max_climb_mps`        | an aerial vehicle's climb rate                             | the same                                     |
| `max_descent_mps`      | an aerial vehicle's descent rate                           | the same                                     |
| `flight_time_min`      | an aerial vehicle's airborne time per cycle, from the baked timeline (`requirements(timeline=tl)`) | the same |
| `load_kg`              | parts on a conveyor / an axis; robots standing on a pedestal | `load_kg`, `capacity_kg`, `max_load_kg`, `payload_kg` |
| `torque_nm`            | a screwdriver's tightening torque: the joint torque on the screws it drives (`bt.assembly.fasten`) | `torque_max_nm`, `max_torque_nm`, `torque_nm` |
| `screw_length_mm`, `thread_max_mm` (≥) / `thread_min_mm` (≤) | the longest screw, the largest and smallest thread the screwdriver has to take | `screw_length_mm`, `thread_max_mm`, `thread_min_mm` |
| `di` `do` `ai` `ao` `safe_di` `safe_do` | points assigned to an I/O node                | the node's declared channels                 |

Every requirement is a minimum (`>=`) unless noted. The derivations are
geometric and deterministic — no sizing, no safety evaluation; a value that
cannot be derived (a grasped part without `mass_kg`) is reported as a note,
never guessed.
"""

from __future__ import annotations

import json
import math
from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional, Union

__all__ = [
    "ALIASES",
    "CheckReport",
    "Finding",
    "Requirement",
    "Requirements",
    "Row",
    "check",
    "requirements",
]

#: Requirement key -> the part attributes that answer it, in priority order.
ALIASES: dict[str, tuple[str, ...]] = {
    "payload_kg": ("payload_kg",),
    "reach_mm": ("reach_mm",),
    # Arms a dual-arm product must have: the arms the cell's motions use.
    "arm_count": ("arm_count",),
    "stroke_mm": ("stroke_mm", "opening_mm"),
    # A hand's widest opening across its grasp surfaces — the multifinger
    # analogue of a parallel gripper's stroke (design-grasping.md G2).
    "aperture_mm": ("aperture_mm",),
    # Holding force the grasp must apply; answered by the gripper's stated
    # capability (max first; a min-only figure still answers conservatively).
    "grip_force_n": ("grip_force_max_n", "grip_force_min_n"),
    "sensing_range_mm": ("sensing_range_mm", "range_mm", "max_range_mm"),
    "fov_deg": ("fov_h_deg", "hfov_deg", "fov_deg"),
    "resolution_h_px": ("resolution_h_px",),
    "resolution_v_px": ("resolution_v_px",),
    "max_range_mm": ("max_range_mm",),
    "min_range_mm": ("min_range_mm",),
    "scan_fov_deg": ("scan_fov_deg",),
    "range_mm": ("range_mm", "max_range_mm", "sensing_range_mm"),
    "protective_height_mm": ("protective_height_mm", "height_mm"),
    "length_mm": ("length_mm",),
    "width_mm": ("width_mm", "belt_width_mm"),
    "speed_mps": ("max_speed_mps", "speed_max_mps", "speed_mps"),
    "max_speed_mps": ("max_speed_mps", "speed_max_mps", "speed_mps"),
    # The heights a machine with a torso works at, hand over floor: the
    # product's lowest must be no higher than the cell's, its highest no
    # lower.
    "vertical_reach_min_mm": ("vertical_reach_min_mm",),
    "vertical_reach_max_mm": ("vertical_reach_max_mm",),
    "max_climb_mps": ("max_climb_mps",),
    "max_descent_mps": ("max_descent_mps",),
    "flight_time_min": ("flight_time_min",),
    # Load sharing (design-cooperative-transport.md): how many platforms may
    # carry one load together, and how much, as the vendor states it.
    "cooperative_units": ("cooperative_units",),
    "cooperative_payload_kg": ("cooperative_payload_kg",),
    "load_kg": ("load_kg", "capacity_kg", "max_load_kg", "payload_kg"),
    # A screwdriver's tightening torque and the screws it takes (the
    # joint's torque lands on the screw lines — `bt.assembly.fasten`).
    "torque_nm": ("torque_max_nm", "max_torque_nm", "torque_nm"),
    "screw_length_mm": ("screw_length_mm", "max_screw_length_mm", "screw_length_max_mm"),
    "thread_max_mm": ("thread_max_mm",),
    "thread_min_mm": ("thread_min_mm",),
    "output_a": ("output_a", "current_a"),
    # The robot cable a placed controller box needs, arm base to box.
    "cable_m": ("cable_m", "cable_length_m"),
    "di": ("di",),
    "do": ("do",),
    "ai": ("ai",),
    "ao": ("ao",),
    "safe_di": ("safe_di",),
    "safe_do": ("safe_do",),
}

_SEVERITY_ORDER = {"error": 0, "warning": 1, "info": 2}
_EPS = 1e-9


# ---------------------------------------------------------------- results


@dataclass
class Requirement:
    """One thing a BOM line must be able to do, and whether its part can."""

    key: str
    value: float
    op: str = ">="
    basis: str = ""
    provided: Optional[float] = None
    provided_key: Optional[str] = None
    #: `ok` | `short` | `unknown` (identified part, no value) | `unidentified`
    status: str = "unknown"
    #: Whether `findings()` reports a shortfall. An I/O node's channel
    #: capacity is the I/O report's business, so those are derived for the
    #: table but not linted twice.
    lint: bool = True

    @property
    def ok(self) -> bool:
        return self.status == "ok"

    def to_dict(self) -> dict[str, Any]:
        return {
            "key": self.key,
            "op": self.op,
            "value": self.value,
            "basis": self.basis,
            "provided": self.provided,
            "provided_key": self.provided_key,
            "status": self.status,
        }

    def __str__(self) -> str:
        return f"{self.key} {self.op} {_fmt(self.value)}"


@dataclass
class Row:
    """One bill-of-materials line with what the cell asks of it."""

    target: str
    names: list[str]
    kind: str
    category: str
    qty: int
    identified: bool
    catalog: Optional[str]
    manufacturer: Optional[str]
    model: Optional[str]
    attributes: dict[str, Any] = field(default_factory=dict)
    requirements: list[Requirement] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)

    @property
    def minimum(self) -> dict[str, float]:
        """The `>=` requirements as `{key: value}` — what `bt.catalog.search(**row.minimum)` takes."""
        return {r.key: r.value for r in self.requirements if r.op == ">="}

    @property
    def status(self) -> str:
        """`ok` | `short` | `unknown` | `unidentified` | `none` (nothing derived)."""
        if not self.requirements:
            return "none" if self.identified else "unidentified"
        if not self.identified:
            return "unidentified"
        if any(r.status == "short" for r in self.requirements):
            return "short"
        if any(r.status == "unknown" for r in self.requirements):
            return "unknown"
        return "ok"

    @property
    def ok(self) -> bool:
        return self.status in ("ok", "none")

    def to_dict(self) -> dict[str, Any]:
        return {
            "target": self.target,
            "names": list(self.names),
            "kind": self.kind,
            "category": self.category,
            "qty": self.qty,
            "identified": self.identified,
            "catalog": self.catalog,
            "manufacturer": self.manufacturer,
            "model": self.model,
            "status": self.status,
            "requirements": [r.to_dict() for r in self.requirements],
            "notes": list(self.notes),
        }


@dataclass
class Finding:
    severity: str
    code: str
    message: str
    target: Optional[str] = None

    def to_dict(self) -> dict[str, Any]:
        d: dict[str, Any] = {"severity": self.severity, "code": self.code, "message": self.message}
        if self.target is not None:
            d["target"] = self.target
        return d


class Requirements:
    """What the cell asks of every BOM line — the result of :func:`requirements`."""

    def __init__(
        self, rows: list[Row], *, margin: float, sequences: list[str], problems: Optional[list[Finding]] = None
    ) -> None:
        self.rows = rows
        self.margin = margin
        self.sequences = sequences
        #: What the cell asks that no part can answer — a formation's load
        #: off its supports (`load_off_support`, error).
        self.problems: list[Finding] = list(problems or [])

    def __iter__(self) -> Iterator[Row]:
        return iter(self.rows)

    def __len__(self) -> int:
        return len(self.rows)

    def __getitem__(self, name: str) -> Row:
        """The row for a BOM line — by its first name or any resident merged into it."""
        for row in self.rows:
            if row.target == name or name in row.names:
                return row
        raise KeyError(f"no BOM line named {name!r} (lines: {[r.target for r in self.rows]})")

    def __contains__(self, name: object) -> bool:
        return any(r.target == name or name in r.names for r in self.rows)

    # ------------------------------------------------------------ views

    def short(self) -> list[Row]:
        return [r for r in self.rows if r.status == "short"]

    def unknown(self) -> list[Row]:
        return [r for r in self.rows if r.status == "unknown"]

    def unidentified(self) -> list[Row]:
        return [r for r in self.rows if not r.identified]

    @property
    def ok(self) -> bool:
        """No line falls short of what the cell asks (unknowns do not count),
        and nothing is asked that no part can answer."""
        return not self.short() and not self.problems

    def findings(self) -> list[Finding]:
        """`spec_short` (error), `spec_unknown` (warning) and
        `requirement_incomplete` (info), in row order, after the cell's
        own problems (`load_off_support`, error). An I/O node's
        channel capacity gets no spec finding — the I/O report already
        lints it — but its robot cable does."""
        out: list[Finding] = list(self.problems)
        for row in self.rows:
            for r in row.requirements:
                if not r.lint:
                    continue
                if r.status == "short":
                    out.append(
                        Finding(
                            "error",
                            "spec_short",
                            f"{row.target}: {r.key} {_fmt(r.provided)} < required {_fmt(r.value)}"
                            f" ({r.basis})",
                            row.target,
                        )
                    )
                elif r.status == "unknown":
                    out.append(
                        Finding(
                            "warning",
                            "spec_unknown",
                            f"{row.target}: needs {r}" + (f" ({r.basis})" if r.basis else "")
                            + f" but the part does not say — add {r.key}= on set_part or pick a catalog item",
                            row.target,
                        )
                    )
            for note in row.notes:
                out.append(Finding("info", "requirement_incomplete", f"{row.target}: {note}", row.target))
        return out

    # ---------------------------------------------------------- formats

    def to_markdown(self) -> str:
        lines = [
            "| line | category | requirement | basis | provided | status |",
            "|---|---|---|---|---|---|",
        ]
        for row in self.rows:
            label = row.target + (f" (x{row.qty})" if row.qty > 1 else "")
            if not row.requirements:
                lines.append(f"| {label} | {row.category} | — | | | {row.status} |")
                continue
            for i, r in enumerate(row.requirements):
                provided = "" if r.provided is None else _fmt(r.provided)
                if r.provided_key and r.provided_key != r.key:
                    provided += f" ({r.provided_key})"
                lines.append(
                    f"| {label if i == 0 else ''} | {row.category if i == 0 else ''} | {r} | {r.basis} |"
                    f" {provided} | {r.status} |"
                )
        notes = [f"- {row.target}: {n}" for row in self.rows for n in row.notes]
        if notes:
            lines += ["", "Notes:", *notes]
        return "\n".join(lines) + "\n"

    def to_json(self) -> str:
        return json.dumps(
            {
                "margin": self.margin,
                "sequences": list(self.sequences),
                "rows": [row.to_dict() for row in self.rows],
            },
            indent=2,
        )

    def to_csv(self) -> str:
        import csv
        import io

        buf = io.StringIO()
        w = csv.writer(buf)
        w.writerow(["line", "category", "qty", "identified", "requirement", "op", "value", "basis", "provided", "status"])
        for row in self.rows:
            if not row.requirements:
                w.writerow([row.target, row.category, row.qty, row.identified, "", "", "", "", "", row.status])
            for r in row.requirements:
                w.writerow(
                    [row.target, row.category, row.qty, row.identified, r.key, r.op, _fmt(r.value), r.basis,
                     "" if r.provided is None else _fmt(r.provided), r.status]
                )
        return buf.getvalue()

    def save(self, path: Union[str, Path], format: Optional[str] = None) -> None:
        path = Path(path)
        fmt = (format or path.suffix.lstrip(".") or "md").lower()
        if fmt in ("md", "markdown"):
            text = self.to_markdown()
        elif fmt == "json":
            text = self.to_json()
        elif fmt == "csv":
            text = self.to_csv()
        else:
            raise ValueError(f"unknown format {fmt!r} — use md, json or csv")
        path.write_text(text, encoding="utf-8")


class CheckReport:
    """Every static check of a cell in one list — what `botrail check` prints."""

    def __init__(self, findings: list[Finding], requirements: Requirements) -> None:
        self.findings = findings
        self.requirements = requirements

    @property
    def ok(self) -> bool:
        return not self.errors()

    def errors(self) -> list[Finding]:
        return [f for f in self.findings if f.severity == "error"]

    def warnings(self) -> list[Finding]:
        return [f for f in self.findings if f.severity == "warning"]

    def infos(self) -> list[Finding]:
        return [f for f in self.findings if f.severity == "info"]

    def __len__(self) -> int:
        return len(self.findings)

    def __iter__(self) -> Iterator[Finding]:
        return iter(self.findings)

    def to_dict(self) -> dict[str, Any]:
        req = self.requirements
        return {
            "ok": self.ok,
            "findings": [f.to_dict() for f in self.findings],
            "requirements": {
                "lines": len(req),
                "short": len(req.short()),
                "unknown": len(req.unknown()),
                "unidentified": len(req.unidentified()),
            },
        }

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), indent=2)

    def to_markdown(self) -> str:
        counts = {s: len([f for f in self.findings if f.severity == s]) for s in _SEVERITY_ORDER}
        head = ("ok" if self.ok else "FAIL") + " — " + ", ".join(f"{n} {s}" for s, n in counts.items() if n)
        if not self.findings:
            return head + " — no findings\n"
        lines = [head, "", "| severity | code | message |", "|---|---|---|"]
        lines += [f"| {f.severity} | {f.code} | {f.message} |" for f in self.findings]
        return "\n".join(lines) + "\n"


# ------------------------------------------------------------- derivation


def requirements(
    scene, *, sequences: Optional[list[str]] = None, margin: float = 0.1, timeline=None,
    cable_slack_m: float = 1.0,
) -> Requirements:
    """Derive what every BOM line must be able to do from the cell it is in,
    and compare it with what the chosen part says (its catalog specs or the
    attributes typed on `set_part`).

    `sequences` limits the programs whose grasps and I/O points are counted
    (default: all). `margin` is added to the reach and flight-time
    requirements (0.1 = 10 %). `timeline` is an optional baked
    `simulate_sequences` result: cycle facts only it can supply — an aerial
    vehicle's airborne time — are derived from it, and left as a note when
    it is absent. `cable_slack_m` is what a placed controller's robot cable
    needs beyond the run along the axes from the arm's base to the box (a
    drop, a loop, the terminations). Nothing is chosen and nothing is
    sized: a number the cell cannot supply (a grasped part with no
    `mass_kg`) becomes a note, not a guess.
    """
    if margin < 0:
        raise ValueError("margin must be >= 0")
    if cable_slack_m < 0:
        raise ValueError("cable_slack_m must be >= 0")
    cell = _Cell(scene, sequences, timeline)
    cell.cable_slack_m = float(cable_slack_m)
    rows: list[Row] = []
    for bom_row in scene.bom().rows:
        names = list(bom_row["names"])
        category = bom_row["category"] or ""
        kind = cell.kind_of(names[0], category)
        identified = bool(bom_row.get("catalog") or bom_row.get("model") or bom_row.get("manufacturer"))
        if category in ("", "vehicle", "robot"):
            # The derived default categories. An aerial machine is shopped
            # in one aisle: narrow them so `search_for` looks there. A
            # category an author or a catalog identity stated is never one
            # of these, so it is never overridden.
            category = cell.category_hint(names[0], kind) or category
        reqs: list[Requirement] = []
        notes: list[str] = []
        for name in names:
            r, n = cell.derive(name, kind, category, margin)
            reqs += r
            notes += n
        reqs = _merge(reqs)
        attributes = dict(bom_row.get("attributes") or {})
        if kind == "io_node":
            # A node's "provided" is what it declares: its channels by kind.
            attributes = {**cell.node_capacity(names[0]), **attributes}
        for r in reqs:
            key, value = _provided(attributes, r.key)
            r.provided, r.provided_key = value, key
            if not identified:
                r.status = "unidentified"
            elif value is None:
                r.status = "unknown"
            else:
                r.status = "ok" if _satisfies(r, value) else "short"
        rows.append(
            Row(
                target=names[0],
                names=names,
                kind=kind,
                category=category,
                qty=int(bom_row.get("qty") or 1),
                identified=identified,
                catalog=bom_row.get("catalog"),
                manufacturer=bom_row.get("manufacturer"),
                model=bom_row.get("model"),
                attributes=attributes,
                requirements=reqs,
                notes=_dedupe(notes),
            )
        )
    return Requirements(rows, margin=margin, sequences=cell.sequence_names, problems=cell.formation_problems())


def check(
    scene, *, sequences: Optional[list[str]] = None, timeline=None,
    cable_slack_m: float = 1.0, service_clearance_m: float = 0.9,
) -> CheckReport:
    """Every static check in one report: the I/O lint, each sequence walked
    for dangling references, unidentified equipment lines (with what the
    cell asks of them), the requirement comparison, and the placement of
    the cabinets — a controller nobody has placed (`controller_unplaced`),
    and the service space in front of a control cabinet's or controller's
    door blocked by something (`service_space`; `service_clearance_m`
    deep, or what the part states as `service_clearance_mm`). `timeline`
    (a baked cycle) adds the cycle-fact requirements — an aerial vehicle's
    flight time; `cable_slack_m` is the robot cable allowance beyond the
    run from arm to box. Errors make `ok` false; `botrail check` prints
    exactly this."""
    if service_clearance_m < 0:
        raise ValueError("service_clearance_m must be >= 0")
    findings: list[Finding] = []
    io_error: Optional[str] = None
    try:
        report = scene.io_report(sequences) if sequences is not None else scene.io_report()
        findings += [Finding(f.severity, f.code, f.message) for f in report.findings]
    except ValueError as e:
        io_error = str(e)
        findings.append(Finding("error", "io_derivation", io_error))
    for name in sequences if sequences is not None else scene.sequence_names:
        # A sequence that cannot even be walked is an error, not a surprise
        # at bake time: `io_points` derives per program and validates the
        # references on the way.
        try:
            scene.io_points(sequences=[name])
        except ValueError as e:
            if io_error is None:
                findings.append(Finding("error", "sequence", f"{name}: {e}", name))
    req = requirements(scene, sequences=sequences, timeline=timeline, cable_slack_m=cable_slack_m)
    unidentified = {tuple(r["names"]) for r in scene.bom().unidentified()}
    for row in req.rows:
        if tuple(row.names) in unidentified:
            message = f"{', '.join(row.names)} ({row.category}) has no maker, model or catalog reference"
            if row.requirements:
                message += " — needs " + ", ".join(str(r) for r in row.requirements)
            findings.append(Finding("info", "unidentified_part", message, row.target))
    findings += req.findings()
    findings += _placement_findings(scene, sequences, req, service_clearance_m)
    # A tool whose installation documents require a part that is missing from
    # its attachment path (a bare 2F-85 without its coupling) is a warning:
    # the product says so, and the cell as authored cannot be built that way.
    from .mounting import report as mounting_report

    for item in mounting_report(scene).items:
        if item.status == "fail":
            code = "required_part_missing" if item.key.startswith("required:") else item.key
            findings.append(Finding("warning", code, item.message, item.target))
    # The routes: bends, exits, lengths, clashes at the current poses, and
    # the connections placed but not yet routed (`route_unrouted`, info).
    for f in json.loads(scene._routing_report_json())["findings"]:
        findings.append(Finding(f["severity"], f["code"], f"{f['route']}: {f['message']}", f["route"]))
    if timeline is not None:
        # The moving spans over the baked cycle: free length, twist, and the
        # rope replay's bends, stretch, sag and contact — each at its time.
        for f in json.loads(scene._routing_timeline_report_json(timeline))["findings"]:
            findings.append(Finding(f["severity"], f["code"], f"{f['route']}: {f['message']}", f["route"]))
    # The connection plan's failed checks — a supply range outside what the
    # load accepts, two supplies into one load — as warnings: the plan is a
    # declaration to review, not the bake.
    from .connections import report as connection_report

    for c in connection_report(scene).checks:
        if c["status"] == "fail":
            findings.append(Finding("warning", "connection", f"{c['target']}: {c['message']}", c["target"]))
    return CheckReport(findings, req)


def _placement_findings(scene, sequences, req: "Requirements", clearance_m: float) -> list[Finding]:
    """Where the cabinets stand. A robot controller nobody has placed (the
    derived `<robot>/controller` line, or a declared node without `place`)
    is an info; a control cabinet or controller whose door face
    (`<name>/front`) has something standing in the service space in front
    of it is a warning. The space is the door's width by the box's height,
    `clearance_m` deep — or what the part states as `service_clearance_mm`,
    the maker's own figure from a catalog pack."""
    out: list[Finding] = []
    cell = _Cell(scene, sequences)
    frames = set(scene.frames)
    for row in req.rows:
        name = row.target
        if row.category == "robot_controller":
            node = cell.nodes.get(name)
            if node is None or not node.get("place"):
                out.append(
                    Finding(
                        "info",
                        "controller_unplaced",
                        f"{name}: the controller is not placed — bt.parts.controller(scene, {name!r}, ...) "
                        "puts the box on the floor plan, or place= on add_io_node names where it stands",
                        name,
                    )
                )
                continue
        elif row.category != "structure.cabinet":
            continue
        front = f"{name}/front"
        extent = cell.extent_of(f"{name}/body")
        if front not in frames or extent is None:
            continue
        stated = _number(row.attributes.get("service_clearance_mm"))
        depth = stated / 1000.0 if stated is not None else float(clearance_m)
        if depth <= 0:
            continue
        w, _, h = extent
        (fx, fy, fz), q = scene.frame(front)
        # The door faces the frame's -Y: the space is the box that side of it.
        ox, oy, oz = _rotate(q, (0.0, -depth / 2.0, 0.0))
        centre = (fx + ox, fy + oy, fz + oz + h / 2.0)
        blockers = cell.obstacles_meeting(centre, q, (w, depth, h), exclude=f"{name}/")
        if blockers:
            shown = ", ".join(blockers[:3]) + (f" and {len(blockers) - 3} more" if len(blockers) > 3 else "")
            out.append(
                Finding(
                    "warning",
                    "service_space",
                    f"{name}: {_fmt(depth)} m in front of {front} is blocked by {shown}",
                    name,
                )
            )
    return out


# ----------------------------------------------------------------- the cell


class _Cell:
    """Everything the derivations read, indexed once from the project JSON."""

    def __init__(self, scene, sequences: Optional[list[str]], timeline=None) -> None:
        self.scene = scene
        self.timeline = timeline
        self.project = json.loads(scene._project_json())
        self.robots: list[str] = list(scene.robots)
        self.default_robot = self.robots[0] if self.robots else None
        all_sequences = {s["name"]: s for s in self.project.get("sequences") or []}
        if sequences is None:
            self.sequences = list(all_sequences.values())
        else:
            missing = [s for s in sequences if s not in all_sequences]
            if missing:
                raise ValueError(f"unknown sequence(s) {missing} (have {sorted(all_sequences)})")
            self.sequences = [all_sequences[s] for s in sequences]
        self.sequence_names = [s["name"] for s in self.sequences]
        self.obstacles: dict[str, dict] = {o["name"]: o for o in self.project.get("obstacles") or []}
        self.sensors: dict[str, dict] = {s["name"]: s["kind"] for s in self.project.get("sensors") or []}
        self.cameras: dict[str, dict] = {c["name"]: c for c in self.project.get("cameras") or []}
        self.lidars: dict[str, dict] = {l["name"]: l for l in self.project.get("lidars") or []}
        self.devices: dict[str, dict] = {d["name"]: d["kind"] for d in self.project.get("devices") or []}
        self.mounts: dict[str, dict] = {
            (r.get("name") or self.default_robot): r["mount"]
            for r in self.project.get("robots") or []
            if r.get("mount")
        }
        io = self.project.get("io") or {}
        self.nodes: dict[str, dict] = {n["name"]: n for n in io.get("nodes") or []}
        self.parts: dict[tuple[str, str], dict] = {(p["target"], p["kind"]): p for p in scene.parts()}
        self.bom_rows: list[dict] = list(scene.bom().rows)
        self.points = self._points(sequences)
        self._holds: dict[str, list[list[str]]] = {}
        self._tool_arms: dict[str, dict[str, Optional[str]]] = {}
        self._mass_cache: dict[str, tuple[str, Optional[float]]] = {}
        self.cable_slack_m = 1.0
        self._routing: Optional[dict] = None
        self._plan: Optional[dict] = None
        self._motion: Optional[dict] = None
        self._formation_loads: dict[str, Optional[dict]] = {}
        self.carriers: set[str] = {
            s["name"] for s in (self.plan.get("supports") or []) if s.get("kind") == "carrier"
        }

    @property
    def routing(self) -> dict:
        """The routing report (cable list rows and findings), read once."""
        if self._routing is None:
            self._routing = json.loads(self.scene._routing_report_json())
        return self._routing

    @property
    def plan(self) -> dict:
        """The routing plan as authored (specs, supports, routes), read once."""
        if self._plan is None:
            self._plan = json.loads(self.scene._routing_plan_json())
        return self._plan

    @property
    def motion(self) -> Optional[dict]:
        """The routing report over the baked cycle, when one was given."""
        if self.timeline is None:
            return None
        if self._motion is None:
            self._motion = json.loads(self.scene._routing_timeline_report_json(self.timeline, 0.05, 0.15))
        return self._motion

    def routed_cable(self, node: str, robots: list[str]) -> Optional[tuple[str, str, float]]:
        """The route that runs an arm's cable to its controller — one whose
        ends are a port on the robot and a port on the node (or on the box
        the node stands in) — as ``(route, robot, cut length)``, the longest
        when several arms share the cabinet."""
        place = (self.nodes.get(node) or {}).get("place")
        best = None
        for row in self.routing.get("routes") or []:
            ends = [row.get("from") or {}, row.get("to") or {}]
            robot = next((e["target"] for e in ends if e.get("target_kind") == "robot" and e["target"] in robots), None)
            box = any(e.get("target") == node or (place and e.get("target") == place) for e in ends)
            length = row.get("cut_length_m")
            if robot is None or not box or not isinstance(length, (int, float)):
                continue
            if best is None or length > best[2]:
                best = (row["name"], robot, float(length))
        return best

    def _points(self, sequences: Optional[list[str]]) -> list[dict]:
        try:
            text = self.scene.io_list("json", sequences) if sequences is not None else self.scene.io_list("json")
        except ValueError:
            return []
        try:
            return list(json.loads(text).get("points") or [])
        except (ValueError, AttributeError):
            return []

    # ------------------------------------------------------------ naming

    def kind_of(self, name: str, category: str) -> str:
        if name in self.robots:
            return "robot"
        head, _, tail = name.rpartition("/")
        if head in self.robots and tail.startswith("tool"):
            return "tool"
        # A tool on a tool — a gripper on a bracket (`arm/tool/tool2`).
        root, *chain = name.split("/")
        if root in self.robots and chain and all(seg.startswith("tool") for seg in chain):
            return "tool"
        if head in self.robots and tail == "controller":
            # The controller an arm needs before a cabinet is declared for
            # it: a node, sized from the points on the arm's implicit host.
            return "io_node"
        # An arm of a dual-arm robot assembled from catalog arms is its
        # own line, sized like a robot.
        if head in self.robots and tail in self.arms_of(head):
            return "robot"
        if name in self.carriers:
            return "carrier"
        kinds = [k for (t, k) in self.parts if t == name]
        if len(kinds) == 1:
            return kinds[0]
        if len(kinds) > 1:
            hint = _kind_hint(category)
            if hint in kinds:
                return hint
            return min(kinds)
        if name in self.devices:
            return "device"
        if name in self.sensors:
            return "sensor"
        if name in self.cameras:
            return "camera"
        if name in self.lidars:
            return "lidar"
        if name in self.nodes:
            return "io_node"
        if name in self.obstacles:
            return "obstacle"
        return "group"

    def vehicle_of(self, robot: str) -> Optional[str]:
        """The vehicle merged into this robot's BOM line — the machine *is*
        the robot: legs (a gait mount), running gear (a wheel mount), or the
        whole airframe (a rigid mount on a vehicle with no body of its own
        — a UAV). Mirrors `Scene::bom`,
        including the escape: a part pinned on the device keeps it a line of
        its own, so the robot does not absorb its requirements."""
        mount = self.mounts.get(robot)
        if not mount:
            return None
        device = mount.get("device")
        kind = self.devices.get(device)
        if not kind or kind.get("kind") != "vehicle" or (device, "device") in self.parts:
            return None
        if mount.get("gait") or mount.get("drive") or not kind.get("body"):
            return device
        return None

    def crew_of(self, robot: str) -> Optional[tuple[str, str]]:
        """`(formation, member vehicle)` when the robot rides a platform of a
        formation (`Scene.add_formation`)."""
        device = (self.mounts.get(robot) or {}).get("device")
        for name, kind in self.devices.items():
            if kind.get("kind") != "vehicle":
                continue
            if any(m.get("vehicle") == device for m in kind.get("members") or []):
                return name, device
        return None

    def formation_load(self, formation: str) -> Optional[dict]:
        """What a formation carries and how its platforms share it, measured
        where the formation starts (where it picks the load up): the heaviest
        hold of any robot riding a member, its mass and centre of mass (each
        mass part's bounds centre, weighted), the members' slots there, and
        each member's share — a rigid load on equally stiff supports (two:
        the lever; three: exact; more: the least-squares plane, stated).
        `None` when no crewmate holds anything."""
        if formation in self._formation_loads:
            return self._formation_loads[formation]
        kind = self.devices.get(formation) or {}
        members = [m.get("vehicle") for m in kind.get("members") or []]
        crew = {r: (self.mounts.get(r) or {}).get("device") for r in self.robots}
        best: Optional[tuple[float, list[str], list[str], list[str]]] = None
        for robot, device in crew.items():
            if device not in members:
                continue
            for hold in self.holds_of(robot):
                mass, names, unknown = self._carried(hold)
                if names and (best is None or mass > best[0]):
                    best = (mass, names, unknown, hold)
        frame = self._parked_frame(kind) if best else None
        if best is None or frame is None:
            self._formation_loads[formation] = None
            return None
        mass, names, unknown, hold = best
        # Each mass part once (a group's mass is one unit's), at the centre
        # of the bounds of what it covers.
        part_mass = {}
        for obj in hold:
            target, m = self.mass_part_of(obj)
            if m is not None:
                part_mass[target] = m
        moment = [0.0, 0.0]
        for target, m in part_mass.items():
            bounds = self.bounds_of_group(target)
            if bounds is None:
                continue
            (lo, hi) = bounds
            moment[0] += m * (lo[0] + hi[0]) / 2.0
            moment[1] += m * (lo[1] + hi[1]) / 2.0
        cog = (moment[0] / mass, moment[1] / mass) if mass > _EPS else (0.0, 0.0)
        position, quaternion = frame
        supports: dict[str, tuple[float, float]] = {}
        for m in kind.get("members") or []:
            slot = (m.get("slot") or {}).get("position") or [0.0, 0.0, 0.0]
            x, y, _ = _rotate(quaternion, (slot[0], slot[1], 0.0))
            supports[m["vehicle"]] = (position[0] + x, position[1] + y)
        shares = dict(zip(supports, _load_shares(list(supports.values()), mass, cog)))
        centre = (sum(p[0] for p in supports.values()) / len(supports), sum(p[1] for p in supports.values()) / len(supports))
        load = {
            "names": names,
            "unknown": unknown,
            "mass": mass,
            "cog": cog,
            "offset": math.hypot(cog[0] - centre[0], cog[1] - centre[1]),
            "supports": supports,
            "shares": shares,
        }
        self._formation_loads[formation] = load
        return load

    def _crew_share(self, robot: str, formation: str, member: str) -> tuple[list[Requirement], list[str]]:
        """What a formation asks of one of its platforms: its share of the
        load, how many platforms share it, and the whole load."""
        load = self.formation_load(formation)
        if load is None:
            return [], [f"formation `{formation}` carries nothing this robot's crew holds — no load share"]
        n = len(load["supports"])
        mass, share = load["mass"], load["shares"].get(member, 0.0)
        what = " + ".join(load["names"])
        model = "equally stiff supports" if n >= 4 else ("the lever between them" if n == 2 else "statics")
        reqs = [
            Requirement(
                "payload_kg",
                _round(max(share, 0.0), 1),
                basis=f"{_fmt(_round(share, 1))} kg of {what} {_fmt(_round(mass, 1))} kg on {n} platforms of "
                f"formation `{formation}`, its centre of mass {load['offset']:.2f} m off the platforms' "
                f"centre ({model})",
            ),
            Requirement("cooperative_units", float(n), basis=f"platforms under one load in formation `{formation}`"),
            Requirement(
                "cooperative_payload_kg", _round(mass, 1), basis=f"{what}, carried by formation `{formation}`"
            ),
        ]
        notes = []
        if load["unknown"]:
            notes.append(f"load share counts no mass for {', '.join(load['unknown'])} — give them mass_kg on set_part")
        return reqs, notes

    def formation_problems(self) -> list[Finding]:
        """A formation whose load's centre of mass lies outside its supports:
        a platform with a negative share lifts off — no part answers that."""
        out: list[Finding] = []
        for name, kind in self.devices.items():
            if kind.get("kind") != "vehicle" or not kind.get("members"):
                continue
            load = self.formation_load(name)
            if load is None:
                continue
            lifting = [(m, f) for m, f in load["shares"].items() if f < -_EPS]
            if lifting:
                who = ", ".join(f"`{m}` ({_fmt(_round(f, 1))} kg)" for m, f in lifting)
                out.append(
                    Finding(
                        "error",
                        "load_off_support",
                        f"formation `{name}`: the centre of mass of {' + '.join(load['names'])} "
                        f"({load['cog'][0]:.2f}, {load['cog'][1]:.2f}) is outside its supports — {who} would lift off",
                        name,
                    )
                )
        return out

    def mast_of(self, robot: str) -> Optional[str]:
        """The `mast` group of a forklift: a lift with no arm on it — the
        catalog's forklift packages name it so, and none of the machine's
        groups states a flange. A mast is not an arm."""
        try:
            model = self.scene.robot_of(robot)
        except ValueError:
            return None
        if "mast" not in model.groups or any(model.group(g).flange for g in model.groups):
            return None
        return "mast"

    def is_forklift(self, robot: str) -> bool:
        """A forklift: a robot that rolls its own vehicle (a wheel mount)
        and lifts with a mast rather than reaching with an arm."""
        return bool((self.mounts.get(robot) or {}).get("drive")) and self.mast_of(robot) is not None

    def category_hint(self, name: str, kind: str) -> Optional[str]:
        """A shopping aisle for a line the author left with the derived
        default category. The aerial machine has exactly one aisle, and so
        does a robot that rolls its own vehicle (a wheel mount): a forklift
        when it lifts with a mast, a mobile manipulator otherwise; other
        ground vehicles stay unhinted (cart, AGV or AMR is a choice)."""
        if kind == "device":
            device = self.devices.get(name)
        elif kind == "robot":
            ridden = self.vehicle_of(name)
            device = self.devices.get(ridden) if ridden else None
            if device and (self.mounts.get(name) or {}).get("drive"):
                return "vehicle.forklift" if self.mast_of(name) else "vehicle.mobile_manipulator"
        else:
            return None
        if device and device.get("kind") == "vehicle" and device.get("aerial"):
            return "vehicle.uav"
        return None

    def derive(self, name: str, kind: str, category: str, margin: float) -> tuple[list[Requirement], list[str]]:
        if kind == "robot":
            return self._robot(name, margin)
        if kind == "tool":
            return self._tool(name, category)
        if kind == "sensor":
            return self._sensor(name, category)
        if kind == "camera":
            return self._camera(name)
        if kind == "lidar":
            return self._lidar(name)
        if kind == "device":
            return self._device(name, margin)
        if kind == "io_node":
            reqs, notes = self._node(name)
            cable, cable_notes = self._controller(name)
            return reqs + cable, notes + cable_notes
        if kind == "carrier":
            return self._carrier(name)
        return self._structure(name, category)

    def _carrier(self, name: str) -> tuple[list[Requirement], list[str]]:
        """What the dress pack a carrier stands for must offer: a bore the
        bundle fits at 50 % fill and, over a baked cycle, the hose length
        between its holders, the stroke a retraction would take up, the
        twist per metre and the bend radius the replay showed. Derived for
        the table and for `search_for`, not linted: the route checks
        (`duct_fill`, `route_tension`, `route_twist`, `route_bend_moving`)
        already say the same about the lines in it."""
        from .routing import FILL_LIMIT, _hose_figures

        plan = self.plan
        carrier = next((s for s in plan.get("supports") or [] if s.get("name") == name), None)
        if carrier is None:
            return [], []
        specs = {s["name"]: s for s in plan.get("specs") or []}
        through = [
            r for r in plan.get("routes") or []
            if any(v.get("kind") == "support" and v.get("name") == name for v in r.get("via") or [])
        ]
        holders = carrier.get("holders") or []
        on = ", ".join(
            f"{h['robot']}/{h['link']}" if h.get("kind") == "link" else str(h.get("name")) for h in holders
        )
        reqs: list[Requirement] = []
        notes: list[str] = []
        if not through:
            return reqs, notes
        ods: list[float] = []
        for r in through:
            od = _number((specs.get(r["spec"]) or {}).get("od_m"))
            if od is None:
                notes.append(f"the bore counts no diameter for route {r['name']!r} — its spec states no od_mm")
            else:
                ods.append(od)
        if ods:
            needed = math.sqrt(sum(od * od for od in ods) / FILL_LIMIT) * 1000.0
            reqs.append(
                Requirement(
                    "inner_mm",
                    _round(needed, 1),
                    basis=f"{len(ods)} line(s) of {', '.join(f'{od * 1000:g}' for od in ods)} mm at "
                    f"{FILL_LIMIT * 100:.0f} % fill, dressed on {on}",
                    lint=False,
                )
            )
        motion = self.motion
        if motion is None:
            notes.append("free length, stroke and twist need the baked cycle — pass requirements(timeline=tl)")
            return reqs, notes
        figures = _hose_figures(motion.get("spans") or [], name)
        if figures is None:
            return reqs, notes
        reqs.append(
            Requirement(
                "free_length_m",
                _round(figures["free_length_m"], 2),
                basis="hose between the holders over the cycle: " + "; ".join(figures["free_basis"])
                + ", plus a bend radius at each end of every span",
                lint=False,
            )
        )
        i = figures["stroke_span"]
        reqs.append(
            Requirement(
                "stroke_m",
                _round(figures["stroke_m"], 3),
                basis=f"holders h{i} → h{i + 1} move {figures['stroke_m']:.3f} m over the cycle — what a "
                "retraction takes up (the loop's slack otherwise)",
                lint=False,
            )
        )
        if figures["twist_at"] is not None:
            i, deg, material = figures["twist_at"]
            reqs.append(
                Requirement(
                    "torsion_deg_m",
                    _round(figures["twist_deg_m"], 0),
                    basis=f"span h{i} → h{i + 1} twists {deg:.0f}° over {material:.2f} m of hose",
                    lint=False,
                )
            )
        if figures["bend_r_m"] is not None:
            i = figures["bend_span"]
            reqs.append(
                Requirement(
                    "bend_r_moving_mm",
                    _round(figures["bend_r_m"] * 1000.0, 0),
                    op="<=",
                    basis=f"the replay bends the hose to r = {figures['bend_r_m'] * 1000:.0f} mm in span h{i} → h{i + 1}",
                    lint=False,
                )
            )
        return reqs, notes

    def _screwdriver(self) -> list[Requirement]:
        """What the screws in the cell ask of a screwdriver: the joint
        torque on their lines, the longest of them, the thread range."""
        screws = [
            (target, part.get("attributes") or {})
            for (target, kind), part in self.parts.items()
            if kind == "obstacle" and (part.get("category") or "") == "fastener"
        ]
        reqs: list[Requirement] = []
        torques = [(t, _number(a.get("torque_nm"))) for t, a in screws]
        torques = [(t, v) for t, v in torques if v is not None]
        if torques:
            t, v = max(torques, key=lambda tv: tv[1])
            reqs.append(Requirement("torque_nm", _round(v, 3), basis=f"drives {t} at {_fmt(v)} N·m"))
        lengths = [(t, _number(a.get("length_mm"))) for t, a in screws]
        lengths = [(t, v) for t, v in lengths if v is not None]
        if lengths:
            t, v = max(lengths, key=lambda tv: tv[1])
            reqs.append(Requirement("screw_length_mm", _round(v, 1), basis=f"{t} is {_fmt(v)} mm long"))
        threads = [(t, _number(a.get("thread_mm"))) for t, a in screws]
        threads = [(t, v) for t, v in threads if v is not None]
        if threads:
            t, v = max(threads, key=lambda tv: tv[1])
            reqs.append(Requirement("thread_max_mm", _round(v, 2), basis=f"{t} is M{_fmt(v)}"))
            t, v = min(threads, key=lambda tv: tv[1])
            reqs.append(Requirement("thread_min_mm", _round(v, 2), op="<=", basis=f"{t} is M{_fmt(v)}"))
        return reqs

    # ------------------------------------------------------------ lookups

    def mass_part_of(self, obstacle: str) -> tuple[str, Optional[float]]:
        """Where an obstacle's mass comes from, as `(target, mass_kg)`: its
        own part, else the nearest group part above it that states a mass
        — one unit's mass, the group being the unit, not a copy for each
        piece under it. When nothing states one, the mass is `None` and
        the target is the part that should (the obstacle's own, else the
        nearest group's, else the obstacle itself)."""
        if obstacle in self._mass_cache:
            return self._mass_cache[obstacle]
        found: tuple[str, Optional[float]] = (obstacle, None)
        part = self.parts.get((obstacle, "obstacle"))
        if part is not None:
            found = (obstacle, _number((part.get("attributes") or {}).get("mass_kg")))
        if found[1] is None:
            named = part is not None
            prefix = obstacle
            while "/" in prefix:
                prefix = prefix.rsplit("/", 1)[0]
                group = self.parts.get((prefix, "group"))
                if group is None:
                    continue
                m = _number((group.get("attributes") or {}).get("mass_kg"))
                if m is not None:
                    found = (prefix, m)
                    break
                if not named:
                    found, named = (prefix, None), True
        self._mass_cache[obstacle] = found
        return found

    def mass_of(self, obstacle: str) -> Optional[float]:
        """`mass_kg` of an obstacle's own part, else of the nearest group
        part above it (one unit's mass, not the group total)."""
        return self.mass_part_of(obstacle)[1]

    def extent_of(self, obstacle: str) -> Optional[tuple[float, float, float]]:
        """The obstacle's own size (box sides, a cylinder's diameter and
        length, a sphere's diameter; a mesh's world AABB)."""
        entry = self.obstacles.get(obstacle)
        if entry is None:
            return None
        geometry = entry.get("geometry") or {}
        kind = geometry.get("kind")
        if kind == "box":
            size = geometry.get("size")
            return (float(size[0]), float(size[1]), float(size[2]))
        if kind == "cylinder":
            d = 2.0 * float(geometry.get("radius", 0.0))
            return (d, d, float(geometry.get("length", 0.0)))
        if kind == "sphere":
            d = 2.0 * float(geometry.get("radius", 0.0))
            return (d, d, d)
        try:
            lo, hi = self.scene.obstacle_bounds(obstacle)
        except ValueError:
            return None
        return (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2])

    def bounds_of_group(self, name: str) -> Optional[tuple[tuple[float, float, float], tuple[float, float, float]]]:
        """World AABB over the obstacle `name` and everything under `name/`."""
        lo = [math.inf] * 3
        hi = [-math.inf] * 3
        found = False
        for obstacle in self.obstacles:
            if obstacle == name or obstacle.startswith(name + "/"):
                try:
                    a, b = self.scene.obstacle_bounds(obstacle)
                except ValueError:
                    continue
                found = True
                for i in range(3):
                    lo[i] = min(lo[i], a[i])
                    hi[i] = max(hi[i], b[i])
        if not found:
            return None
        return (lo[0], lo[1], lo[2]), (hi[0], hi[1], hi[2])

    def arms_of(self, robot: str) -> list[str]:
        """The arms (planning groups) of a dual-arm robot; empty for a
        robot with one. A whole-body machine also groups its torso, its
        head, its hands and torso-with-arm composites: where the groups
        state a flange (a catalog package's arms do), only those are arms."""
        try:
            model = self.scene.robot_of(robot)
            groups = list(model.groups)
        except ValueError:
            return []
        if len(groups) <= 1 or self.mast_of(robot):
            return []
        flanged = [g for g in groups if model.group(g).flange]
        if flanged:
            return flanged
        # A group of free-spinning joints is running gear — a vehicle
        # package's wheels and castors, grouped chain by chain — not an arm.
        limits = dict(zip(model.joint_names, model.joint_limits))
        arms = [g for g in groups if any(limits.get(j) is not None for j in model.group(g).joints)]
        return arms if len(arms) > 1 else []

    def robot_and_arm(self, name: str) -> tuple[str, Optional[str]]:
        """A BOM line `robot/arm` (an arm mounted from the catalog) split
        into the robot and the arm; any other line is a whole robot."""
        robot, _, arm = name.rpartition("/")
        if robot and arm in self.arms_of(robot):
            return robot, arm
        return name, None

    def holds_of(self, robot: str, arm: Optional[str] = None) -> list[list[str]]:
        """What the robot holds at once: the objects attached to it now
        (one hold), then what each counted step's `attach` actions take
        together — a pallet's boards and the load on them go up as one.
        With `arm`, the holds of that arm."""
        key = robot if arm is None else f"{robot}/{arm}"
        if key in self._holds:
            return self._holds[key]
        tip = None
        if arm is not None:
            group = self.scene.robot_of(robot).group(arm)
            tip = group.flange or group.tip
        now: list[str] = []
        for obstacle, entry in self.obstacles.items():
            attached = entry.get("attached_to")
            if (
                attached
                and (attached.get("robot") or self.default_robot) == robot
                and (arm is None or attached.get("link") == tip)
            ):
                now.append(obstacle)
        holds: list[list[str]] = [now] if now else []
        for sequence in self.sequences:
            for step in _walk_steps(sequence.get("steps") or []):
                taken: list[str] = []
                for action in step.get("actions") or []:
                    if action.get("type") != "attach" or (action.get("robot") or self.default_robot) != robot:
                        continue
                    if arm is not None and action.get("group") != arm:
                        continue
                    obj = action.get("object")
                    if obj and obj not in taken:
                        taken.append(obj)
                if taken:
                    holds.append(taken)
        self._holds[key] = holds
        return holds

    def grasped_by(self, robot: str, arm: Optional[str] = None) -> list[str]:
        """Objects the robot holds now or grasps in a counted sequence —
        with `arm`, those that arm grasps."""
        names: list[str] = []
        for hold in self.holds_of(robot, arm):
            for obj in hold:
                if obj not in names:
                    names.append(obj)
        return names

    def taught_of(self, robot: str, arm: Optional[str] = None) -> list[tuple[str, list[float]]]:
        """`(motion, goal q)` of every taught segment of the robot's
        motions. With `arm`, the motions that move that arm: its own
        group's, whole-robot ones, and those of a composite that moves it
        together with the torso."""
        model = self.scene.robot_of(robot)
        mine = set(model.group(arm).joints) if arm is not None else set()
        taught: list[tuple[str, list[float]]] = []
        for motion in self.project.get("motions") or []:
            if (motion.get("robot") or self.default_robot) != robot:
                continue
            group = motion.get("group")
            if arm is not None and group not in (None, arm):
                if group not in model.groups or not mine <= set(model.group(group).joints):
                    continue
            for segment in motion.get("segments") or []:
                if segment.get("goal_positions"):
                    taught.append((str(motion["name"]), list(segment["goal_positions"])))
        return taught

    def heights_of(self, robot: str) -> list[tuple[float, str, str]]:
        """`(height, arm, motion)` of every taught hand position over the
        floor the machine stands on — its arms' tips, its vehicle's plane."""
        mount = self.mounts.get(robot) or {}
        offset = ((mount.get("offset") or {}).get("position") or [0.0, 0.0, 0.0])[2]
        floor = self.scene.robot_base_pose_of(robot)[0][2] - float(offset)
        model = self.scene.robot_of(robot)
        heights: list[tuple[float, str, str]] = []
        for arm in self.arms_of(robot) or [None]:
            try:
                tip = model.group(arm).tip if arm is not None else model.tcp_link
            except ValueError:
                continue
            for motion, q in self.taught_of(robot, arm):
                try:
                    position, _ = self.scene.link_pose_at(tip, q, robot=robot)
                except ValueError:
                    continue
                heights.append((float(position[2]) - floor, arm or robot, motion))
        return heights

    def fork_heights_of(self, robot: str) -> list[tuple[float, str]]:
        """`(height, step or motion)` of every position the cycle puts a
        forklift's fork seat (its TCP) at, over the floor it stands on:
        the targets of the ramps that drive its mast in the counted
        sequences — each ramp leaving the joints where it put them for the
        next — and the goals of any taught motion."""
        mount = self.mounts.get(robot) or {}
        offset = ((mount.get("offset") or {}).get("position") or [0.0, 0.0, 0.0])[2]
        floor = self.scene.robot_base_pose_of(robot)[0][2] - float(offset)
        model = self.scene.robot_of(robot)
        try:
            seat = model.tcp_link
        except ValueError:
            return []
        names = list(model.joint_names)
        rest = list(self.scene.joint_positions_of(robot))
        goals: list[tuple[list[float], str]] = [(q, motion) for motion, q in self.taught_of(robot)]
        for sequence in self.sequences:
            state = list(rest)
            for step in _walk_steps(sequence.get("steps") or []):
                for action in step.get("actions") or []:
                    if action.get("type") != "start_ramp" or (action.get("robot") or self.default_robot) != robot:
                        continue
                    for target in action.get("targets") or []:
                        if target.get("joint") in names:
                            state[names.index(target["joint"])] = float(target["value"])
                    goals.append((list(state), str(step.get("name") or "")))
        heights: list[tuple[float, str]] = []
        for q, where in goals:
            try:
                position, _ = self.scene.link_pose_at(seat, q, robot=robot)
            except ValueError:
                continue
            heights.append((float(position[2]) - floor, where))
        return heights

    def targets_of(
        self, robot: str, arm: Optional[str] = None
    ) -> tuple[list[tuple[float, float, float]], str, list[str]]:
        """Positions of every taught segment goal of the robot's motions,
        measured at the flange when the robot declares one (a reach spec
        is quoted to the flange, not past the tool), else at the TCP. With
        `arm`, the motions of that arm (and whole-robot ones), measured at
        the arm's own flange or tip."""
        notes: list[str] = []
        if arm is not None:
            group = self.scene.robot_of(robot).group(arm)
            link, where = (group.flange, "flange") if group.flange else (group.tip, "TCP")
        else:
            link, where = self._flange_link(robot), "flange"
            if link is None:
                try:
                    link = self.scene.robot_of(robot).tcp_link
                except ValueError:
                    link = None
                where = "TCP"
        targets: list[tuple[float, float, float]] = []
        for motion in self.project.get("motions") or []:
            owner = motion.get("robot") or self.default_robot
            if owner != robot:
                continue
            if arm is not None and motion.get("group") not in (None, arm):
                continue
            for segment in motion.get("segments") or []:
                q = segment.get("goal_positions")
                if not q:
                    continue
                if link is None:
                    notes.append(f"reach not derived — motion `{motion['name']}` is taught but the robot has no TCP link")
                    break
                try:
                    position, _ = self.scene.link_pose_at(link, list(q), robot=robot)
                except ValueError as e:
                    notes.append(f"reach skips motion `{motion['name']}`: {e}")
                    break
                targets.append((float(position[0]), float(position[1]), float(position[2])))
        return targets, where, notes

    def _flange_link(self, robot: str) -> Optional[str]:
        """The flange link a catalog robot declares (`None` for a plain URDF)."""
        for entry in self.project.get("robots") or []:
            if (entry.get("name") or self.default_robot) != robot:
                continue
            source = entry.get("source") or {}
            if source.get("kind") == "composite":
                return source.get("flange") or (source.get("base") or {}).get("flange")
            return source.get("flange")
        return None

    def node_capacity(self, node: str) -> dict[str, float]:
        """Declared channels of an I/O node, counted by kind (`di`, `do`,
        `ai`, `ao`, `safe_di`, `safe_do`)."""
        entry = self.nodes.get(node)
        if not entry:
            return {}
        counts: dict[str, float] = {}
        for channel in entry.get("channels") or []:
            kind = str(channel.get("kind") or "").lower()
            if kind in ("di", "do", "ai", "ao", "safe_di", "safe_do"):
                counts[kind] = counts.get(kind, 0.0) + 1.0
        return counts

    def tool_rows(self, robot: str) -> list[dict]:
        return [r for r in self.bom_rows if any(n.startswith(robot + "/tool") for n in r["names"])]

    def tool_units(self, robot: str) -> list[tuple[str, Optional[float]]]:
        """The robot's own tools, one by one, as `(line name, kg)`. A line
        of the bill merges identical products, so the same gripper on two
        robots — or on the two arms of one — is one row of two names: only
        the names under this robot count, each once."""
        units: list[tuple[str, Optional[float]]] = []
        for row in self.tool_rows(robot):
            mass = _number((row.get("attributes") or {}).get("mass_kg"))
            units += [(n, mass) for n in row["names"] if n.startswith(robot + "/tool")]
        return units

    def tool_arms(self, robot: str) -> dict[str, Optional[str]]:
        """Which arm each tool line of a robot hangs off (`{"yumi/tool":
        "left", "yumi/tool2": "right"}`): the group `attach_tool(group=)`
        named, a tool on a tool its carrier's — `None` where no arm was
        named. Follows the names `Scene.bom` gives the lines of a robot's
        provenance (its base, then each tool in the order it was attached)."""
        if robot in self._tool_arms:
            return self._tool_arms[robot]
        arms: dict[str, Optional[str]] = {}
        counter = 0

        def walk(source, name: str, arm: Optional[str]) -> None:
            nonlocal counter
            if not isinstance(source, dict) or source.get("kind") != "composite":
                return
            walk(source.get("base"), name, arm)
            if source.get("role") == "arm":
                # An arm bolted to a body is a line of its own (`robot/left`),
                # and the tools on it are that line's.
                mounted = source.get("group") or (source.get("prefix") or "").rstrip("_") or "arm"
                walk(source.get("tool"), f"{name}/{mounted}", mounted)
                return
            counter += 1
            line = f"{name}/tool" if counter == 1 else f"{name}/tool{counter}"
            arms[line] = source.get("group") or arm
            walk(source.get("tool"), line, arms[line])

        for entry in self.project.get("robots") or []:
            if (entry.get("name") or self.default_robot) == robot:
                walk(entry.get("source"), robot, None)
        self._tool_arms[robot] = arms
        return arms

    def arm_loads(self, robot: str, arms: list[str]) -> list[tuple[str, list[tuple[str, Optional[float]]], list[list[str]]]]:
        """What each arm of a dual-arm product carries, as `(arm, its tools,
        its holds)`. A tool attached without naming an arm, and a grasp
        whose `attach` names none, could be any arm's: they count on every
        arm."""
        on = self.tool_arms(robot)
        units = self.tool_units(robot)
        own = {a: self.holds_of(robot, a) for a in arms}
        named = [hold for a in arms for hold in own[a]]
        loose = [hold for hold in self.holds_of(robot) if hold not in named]
        return [
            (a, [(n, m) for n, m in units if on.get(n) == a or on.get(n) not in arms], own[a] + loose)
            for a in arms
        ]

    def robot_row(self, robot: str) -> Optional[dict]:
        for r in self.bom_rows:
            if robot in r["names"]:
                return r
        return None

    # ------------------------------------------------------------- rules

    def _robot(self, name: str, margin: float) -> tuple[list[Requirement], list[str]]:
        # A BOM line is a whole robot, or one arm of a dual-arm robot
        # assembled from catalog arms (`robot/arm`): that arm's tools,
        # grasps and targets, measured from its own base.
        robot, arm = self.robot_and_arm(name)
        reqs: list[Requirement] = []
        notes: list[str] = []
        # A platform of a formation bears its share of the formation's load,
        # whichever crewmate holds it — not the hold.
        crew = self.crew_of(robot) if arm is None else None
        if crew:
            r, n = self._crew_share(robot, *crew)
            reqs += r
            notes += n
        # Payload is an arm's: its tool(s) plus the heaviest thing it holds
        # at once. A dual-arm product is one line with a payload per arm, so
        # each arm is loaded on its own and the line asks for the most
        # loaded arm's figure.
        product_arms = self.arms_of(robot) if arm is None and not crew else []
        if len(product_arms) > 1:
            loads = self.arm_loads(robot, product_arms)
        else:
            loads = [("", self.tool_units(name), [] if crew else self.holds_of(robot, arm))]
        asked: Optional[tuple[float, str]] = None
        tool_unknown = False
        unknown: list[str] = []
        for label, units, holds in loads:
            has_tool = bool(units)
            tool_known = all(m is not None for _, m in units)
            tool_mass = sum(m for _, m in units if m is not None)
            heaviest, missing = self._heaviest_hold(holds)
            tool_unknown = tool_unknown or (has_tool and not tool_known)
            unknown += [n for n in missing if n not in unknown]
            if not ((has_tool and tool_known) or heaviest is not None):
                continue
            basis: list[str] = []
            if has_tool:
                basis.append(f"tool {_fmt(tool_mass)} kg" if tool_known else "tool mass unknown")
            if heaviest is not None:
                basis.append(f"grasps {heaviest[0]} {_fmt(heaviest[1])} kg")
            value = tool_mass + (heaviest[1] if heaviest is not None else 0.0)
            if asked is None or value > asked[0]:
                asked = (value, (f"arm `{label}`: " if label else "") + ", ".join(basis))
        if asked is not None:
            reqs.append(Requirement("payload_kg", _round(asked[0], 3), basis=asked[1]))
        if tool_unknown:
            notes.append("payload counts no tool mass — the tool has no mass_kg")
        if unknown:
            notes.append(f"payload counts no mass for {', '.join(unknown)} — give them mass_kg on set_part")
        # Reach is per arm: from the arm's own base, at its own tip. A
        # dual-arm product (one line, several arms) asks for the farthest
        # arm's figure; an arm mounted from the catalog is its own line.
        # A forklift reaches nowhere: its forks are where its mast puts
        # them, and what the cell asks of the mast follows below.
        forklift = arm is None and self.is_forklift(robot)
        arms = [] if forklift else ([arm] if arm is not None else (self.arms_of(robot) or [None]))
        farthest_arm: Optional[tuple[float, str, Optional[str]]] = None
        for a in arms:
            if a is None:
                targets, where, reach_notes = self.targets_of(robot, a)
                notes += reach_notes
                base = self._arm_base(robot, a)
                spans = [_dist(t, base) for t in targets]
            else:
                # An arm's base is where each target was taught with it: on
                # a torso that is the lift up for the top shelf and down
                # for the bottom one, not where the arm happens to stand
                # now. A composite's targets count too, from the base they
                # move. (On a rigid body this is the same measurement.)
                group = self.scene.robot_of(robot).group(a)
                link, where = (group.flange, "flange") if group.flange else (group.tip, "TCP")
                spans = []
                for motion, q in self.taught_of(robot, a):
                    try:
                        tip_at, _ = self.scene.link_pose_at(link, q, robot=robot)
                        # From the arm's first joint — its shoulder — not the
                        # origin of the body it is bolted to: a chest's
                        # origin is a shoulder's width off, and a vendor
                        # quotes an arm's reach from the shoulder.
                        base_at, _ = self.scene.link_pose_at(group.first_link, q, robot=robot)
                    except ValueError as e:
                        notes.append(f"reach skips motion `{motion}`: {e}")
                        continue
                    spans.append(_dist(tip_at, base_at))
            if not spans:
                continue
            far = max(spans)
            if farthest_arm is None or far > farthest_arm[0]:
                farthest_arm = (far, where, a)
        # A machine mounted as its vehicle's wheels carries its arms' bases on
        # its own torso: how far a hand is from its shoulder is that machine's
        # way of standing at the work, not something the cell asks — another
        # machine lifts, bows or squats differently and measures differently.
        # As a requirement it would be compared with a vendor's figure as an
        # error and filter the catalog by it, the taught machine included.
        own_bases = arm is None and bool((self.mounts.get(robot) or {}).get("drive"))
        if farthest_arm is not None and own_bases:
            notes.append(
                "reach_mm is not asked of a machine that moves its own arms' bases — the cell asks "
                "its working heights (vertical_reach_*), and whether a machine reaches them is its "
                "teaching's and its bake's to say"
            )
        elif farthest_arm is not None:
            far, where, a = farthest_arm
            whose = "the base" if a is None else f"the {a} arm's first joint"
            reqs.append(
                Requirement(
                    "reach_mm",
                    _round(far * 1000.0 * (1.0 + margin), 1),
                    basis=f"farthest taught target {far:.2f} m from {whose} ({where}), +{margin:.0%}",
                )
            )
        # A machine that rolls its own vehicle works at the heights its
        # torso gives it: the lowest and the highest taught hand position
        # over the floor it stands on — what tells a lift column from a
        # bowing waist from a fixed pedestal. A forklift's are its mast's.
        if forklift:
            r, n = self._mast(robot)
            reqs += r
            notes += n
        elif arm is None and (self.mounts.get(robot) or {}).get("drive"):
            heights = self.heights_of(robot)
            if heights:
                low, high = min(heights), max(heights)
                for key, op, (height, whose, motion), which in (
                    ("vertical_reach_min_mm", "<=", low, "lowest"),
                    ("vertical_reach_max_mm", ">=", high, "highest"),
                ):
                    reqs.append(
                        Requirement(
                            key,
                            _round(height * 1000.0, 1),
                            op=op,
                            basis=f"{which} taught hand position {height:.2f} m over the floor "
                            f"({whose}, `{motion}`)",
                        )
                    )
        if arm is None and self.arms_of(robot):
            # An arm is taught by a motion of its own group, or of a
            # composite that moves it with the torso.
            model = self.scene.robot_of(robot)
            taught = [
                set(model.group(str(m["group"])).joints)
                for m in self.project.get("motions") or []
                if (m.get("robot") or self.default_robot) == robot
                and m.get("group") in model.groups
            ]
            used = [
                a
                for a in self.arms_of(robot)
                if any(set(model.group(a).joints) <= joints for joints in taught)
            ]
            reqs.append(
                Requirement(
                    "arm_count",
                    float(len(used) or len(self.arms_of(robot))),
                    basis=f"arms taught: {', '.join(used)}" if used else "arms of the robot",
                )
            )
        # A machine tool in the cell asks for reach before anything is
        # taught: its table, through its side opening, from this base.
        # Only a machine within an arm's length of the base is this
        # robot's to serve (a second machine across the hall is not).
        base_pose = self._arm_base(robot, arm)
        for row in self.scene.bom().rows:
            category = str(row.get("category") or "")
            if category.startswith("machine_tool.vmc"):
                frame, what, through = "table", "the table", "its side opening"
            elif category.startswith("machine_tool.lathe"):
                frame, what, through = "spindle", "the spindle", "its front opening"
            else:
                continue
            machine = str((row.get("names") or [""])[0])
            target = self.scene.frames.get(f"{machine}/{frame}")
            if target is None:
                continue
            distance = _dist(target[0], base_pose)
            if distance > 3.0:
                continue
            reqs.append(
                Requirement(
                    "reach_mm",
                    _round(distance * 1000.0 * (1.0 + margin), 1),
                    basis=f"{what} of `{machine}` {distance:.2f} m from the base, through {through}, +{margin:.0%}",
                )
            )
        ridden = self.vehicle_of(robot)
        if ridden is not None:
            # The machine is the robot (legs, or a whole airframe): what the
            # cell asks of its vehicle lands on the same line its specs do.
            r, n = self._vehicle(ridden, self.devices[ridden], margin)
            reqs += r
            notes += n
            if forklift:
                # A forklift's sheet quotes two speeds: drive unit first
                # (its top speed, `max_speed_mps`) and forks first — the
                # machine's +X, so the vehicle's forward gear.
                speed = float(self.devices[ridden].get("speed") or 0.0)
                if speed > _EPS:
                    reqs.append(
                        Requirement("max_speed_fork_first_mps", _round(speed, 3), basis="travel speed forks first")
                    )
        return reqs, notes

    def _mast(self, robot: str) -> tuple[list[Requirement], list[str]]:
        """What the cell asks of a forklift's mast: the fork seat's highest
        position over the floor (the lift height a put-away needs) and its
        lowest (the lowered fork height a floor pallet's pockets allow),
        read off the cycle's ramps and taught motions."""
        heights = self.fork_heights_of(robot)
        if not heights:
            return [], []
        low, high = min(heights), max(heights)
        return [
            Requirement(
                "lift_height_mm",
                _round(high[0] * 1000.0, 1),
                basis=f"highest fork position {high[0]:.3f} m over the floor (`{high[1]}`)",
            ),
            Requirement(
                "fork_height_lowered_mm",
                _round(low[0] * 1000.0, 1),
                op="<=",
                basis=f"lowest fork position {low[0]:.3f} m over the floor (`{low[1]}`)",
            ),
        ], []

    def _arm_base(self, robot: str, arm: Optional[str]) -> tuple[float, float, float]:
        """Where reach is measured from: the robot's base, or an arm's
        first joint (rigid on the body, so the current posture will do)."""
        if arm is None:
            return self.scene.robot_base_pose_of(robot)[0]
        group = self.scene.robot_of(robot).group(arm)
        return self.scene.link_pose(group.first_link, robot=robot)[0]

    def _tool(self, name: str, category: str) -> tuple[list[Requirement], list[str]]:
        robot = name.split("/")[0]
        grasped = self.grasped_by(robot)
        reqs: list[Requirement] = []
        notes: list[str] = []
        if category.startswith(("tool.screwdriver", "tool.nutrunner")):
            reqs += self._screwdriver()
        heaviest, unknown = self._heaviest_hold(self.holds_of(robot))
        if heaviest is not None:
            reqs.append(Requirement("payload_kg", _round(heaviest[1], 3), basis=f"grasps {heaviest[0]} {_fmt(heaviest[1])} kg"))
        if unknown and heaviest is None:
            notes.append(f"payload not derived — {', '.join(unknown)} have no mass_kg")
        mechanical = category.startswith(("gripper.parallel", "gripper.multifinger"))
        if mechanical:
            # The part must fit in the opening: a parallel gripper's stroke,
            # a hand's aperture — same derivation, category-named key.
            widest: Optional[tuple[str, float]] = None
            for obj in grasped:
                extent = self.extent_of(obj)
                if extent is None:
                    continue
                side = min(extent)
                if widest is None or side > widest[1]:
                    widest = (obj, side)
            if widest is not None:
                key = (
                    "aperture_mm"
                    if category.startswith("gripper.multifinger")
                    else "stroke_mm"
                )
                reqs.append(
                    Requirement(
                        key,
                        _round(widest[1] * 1000.0, 1),
                        basis=f"smallest side of {widest[0]} ({widest[1] * 1000.0:.0f} mm)",
                    )
                )
        if mechanical and heaviest is not None:
            # Static holding force with the assumptions written down:
            # F × μ × surfaces ≥ m g × SF, at μ 0.5, two friction surfaces,
            # safety factor 2 (the baked timeline's grasp_report re-checks
            # with the cell's real μ and carry acceleration).
            required = heaviest[1] * 9.81 * 2.0 / (0.5 * 2.0)
            reqs.append(
                Requirement(
                    "grip_force_n",
                    _round(required, 1),
                    basis=(
                        f"holding {heaviest[0]} {_fmt(heaviest[1])} kg: "
                        "m·g × SF 2 / (μ 0.5 × 2 surfaces)"
                    ),
                )
            )
        return reqs, notes

    def _sensor(self, name: str, category: str) -> tuple[list[Requirement], list[str]]:
        kind = self.sensors.get(name)
        if not kind:
            return [], []
        reqs: list[Requirement] = []
        if kind.get("kind") == "beam":
            span = _dist(kind["from"], kind["to"])
            if category.startswith("sensor.light_curtain"):
                reqs.append(Requirement("range_mm", _round(span * 1000.0, 1), basis=f"beam span {span:.2f} m"))
                bounds = self.bounds_of_group(name)
                if bounds is not None:
                    height = bounds[1][2] - bounds[0][2]
                    reqs.append(
                        Requirement(
                            "protective_height_mm",
                            _round(height * 1000.0, 1),
                            basis=f"post height {height:.2f} m",
                        )
                    )
            else:
                reqs.append(Requirement("sensing_range_mm", _round(span * 1000.0, 1), basis=f"beam span {span:.2f} m"))
        elif kind.get("kind") == "zone":
            size = kind.get("size") or [0, 0, 0]
            half = 0.5 * math.hypot(float(size[0]), float(size[1]))
            reqs.append(
                Requirement(
                    "range_mm",
                    _round(half * 1000.0, 1),
                    basis=f"half-diagonal of the {size[0]:g} x {size[1]:g} m zone",
                )
            )
        return reqs, []

    def _camera(self, name: str) -> tuple[list[Requirement], list[str]]:
        """What the cell asks of a camera: the authored framing (fov,
        resolution) always; a working-distance band only when a vision
        sensor actually judges through it (a presentation-only camera has
        no range requirement — its far clip is a draw distance, not a
        spec). `min_range_mm` is a `<=` requirement, so like the other
        ceiling checks it gates `check` but stays out of `row.minimum`
        (design-camera.md §11 B5)."""
        camera = self.cameras.get(name)
        if not camera:
            return [], []
        reqs: list[Requirement] = [
            Requirement(
                "fov_deg",
                _round(float(camera.get("fov_deg") or 0.0), 2),
                basis="authored field of view",
            )
        ]
        resolution = camera.get("resolution") or [0, 0]
        for key, value in (("resolution_h_px", resolution[0]), ("resolution_v_px", resolution[1])):
            reqs.append(Requirement(key, float(value), basis="authored resolution"))
        bands = []
        for sensor_name, kind in self.sensors.items():
            if kind.get("kind") != "vision" or kind.get("camera") != name:
                continue
            band = kind.get("detect_range") or [camera.get("near"), camera.get("far")]
            bands.append((sensor_name, float(band[0]), float(band[1])))
        if bands:
            far_name, _, far_m = max(bands, key=lambda b: b[2])
            near_name, near_m, _ = min(bands, key=lambda b: b[1])
            reqs.append(
                Requirement(
                    "max_range_mm",
                    _round(far_m * 1000.0, 1),
                    basis=f"vision sensor `{far_name}` judges out to {far_m:g} m",
                )
            )
            reqs.append(
                Requirement(
                    "min_range_mm",
                    _round(near_m * 1000.0, 1),
                    op="<=",
                    basis=f"vision sensor `{near_name}` judges from {near_m:g} m",
                )
            )
        return reqs, []

    def _lidar(self, name: str) -> tuple[list[Requirement], list[str]]:
        """What the cell asks of a lidar: the authored sweep angle always;
        a measuring band — and `field_evaluation`, the product feature the
        judgement runs on — only when field sensors actually judge through
        it (a survey-only scanner has no range requirement — its authored
        max range is a scan reach, not a spec). `min_range_mm` is a `<=`
        requirement — a device with a bigger blind ring than authored
        would miss the close intrusions the sim detected — so it gates
        `check` but stays out of `row.minimum` (design-lidar.md 判断 L12,
        the camera rule applied to sweeps)."""
        lidar = self.lidars.get(name)
        if not lidar:
            return [], []
        reqs: list[Requirement] = [
            Requirement(
                "scan_fov_deg",
                _round(float(lidar.get("fov_deg") or 0.0), 2),
                basis="authored sweep angle",
            )
        ]
        channels = int(lidar.get("channels") or 1)
        if channels > 1:
            # A 3D sweep was authored: fewer rings or a narrower vertical
            # field could not reproduce the scans the sim analyzed.
            reqs.append(
                Requirement("channels", channels, basis="authored scan rings")
            )
            reqs.append(
                Requirement(
                    "vfov_deg",
                    _round(float(lidar.get("vfov_deg") or 0.0), 2),
                    basis="authored vertical field",
                )
            )
        band = lidar.get("range") or [0.0, 0.0]
        radii = []
        for sensor_name, kind in self.sensors.items():
            if kind.get("kind") != "field" or kind.get("lidar") != name:
                continue
            radius = kind.get("range")
            radii.append((sensor_name, float(radius if radius is not None else band[1])))
        if radii:
            far_name, far_m = max(radii, key=lambda r: r[1])
            # Field evaluation is a product feature, not a given: a 3D
            # perception lidar measures the same distances but carries no
            # field engine — a cell judging through fields can only be
            # built from a device that evaluates them (measurement-grade
            # like an LMS1xx, or a safety scanner).
            reqs.append(
                Requirement(
                    "field_evaluation",
                    1,
                    basis="field sensors judge through it — the device must evaluate fields",
                )
            )
            reqs.append(
                Requirement(
                    "max_range_mm",
                    _round(far_m * 1000.0, 1),
                    basis=f"field sensor `{far_name}` sweeps out to {far_m:g} m",
                )
            )
            reqs.append(
                Requirement(
                    "min_range_mm",
                    _round(float(band[0]) * 1000.0, 1),
                    op="<=",
                    basis="authored blind ring — a bigger one would miss close intrusions",
                )
            )
        return reqs, []

    def _device(self, name: str, margin: float) -> tuple[list[Requirement], list[str]]:
        kind = self.devices.get(name)
        if not kind:
            return [], []
        reqs: list[Requirement] = []
        notes: list[str] = []
        k = kind.get("kind")
        if k == "conveyor":
            pose = kind["zone_pose"]
            size = [float(v) for v in kind["zone_size"]]
            velocity = [float(v) for v in kind["velocity"]]
            speed = _norm(velocity)
            direction = _unit(velocity) if speed > _EPS else (1.0, 0.0, 0.0)
            q = pose["quaternion"]
            along = _extent_along(size, _rotate_inverse(q, direction))
            across_dir = _cross((0.0, 0.0, 1.0), direction)
            if _norm(across_dir) < _EPS:
                across_dir = (0.0, 1.0, 0.0)
            across = _extent_along(size, _rotate_inverse(q, _unit(across_dir)))
            reqs.append(Requirement("length_mm", _round(along * 1000.0, 1), basis="zone length along the belt"))
            reqs.append(Requirement("width_mm", _round(across * 1000.0, 1), basis="zone width across the belt"))
            if speed > _EPS:
                reqs.append(Requirement("speed_mps", _round(speed, 3), basis="belt speed"))
            carried = self._objects_in(pose["position"], q, size)
            load, unknown = self._total_mass(carried)
            if len(carried) > len(unknown):
                reqs.append(
                    Requirement("load_kg", _round(load, 3), basis=f"{len(carried)} part(s) on the belt at start")
                )
            if unknown:
                notes.append(f"load counts no mass for {', '.join(unknown)} — give them mass_kg on set_part")
        elif k == "linear_axis":
            lo, hi = kind.get("range") or [0.0, 0.0]
            reqs.append(Requirement("stroke_mm", _round((float(hi) - float(lo)) * 1000.0, 1), basis="axis range"))
            speed = float(kind.get("speed") or 0.0)
            if speed > _EPS:
                reqs.append(Requirement("speed_mps", _round(speed, 3), basis="axis speed"))
            objects = list(kind.get("objects") or [])
            load, unknown = self._total_mass(objects)
            if len(objects) > len(unknown):
                reqs.append(Requirement("load_kg", _round(load, 3), basis=f"carries {', '.join(objects)}"))
            if unknown:
                notes.append(f"load counts no mass for {', '.join(unknown)} — give them mass_kg on set_part")
        elif k == "vehicle":
            r, n = self._vehicle(name, kind, margin)
            reqs += r
            notes += n
        return reqs, notes

    def _vehicle(self, name: str, kind: dict, margin: float) -> tuple[list[Requirement], list[str]]:
        reqs: list[Requirement] = []
        notes: list[str] = []
        speed = float(kind.get("speed") or 0.0)
        reverse = float(kind.get("reverse_speed") or 0.0)
        if reverse > speed + _EPS:
            reqs.append(Requirement("max_speed_mps", _round(reverse, 3), basis="travel speed in reverse"))
        elif speed > _EPS:
            reqs.append(Requirement("max_speed_mps", _round(speed, 3), basis="travel speed"))
        aerial = kind.get("aerial")
        if aerial:
            reqs.append(Requirement("max_climb_mps", _round(float(aerial["climb_speed"]), 3), basis="climb rate"))
            reqs.append(
                Requirement("max_descent_mps", _round(float(aerial["descent_speed"]), 3), basis="descent rate")
            )
            # Flight time is a cycle fact, so it needs the baked cycle: the
            # airborne seconds are read exactly off the vehicle's closed-form
            # track — every moving span, plus every hover above the starting
            # pad (waiting *on* the pad costs nothing). This is a comparison
            # against the declared hover endurance, not a battery model.
            if self.timeline is None:
                notes.append("flight time not compared — bake the cycle and pass requirements(timeline=tl)")
            else:
                try:
                    airborne = float(self.timeline.vehicle_airborne(name))
                except ValueError as e:
                    airborne = 0.0
                    notes.append(f"flight time not compared — {e}")
                if airborne > _EPS:
                    reqs.append(
                        Requirement(
                            "flight_time_min",
                            _round(airborne * (1.0 + margin) / 60.0, 2),
                            basis=f"airborne {airborne:.1f} s per cycle, +{margin:.0%}",
                        )
                    )
        tray = kind.get("tray")
        frame = self._parked_frame(kind) if tray else None
        if frame is not None:
            position, quaternion = frame
            pose = tray["pose"]
            offset = _rotate(quaternion, pose["position"])
            zone_position = tuple(position[i] + offset[i] for i in range(3))
            zone_quaternion = _quat_mul(quaternion, pose["quaternion"])
            body = set(kind.get("body") or [])
            carried = [o for o in self._objects_in(zone_position, zone_quaternion, tray["size"]) if o not in body]
            load, unknown = self._total_mass(carried)
            if len(carried) > len(unknown):
                reqs.append(
                    Requirement("payload_kg", _round(load, 3), basis=f"{len(carried)} part(s) on the deck at start")
                )
            if unknown:
                notes.append(f"deck load counts no mass for {', '.join(unknown)} — give them mass_kg on set_part")
        return reqs, notes

    def _parked_frame(self, kind: dict) -> Optional[tuple[tuple[float, float, float], tuple[float, float, float, float]]]:
        """World pose of the vehicle parked at its start station — a mirror
        of `VehiclePath::frame_at` (the studio keeps the same mirror in TS):
        the heading faces the leg leaving the waypoint (wrapping on a ring),
        or the leg arriving when nothing leaves."""
        path = kind.get("path") or {}
        waypoints = [(list(w) + [0.0])[:3] for w in path.get("waypoints") or []]
        stations = {s["name"]: int(s["index"]) for s in path.get("stations") or []}
        at = stations.get(kind.get("start"))
        n = len(waypoints)
        if at is None or not 0 <= at < n:
            return None
        ring = bool(path.get("ring"))

        def direction(i: int, j: int) -> Optional[float]:
            dx = waypoints[j][0] - waypoints[i][0]
            dy = waypoints[j][1] - waypoints[i][1]
            # Heading is about +Z: only the horizontal run can set it.
            return math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-9 else None

        heading: Optional[float] = None
        for step in range(1, n):
            if ring:
                j = (at + step) % n
            elif at + step < n:
                j = at + step
            else:
                break
            heading = direction(at, j)
            if heading is not None:
                break
        if heading is None:
            for step in range(1, n):
                if ring:
                    j = (at + n - (step % n)) % n
                elif step <= at:
                    j = at - step
                else:
                    break
                heading = direction(j, at)
                if heading is not None:
                    break
        if heading is None:
            heading = 0.0
        p = waypoints[at]
        q = (0.0, 0.0, math.sin(heading / 2.0), math.cos(heading / 2.0))
        return (float(p[0]), float(p[1]), float(p[2])), q

    def _node(self, name: str) -> tuple[list[Requirement], list[str]]:
        # A derived controller line (`<robot>/controller`) owns the points
        # the derivation put on the arm's implicit host, `<robot>`.
        head, _, tail = name.rpartition("/")
        hosts = {name, f"<{head}>"} if tail == "controller" and head in self.robots else {name}
        counts: dict[str, int] = {}
        for point in self.points:
            status = point.get("status")
            on_node = point.get("node") == name and status == "bound"
            hosted = status != "bound" and point.get("host") in hosts
            if not (on_node or hosted):
                continue
            key = str(point.get("kind") or "").lower()
            if key not in ("di", "do", "ai", "ao"):
                continue
            if point.get("safety"):
                key = "safe_" + key
            counts[key] = counts.get(key, 0) + 1
        reqs = [
            Requirement(key, float(n), basis=f"{n} point(s) assigned to this node", lint=False)
            for key, n in sorted(counts.items())
        ]
        return reqs, []

    def _controller(self, name: str) -> tuple[list[Requirement], list[str]]:
        """The robot cable a placed controller needs: from each arm's base to
        the box along the axes — a cable runs in a duct or a trench, not as
        the crow flies — plus the slack, the farthest arm's figure. A
        controller without a `place` gets no figure (`controller_unplaced`
        says so); a `place` that names nothing in the scene is a note."""
        node = self.nodes.get(name)
        kind = (node or {}).get("kind") or {}
        if not node or kind.get("kind") != "robot_controller":
            return [], []
        robots = [r for r in kind.get("robots") or [] if r in self.robots]
        if (routed := self.routed_cable(name, robots)) is not None:
            # A route is the cable: its cut length (run, allowances, slack)
            # replaces the along-the-axes estimate.
            route, robot, length = routed
            return [
                Requirement(
                    "cable_m",
                    _round(length, 2),
                    basis=f"route {route!r}: {robot} to {name}, cut length {length:.2f} m (run + allowances + slack)",
                )
            ], []
        place = node.get("place")
        if not place:
            return [], []
        box = self._place_origin(place)
        if box is None:
            return [], [f"cable length needs the box — place {place!r} is not an obstacle or a frame of this scene"]
        farthest: Optional[tuple[float, str]] = None
        for robot in kind.get("robots") or []:
            if robot not in self.robots:
                continue
            base = self.scene.robot_base_pose_of(robot)[0]
            run = sum(abs(float(b) - float(p)) for b, p in zip(base, box))
            if farthest is None or run > farthest[0]:
                farthest = (run, robot)
        if farthest is None:
            return [], []
        run, robot = farthest
        return [
            Requirement(
                "cable_m",
                _round(run + self.cable_slack_m, 2),
                basis=f"{robot} base to {place} {run:.2f} m along the axes + {_fmt(self.cable_slack_m)} m slack",
            )
        ], []

    def _place_origin(self, place: str) -> Optional[tuple[float, float, float]]:
        entry = self.obstacles.get(place)
        if entry is not None:
            p = (entry.get("pose") or {}).get("position")
            if p is not None:
                return (float(p[0]), float(p[1]), float(p[2]))
        if place in self.scene.frames:
            return tuple(self.scene.frame(place)[0])  # type: ignore[return-value]
        return None

    def _structure(self, name: str, category: str) -> tuple[list[Requirement], list[str]]:
        reqs: list[Requirement] = []
        notes: list[str] = []
        if category.startswith(("structure.pedestal", "structure.table")):
            bounds = self.bounds_of_group(name)
            if bounds is not None:
                (x0, y0, _), (x1, y1, top) = bounds
                load = 0.0
                standing: list[str] = []
                for robot in self.robots:
                    base = self.scene.robot_base_pose_of(robot)[0]
                    if x0 - 0.02 <= base[0] <= x1 + 0.02 and y0 - 0.02 <= base[1] <= y1 + 0.02 and abs(base[2] - top) <= 0.05:
                        standing.append(robot)
                        row = self.robot_row(robot)
                        m = _number((row.get("attributes") or {}).get("mass_kg")) if row else None
                        if m is None:
                            notes.append(f"load counts no mass for {robot} — it has no mass_kg")
                        else:
                            load += m
                        for tool in self.tool_rows(robot):
                            tm = _number((tool.get("attributes") or {}).get("mass_kg"))
                            if tm is not None:
                                load += tm * int(tool.get("qty") or 1)
                if standing:
                    reqs.append(Requirement("load_kg", _round(load, 3), basis=f"{', '.join(standing)} standing on it"))
        elif category == "power_supply":
            # Each supply must cover the loads at its own voltage: a part's
            # `voltage_v` against the supply's `output_v` (the I/O lint's
            # 0.5 V tolerance). A load that does not say its voltage counts
            # against every supply, and a supply that does not say its
            # voltage counts every load — conservative, never silent.
            supply_row = next((r for r in self.bom_rows if name in r["names"]), None)
            supply_v = _number(((supply_row or {}).get("attributes") or {}).get("output_v"))
            units = int((supply_row or {}).get("qty") or 1)
            total = 0.0
            lines = 0
            unvoiced: list[str] = []
            peers: list[str] = []
            for row in self.bom_rows:
                if name in row["names"]:
                    continue
                attrs = row.get("attributes") or {}
                if supply_v is not None and str(row.get("category") or "") == "power_supply":
                    peer_v = _number(attrs.get("output_v"))
                    if peer_v is not None and abs(peer_v - supply_v) <= 0.5:
                        peers.extend(row["names"])
                current = _number(attrs.get("current_a"))
                if current is None:
                    continue
                load_v = _number(attrs.get("voltage_v"))
                if supply_v is not None and load_v is not None and abs(load_v - supply_v) > 0.5:
                    continue
                if supply_v is not None and load_v is None:
                    unvoiced.extend(row["names"])
                total += current * int(row.get("qty") or 1)
                lines += 1
            if lines:
                at = f" at {_fmt(supply_v)} V" if supply_v is not None else ""
                reqs.append(Requirement("output_a", _round(total, 3), basis=f"sum of current_a over {lines} line(s){at}"))
            if unvoiced:
                notes.append(f"current counts {', '.join(unvoiced)} with no voltage_v — give them voltage_v on set_part to keep them off the other supplies")
            if units > 1:
                notes.append(f"{units} units — the same loads are counted against each unit")
            if peers:
                notes.append(f"{', '.join(peers)} also supplies {_fmt(supply_v)} V — the same loads are counted against each")
        return reqs, notes

    # ----------------------------------------------------------- helpers

    def _carried(self, objects: list[str]) -> tuple[float, list[str], list[str]]:
        """The mass of objects held or carried together, counted by the
        part it comes from (a group part once, not once per piece): the
        total, the parts it came from, and what nothing gives a mass."""
        total = 0.0
        names: list[str] = []
        unknown: list[str] = []
        for obj in objects:
            target, m = self.mass_part_of(obj)
            if m is None:
                if target not in unknown:
                    unknown.append(target)
            elif target not in names:
                names.append(target)
                total += m
        return total, names, unknown

    def _heaviest_hold(self, holds: list[list[str]]) -> tuple[Optional[tuple[str, float]], list[str]]:
        """The heaviest of what is held at once, as `(what, kg)`: one
        part's name, or the names of the parts lifted together."""
        heaviest: Optional[tuple[str, float]] = None
        unknown: list[str] = []
        for hold in holds:
            mass, names, missing = self._carried(hold)
            for name in missing:
                if name not in unknown:
                    unknown.append(name)
            if names and (heaviest is None or mass > heaviest[1]):
                heaviest = (" + ".join(names), mass)
        return heaviest, unknown

    def _total_mass(self, objects: list[str]) -> tuple[float, list[str]]:
        total, _names, unknown = self._carried(objects)
        return total, unknown

    def obstacles_meeting(self, position, quaternion, size, *, exclude: str = "", ground_z: float = 0.02) -> list[str]:
        """Solid obstacles whose bounds overlap a yaw-oriented box: not the
        ones under `exclude` (the cabinet's own parts), not what rides a
        robot, not decoration (`enabled=False`), not the floor."""
        hits: list[str] = []
        for obstacle, entry in self.obstacles.items():
            if (exclude and obstacle.startswith(exclude)) or entry.get("attached_to"):
                continue
            if entry.get("enabled") is False:
                continue
            try:
                lo, hi = self.scene.obstacle_bounds(obstacle)
            except ValueError:
                continue
            if hi[2] <= ground_z:
                continue
            if _box_meets_aabb(position, quaternion, size, lo, hi):
                hits.append(obstacle)
        return hits

    def _objects_in(self, position, quaternion, size) -> list[str]:
        """Free obstacles whose origin lies inside an oriented box."""
        names: list[str] = []
        for obstacle, entry in self.obstacles.items():
            if entry.get("attached_to"):
                continue
            p = entry.get("pose", {}).get("position")
            if p is None:
                continue
            local = _rotate_inverse(quaternion, (p[0] - position[0], p[1] - position[1], p[2] - position[2]))
            if all(abs(local[i]) <= float(size[i]) / 2.0 + 1e-6 for i in range(3)):
                names.append(obstacle)
        return names


# ------------------------------------------------------------------ utils


def _kind_hint(category: str) -> str:
    if category.startswith(("conveyor", "axis", "vehicle", "machine_tool.door", "feeder")):
        return "device"
    if category.startswith("hmi.button"):
        return "sensor"
    if category == "sensor.camera":
        return "camera"
    if category == "sensor.lidar":
        return "lidar"
    if category.startswith("sensor"):
        return "sensor"
    if category in ("plc", "plc.safety", "io.remote", "robot_controller") or category.startswith("io."):
        return "io_node"
    return "group"


def _walk_steps(steps: list[dict]) -> Iterator[dict]:
    for step in steps:
        yield step
        for arm in step.get("select") or []:
            yield from _walk_steps(arm.get("steps") or [])


def _walk_actions(steps: list[dict]) -> Iterator[dict]:
    for step in _walk_steps(steps):
        yield from step.get("actions") or []


def _load_shares(supports: list[tuple[float, float]], weight: float, cog: tuple[float, float]) -> list[float]:
    """How a rigid load of `weight` with its centre of mass at `cog` rests
    on point supports of equal stiffness: forces `F_i = a + b·x_i + c·y_i`
    (a plane over the supports) with the sum `weight` and the moment the
    load's. Two supports, or any on one line, are the lever along it; three
    are the exact statics; more, the least-squares plane. A negative share
    is a support the load would lift off."""
    n = len(supports)
    if n == 0:
        return []
    if n == 1:
        return [weight]
    mx = sum(p[0] for p in supports) / n
    my = sum(p[1] for p in supports) / n
    xs = [(p[0] - mx, p[1] - my) for p in supports]
    cx, cy = cog[0] - mx, cog[1] - my
    sxx = sum(x * x for x, _ in xs)
    syy = sum(y * y for _, y in xs)
    sxy = sum(x * y for x, y in xs)
    det = sxx * syy - sxy * sxy
    scale = max(sxx + syy, _EPS)
    if abs(det) > 1e-9 * scale * scale:
        b = weight * (syy * cx - sxy * cy) / det
        c = weight * (sxx * cy - sxy * cx) / det
        return [weight / n + b * x + c * y for x, y in xs]
    # On one line: the lever along it (the load's offset across it is the
    # platforms' decks' to take, not a share).
    ux, uy = (xs[0][0], xs[0][1]) if math.hypot(*xs[0]) > _EPS else (xs[-1][0], xs[-1][1])
    length = math.hypot(ux, uy)
    if length < _EPS:
        return [weight / n] * n
    ux, uy = ux / length, uy / length
    along = [x * ux + y * uy for x, y in xs]
    b = weight * (cx * ux + cy * uy) / sum(s * s for s in along)
    return [weight / n + b * s for s in along]


def _merge(reqs: list[Requirement]) -> list[Requirement]:
    """Same key from several residents of one line -> the strictest value."""
    merged: dict[str, Requirement] = {}
    order: list[str] = []
    for r in reqs:
        if r.key not in merged:
            merged[r.key] = Requirement(r.key, r.value, r.op, r.basis, lint=r.lint)
            order.append(r.key)
            continue
        m = merged[r.key]
        if r.op == ">=" and r.value > m.value:
            m.value, m.basis = r.value, r.basis
        elif r.op == "==" and r.basis not in m.basis:
            m.basis = f"{m.basis} / {r.basis}"
    return [merged[k] for k in order]


def _provided(attributes: dict[str, Any], key: str) -> tuple[Optional[str], Optional[float]]:
    for alias in ALIASES.get(key, (key,)):
        value = _number(attributes.get(alias))
        if value is not None:
            return alias, value
    return None, None


def _satisfies(r: Requirement, provided: float) -> bool:
    if r.op == ">=":
        return provided + _EPS >= r.value
    if r.op == "<=":
        return provided - _EPS <= r.value
    return abs(provided - r.value) <= _EPS


def _number(value: Any) -> Optional[float]:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)):
        return float(value)
    return None


def _round(value: float, digits: int) -> float:
    return float(round(value, digits))


def _fmt(value: Optional[float]) -> str:
    if value is None:
        return "?"
    if abs(value - round(value)) < 1e-9:
        return str(round(value))
    return f"{value:.3g}" if abs(value) < 1 else f"{value:.4g}"


def _dedupe(items: list[str]) -> list[str]:
    seen: set[str] = set()
    out: list[str] = []
    for item in items:
        if item not in seen:
            seen.add(item)
            out.append(item)
    return out


def _dist(a, b) -> float:
    return math.sqrt(sum((float(a[i]) - float(b[i])) ** 2 for i in range(3)))


def _norm(v) -> float:
    return math.sqrt(sum(float(x) * float(x) for x in v))


def _unit(v) -> tuple[float, float, float]:
    n = _norm(v)
    return (float(v[0]) / n, float(v[1]) / n, float(v[2]) / n)


def _cross(a, b) -> tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _rotate(q, v) -> tuple[float, float, float]:
    """Rotate `v` by the unit quaternion `q = (x, y, z, w)`."""
    x, y, z, w = (float(c) for c in q)
    vx, vy, vz = (float(c) for c in v)
    # t = 2 q_vec x v ; v' = v + w t + q_vec x t
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def _rotate_inverse(q, v) -> tuple[float, float, float]:
    x, y, z, w = (float(c) for c in q)
    return _rotate((-x, -y, -z, w), v)


def _box_meets_aabb(centre, q, size, lo, hi) -> bool:
    """Whether a box (`size` = width, depth, height, turned by the yaw of
    `q` about `centre`) overlaps a world-aligned box — the separating-axis
    test on the four plan axes plus the height interval. Faces that merely
    touch do not count."""
    eps = 1e-6
    cx, cy, cz = (float(c) for c in centre)
    w, d, h = (float(c) for c in size)
    if cz - h / 2.0 >= float(hi[2]) - eps or cz + h / 2.0 <= float(lo[2]) + eps:
        return False
    ux = _rotate(q, (1.0, 0.0, 0.0))
    uy = _rotate(q, (0.0, 1.0, 0.0))
    axes = ((ux[0], ux[1]), (uy[0], uy[1]))
    halves = (w / 2.0, d / 2.0)
    corners = [
        (cx + sx * halves[0] * axes[0][0] + sy * halves[1] * axes[1][0],
         cy + sx * halves[0] * axes[0][1] + sy * halves[1] * axes[1][1])
        for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)
    ]
    for i in (0, 1):
        if max(c[i] for c in corners) <= float(lo[i]) + eps or min(c[i] for c in corners) >= float(hi[i]) - eps:
            return False
    aabb = [(float(lo[0]), float(lo[1])), (float(hi[0]), float(lo[1])),
            (float(lo[0]), float(hi[1])), (float(hi[0]), float(hi[1]))]
    for axis, half in zip(axes, halves):
        c0 = cx * axis[0] + cy * axis[1]
        proj = [p[0] * axis[0] + p[1] * axis[1] for p in aabb]
        if max(proj) <= c0 - half + eps or min(proj) >= c0 + half - eps:
            return False
    return True


def _quat_mul(a, b) -> tuple[float, float, float, float]:
    """Compose unit quaternions `a ∘ b`, both `(x, y, z, w)`."""
    ax, ay, az, aw = (float(c) for c in a)
    bx, by, bz, bw = (float(c) for c in b)
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _extent_along(size, local_dir) -> float:
    """Extent of a box of `size` measured along a unit direction given in its own frame."""
    return sum(abs(float(local_dir[i])) * float(size[i]) for i in range(3))
