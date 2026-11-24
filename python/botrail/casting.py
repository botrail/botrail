"""Die casting: what a cell is sized on before anything moves, and the
machine's own program once it does.

A die casting machine is chosen and set against a die the way a part
program is checked against a setup: is the machine strong enough to hold
this die shut, does the ladle carry the shot, how full is the sleeve when
the plunger starts, how fast does the metal go through the gate. None of
it is a flow or a solidification analysis — it is the arithmetic a
foundry engineer does on the back of the casting plan, written so that a
cell does it on what it actually stands on:

    shot = bt.casting.Shot.from_meshes(shot="shot.obj", product="as_cast.obj", gate_mm2=565.0)
    machine = bt.casting.Machine(clamp_kn=8500.0, tip_mm=100.0, sleeve_m=0.685, pour_kg=8.0)
    sizing = bt.casting.check(machine, shot, bt.casting.Conditions(pressure_mpa=40.0, fast_mps=3.0))
    print(sizing.summary())          # 90.8 MPa the die may be cast at, 25.3 % sleeve fill, 41.7 m/s at the gate
    assert sizing.ok, sizing.findings

`measure` is what makes that derived rather than typed: the shot's weight
and the area it presents to the clamp are taken off the closed mesh the
die was made from, so a die that changes takes its figures with it.

The same conditions sheet runs the machine. `Conditions` carries the
shot's profile by plunger stroke and the cycle's own times, and
`sequence` writes from it the program of a machine standing in the cell
(`bt.parts.die_casting_machine`): die shut, pour, the shot's phases on
the plunger joint, cooling, die open, ejection, spray — with the
handshake its ladle, its extractor and its sprayer answer. `cycle` reads
one cycle back out of a bake and `sheet` writes the setting sheet, with
the cycle as it ran:

    hs = bt.casting.sequence(scene, dcm, conditions, source="caster", castings=["shot"],
                             biscuit=0.033, shot=shot, clearance=0.70)
    tl = scene.simulate_sequences([hs.program, "ladle", "extract", "spray", "operator"])
    print(bt.casting.sheet(dcm, conditions, shot, biscuit=0.033, steps=bt.casting.cycle(tl, hs)))

The metal is not simulated: the casting is there when the plunger stops
on the biscuit, because the conditions say so.

What comes off the die is hot, and for how long is arithmetic too: a
thin-walled casting is one lump of metal at one temperature, losing its
heat to what it is in. `cool` works that out from the casting's own mesh
(its surface and its mass) and where the cell has it — still on the die,
in the air, under the quench tank's water — and `show_temperature` draws
it on the baked cycle in the colour of the band it is in, with the key:

    lump = bt.casting.measure("trimmed.obj")
    heat = bt.casting.cool(lump, 350.0, [(opened, "die"), (ejected, "air"), (dipped, "water"), (lifted, "air")])
    heat.at(lifted), heat.when(60.0)               # °C out of the tank; when it can be held
    shown = bt.casting.show_temperature(scene, tl, "part/0", heat)

Units follow the trade where it has one — kN, MPa, kg, mm² for a gate, mm
for a plunger tip — and SI elsewhere (m, m², m³, s).
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional, Union

from . import seq
from .parts import DieCastingMachine
from .select import Finding
from .tending import Handshake

Point3 = tuple[float, float, float]

DIE_CASTING = "die_casting"

#: ADC12 (JIS H 5302) solid, kg/m³ — what a mesh's volume weighs.
ADC12_SOLID = 2700.0
#: ADC12 as poured, kg/m³ (approximate: aluminium alloys lose about a tenth
#: of their density melting) — what a shot's weight fills of the sleeve.
ADC12_LIQUID = 2450.0
#: ADC12's specific heat, J/(kg·K) — what a kilogram gives up cooling one
#: degree (about 0.96 kJ/(kg·K) over the range a casting cools through).
ADC12_HEAT = 963.0


# ----------------------------------------------------------------- measuring

@dataclass(frozen=True)
class Solid:
    """A closed mesh, measured: its `volume` (m³), its `bounds` (two
    corners, m) and the area of its shadow along `axis` — `projected`, m²,
    the area a die presents to the clamp when `axis` is the way it opens."""

    volume: float
    bounds: tuple[Point3, Point3]
    projected: float
    axis: Point3
    triangles: int
    #: The area of its skin, m² — what it loses its heat through.
    surface: float = 0.0

    def mass(self, density: float = ADC12_SOLID) -> float:
        """Kilograms at `density` (kg/m³)."""
        return self.volume * density

    @property
    def size(self) -> Point3:
        lo, hi = self.bounds
        return (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2])


def _read_obj(path: Path, scale: float) -> tuple[list[Point3], list[tuple[int, int, int]]]:
    vertices: list[Point3] = []
    triangles: list[tuple[int, int, int]] = []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            if line.startswith("v "):
                x, y, z = line.split()[1:4]
                vertices.append((float(x) * scale, float(y) * scale, float(z) * scale))
            elif line.startswith("f "):
                index = [int(word.split("/")[0]) for word in line.split()[1:]]
                index = [i - 1 if i > 0 else len(vertices) + i for i in index]
                triangles.extend((index[0], index[k], index[k + 1]) for k in range(1, len(index) - 1))
    if not triangles:
        raise ValueError(f"bt.casting.measure: {path} has no faces (an OBJ with `v` and `f` lines is expected)")
    return vertices, triangles


def _basis(axis: Sequence[float]) -> tuple[Point3, Point3]:
    """Two unit vectors spanning the plane square to `axis`."""
    length = math.sqrt(sum(a * a for a in axis))
    if length < 1e-12:
        raise ValueError("bt.casting.measure: axis is a zero vector")
    n = tuple(a / length for a in axis)
    seed = (1.0, 0.0, 0.0) if abs(n[0]) < 0.9 else (0.0, 1.0, 0.0)
    u = (seed[1] * n[2] - seed[2] * n[1], seed[2] * n[0] - seed[0] * n[2], seed[0] * n[1] - seed[1] * n[0])
    norm = math.sqrt(sum(a * a for a in u))
    u = tuple(a / norm for a in u)
    v = (n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2], n[0] * u[1] - n[1] * u[0])
    return u, v  # type: ignore[return-value]


def _shadow(points: list[tuple[float, float]], triangles: list[tuple[int, int, int]], cell: float) -> float:
    """The area covered by the triangles in the plane, counted in cells of
    side `cell` whose centres one of them covers."""
    x0 = min(p[0] for p in points)
    y0 = min(p[1] for p in points)
    columns = int((max(p[0] for p in points) - x0) / cell) + 2
    rows = int((max(p[1] for p in points) - y0) / cell) + 2
    grid = [bytearray(columns) for _ in range(rows)]
    for a, b, c in triangles:
        tri = sorted((points[a], points[b], points[c]), key=lambda p: p[1])
        (ax, ay), (bx, by), (cx, cy) = tri
        if cy - ay < 1e-15:
            continue
        first = max(math.ceil((ay - y0) / cell - 0.5), 0)
        last = min(math.floor((cy - y0) / cell - 0.5), rows - 1)
        for row in range(first, last + 1):
            y = y0 + (row + 0.5) * cell
            long = ax + (cx - ax) * (y - ay) / (cy - ay)
            if y < by:
                short = ax + (bx - ax) * (y - ay) / (by - ay) if by - ay > 1e-15 else bx
            else:
                short = bx + (cx - bx) * (y - by) / (cy - by) if cy - by > 1e-15 else bx
            left, right = (long, short) if long < short else (short, long)
            i0 = max(math.ceil((left - x0) / cell - 0.5), 0)
            i1 = min(math.floor((right - x0) / cell - 0.5), columns - 1)
            if i1 >= i0:
                grid[row][i0:i1 + 1] = b"\x01" * (i1 - i0 + 1)
    return sum(row.count(1) for row in grid) * cell * cell


def measure(
    path: Union[str, Path],
    *,
    axis: Sequence[float] = (0.0, 0.0, 1.0),
    resolution: float = 0.0005,
    scale: float = 1.0,
) -> Solid:
    """Measures a closed triangle mesh (an OBJ file, metres times `scale`).

    The volume is exact for the mesh (the sum of the tetrahedra its faces
    make with the origin — which is why the mesh has to be closed and
    wound outward). The projected area is the shadow along `axis`, counted
    on a grid of `resolution` (m): good to about the outline's length
    times a quarter of the cell, 0.1 % for a hand-sized die at the
    default."""
    path = Path(path)
    vertices, triangles = _read_obj(path, scale)
    volume = 0.0
    surface = 0.0
    for a, b, c in triangles:
        (ax, ay, az), (bx, by, bz), (cx, cy, cz) = vertices[a], vertices[b], vertices[c]
        volume += ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx)
        ux, uy, uz, vx, vy, vz = bx - ax, by - ay, bz - az, cx - ax, cy - ay, cz - az
        surface += math.sqrt((uy * vz - uz * vy) ** 2 + (uz * vx - ux * vz) ** 2 + (ux * vy - uy * vx) ** 2)
    volume /= 6.0
    surface /= 2.0
    if volume <= 0.0:
        raise ValueError(
            f"bt.casting.measure: {path} encloses {volume:.3e} m³ — a closed mesh wound outward is expected"
        )
    lo = tuple(min(v[k] for v in vertices) for k in range(3))
    hi = tuple(max(v[k] for v in vertices) for k in range(3))
    u, v = _basis(axis)
    flat = [(p[0] * u[0] + p[1] * u[1] + p[2] * u[2], p[0] * v[0] + p[1] * v[1] + p[2] * v[2]) for p in vertices]
    projected = _shadow(flat, triangles, float(resolution))
    unit = math.sqrt(sum(a * a for a in axis))
    return Solid(volume, (lo, hi), projected, tuple(a / unit for a in axis), len(triangles),  # type: ignore[arg-type]
                 surface)


# -------------------------------------------------------------------- sizing

@dataclass(frozen=True)
class Machine:
    """What of a die casting machine the sizing reads.

    * `clamp_kn` — the clamping force.
    * `tip_mm` — the plunger tip's diameter (the sleeve's bore). A machine
      takes several; this is the one fitted.
    * `sleeve_m` — the sleeve's working length: from the plunger tip at
      rest to the die's parting face, which is the volume the ladle pours
      into.
    * `pour_kg` — the most its ladle delivers in one pour (`None`: not
      checked)."""

    clamp_kn: float
    tip_mm: float
    sleeve_m: float
    pour_kg: Optional[float] = None

    @classmethod
    def of(cls, machine: DieCastingMachine) -> "Machine":
        """The figures of a machine standing in a scene
        (`bt.parts.die_casting_machine`): its clamp, the tip fitted, the
        sleeve as long as the die it was set up for makes it, its ladle."""
        return cls(machine.clamp_kn, machine.tip * 1e3, machine.sleeve, machine.pour_kg)

    @property
    def tip_mm2(self) -> float:
        return math.pi * self.tip_mm ** 2 / 4.0


@dataclass(frozen=True)
class Shot:
    """What a die asks of the machine: the metal poured (`mass_kg`, with
    biscuit, runners and overflows), the casting in it (`product_kg`), the
    area it presents to the clamp (`projected_m2`, everything the metal
    wets in the parting plane) and the gate's cross-section (`gate_mm2`)."""

    mass_kg: float
    product_kg: float
    projected_m2: float
    gate_mm2: float

    @classmethod
    def from_meshes(
        cls,
        shot: Union[str, Path],
        product: Union[str, Path],
        *,
        gate_mm2: float,
        density: float = ADC12_SOLID,
        axis: Sequence[float] = (0.0, 0.0, 1.0),
        resolution: float = 0.0005,
    ) -> "Shot":
        """The shot as the die's meshes have it: `shot` the whole pour and
        `product` the casting, both closed and in metres, `axis` the way
        the die opens."""
        whole = measure(shot, axis=axis, resolution=resolution)
        part = measure(product, axis=axis, resolution=resolution)
        return cls(whole.mass(density), part.mass(density), whole.projected, float(gate_mm2))

    @property
    def yield_(self) -> float:
        """The share of the pour that is casting."""
        return self.product_kg / self.mass_kg


@dataclass(frozen=True)
class Conditions:
    """The casting conditions: a machine's setting sheet for one die.

    What the sizing reads — `pressure_mpa`, the casting (intensified)
    pressure on the metal; `fast_mps`, the plunger's speed while the
    cavity fills; `melt_kg_m3`, the density the alloy is poured at.

    The shot's profile, by plunger stroke (m from the tip at rest):
    `slow_mps` up to `fast_at_m`, `fast_mps` from there, and — where the
    sheet has one — `decel_mps` from `decel_at_m` until the tip stops on
    the biscuit. `delay_s` is the pause between the pour and the shot,
    `rise_s` the pressure's rise once the cavity is full.

    The cycle: `cooling_s` with the die shut after the shot; `open_m`, how
    far the die opens (a machine opens no further than the casting and the
    hand need); `close_s` and `open_s`, what the platen takes over that
    distance; `eject_m` in `eject_s` and back in `retract_s`; `return_s`
    for the plunger going back, under the spray. `warmup` is how many
    shots a cold die is given before one counts as a casting (the
    machine marks them, and the cell sends them back to the furnace)."""

    pressure_mpa: float
    fast_mps: float
    alloy: str = "ADC12"
    melt_c: Optional[float] = None
    slow_mps: Optional[float] = None
    melt_kg_m3: float = ADC12_LIQUID
    fast_at_m: Optional[float] = None
    decel_mps: Optional[float] = None
    decel_at_m: Optional[float] = None
    delay_s: float = 0.0
    rise_s: float = 0.0
    cooling_s: Optional[float] = None
    open_m: Optional[float] = None
    close_s: Optional[float] = None
    open_s: Optional[float] = None
    eject_m: Optional[float] = None
    eject_s: float = 0.5
    retract_s: float = 0.5
    return_s: float = 2.0
    warmup: int = 0

    def profile(self, end: float) -> list[tuple[str, float, float]]:
        """The shot as phases `(name, stroke reached, seconds)` up to
        `end`, the stroke at which the tip stops on the biscuit."""
        if self.slow_mps is None or self.fast_at_m is None:
            raise ValueError("bt.casting: a shot profile needs slow_mps and fast_at_m")
        marks = [("slow", 0.0, self.fast_at_m, self.slow_mps)]
        if self.decel_at_m is not None and self.decel_mps is not None:
            marks += [("fast", self.fast_at_m, self.decel_at_m, self.fast_mps),
                      ("decelerating", self.decel_at_m, end, self.decel_mps)]
        else:
            marks.append(("fast", self.fast_at_m, end, self.fast_mps))
        phases = []
        for name, start, stop, speed in marks:
            if not start < stop <= end + 1e-9:
                raise ValueError(
                    f"bt.casting: the {name} phase runs from {start * 1e3:.0f} to {stop * 1e3:.0f} mm of plunger "
                    f"stroke, and the tip stops on the biscuit at {end * 1e3:.0f} mm"
                )
            if speed <= 0:
                raise ValueError(f"bt.casting: the {name} speed must be positive")
            phases.append((name, stop, (stop - start) / speed))
        return phases


@dataclass
class Sizing:
    """What `check` worked out, and what it found wrong.

    * `max_pressure_mpa` — the casting pressure the clamp holds this die
      shut against (clamping force over projected area, less the safety
      factor);
    * `opening_kn` — what the metal pushes the die open with at the
      conditions' pressure, and `clamp_use` that as a share of the clamp;
    * `sleeve_fill` — how much of the sleeve the pour fills as the plunger
      starts;
    * `gate_ratio` — bore area over gate area, and `gate_mps` the metal's
      speed through the gate at the fast shot speed;
    * `yield_` — casting over pour."""

    max_pressure_mpa: float
    opening_kn: float
    clamp_use: float
    sleeve_fill: float
    gate_ratio: float
    gate_mps: float
    yield_: float
    findings: list[Finding] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        """No error among the findings (warnings are a reviewer's)."""
        return not any(f.severity == "error" for f in self.findings)

    def summary(self) -> str:
        lines = [
            (f"clamp: the die may be cast at up to {self.max_pressure_mpa:.1f} MPa; "
             f"{self.opening_kn:.0f} kN opens it at the set pressure ({self.clamp_use * 100:.0f} % of the clamp)"),
            f"sleeve: {self.sleeve_fill * 100:.1f} % full as the plunger starts",
            f"gate: ratio {self.gate_ratio:.1f}, {self.gate_mps:.1f} m/s through it",
            f"yield: {self.yield_ * 100:.1f} % of the pour is casting",
        ]
        lines += [f"{f.severity}: {f.message}" for f in self.findings]
        return "\n".join(lines)


def check(
    machine: Machine,
    shot: Shot,
    conditions: Conditions,
    *,
    safety: float = 1.0,
    fill: tuple[float, float] = (0.2, 0.7),
    gate_speed: tuple[float, float] = (30.0, 60.0),
) -> Sizing:
    """The die against the machine, at these conditions.

    Errors are what cannot be cast as set: `clamp_short` (the metal opens
    the die: pressure x projected area x `safety` over the clamping
    force) and `pour_over_ladle` (the shot is more than the ladle
    carries). Warnings are a foundry's rules of thumb, which a reviewer
    would ask about and which `fill` and `gate_speed` move: `sleeve_fill`
    outside `fill` (too empty and the metal chills and traps air on its
    way, too full and it spills as the plunger starts) and `gate_speed`
    outside `gate_speed` m/s (too slow and the cavity does not fill, too
    fast and the die erodes).

    `safety` is the factor the clamp is asked to hold over the opening
    force; 1.0 is the balance itself, the figure a machine maker quotes."""
    area_cm2 = shot.projected_m2 * 1e4
    max_pressure = machine.clamp_kn / (area_cm2 * safety) * 10.0          # kN/cm² -> MPa
    opening = conditions.pressure_mpa * area_cm2 / 10.0                     # kN
    sleeve_m3 = machine.tip_mm2 * 1e-6 * machine.sleeve_m
    sleeve_fill = shot.mass_kg / conditions.melt_kg_m3 / sleeve_m3
    ratio = machine.tip_mm2 / shot.gate_mm2
    gate_mps = conditions.fast_mps * ratio
    sizing = Sizing(max_pressure, opening, opening * safety / machine.clamp_kn, sleeve_fill, ratio, gate_mps,
                    shot.yield_)
    found = sizing.findings
    if opening * safety > machine.clamp_kn:
        found.append(Finding(
            "error", "clamp_short",
            (f"{conditions.pressure_mpa:g} MPa on {area_cm2:.0f} cm² opens the die with {opening:.0f} kN"
             + (f" (x {safety:g} safety = {opening * safety:.0f} kN)" if safety != 1.0 else "")
             + f"; the machine clamps {machine.clamp_kn:g} kN — it holds this die up to {max_pressure:.1f} MPa"),
        ))
    if machine.pour_kg is not None and shot.mass_kg > machine.pour_kg:
        found.append(Finding(
            "error", "pour_over_ladle",
            f"the shot is {shot.mass_kg:.2f} kg; the ladle pours {machine.pour_kg:g} kg at most",
        ))
    if not fill[0] <= sleeve_fill <= fill[1]:
        found.append(Finding(
            "warning", "sleeve_fill",
            (f"the sleeve is {sleeve_fill * 100:.0f} % full as the plunger starts "
             f"({shot.mass_kg:.2f} kg in a {machine.tip_mm:g} mm bore, {machine.sleeve_m * 1e3:.0f} mm long); "
             f"{fill[0] * 100:.0f}–{fill[1] * 100:.0f} % is the range asked for"),
        ))
    if not gate_speed[0] <= gate_mps <= gate_speed[1]:
        found.append(Finding(
            "warning", "gate_speed",
            (f"the metal passes the gate at {gate_mps:.0f} m/s ({conditions.fast_mps:g} m/s on the plunger, "
             f"gate ratio {ratio:.1f}); {gate_speed[0]:g}–{gate_speed[1]:g} m/s is the range asked for"),
        ))
    return sizing


# ----------------------------------------------------------------- the cycle

#: What the machine says to its cell, and what the cell answers — the
#: roles of `sequence`'s handshake.
_MACHINE_ROLES = ("running", "die_closed", "die_open", "ladle_req", "pour_req", "ejected", "released",
                  "spray_req", "scrap")
_CELL_ROLES = ("start", "poured", "extract_ready", "taken", "extract_out", "sprayed", "spray_out",
               "part_ok", "melt_ok", "warm_up")
#: The cell's answers a machine runs without: up until a cell that has the
#: equipment (a part check, a furnace's level) takes them down.
_PERMISSIVES = ("part_ok", "melt_ok")


# ------------------------------------------------------------------- cooling

@dataclass(frozen=True)
class Cooling:
    """What a casting off the die cools in, and how hard each takes heat
    off its skin: the shop's air (`air_c` °C, `air` W/(m²·K) — still air,
    and what little bare aluminium radiates) and the quench tank's water
    (`water_c`, `water` — a part dipped in a stirred tank). The figures
    are the order a shop works with, not a measurement of one; `heat`
    (J/(kg·K)) and `density` (kg/m³) are the alloy's.

    The casting is taken as one lump at one temperature. A thin-walled
    one is: across a 3 mm wall the Biot number is a few hundredths even
    under water. A biscuit is not — its heart stays hot longer than its
    lump says."""

    air_c: float = 25.0
    air: float = 12.0
    water_c: float = 35.0
    water: float = 2500.0
    heat: float = ADC12_HEAT
    density: float = ADC12_SOLID

    def time_constant(self, solid: Solid, medium: str) -> float:
        """Seconds for what `solid` is above its surroundings to fall to
        1/e of it, in `medium` (`"air"` or `"water"`): its heat over what
        its skin gives up a degree."""
        if medium not in ("air", "water"):
            raise ValueError(f"bt.casting: a casting cools in \"air\" or \"water\", not {medium!r}")
        if solid.surface <= 0.0:
            raise ValueError("bt.casting: the solid has no surface measured (bt.casting.measure gives it)")
        film = self.air if medium == "air" else self.water
        return self.density * self.heat * solid.volume / (film * solid.surface)


@dataclass(frozen=True)
class Temperature:
    """A lump's temperature over time, °C: `start_c` until the first
    span, then each span's fall toward what it is in — `(from s, toward
    °C, time constant s)`, to the next span's time; a time constant of
    infinity holds it where it is. `cool` makes one."""

    start_c: float
    spans: tuple[tuple[float, float, float], ...]

    @property
    def since(self) -> float:
        """The first span's time: where its story begins."""
        return self.spans[0][0]

    def at(self, t: float) -> float:
        """°C at time `t`."""
        value = self.start_c
        for k, (start, toward, tau) in enumerate(self.spans):
            if t <= start:
                break
            until = self.spans[k + 1][0] if k + 1 < len(self.spans) else math.inf
            if math.isfinite(tau):
                value = toward + (value - toward) * math.exp(-(min(t, until) - start) / tau)
        return value

    def after(self, t: float) -> "Temperature":
        """The same temperature with its story beginning at `t`, at what
        it is then: a casting that becomes an object of its own part way
        — the press makes a casting and a gating of the shot — is drawn
        from there (`show_temperature` draws a temperature from its first
        time on)."""
        if t <= self.since:
            return self
        k = max(i for i, span in enumerate(self.spans) if span[0] <= t)
        return Temperature(self.at(t), ((float(t), *self.spans[k][1:]), *self.spans[k + 1:]))

    def when(self, level_c: float) -> Optional[float]:
        """The first time it is at `level_c` or under — its first time if
        it starts there, `None` if it never comes down to it."""
        value = self.start_c
        if value <= level_c:
            return self.since
        for k, (start, toward, tau) in enumerate(self.spans):
            until = self.spans[k + 1][0] if k + 1 < len(self.spans) else math.inf
            if not math.isfinite(tau):
                continue
            if toward < level_c:
                at = start - tau * math.log((level_c - toward) / (value - toward))
                if at <= until:
                    return at
            if not math.isfinite(until):
                return None
            value = toward + (value - toward) * math.exp(-(until - start) / tau)
        return None


def cool(
    solid: Solid,
    start_c: float,
    media: Sequence[tuple[float, str]],
    cooling: Cooling = Cooling(),
) -> Temperature:
    """The temperature of `solid` — a casting, measured — that starts at
    `start_c` (°C, as the die lets it go) and is, from each time on, in
    what `media` says: `(time, "die" | "air" | "water")`, times rising.
    On the `"die"` it is held at what it has (how hot the die lets it go
    is the conditions sheet's cooling time, not worked out here); in the
    air and under water it falls toward them with `cooling`'s constants
    and its own surface and mass."""
    if not media:
        raise ValueError("bt.casting.cool: say where the casting is — at least one (time, medium)")
    times = [float(t) for t, _ in media]
    if any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("bt.casting.cool: the media's times must rise")
    spans = []
    for t, medium in media:
        if medium == "die":
            spans.append((float(t), float(start_c), math.inf))
        elif medium in ("air", "water"):
            toward = cooling.air_c if medium == "air" else cooling.water_c
            spans.append((float(t), toward, cooling.time_constant(solid, medium)))
        else:
            raise ValueError(f"bt.casting.cool: a casting is on the \"die\", in \"air\" or in \"water\", not {medium!r}")
    return Temperature(float(start_c), tuple(spans))


def _turbo(t: float) -> Point3:
    """Google's fit of the turbo colour map, as linear RGB: the same ramp
    the studio draws a depth picture in."""
    c = min(1.0, max(0.0, t))
    v4 = (1.0, c, c * c, c * c * c)
    v2 = (v4[2] * v4[2], v4[3] * v4[2])
    rows = (((0.13572138, 4.6153926, -42.66032258, 132.13108234), (-152.94239396, 59.28637943)),
            ((0.09140261, 2.19418839, 4.84296658, -14.18503333), (4.27729857, 2.82956604)),
            ((0.1066733, 12.64194608, -60.58204836, 110.36276771), (-89.90310912, 27.34824973)))
    srgb = [min(1.0, max(0.0, sum(a * b for a, b in zip(v4, four)) + sum(a * b for a, b in zip(v2, two))))
            for four, two in rows]
    return tuple(round(v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4, 4) for v in srgb)  # type: ignore[return-value]


#: The bands a casting's temperature is drawn in: `(from °C, colour)`,
#: hottest first, linear RGB. Under the last it is drawn as it is — cool
#: enough to take in the hand.
HEAT_SCALE: tuple[tuple[float, Point3], ...] = tuple(
    (level, _turbo(t)) for level, t in ((300.0, 0.86), (200.0, 0.78), (150.0, 0.70), (100.0, 0.63), (80.0, 0.50), (60.0, 0.32))
)


def heat_band(celsius: float, scale: Sequence[tuple[float, Point3]] = HEAT_SCALE) -> Optional[Point3]:
    """The colour of the band `celsius` is in; `None` under the last."""
    return next((color for level, color in scale if celsius >= level), None)


def show_temperature(
    scene,
    timeline,
    target: str,
    temperature: Union[Temperature, Sequence[Temperature]],
    *,
    scale: Sequence[tuple[float, Point3]] = HEAT_SCALE,
    title: str = "casting temperature [°C]",
):
    """`timeline` with `target` drawn in the colour of the band its
    temperature is in, from that temperature's first time on, and as it
    is once it is under the last band — false colour, with its key
    beside the viewport (aluminium at 350 °C does not glow).

    `temperature` is what `cool` gave, or several: an object out of a
    feeder is one casting after another, each from its own first time
    until the next one's. Display only (`Scene.show_shapes` with the
    target's own shape): what the cell collides, grips and verifies is
    untouched. Returns the timeline to play."""
    curves = [temperature] if isinstance(temperature, Temperature) else sorted(temperature, key=lambda c: c.since)
    if not curves:
        raise ValueError("bt.casting.show_temperature: give at least one temperature")
    levels = [level for level, _ in scale]
    if any(b >= a for a, b in zip(levels, levels[1:])):
        raise ValueError("bt.casting.show_temperature: the scale's bands go hottest first")
    stages: list[tuple[float, None, Optional[Point3]]] = []
    for k, curve in enumerate(curves):
        until = curves[k + 1].since if k + 1 < len(curves) else math.inf
        marks = [(curve.since, heat_band(curve.at(curve.since), scale))]
        for i, level in enumerate(levels):
            at = curve.when(level)
            if at is not None and curve.since < at < until:
                marks.append((at, scale[i + 1][1] if i + 1 < len(scale) else None))
        for at, color in sorted(marks, key=lambda mark: mark[0]):
            if stages and (at <= stages[-1][0] or color == stages[-1][2]):
                if at <= stages[-1][0]:
                    stages[-1] = (stages[-1][0], None, color)
                continue
            stages.append((max(at, 0.0), None, color))
    stops = [(color, f"over {levels[0]:g}" if i == 0 else f"{level:g} – {levels[i - 1]:g}")
             for i, (level, color) in enumerate(scale)]
    return scene.show_shapes(timeline, target, stages, legend=(title, stops))


def sequence(
    scene,
    machine: DieCastingMachine,
    conditions: Conditions,
    *,
    source: str,
    castings: Sequence[str],
    biscuit: float,
    shot: Optional[Shot] = None,
    clearance: Optional[float] = None,
    safety: float = 1.0,
    signals: Optional[dict[str, str]] = None,
    program: Optional[str] = None,
    node: bool = True,
) -> Handshake:
    """Writes the machine's own program from its casting conditions — the
    cycle a die casting machine runs, and what it says to the ladle, the
    extractor and the sprayer round it. Like a machine tool's, it is one
    more program scanned beside the cell's:

    * **close** — the die shuts (`close_s`) once the cell says `start`,
      the extractor and the sprayer are out (`extract_out`, `spray_out`),
      the casting before it came out whole (`part_ok`: nothing is left in
      the die), there is metal to pour (`melt_ok`), the safety door is
      shut and no E-stop is in. `running` is up from here until the
      machine stands ready again. `part_ok` and `melt_ok` stand up unless
      the cell takes them down — a cell without a part check or a furnace
      level runs as if it had them;
    * **pour** — `pour_req` up; the ladle answers `poured`. The ladle is
      told ahead of that — `ladle_req`, up as the spray of the cycle
      before starts (and at the die's closing, for a first shot), down
      once it has poured — so that it stands over the sleeve with its
      metal as the die locks, and not a cooling's length before;
    * **shot** — after `delay_s` the plunger runs the conditions' profile
      (slow, fast, decelerating — each phase a ramp to its stroke) and
      stops on the biscuit, `biscuit` short of the parting plane. The
      casting is there: `source` puts the next of `castings` in the
      cavity, and the die holds it;
    * **cool** — `cooling_s`, die shut;
    * **open** — the die opens `open_m` (`open_s`), the casting riding the
      moving half; `die_open` up, and the machine waits for the extractor
      to say it is in place (`extract_ready`);
    * **eject** — the ejector pushes the casting off (`eject_m`);
      `ejected` up, and the machine waits for `taken` — the extractor's
      hand closed on it — before it lets go (`released`) and draws the
      ejector back. The casting is never free: a hand whose hold follows
      its coil with a reach (`scene.bind_grasp(..., reach_m=)`) takes it
      the moment the die's hold drops, and what its jaws may touch
      (`scene.allow_link_obstacle_contact`) they may touch while the
      ejector still carries it;
    * **spray** — with the extractor out again, `spray_req` up; the
      plunger goes back under the spray; the sprayer answers `sprayed`
      and drops it once the request is down. Then the die shuts again.

    **Warm-up shots.** With the cell's `warm_up` up, the first
    `conditions.warmup` shots are a cold die's: `scrap` is up from the
    die's closing on each of them until it closes on the next, and the
    cell sends them back to the furnace instead of on down the line. The
    machine counts what it casts in the words `<machine>.shots` (every
    shot) and `<machine>.warm` (the warm-up shots of this start; taken
    back to zero when `warm_up` drops).

    The roles are named `<machine>/<role>` unless `signals` renames them
    (a maker's tag), and come back on the `Handshake` — the cell's
    programs wait on `hs.signal("die_open")` whatever the machine is
    called. The machine's control is an I/O node hosting the program
    (`node`), so the handshake shows as wires on the I/O list.

    Refused as the cell is built, by name: a shot the machine cannot
    cast (`shot` is sized against it first — a die it cannot hold shut, a
    pour its ladle cannot carry), a die opening short of `clearance`
    (what the casting and the hand need between the die faces) or past
    the die stroke, an ejection past the ejector's stroke, and a shot
    profile that does not fit the plunger's."""
    name = machine.name
    program = program or name
    c = conditions
    missing = [key for key in ("cooling_s", "open_m", "close_s", "open_s", "eject_m") if getattr(c, key) is None]
    if missing:
        raise ValueError(f"bt.casting.sequence: the conditions leave out {', '.join(missing)}")
    if shot is not None:
        sizing = check(Machine.of(machine), shot, c, safety=safety)
        errors = [f.message for f in sizing.findings if f.severity == "error"]
        if errors:
            raise ValueError("bt.casting.sequence: " + "; ".join(errors))
    if c.open_m > machine.die_stroke + 1e-9:
        raise ValueError(
            f"bt.casting.sequence: open_m = {c.open_m * 1e3:.0f} mm is past the die stroke "
            f"({machine.die_stroke * 1e3:.0f} mm)"
        )
    if clearance is not None and c.open_m < clearance - 1e-9:
        raise ValueError(
            f"bt.casting.sequence: the die opens {c.open_m * 1e3:.0f} mm (open_m); the casting and the hand "
            f"need {clearance * 1e3:.0f} mm between its faces"
        )
    if c.eject_m > machine.ejector_stroke + 1e-9:
        raise ValueError(
            f"bt.casting.sequence: eject_m = {c.eject_m * 1e3:.0f} mm is past the ejector's stroke "
            f"({machine.ejector_stroke * 1e3:.0f} mm)"
        )
    end = machine.shot_end - float(biscuit)
    if not 0.0 < end <= machine.plunger_stroke + 1e-9:
        raise ValueError(
            f"bt.casting.sequence: the tip stops on the biscuit at {end * 1e3:.0f} mm of stroke; the plunger "
            f"has {machine.plunger_stroke * 1e3:.0f} mm"
        )
    phases = c.profile(end)

    roles = {role: f"{name}/{role}" for role in (*_MACHINE_ROLES, *_CELL_ROLES)}
    for role, signal in (signals or {}).items():
        if role not in roles:
            raise ValueError(f"bt.casting.sequence: no role {role!r} to rename — one of {sorted(roles)}")
        roles[role] = signal
    for role, signal in roles.items():
        scene.define_signal(signal, initial=role in _PERMISSIVES)
    # The die's hold on the casting: on from the shot until the extractor
    # has it — the casting rides the ejector plate, so it goes with the
    # moving half as the die opens and comes off the core as it is ejected.
    hold = f"{name}/cast"
    scene.define_signal(hold)
    scene.bind_grasp(hold, robot=machine.axes, parts=list(castings), link=machine.ejector_link)
    if machine.door_lanes:
        roles["door_closed"] = machine.door_lanes[0]
    if machine.estop is not None:
        roles["estop"] = machine.estop

    S = seq
    axes = machine.axes

    def up(role: str, value: bool = True):
        return S.set_signal(roles[role], value)

    def ramp(joint: str, value: float, seconds: float):
        return S.ramp({joint: value}, max(float(seconds), 0.01), robot=axes)

    ready = [S.signal(roles["start"]), S.signal(roles["extract_out"]), S.signal(roles["spray_out"]),
             S.signal(roles["part_ok"]), S.signal(roles["melt_ok"])]
    if "door_closed" in roles:
        ready.append(S.signal(roles["door_closed"]))
    if "estop" in roles:
        ready.append(S.signal(roles["estop"], False))
    sq = scene.sequence(program)
    sq.step("ready", actions=[up("running", False)], transition=S.all_of(*ready))
    sq.step("close die", actions=[up("running"), up("ladle_req"), up("die_open", False),
                                  ramp("clamp", 0.0, c.close_s)])
    sq.step("pour", actions=[up("die_closed"), up("pour_req")], transition=S.signal(roles["poured"]))
    sq.step("poured", actions=[up("pour_req", False), up("ladle_req", False)], transition=S.elapsed(c.delay_s))
    for phase, stroke, seconds in phases:
        sq.step(f"shot {phase}", actions=[ramp("shot", stroke, seconds)])
    # The casting first, the die's hold on it a scan later: a hold taken in
    # the same scan would find the cavity still empty.
    sq.step("cast", actions=[S.start(source)], transition=S.elapsed(max(c.rise_s, 0.02)))
    sq.step("cool", actions=[S.set_signal(hold)], transition=S.elapsed(c.cooling_s))
    sq.step("open die", actions=[up("die_closed", False), ramp("clamp", c.open_m, c.open_s)])
    sq.step("die open", actions=[up("die_open")], transition=S.signal(roles["extract_ready"]))
    sq.step("eject", actions=[ramp("eject", c.eject_m, c.eject_s)])
    sq.step("ejected", actions=[up("ejected")], transition=S.signal(roles["taken"]))
    sq.step("release", actions=[S.set_signal(hold, False), up("released"), ramp("eject", 0.0, c.retract_s)],
            transition=S.all_of(S.done(), S.signal(roles["extract_out"])))
    sq.step("spray", actions=[up("ejected", False), up("released", False), up("spray_req"), up("ladle_req"),
                              ramp("shot", 0.0, c.return_s)],
            transition=S.all_of(S.done(), S.signal(roles["sprayed"])))
    sq.step("sprayed", actions=[up("spray_req", False)], transition=S.signal(roles["sprayed"], False))
    # What it has cast, and which of it a cold die's: counted as the die
    # takes hold of each shot, and decided as the die closes on it — so
    # `scrap` says the same thing of a shot from before it is poured until
    # the next one is on its way.
    shots, warm = f"{name}.shots", f"{name}.warm"
    scene.define_word(shots, 0, integer=True)
    scene.define_word(warm, 0, integer=True)
    closing = S.step_active(program, "close die")
    cold = S.all_of(S.signal(roles["warm_up"]), S.word(warm) < int(c.warmup))
    sq.rung(S.all_of(closing, cold), comment="a warm-up shot").set(roles["scrap"])
    sq.rung(S.all_of(closing, S.not_(cold))).reset(roles["scrap"])
    sq.rung(S.rising(hold), comment="shots cast").move(shots, S.word(shots) + 1)
    sq.rung(S.all_of(S.rising(hold), S.signal(roles["scrap"]))).move(warm, S.word(warm) + 1)
    sq.rung(S.signal(roles["warm_up"], False)).move(warm, 0)
    sq.gates(cycle=True)

    made = None
    if node:
        made = f"{name}/control"
        scene.add_io_node(made, kind="plc", programs=[program], label=f"{name} control")
    return Handshake(name, DIE_CASTING, program, door=machine.door, node=made, signals=roles)


def cycle(timeline, handshake: Handshake, which: int = -1) -> list[tuple[str, float, float]]:
    """One cycle of the machine out of a bake, as `(step, start, end)` in
    the order they ran: from one `close die` to the next. `which` picks
    the cycle — the last complete one by default (the first has nothing
    to wait for before it and reads short)."""
    prefix = f"{handshake.program}/"
    spans = sorted(
        ((name[len(prefix):], start, end) for name, start, end in timeline.step_spans if name.startswith(prefix)),
        key=lambda span: span[1],
    )
    starts = [i for i, span in enumerate(spans) if span[0] == "close die"]
    whole = [(a, b) for a, b in zip(starts, starts[1:])]
    if not whole:
        raise ValueError(f"bt.casting.cycle: `{handshake.program}` did not run a whole cycle in this bake")
    a, b = whole[which]
    return spans[a:b]


def sheet(
    machine: DieCastingMachine,
    conditions: Conditions,
    shot: Shot,
    *,
    biscuit: float,
    safety: float = 1.0,
    title: str = "Casting conditions",
    steps: Optional[Sequence[tuple[str, float, float]]] = None,
) -> str:
    """The setting sheet as Markdown: the machine as it is set up, what
    the die asks of it, the conditions, what `check` makes of them — and,
    with `steps` (`cycle` of a bake), the cycle as it ran."""
    c = conditions
    sizing = check(Machine.of(machine), shot, c, safety=safety)
    end = machine.shot_end - float(biscuit)

    def row(*cells) -> str:
        return "| " + " | ".join(str(cell) for cell in cells) + " |"

    def given(value, unit: str, scale: float = 1.0, digits: int = 0) -> str:
        return "—" if value is None else f"{value * scale:.{digits}f} {unit}"

    out = [f"# {title}", "", "## Machine and die", "", row("item", "value"), row("---", "---"),
           row("clamping force", f"{machine.clamp_kn:.0f} kN"),
           row("die (fixed + moving)", f"{machine.die[0] * 1e3:.0f} + {machine.die[1] * 1e3:.0f} mm"),
           row("plunger tip", f"{machine.tip * 1e3:.0f} mm"),
           row("sleeve, tip at rest to parting plane", f"{machine.sleeve * 1e3:.0f} mm"),
           row("biscuit", f"{biscuit * 1e3:.0f} mm — the tip stops at {end * 1e3:.0f} mm of stroke"),
           row("ladle, most per pour", given(machine.pour_kg, "kg", digits=1)),
           "", "## Shot", "", row("item", "value"), row("---", "---"),
           row("poured", f"{shot.mass_kg:.2f} kg"), row("casting", f"{shot.product_kg:.2f} kg"),
           row("projected area", f"{shot.projected_m2 * 1e4:.0f} cm²"),
           row("gate", f"{shot.gate_mm2:.0f} mm²"),
           "", "## Conditions", "", row("item", "value"), row("---", "---"),
           row("alloy", c.alloy), row("melt", given(c.melt_c, "°C")),
           row("slow speed", given(c.slow_mps, "m/s", digits=2)),
           row("fast speed, from", f"{c.fast_mps:.2f} m/s, {given(c.fast_at_m, 'mm', 1e3)}"),
           row("deceleration, from", f"{given(c.decel_mps, 'm/s', digits=2)}, {given(c.decel_at_m, 'mm', 1e3)}"),
           row("casting pressure", f"{c.pressure_mpa:.0f} MPa"),
           row("pressure rise", given(c.rise_s, "ms", 1e3)), row("shot delay", given(c.delay_s, "s", digits=1)),
           row("cooling", given(c.cooling_s, "s", digits=1)),
           row("die opening", given(c.open_m, "mm", 1e3)),
           row("die close / open", f"{given(c.close_s, 's', digits=1)} / {given(c.open_s, 's', digits=1)}"),
           row("ejection", f"{given(c.eject_m, 'mm', 1e3)} in {c.eject_s:.1f} s, back in {c.retract_s:.1f} s"),
           row("plunger return", f"{c.return_s:.1f} s"),
           row("warm-up shots", f"{int(c.warmup)}"),
           "", "## Sizing", "", *[f"- {line}" for line in sizing.summary().splitlines()]]
    if steps:
        out += ["", "## Cycle", "", row("step", "from (s)", "seconds"), row("---", "---", "---")]
        t0 = steps[0][1]
        out += [row(name, f"{start - t0:.2f}", f"{end_ - start:.2f}") for name, start, end_ in steps]
        out += ["", f"Cycle: {steps[-1][2] - t0:.1f} s ({3600.0 / (steps[-1][2] - t0):.0f} shots an hour)."]
    return "\n".join(out) + "\n"
