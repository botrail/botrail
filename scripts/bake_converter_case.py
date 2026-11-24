"""Bakes the converter case of the die casting examples to closed meshes.

The drawing is `examples/casting/_converter_case.py`; this builds its
solids with a boolean kernel and writes them under
`examples/assets/converter_case/` (OBJ + MTL, metres, the part's frame).
The examples read the baked files and never import the kernel, so it is
a tool's dependency, not botrail's:

    uv run --no-project --python 3.12 --with manifold3d==3.5.3 --with numpy \\
        python scripts/bake_converter_case.py            # write
    ... python scripts/bake_converter_case.py --check    # compare with what is there

It prints what the meshes weigh and project, next to the published
figures they are drawn to (UBE Machinery's technical report — see the
drawing). `python/tests/test_converter_case.py` measures the baked files
again, without the kernel.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np
from manifold3d import CrossSection, FillRule, JoinType, Manifold, OpType

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "examples" / "casting"))

import _converter_case as C

ROUND = 48     # segments round a hole or a boss
CORNER = 40    # segments per turn on an outline's corners
OVERLAP = 0.2  # how far one feature runs into the next, so that a union is never a touch
BIG = 1000.0
CLASH = 1.0    # mm³ two solids may share before it is called an overlap (tessellation noise is ~0.01)

MATERIALS = {
    # name: (Kd linear RGB, metallic, roughness)
    "cast_aluminium": ((0.55, 0.56, 0.57), 0.90, 0.62),
    "machined_aluminium": ((0.80, 0.81, 0.83), 1.00, 0.28),
    "die_steel": ((0.34, 0.36, 0.39), 0.60, 0.50),
    "die_face": ((0.58, 0.60, 0.63), 0.80, 0.32),
}


# ------------------------------------------------------------------ solids

def rounded(w: float, h: float, r: float) -> CrossSection:
    """A `w` x `h` rectangle about the origin with corner radius `r`."""
    r = max(min(r, w / 2 - 1e-3, h / 2 - 1e-3), 0.05)
    return CrossSection.square((w - 2 * r, h - 2 * r), True).offset(r, JoinType.Round, 2.0, CORNER)


def prism(section: CrossSection, z0: float, z1: float) -> Manifold:
    return Manifold.extrude(section, z1 - z0).translate((0.0, 0.0, z0))


def tapered(w: float, h: float, r: float, z0: float, z1: float, at: float | None = None) -> Manifold:
    """A rounded-rectangle prism from `z0` to `z1` that is `w` x `h` at the
    height `at` (`z1` by default) and leans in by the draft below it — a
    wall the die pulls off upward. Two prisms drawn at the same `at` share
    their walls however far each runs."""
    at = z1 if at is None else at
    low, high = C.draft(at - z0), C.draft(z1 - at)
    wb, hb = w - 2 * low, h - 2 * low
    wt, ht = w + 2 * high, h + 2 * high
    return Manifold.extrude(rounded(wb, hb, r - low), z1 - z0, 0, 0.0, (wt / wb, ht / hb)).translate((0.0, 0.0, z0))


def cyl(x: float, y: float, z0: float, z1: float, r0: float, r1: float | None = None) -> Manifold:
    """A cylinder (or a cone frustum, `r0` at `z0` and `r1` at `z1`)."""
    return Manifold.cylinder(z1 - z0, r0, r0 if r1 is None else r1, ROUND).translate((x, y, z0))


def box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> Manifold:
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def union(solids: list[Manifold]) -> Manifold:
    return Manifold.batch_boolean(solids, OpType.Add)


def body_size() -> tuple[float, float]:
    return C.LENGTH - 2 * C.FLANGE_W, C.WIDTH - 2 * C.FLANGE_W


def cavity(top: float) -> Manifold:
    """The inside of the box up to `top`: what the moving die's core fills."""
    bw, bh = body_size()
    floor = -C.body_depth() + C.FLOOR
    return tapered(bw - 2 * C.WALL, bh - 2 * C.WALL, C.BODY_R - C.WALL, floor, top, at=0.0)


def outside(top: float, seat: float) -> Manifold:
    """The casting without its cavity, up to `top`: body, flange, bosses,
    fins, pads and ports as one solid — the shape of the fixed die's
    cavity."""
    bw, bh = body_size()
    under = -C.body_depth()                       # the floor's underside
    solids = [
        tapered(bw, bh, C.BODY_R, under, top, at=0.0),
        tapered(C.LENGTH, C.WIDTH, C.FLANGE_R, -C.FLANGE_T, top, at=0.0),
    ]
    for x, y in C.bolts() + C.dowels():
        z0 = -C.FLANGE_T - C.BOSS_H
        solids.append(cyl(x, y, z0, -C.FLANGE_T + OVERLAP, C.BOSS_R - C.draft(C.BOSS_H), C.BOSS_R))
    fin, height = C.FIN, C.FIN_H + OVERLAP
    lean = C.draft(height)
    for y in C.fin_rows():
        tip = CrossSection.square((fin["length"] - 2 * lean, fin["tip"]), True)
        scale = (fin["length"] / (fin["length"] - 2 * lean), fin["root"] / fin["tip"])
        solids.append(Manifold.extrude(tip, height, 0, 0.0, scale).translate((0.0, y, -C.DEPTH)))
    for (x, y), spec in [(p, C.PAD) for p in C.pads()] + [(p, C.PORT) for p in C.ports()]:
        z0 = -C.DEPTH - seat
        r = spec["radius"]
        solids.append(cyl(x, y, z0, under + OVERLAP, r - C.draft(under - z0), r))
    return union(solids)


def standing(seat: float) -> Manifold:
    """What stands on the floor inside the box: the board bosses, `seat`
    proud, and the ribs."""
    floor = -C.body_depth() + C.FLOOR
    solids = [
        cyl(x, y, floor - OVERLAP, floor + C.PCB["height"] + seat, C.PCB["radius"],
            C.PCB["radius"] - C.draft(C.PCB["height"]))
        for x, y in C.pcb_bosses()
    ]
    rib, (_, inner) = C.RIB, body_size()
    for x in rib["at_x"]:
        root = CrossSection.square((rib["root"], inner - 2 * C.WALL), True)
        solids.append(Manifold.extrude(root, rib["height"] + OVERLAP, 0, 0.0, (rib["tip"] / rib["root"], 1.0))
                      .translate((x, 0.0, floor - OVERLAP)))
    return union(solids)


def casting(top: float, seat: float) -> Manifold:
    """The part as the die leaves it: sealing face at `top`, board bosses
    `seat` proud, pads and ports `seat` long — and no holes."""
    return outside(top, seat) - cavity(top + 1.0) + standing(seat)


#: The holes drilled from the opening's side — the first operation's.
FIRST_SIDE = ("bolt", "dowel", "pcb")


def holes() -> list[tuple[str, float, float, float, float, float]]:
    """Every hole of the drawing as (kind, x, y, radius, z0, z1)."""
    out = []
    for x, y in C.bolts():
        out.append(("bolt", x, y, C.BOLT["pilot"] / 2, -C.BOLT["depth"], 0.0))
    for x, y in C.dowels():
        out.append(("dowel", x, y, C.DOWEL["diameter"] / 2, -C.DOWEL["depth"], 0.0))
    top = C.pcb_top()
    for x, y in C.pcb_bosses():
        out.append(("pcb", x, y, C.PCB["pilot"] / 2, top - C.PCB["depth"], top))
    for x, y in C.pads():
        out.append(("pad", x, y, C.PAD["pilot"] / 2, -C.DEPTH, -C.DEPTH + C.PAD["depth"]))
    floor = -C.body_depth() + C.FLOOR
    for x, y in C.ports():
        out.append(("port", x, y, C.PORT["pilot"] / 2, -C.DEPTH, floor))
    return out


def finished(as_cast: Manifold) -> Manifold:
    """The drawing: the casting faced, spot-faced, drilled."""
    cuts = [
        box(-BIG, BIG, -BIG, BIG, 0.0, 10.0),                       # the sealing face
        box(-BIG, BIG, -BIG, BIG, -C.DEPTH - 10.0, -C.DEPTH),       # pad and port faces
    ]
    top = C.pcb_top()
    for x, y in C.pcb_bosses():
        cuts.append(cyl(x, y, top, top + 5.0, C.PCB["radius"] + 2.0))
    for kind, x, y, r, z0, z1 in holes():
        up = kind in ("bolt", "dowel", "pcb")                       # drilled from above / from below
        cuts.append(cyl(x, y, z0 if up else z0 - 5.0, z1 + 5.0 if up else z1 + (5.0 if kind == "port" else 0.0), r))
    return as_cast - union(cuts)


def first_operation(as_cast: Manifold) -> Manifold:
    """The part as its first operation leaves it: the sealing face, the
    board bosses and every hole of the opening's side cut — the mounting
    pads and the ports still as cast. The operation's own drawing: what
    the first machine's part is measured against."""
    cuts = [box(-BIG, BIG, -BIG, BIG, 0.0, 10.0)]
    top = C.pcb_top()
    for x, y in C.pcb_bosses():
        cuts.append(cyl(x, y, top, top + 5.0, C.PCB["radius"] + 2.0))
    for kind, x, y, r, z0, z1 in holes():
        if kind in FIRST_SIDE:
            cuts.append(cyl(x, y, z0, z1 + 5.0, r))
    return as_cast - union(cuts)


def gating(zp: float, *, top: float | None = None, cut: float | None = None) -> list[Manifold]:
    """Biscuit, runners, gate, overflows and chill vents, all below the
    parting plane `zp` (the fixed die's side). `top` carries them above
    it (a cutter for the die); `cut` ends every gate that far off the
    casting instead of running into it (what the trim press cuts off)."""
    top = zp if top is None else top
    meet = OVERLAP if cut is None else -cut        # how far a gate runs into the casting
    edge = C.WIDTH / 2                             # the flange's edge, on -Y (gate) and +Y (overflows)
    gate_y = -edge - C.GATE_LAND                   # where the gate land meets the cross runner
    cross_y = gate_y - C.GATE_RUNNER_W
    half = C.GATE_W / 2
    solids = [
        cyl(0.0, C.SHOT_Y, zp - C.BISCUIT_T, top, C.SLEEVE_D / 2),
        box(-C.MAIN_RUNNER_W / 2, C.MAIN_RUNNER_W / 2, C.SHOT_Y + 35.0, cross_y + OVERLAP, zp - C.RUNNER_H, top),
        box(-half, half, cross_y, gate_y + OVERLAP, zp - C.RUNNER_H, top),
        box(-half, half, gate_y, -edge + meet, zp - C.GATE_T, top),
    ]
    (ox, oy, oz), (gw, gt, gl) = C.OVERFLOW["size"], C.OVERFLOW["gate"]
    for x in C.OVERFLOW_TOP_X:
        solids.append(box(x - gw / 2, x + gw / 2, edge - meet, edge + gl + OVERLAP, zp - gt, top))
        solids.append(box(x - ox / 2, x + ox / 2, edge + gl, edge + gl + oy, zp - oz, top))
    side = C.LENGTH / 2
    for sx in (-1.0, 1.0):
        for y in C.OVERFLOW_SIDE_Y:
            a, b = sorted((sx * (side - meet), sx * (side + gl + OVERLAP)))
            solids.append(box(a, b, y - gw / 2, y + gw / 2, zp - gt, top))
            a, b = sorted((sx * (side + gl), sx * (side + gl + oy)))
            solids.append(box(a, b, y - ox / 2, y + ox / 2, zp - oz, top))
    vx, vy, vt = C.CHILL_VENT["size"]
    y0 = edge + gl + oy
    for x in C.CHILL_VENT["at_x"]:
        solids.append(box(x - vx / 2, x + vx / 2, y0 - OVERLAP, y0 + vy, zp - vt, top))
    return solids


def stubs(zp: float) -> list[Manifold]:
    """What the trim press leaves standing at each gate."""
    edge, side, half = C.WIDTH / 2, C.LENGTH / 2, C.GATE_W / 2
    gw, gt, _ = C.OVERFLOW["gate"]
    solids = [box(-half, half, -edge - C.STUB, -edge + OVERLAP, zp - C.GATE_T, zp)]
    for x in C.OVERFLOW_TOP_X:
        solids.append(box(x - gw / 2, x + gw / 2, edge - OVERLAP, edge + C.STUB, zp - gt, zp))
    for sx in (-1.0, 1.0):
        for y in C.OVERFLOW_SIDE_Y:
            a, b = sorted((sx * (side - OVERLAP), sx * (side + C.STUB)))
            solids.append(box(a, b, y - gw / 2, y + gw / 2, zp - gt, zp))
    return solids


def trim_nest() -> Manifold:
    """The trim press's lower die: the flange sits on its top face, the
    body hangs in its pocket, and everything the press cuts off overhangs
    it."""
    c = C.NEST_CLEARANCE
    bw, bh = body_size()
    top = -C.FLANGE_T
    block = prism(rounded(C.LENGTH + 3.0, C.WIDTH + 3.0, C.FLANGE_R + 1.5), top - C.NEST_H, top)
    pocket = [prism(rounded(bw + 2 * c, bh + 2 * c, C.BODY_R + c), -C.DEPTH - C.SEAT_ALLOWANCE - c - 1.0, top + 1.0)]
    for x, y in C.bolts() + C.dowels():
        pocket.append(cyl(x, y, top - C.BOSS_H - c, top + 1.0, C.BOSS_R + c))
    return block - union(pocket)


def build() -> dict[str, Manifold]:
    """The solids. No boolean here has two operands with a face in common:
    where a cutter's face would lie in its target's (the parting plane, a
    gate's end), the cutter is drawn through it instead — coincident faces
    leave zero-thickness skins (`skin_mm2` looks for them)."""
    zp, seat = C.parting_z(), C.SEAT_ALLOWANCE
    as_cast = casting(zp, seat)
    design = finished(as_cast)
    trimmed = as_cast + union(stubs(zp))
    shot = as_cast + union(gating(zp))
    returns = union(gating(zp, cut=C.STUB))
    die = (C.DIE_X[0], C.DIE_X[1], C.DIE_Y[0], C.DIE_Y[1])
    high = zp + 1.0
    bore = cyl(0.0, C.SHOT_Y, zp - C.DIE_FIXED_T - 1.0, high, C.SLEEVE_D / 2)
    void = union([outside(high, seat), bore, *gating(zp, top=high)])
    fixed = box(*die, zp - C.DIE_FIXED_T, zp) - void
    core = cavity(zp + OVERLAP) - standing(seat)   # the inside of the box, less what stands in it
    moving = box(*die, zp, zp + C.DIE_MOVING_T) + core
    return {
        "design": design,
        "op10": first_operation(as_cast),
        "as_cast": as_cast,
        "trimmed": trimmed,
        "shot": shot,
        "returns": returns,
        "die_fixed": fixed,
        "die_moving": moving,
        "trim_nest": trim_nest(),
    }


# ------------------------------------------------------------------- output

def arrays(solid: Manifold) -> tuple[np.ndarray, np.ndarray]:
    mesh = solid.to_mesh()
    return np.asarray(mesh.vert_properties, dtype=np.float64)[:, :3], np.asarray(mesh.tri_verts, dtype=np.int64)


def machined(vertices: np.ndarray, triangles: np.ndarray, first_only: bool = False) -> np.ndarray:
    """Which triangles of the finished part a cutter made: the faced
    planes and every hole's wall and bottom — or (`first_only`) of the
    part as its first operation leaves it: the opening's side alone."""
    p = vertices[triangles]
    centre = p.mean(axis=1)
    normal = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
    eps = 1e-4
    cut = (np.abs(centre[:, 2]) < eps) & (normal[:, 2] > 0.99)
    cut |= (np.abs(centre[:, 2] - C.pcb_top()) < eps) & (normal[:, 2] > 0.99)
    faced = (np.abs(centre[:, 2] + C.DEPTH) < eps) & (normal[:, 2] < -0.99)
    near = np.zeros(len(centre), dtype=bool)
    for (x, y), spec in [(q, C.PAD) for q in C.pads()] + [(q, C.PORT) for q in C.ports()]:
        near |= np.hypot(centre[:, 0] - x, centre[:, 1] - y) < spec["radius"] + eps
    if not first_only:
        cut |= faced & near
    for kind, x, y, r, z0, z1 in holes():
        if first_only and kind not in FIRST_SIDE:
            continue
        inside = np.hypot(centre[:, 0] - x, centre[:, 1] - y) < r + 1e-3
        cut |= inside & (centre[:, 2] > z0 - eps) & (centre[:, 2] < z1 + eps)
    return cut


def die_face(vertices: np.ndarray, triangles: np.ndarray, zp: float) -> np.ndarray:
    """Which triangles of a die half are its working face: everything
    that is not one of the block's outer sides."""
    centre = vertices[triangles].mean(axis=1)
    eps = 1e-4
    outside = (np.abs(centre[:, 0] - C.DIE_X[0]) < eps) | (np.abs(centre[:, 0] - C.DIE_X[1]) < eps)
    outside |= (np.abs(centre[:, 1] - C.DIE_Y[0]) < eps) | (np.abs(centre[:, 1] - C.DIE_Y[1]) < eps)
    outside |= (np.abs(centre[:, 2] - (zp - C.DIE_FIXED_T)) < eps) | (np.abs(centre[:, 2] - (zp + C.DIE_MOVING_T)) < eps)
    return ~outside


def obj_text(name: str, solid: Manifold) -> str:
    vertices, triangles = arrays(solid)
    if name in ("design", "op10"):
        mask = machined(vertices, triangles, first_only=name == "op10")
        groups = [("cast_aluminium", triangles[~mask]), ("machined_aluminium", triangles[mask])]
    elif name.startswith("die_"):
        mask = die_face(vertices, triangles, C.parting_z())
        groups = [("die_steel", triangles[~mask]), ("die_face", triangles[mask])]
    elif name == "trim_nest":
        groups = [("die_steel", triangles)]
    else:
        groups = [("cast_aluminium", triangles)]
    lines = [f"# {name} — baked by scripts/bake_converter_case.py from examples/casting/_converter_case.py",
             "# metres; the part's frame (origin: centre of the finished sealing face, +Z out of the opening)",
             "mtllib converter_case.mtl", f"o {name}"]
    lines += [f"v {x:.6f} {y:.6f} {z:.6f}" for x, y, z in vertices * 1e-3]
    for material, faces in groups:
        if len(faces):
            lines.append(f"usemtl {material}")
            lines += [f"f {a} {b} {c}" for a, b, c in faces + 1]
    return "\n".join(lines) + "\n"


def mtl_text() -> str:
    lines = ["# materials of the converter case meshes (Kd linear RGB; Pm metallic, Pr roughness)"]
    for name, (kd, metallic, roughness) in MATERIALS.items():
        lines += [f"newmtl {name}", "Kd {:.3f} {:.3f} {:.3f}".format(*kd), f"Pm {metallic:.2f}", f"Pr {roughness:.2f}", ""]
    return "\n".join(lines)


def projected_mm2(solid: Manifold) -> float:
    """The area of the solid's shadow on the parting plane."""
    return CrossSection(solid.project().to_polygons(), FillRule.Positive).area()


def report(solids: dict[str, Manifold]) -> list[str]:
    pub = C.PUBLISHED
    kg = {name: s.volume() * 1e-9 * C.DENSITY for name, s in solids.items()}
    area = projected_mm2(solids["shot"]) / 100.0
    ratio = C.sleeve_area_mm2() / C.gate_area_mm2()

    def line(what: str, value: float, published: float, unit: str) -> str:
        return f"  {what:26s} {value:9.3f} {unit:4s} published {published:9.3f}  ({(value / published - 1) * 100:+.1f} %)"

    out = [
        line("as cast", kg["as_cast"], pub["product_kg"], "kg"),
        line("shot", kg["shot"], pub["shot_kg"], "kg"),
        line("projected, shot", area, pub["projected_cm2"], "cm²"),
        line("gate ratio", ratio, pub["gate_ratio"], ""),
        f"  finished part              {kg['design']:9.3f} kg   ({(kg['as_cast'] - kg['design']) * 1e3:.0f} g of chips)",
        f"  after the first operation  {kg['op10']:9.3f} kg   ({(kg['as_cast'] - kg['op10']) * 1e3:.0f} g of them)",
        f"  returns                    {kg['returns']:9.3f} kg   (yield {kg['trimmed'] / kg['shot'] * 100:.1f} %)",
    ]
    for name, s in solids.items():
        v, t = arrays(s)
        lo, hi = v.min(axis=0), v.max(axis=0)
        out.append(f"  {name:10s} {len(t):6d} triangles  {s.volume() / 1e3:10.1f} cm³  "
                   f"x {lo[0]:7.1f}..{hi[0]:6.1f}  y {lo[1]:7.1f}..{hi[1]:6.1f}  z {lo[2]:7.1f}..{hi[2]:6.1f}")
    return out


def skin_mm2(solid: Manifold) -> float:
    """The area of the solid's surface that bounds nothing: faces with
    empty space (or material) on both sides — what a boolean leaves when
    two of its operands' faces coincide. Found by casting a ray from just
    in front of and just behind every triangle."""
    vertices, triangles = arrays(solid)
    p = vertices[triangles]
    e1, e2 = p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]
    normal = np.cross(e1, e2)
    area = np.linalg.norm(normal, axis=1) / 2
    unit = normal / np.maximum(2 * area[:, None], 1e-12)
    centre = p.mean(axis=1)
    ray = np.array([0.1234, 0.4567, 0.8811])
    ray /= np.linalg.norm(ray)
    h = np.cross(ray, e2)
    a = np.einsum("ij,ij->i", e1, h)
    ok = np.abs(a) > 1e-12
    f = np.where(ok, 1.0 / np.where(ok, a, 1.0), 0.0)

    def inside(points: np.ndarray) -> np.ndarray:
        out = np.zeros(len(points), dtype=bool)
        for i in range(0, len(points), 128):
            s = points[i:i + 128, None, :] - p[None, :, 0, :]
            u = f * np.einsum("mnj,nj->mn", s, h)
            q = np.cross(s, e1[None, :, :])
            v = f * np.einsum("j,mnj->mn", ray, q)
            d = f * np.einsum("nj,mnj->mn", e2, q)
            hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (d > 1e-9)
            out[i:i + 128] = hit.sum(axis=1) % 2 == 1
        return out

    step = 1e-3
    bad = (inside(centre + unit * step) == inside(centre - unit * step)) & (area > 1e-6)
    return float(area[bad].sum())


def consistency(solids: dict[str, Manifold]) -> list[str]:
    """What must hold between the solids, as problems (none when sound)."""
    problems = []
    for name, s in solids.items():
        if s.is_empty() or s.volume() <= 0:
            problems.append(f"{name} is not a solid")
            continue
        skin = skin_mm2(s)
        if skin > 1.0:
            problems.append(f"{name} has {skin:.1f} mm² of surface that bounds nothing (a zero-thickness skin)")
    v = {name: s.volume() for name, s in solids.items()}

    def close(a: float, b: float, what: str, tol: float = 1.0) -> None:
        if abs(a - b) > tol:
            problems.append(f"{what}: {a:.2f} mm³ against {b:.2f} mm³")

    close(v["trimmed"] + v["returns"], v["shot"], "trimmed + returns is not the shot")
    spill = (solids["design"] - solids["as_cast"]).volume()
    if spill > 1e-3:
        problems.append(f"the finished part stands {spill:.3f} mm³ outside the casting")
    # The first operation's part lies between the two: nothing of it
    # outside the casting, nothing of the finished part outside it.
    for inner, outer in (("op10", "as_cast"), ("design", "op10")):
        spill = (solids[inner] - solids[outer]).volume()
        if spill > 1e-3:
            problems.append(f"{inner} stands {spill:.3f} mm³ outside {outer}")
    for half in ("die_fixed", "die_moving"):
        clash = (solids[half] ^ solids["shot"]).volume()
        if clash > CLASH:
            problems.append(f"{half} overlaps the shot by {clash:.3f} mm³")
    clash = (solids["die_fixed"] ^ solids["die_moving"]).volume()
    if clash > CLASH:
        problems.append(f"the die halves overlap by {clash:.3f} mm³")
    blocks = (C.DIE_X[1] - C.DIE_X[0]) * (C.DIE_Y[1] - C.DIE_Y[0]) * (C.DIE_FIXED_T + C.DIE_MOVING_T)
    polygon = 0.5 * ROUND * (C.SLEEVE_D / 2) ** 2 * math.sin(2 * math.pi / ROUND)   # the bore as meshed
    bore = polygon * (C.DIE_FIXED_T - C.BISCUIT_T)                  # the sleeve behind the biscuit, open
    close(v["die_fixed"] + v["die_moving"] + v["shot"] + bore, blocks, "die halves + shot + sleeve do not fill the die", 50.0)
    clash = (solids["trim_nest"] ^ solids["trimmed"]).volume()
    if clash > CLASH:
        problems.append(f"the trim nest overlaps the casting by {clash:.3f} mm³")
    clash = (solids["trim_nest"] ^ solids["returns"]).volume()
    if clash > CLASH:
        problems.append(f"the trim nest is under the gating by {clash:.3f} mm³ (it could not fall)")
    return problems


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--out", type=Path, default=C.ASSETS)
    parser.add_argument("--check", action="store_true", help="compare with the files in --out instead of writing")
    args = parser.parse_args()

    solids = build()
    print("\n".join(report(solids)))
    problems = consistency(solids)
    for problem in problems:
        print(f"  PROBLEM: {problem}")
    files = {f"{name}.obj": obj_text(name, solid) for name, solid in solids.items()}
    files["converter_case.mtl"] = mtl_text()
    if args.check:
        stale = [name for name, text in files.items()
                 if not (args.out / name).exists() or (args.out / name).read_text() != text]
        for name in stale:
            print(f"  STALE: {args.out / name}")
        return 1 if stale or problems else 0
    args.out.mkdir(parents=True, exist_ok=True)
    for name, text in files.items():
        (args.out / name).write_text(text)
    size = sum(len(text) for text in files.values())
    print(f"wrote {len(files)} files to {args.out} ({size / 1e6:.2f} MB)")
    return 1 if problems else 0


if __name__ == "__main__":
    raise SystemExit(main())
