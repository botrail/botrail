"""A frame's parts list, against the one its maker's design tool exports.

An aluminium frame is usually drawn in its maker's design tool, and what
that tool exports is the order: MISUMI FRAMES writes a parts list — part
numbers and counts — for whatever was drawn. MISUMI publishes the lists of
its own design cases, and its pages on designing with the frame work
examples through to part numbers. This script declares two of those
frames member by member (`bt.parts.FrameUnit`) from the catalog's frame
pack and prints what botrail orders for each beside what MISUMI lists:

- **FRAMES design case 041**, a storage shelf of W630 x D280 x H625: two
  rings of two full-width rails and six cross members, four posts between
  them, a plate adjuster under each corner of the lower ring. A cross
  member in the run takes a bracket either side at each end; the two at
  the ends, and the posts, one in each corner they make. Three cut
  lengths, 56 bracket sets, four adjusters.
  (https://jp.misumi-ec.com/special/alumiframe/frames/support/case_study/case041/)
- **the panel on brackets** of MISUMI's page on mounting panels: two
  400 mm and two 340 mm profiles around a 340 x 340 opening, an acrylic
  sheet a millimetre short of it on every side, bolted to the four tapped
  brackets in its corners — the sheet ordered with its four holes in its
  part number.
  (https://jp.misumi-ec.com/special/alumiframe/assembling/assembly_method/panel_attachment/)

Every line has to agree, and none may be left over on either side; the
script exits 1 otherwise. It also rates the shelf's top rail the way the
maker's guide rates a profile — the load that bends it by a thousandth of
its length (`bt.assembly.frame_loads`).

    python examples/assembly/frame_parts_list.py [--studio]

Needs the catalog (`pip install botrail[catalog]`) for the frame pack; the
functions take any pack of the same vocabulary (`catalog=`).
"""

from __future__ import annotations

import argparse
import sys

import botrail as bt

FRAME = "misumi/hfs/6-series/r4"

# What MISUMI lists. The shelf: the parts list CSV on the design case's
# page. The panel: the part-selection table of the bracket mounting method.
CASE_041 = {"HFS6-3030-220": 12, "HFS6-3030-440": 4, "HFS6-3030-630": 4, "HBLFSN6-SET": 56, "HAJPS6": 4}
PANEL_EXAMPLE = {
    "HFS6-3030-400": 2, "HFS6-3030-340": 2, "HBLFSN6-C-SET": 4, "HCBM5-8": 4,
    "ACAE4H-338-338-5-F316-G316-N5": 1,
}

CROSS_AT = (-0.300, -0.180, -0.060, 0.060, 0.180, 0.300)   # the six cross members along a ring


def shelf(scene: bt.Scene, catalog=FRAME, name: str = "shelf", position=(0.0, 0.0)) -> bt.parts.FrameUnit:
    """FRAMES design case 041, placed member by member — not yet built."""
    unit = bt.parts.FrameUnit(scene, name, catalog=catalog, position=position)
    for ring, z in (("low", 0.140), ("top", 0.610)):
        for side, y in (("front", -0.125), ("back", 0.125)):
            unit.member(f"{ring}_{side}", (-0.315, y, z), (0.315, y, z))
        for i, x in enumerate(CROSS_AT):
            cross = unit.member(f"{ring}_cross{i}", (x, -0.110, z), (x, 0.110, z))
            for side in ("front", "back"):
                unit.joint(cross, f"{ring}_{side}")
                if 0 < i < len(CROSS_AT) - 1:
                    # In the run of the rail: a second bracket, on the far side.
                    unit.joint(cross, f"{ring}_{side}", toward=(x * 3.0, 0.0, z))
    for i, (x, y) in enumerate(((-0.300, -0.125), (0.300, -0.125), (-0.300, 0.125), (0.300, 0.125))):
        post = unit.member(f"post{i}", (x, y, 0.155), (x, y, 0.595))
        for ring in ("low", "top"):
            unit.joint(post, f"{ring}_{'front' if y < 0 else 'back'}")
            unit.joint(post, f"{ring}_cross{0 if x < 0 else len(CROSS_AT) - 1}")
    # The shelf stands on its lower ring: an adjuster under each end of its rails.
    for side in ("front", "back"):
        unit.foot(f"low_{side}", end="frm")
        unit.foot(f"low_{side}", end="to")
    return unit


def window(
    scene: bt.Scene, catalog=FRAME, name: str = "window", position=(0.0, 0.0), material: str = "acrylic-economy",
) -> bt.parts.FrameUnit:
    """MISUMI's panel-on-brackets example, placed member by member — not yet built."""
    unit = bt.parts.FrameUnit(scene, name, catalog=catalog, position=position)
    unit.member("bottom", (-0.2, 0.0, 0.015), (0.2, 0.0, 0.015))
    unit.member("top", (-0.2, 0.0, 0.385), (0.2, 0.0, 0.385))
    unit.member("left", (-0.185, 0.0, 0.03), (-0.185, 0.0, 0.37))
    unit.member("right", (0.185, 0.0, 0.03), (0.185, 0.0, 0.37))
    for post in ("left", "right"):
        for rail in ("bottom", "top"):
            unit.joint(post, rail)
    # 338 x 338: the 340 x 340 opening less a millimetre all round, 5 thick,
    # outside the brackets and flush with the frame's face.
    unit.panel("sheet", (0.338, 0.005, 0.338), (0.0, -0.0125, 0.2), material=material, mount="bracket",
               around=("left", "right", "bottom", "top"))
    return unit


def ordered(scene: bt.Scene, unit: str) -> dict[str, int]:
    """What is ordered for `unit`: part number -> quantity over its lines."""
    out: dict[str, int] = {}
    for entry in scene.parts():
        if entry["target"].startswith(unit + "/"):
            out[entry["model"]] = out.get(entry["model"], 0) + entry["qty"]
    return out


def compare(title: str, listed: dict[str, int], ours: dict[str, int]) -> bool:
    """Prints the two lists side by side; True when they are the same list."""
    print(title)
    print(f"  {'part number':<34} {'MISUMI':>6} {'botrail':>7}")
    same = True
    for model in [*listed, *(m for m in ours if m not in listed)]:
        a, b = listed.get(model), ours.get(model)
        ok = a == b
        same = same and ok
        print(f"  {model:<34} {'-' if a is None else a:>6} {'-' if b is None else b:>7}  {'ok' if ok else 'DIFFERS'}")
    return same


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--studio", action="store_true")
    args = parser.parse_args()

    scene = bt.Scene()
    rack = shelf(scene, FRAME)
    # What the top front rail could carry, were it a shelf board's edge.
    rack.load("top_front", 10.0, spread=True)
    rack.build()
    window(scene, FRAME, position=(1.0, 0.0)).build()

    same = compare("MISUMI FRAMES design case 041 — storage shelf, W630 x D280 x H625", CASE_041, ordered(scene, "shelf"))
    same = compare("MISUMI's panel on brackets — a 400 x 340 frame", PANEL_EXAMPLE, ordered(scene, "window")) and same
    for row in bt.assembly.frame_loads(scene):
        print(f"{row['unit']}/{row['member']} ({row['model']}): {row['load_kg']:g} kg spread along it bends it "
              f"{row['deflection_mm']:.3f} mm; the maker's guide allows {row['limit_mm']:.2f} mm — "
              f"{row['allowable_kg']:.0f} kg with its ends {row['ends']}")
    print("the parts lists agree" if same else "the parts lists DIFFER")
    if args.studio:
        bt.studio(scene)
    return 0 if same else 1


if __name__ == "__main__":
    sys.exit(main())
