"""The bill of an aluminium frame against the frame maker's own outputs
(.internal/design-part-level.md §13, P4). What these tests pin:

* MISUMI FRAMES design case 041 — a storage shelf — comes out line for
  line: three cut lengths, 56 bracket sets, four adjuster units;
* MISUMI's worked example of a panel bolted to its brackets comes out
  line for line: the sheet with its four holes in its part number, four
  tapped brackets, four screws;
* the pack's vocabulary: brackets as sets or loose, the wide bracket
  where two slot rows meet, end taps in the profile's article, feet by
  kind and by the leg's section;
* an enclosure bolts its sheets where the pack sells them, and a sheet
  the pack does not list keeps its holes and loses its number;
* what is declared survives a rebuild and a project file, and a record
  written before any of this still replays;
* the deflection guide: `bt.assembly.frame_loads` reproduces MISUMI's
  strength guide table (and so the strength check of its design tool).

The two frames are the ones `examples/assembly/frame_parts_list.py`
declares and prints beside MISUMI's lists. The pack is the configuration
of `misumi/hfs/6-series/r4` without its pictures, so nothing here needs
the catalog.
"""

import sys
from pathlib import Path

import pytest

import botrail as bt

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
sys.path.insert(0, str(EXAMPLES / "assembly"))

import frame_parts_list as example  # noqa: E402

FRAME_PACK = """
schema_version: '0.1'
id: misumi/hfs/6-series/r4
kind: spec
category: structure.frame
name: Aluminium frame 6 series
manufacturer: {name: MISUMI}
distribution: public
configuration:
  generator: frame_unit
  params:
    finish:
      values: [clear, black]
      default: clear
    hardware:
      values: [set, loose]
      default: set
  components:
  - role: profile_3030
    category: structure.frame.profile
    part_number: '{finish_code}6-3030-{length_mm}{tap_code}'
    length_mm: {min: 50.0, max: 4000.0, step: 0.5, default: 1000.0}
    local:
      tap:
        values: [none, frm, to, both]
        default: none
    dimensions_mm: {w: 30.0, d: 30.0, slot: 8.0}
    mass:
      per_mm: {length_mm: 0.0009}
    codes:
      finish: {clear: HFS, black: HFSB}
      tap: {none: '', frm: -LTP, to: -RTP, both: -LTP-RTP}
  - role: profile_3060
    category: structure.frame.profile
    part_number: '{finish_code}6-3060-{length_mm}{tap_code}'
    length_mm: {min: 50.0, max: 4000.0, step: 0.5, default: 1000.0}
    local:
      tap:
        values: [none, frm, to, both]
        default: none
    dimensions_mm: {w: 30.0, d: 60.0, slot: 8.0}
    mass:
      per_mm: {length_mm: 0.0016}
    codes:
      finish: {clear: HFS, black: HFSB}
      tap: {none: '', frm: -LTP, to: -RTP, both: -LTP-RTP}
  - role: profile_6060
    category: structure.frame.profile
    part_number: '{finish_code}6-6060-{length_mm}{tap_code}'
    length_mm: {min: 50.0, max: 4000.0, step: 0.5, default: 1000.0}
    local:
      tap:
        values: [none, frm, to, both]
        default: none
    dimensions_mm: {w: 60.0, d: 60.0, slot: 8.0}
    mass:
      per_mm: {length_mm: 0.00263}
    codes:
      finish: {clear: HFS, black: HFSB}
      tap: {none: '', frm: -LTP, to: -RTP, both: -LTP-RTP}
  - role: bracket_set
    category: structure.frame.hardware
    part_number: HBLFSN6-SET
    dimensions_mm: {thickness: 4.0}
  - {role: bracket_set_wide, category: structure.frame.hardware, part_number: HBLFSD6-SET}
  - role: bracket_set_tapped
    category: structure.frame.hardware
    part_number: HBLFSN6-C-SET
    dimensions_mm: {thickness: 4.0}
  - {role: bracket_set_wide_tapped, category: structure.frame.hardware, part_number: HBLFSD6-C-SET}
  - role: bracket
    category: structure.frame.hardware
    part_number: HBLFS6
    dimensions_mm: {leg: 28.0, width: 20.0, thickness: 4.5}
    mass:
      base_kg: 0.013
  - {role: bolt, category: structure.frame.hardware, part_number: CBM6-12}
  - {role: nut, category: structure.frame.hardware, part_number: HNTT6-6}
  - {role: panel_screw, category: structure.frame.hardware, part_number: HCBM5-8}
  - role: foot
    category: structure.frame.hardware
    variants:
    - {kind: adjuster_unit, section: '3030', part_number: HAJPS6}
    - {kind: adjuster_unit, section: '6060', part_number: HAJPS6060}
    - {kind: caster_unit, section: '3030', part_number: HCHPS6}
    - {kind: caster_unit, section: '6060', part_number: HCHPS6}
    - {kind: adjuster_pad, section: '3030', part_number: NFJNS8-50}
    local:
      kind:
        values: [adjuster_unit, caster_unit, adjuster_pad]
        default: adjuster_unit
      section:
        values: ['3030', '6060']
        default: '3030'
  - role: panel
    category: structure.frame.panel
    part_number: '{material_code}4H-{width_mm}-{height_mm}-{thickness_mm}-F{pitch_w_mm}-G{pitch_h_mm}-N5'
    local:
      material:
        values: [PET, acrylic, acrylic-economy]
        default: PET
      thickness_mm:
        values: [3, 5]
        default: 5
      width_mm: {min: 203.0, max: 1138.0, step: 1.0, default: 500.0}
      height_mm: {min: 168.0, max: 958.0, step: 1.0, default: 400.0}
      pitch_w_mm: {min: 181.0, max: 1116.0, step: 1.0, default: 478.0}
      pitch_h_mm: {min: 146.0, max: 936.0, step: 1.0, default: 378.0}
    codes:
      material: {PET: PYA, acrylic: ACA, acrylic-economy: ACAE}
  - role: cap_3030
    category: structure.frame.hardware
    part_number: HFC6-3030-B
    dimensions_mm: {thickness: 3.0}
  - role: cap_3060
    category: structure.frame.hardware
    part_number: HFC6-3060-B
    dimensions_mm: {thickness: 3.0}
  - role: cap_6060
    category: structure.frame.hardware
    part_number: HFC6-6060-B
    dimensions_mm: {thickness: 3.0}
  rules:
    joint: butt
    brackets_per_joint: 1
    nuts_per_bracket: 2
    bolts_per_bracket: 2
    wide_bracket_from_mm: 60
    foot_tap: [adjuster_pad]
    panel_clearance_mm: 1
    panel_hole_inset_mm: 12
    panel_holes: 4
    panel_seat_mm: 10
    youngs_modulus_n_mm2: 69972
    deflection_ratio: 1000
    second_moment_mm4:
      profile_3030: {w: 28300, d: 28300}
      profile_3060: {w: 53300, d: 205300}
      profile_6060: {w: 413500, d: 413500}
"""

G = 9.80665


@pytest.fixture()
def pack(tmp_path: Path) -> Path:
    directory = tmp_path / "hfs6"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(FRAME_PACK)
    return directory


def bill(scene, unit: str) -> dict:
    """What is ordered for `unit`: model -> quantity, over every line under
    it (the bill itself merges an article across units)."""
    return example.ordered(scene, unit)


# ------------------------------------------------- the maker's own outputs


def test_the_design_tools_parts_list_comes_out_line_for_line(pack: Path) -> None:
    """The parts list MISUMI FRAMES exports for its design case 041 is
    `HFS6-3030-220` x12, `-440` x4, `-630` x4, `HBLFSN6-SET` x56 and
    `HAJPS6` x4 — nothing else. The same frame, declared member by
    member, orders exactly that."""
    scene = bt.Scene()
    built = example.shelf(scene, pack).build()
    assert bill(scene, "shelf") == example.CASE_041 == {
        "HFS6-3030-220": 12, "HFS6-3030-440": 4, "HFS6-3030-630": 4, "HBLFSN6-SET": 56, "HAJPS6": 4,
    }
    # A set is one line: its bolts and nuts come with it.
    assert scene.part("shelf/hardware/bolts") is None and scene.part("shelf/hardware/nuts") is None
    # The shelf stands 625 high on feet that fill the 125 mm under its ring,
    # one under each corner — half a section in from the ends of the rails.
    los, his = zip(*(scene.obstacle_bounds(name) for name in built.obstacles))
    assert min(lo[2] for lo in los) == pytest.approx(0.0) and max(hi[2] for hi in his) == pytest.approx(0.625)
    feet = sorted(name for name in scene.obstacle_names if name.startswith("shelf/hardware/feet/"))
    assert len(feet) == 4
    centres = sorted(
        tuple(round((lo[i] + hi[i]) / 2, 4) for i in range(2))
        for lo, hi in (scene.obstacle_bounds(name) for name in feet)
    )
    assert centres == [(-0.3, -0.125), (-0.3, 0.125), (0.3, -0.125), (0.3, 0.125)]
    assert all(scene.obstacle_bounds(name)[1][2] == pytest.approx(0.125) for name in feet)
    # The two brackets of a cross member in the run stand either side of it.
    sets = [name for name in scene.obstacle_names if name.startswith("shelf/hardware/brackets/set/")]
    assert len(sets) == 56
    xs = sorted(round((scene.obstacle_bounds(name)[0][0] + scene.obstacle_bounds(name)[1][0]) / 2, 4) for name in sets)
    assert len({x for x in xs if 0.07 < x < 0.17}) == 2  # either side of the member at x = 0.06 … 0.18
    assert sum(1 for x in xs if 0.0 < x < 0.06) == sum(1 for x in xs if 0.06 < x < 0.12)


def test_the_makers_panel_example_comes_out_line_for_line(pack: Path) -> None:
    """MISUMI's page on mounting a panel to brackets lists, for a
    400 x 340 frame: `HFS6-3030-400` x2, `HFS6-3030-340` x2,
    `HBLFSN6-C-SET` x4, `HCBM5-8` x4 and the sheet
    `ACAE4H-338-338-5-F316-G316-N5` — a millimetre short of the opening
    on every side, its holes 11 mm in from its edges."""
    scene = bt.Scene()
    example.window(scene, pack).build()
    assert bill(scene, "window") == example.PANEL_EXAMPLE == {
        "HFS6-3030-400": 2, "HFS6-3030-340": 2, "HBLFSN6-C-SET": 4, "HCBM5-8": 4,
        "ACAE4H-338-338-5-F316-G316-N5": 1,
    }
    # The four joints' own brackets are the tapped ones: no plain set is left.
    assert not any("/brackets/set/" in name for name in scene.obstacle_names)
    sheet = scene.part("window/panels/acrylic_economy-338x338")
    assert sheet["category"] == "structure.frame.panel" and sheet["manufacturer"] == "MISUMI"
    assert sheet["description"] == "acrylic-economy panel 338x338 t5, 4 holes"
    # The screws are counted, not placed.
    assert scene.part("window/hardware/panel_screws")["kind"] == "item"
    assert "window/hardware/panel_screws" not in scene.obstacle_names


def test_a_sheet_is_ordered_long_side_first(pack: Path) -> None:
    """The design procedure page orders a cover's sheets as
    `PYA4H-953-768-5-F931-G746-N5`: the long side first, whichever way
    the sheet stands."""
    for size in ((0.953, 0.005, 0.768), (0.768, 0.005, 0.953)):
        scene = bt.Scene()
        F = bt.parts.FrameUnit(scene, "cover", catalog=pack)
        w, h = size[0], size[2]
        F.member("bottom", (-w / 2 - 0.031, 0.0, 0.015), (w / 2 + 0.031, 0.0, 0.015))
        F.member("top", (-w / 2 - 0.031, 0.0, h + 0.047), (w / 2 + 0.031, 0.0, h + 0.047))
        F.member("left", (-w / 2 - 0.016, 0.0, 0.03), (-w / 2 - 0.016, 0.0, h + 0.032))
        F.member("right", (w / 2 + 0.016, 0.0, 0.03), (w / 2 + 0.016, 0.0, h + 0.032))
        F.panel("sheet", size, (0.0, -0.0125, h / 2 + 0.031), material="PET", mount="bracket",
                around=("left", "right", "bottom", "top"))
        F.build()
        models = bill(scene, "cover")
        assert models["PYA4H-953-768-5-F931-G746-N5"] == 1
        # No joint was declared, so the four tapped brackets are the panel's own.
        assert models["HBLFSN6-C-SET"] == 4 and "HBLFSN6-SET" not in models


def test_the_example_prints_the_two_lists_and_agrees(pack: Path, monkeypatch, capsys) -> None:
    """`frame_parts_list.py` is the comparison as a command: both frames
    beside MISUMI's lists, and an exit code that says whether they agree."""
    monkeypatch.setattr(example, "FRAME", pack)
    monkeypatch.setattr(sys, "argv", ["frame_parts_list.py"])
    assert example.main() == 0
    out = capsys.readouterr().out
    assert "HBLFSN6-SET                            56      56  ok" in out
    assert "ACAE4H-338-338-5-F316-G316-N5           1       1  ok" in out
    assert "DIFFERS" not in out and out.rstrip().endswith("the parts lists agree")
    # A 630 mm rail of 30 x 30, 10 kg spread along it: 384 E I / (5 x 1000 L²) is 39 kg.
    assert "shelf/top_front (HFS6-3030-630): 10 kg spread along it bends it 0.161 mm" in out
    # A list that is one line off is said to differ, and the command fails.
    monkeypatch.setitem(example.CASE_041, "HAJPS6", 6)
    assert example.main() == 1
    assert "HAJPS6                                  6       4  DIFFERS" in capsys.readouterr().out


# ------------------------------------------------------- the vocabulary


def test_loose_hardware_is_the_standard_units_set(pack: Path) -> None:
    """MISUMI's standard unit HAUBA6-3030-W620-D480-H570 is sold as
    profiles, 24 plain brackets, 48 bolts and 48 nuts. `hardware="loose"`
    counts a joint that way; the default counts it as the design tool
    does — one set a joint."""
    scene = bt.Scene()
    bt.parts.frame_unit(scene, "stand", (0.62, 0.48, 0.57), catalog=pack, hardware="loose")
    assert bill(scene, "stand") == {
        "HFS6-3030-620": 2, "HFS6-3030-560": 2, "HFS6-3030-540": 4, "HFS6-3030-420": 4,
        "HBLFS6": 24, "CBM6-12": 48, "HNTT6-6": 48, "HFC6-3030-B": 4,
    }
    assert scene.part("stand")["attributes"]["hardware"] == "loose"
    scene = bt.Scene()
    bt.parts.frame_unit(scene, "stand", (0.62, 0.48, 0.57), catalog=pack)
    assert bill(scene, "stand") == {
        "HFS6-3030-620": 2, "HFS6-3030-560": 2, "HFS6-3030-540": 4, "HFS6-3030-420": 4,
        "HBLFSN6-SET": 24, "HFC6-3030-B": 4,
    }
    # The pack states no height for its feet, so a table stands on none
    # until it is told how high they hold it.
    assert not any("/feet" in name for name in scene.obstacle_names)


def test_a_wide_bracket_joins_two_slot_rows(pack: Path) -> None:
    """Rails of 30 x 60 on edge meet each other over 60 mm — two slot
    rows — and take the two-row bracket; where one meets a leg over
    30 mm, the single-row one."""
    scene = bt.Scene()
    bt.parts.frame_unit(scene, "base", (0.9, 0.7, 0.74), catalog=pack, legs="6060", rails="3060")
    models = bill(scene, "base")
    assert (models["HBLFSD6-SET"], models["HBLFSN6-SET"]) == (8, 16)
    assert scene.part("base/hardware/brackets/set_wide")["qty"] == 8
    # Loose, the pack has one plain bracket for both.
    scene = bt.Scene()
    bt.parts.frame_unit(scene, "base", (0.9, 0.7, 0.74), catalog=pack, legs="6060", rails="3060", hardware="loose")
    assert bill(scene, "base")["HBLFS6"] == 24


def test_an_end_tap_is_part_of_the_article(pack: Path) -> None:
    """End machining is ordered with the profile: `-LTP` at the member's
    first end, `-RTP` at its second, both for both — and two members of
    one length are two lines when their machining differs."""
    scene = bt.Scene()
    F = bt.parts.FrameUnit(scene, "rig", catalog=pack)
    F.member("a", (0.0, 0.0, 0.0), (0.0, 0.0, 0.8), tap="frm")
    F.member("b", (0.2, 0.0, 0.0), (0.2, 0.0, 0.8), tap="to")
    F.member("c", (0.4, 0.0, 0.0), (0.4, 0.0, 0.8))
    F.member("d", (0.6, 0.0, 0.0), (0.6, 0.0, 0.8), section="3060")
    F.tap("c", "frm")
    F.tap("c", "to")
    F.tap("d", "to")
    F.build()
    assert bill(scene, "rig") == {
        "HFS6-3030-800-LTP": 1, "HFS6-3030-800-RTP": 1, "HFS6-3030-800-LTP-RTP": 1, "HFS6-3060-800-RTP": 1,
    }
    assert scene.part("rig/profiles/3030/l800-both")["qty"] == 1
    assert "rig/profiles/3030/l800-frm/a" in scene.obstacle_names
    with pytest.raises(ValueError, match="a member's tap is one of frm/to/both"):
        F.member("e", (0.8, 0.0, 0.0), (0.8, 0.0, 0.8), tap="left")
    with pytest.raises(ValueError, match="no member 'z' to tap"):
        F.tap("z", "frm")


def test_feet_are_ordered_by_kind_and_by_the_legs_section(pack: Path) -> None:
    scene = bt.Scene()
    # A screw-in adjuster pad goes into a tap in the leg's lower end: the
    # legs are ordered with it (MISUMI FRAMES design case 037 — `NFJNS8-50`
    # under `HFS6-3030-800-LTP` / `-RTP`).
    built = bt.parts.frame_unit(scene, "bench", (0.6, 0.6, 0.85), catalog=pack, feet="adjuster_pad", foot=0.05)
    models = bill(scene, "bench")
    assert (models["HFS6-3030-770-LTP"], models["NFJNS8-50"]) == (4, 4)
    assert not any(model.startswith("HFS6-3030-770") and not model.endswith("-LTP") for model in models)
    los = [scene.obstacle_bounds(name)[0][2] for name in built.obstacles]
    assert min(los) == pytest.approx(0.0)
    legs = [name for name in scene.obstacle_names if "/l770-frm/" in name]
    assert len(legs) == 4 and all(scene.obstacle_bounds(name)[0][2] == pytest.approx(0.05) for name in legs)
    # The plate units need no machining, and follow the leg's section.
    for kind, section, article in (
        ("adjuster_unit", "3030", "HAJPS6"), ("adjuster_unit", "6060", "HAJPS6060"),
        ("caster_unit", "3030", "HCHPS6"), ("caster_unit", "6060", "HCHPS6"), (True, "6060", "HAJPS6060"),
    ):
        scene = bt.Scene()
        bt.parts.frame_unit(scene, "bench", (0.6, 0.6, 0.85), catalog=pack, legs=section, feet=kind, foot=0.08)
        models = bill(scene, "bench")
        assert models[article] == 4 and not any("TP" in model for model in models), (kind, section)
        assert scene.part(f"bench/hardware/feet/{section}")["model"] == article
    # What is not sold is refused.
    scene = bt.Scene()
    with pytest.raises(ValueError, match="kind=adjuster_pad x section=6060"):
        bt.parts.frame_unit(scene, "bench", (0.6, 0.6, 0.85), catalog=pack, legs="6060", feet="adjuster_pad", foot=0.05)
    with pytest.raises(ValueError, match="section=3060 is not available — choose from 3030 / 6060"):
        bt.parts.frame_unit(scene, "bench", (0.6, 0.6, 0.85), catalog=pack, legs="3060", feet=True, foot=0.05)
    with pytest.raises(ValueError, match="kind=spike is not available"):
        bt.parts.frame_unit(scene, "bench", (0.6, 0.6, 0.85), catalog=pack, feet="spike", foot=0.05)
    # The pack does not say how tall its feet stand, so the caller does.
    with pytest.raises(ValueError, match="does not say how tall its feet stand — give foot="):
        bt.parts.frame_unit(scene, "bench", (0.6, 0.6, 0.85), catalog=pack, feet=True)
    assert scene.obstacle_names == [] and scene.parts() == []
    # A height alone asks for feet.
    bt.parts.frame_unit(scene, "bench", (0.6, 0.6, 0.85), catalog=pack, foot=0.08)
    assert bill(scene, "bench")["HAJPS6"] == 4
    # A foot that screws in goes under a leg, not under a rail's end.
    F = bt.parts.FrameUnit(bt.Scene(), "ring", catalog=pack)
    F.member("rail", (-0.3, 0.0, 0.1), (0.3, 0.0, 0.1))
    with pytest.raises(ValueError, match="under an end"):
        F.foot("rail")
    F.foot("rail", "adjuster_pad", end="frm")
    with pytest.raises(ValueError, match="screws into the end of a leg — member 'rail' is horizontal"):
        F.build()


def test_a_pack_without_feet_still_leaves_room_for_them(pack: Path, tmp_path: Path) -> None:
    """Before packs sold feet, `feet=True` stood the legs 30 mm off the
    floor and counted nothing — the room for adjusters bought elsewhere. A
    cell written that way against an earlier revision builds as it did."""
    import yaml

    manifest = yaml.safe_load(FRAME_PACK)
    manifest["id"] = "misumi/hfs/6-series/r3"
    parts = manifest["configuration"]["components"]
    manifest["configuration"]["components"] = [c for c in parts if c["role"] != "foot"]
    older = tmp_path / "older"
    older.mkdir()
    (older / "manifest.yaml").write_text(yaml.safe_dump(manifest, sort_keys=False))

    scene = bt.Scene()
    built = bt.parts.frame_unit(scene, "guard", (0.9, 0.8, 1.0), catalog=older, template="enclosure", feet=True)
    legs = [name for name in built.obstacles if "/profiles/" in name and name.rsplit("/", 1)[1].startswith("leg")]
    assert len(legs) == 4 and all(scene.obstacle_bounds(name)[0][2] == pytest.approx(0.03) for name in legs)
    assert not any("/feet" in entry["target"] for entry in scene.parts())
    assert bill(scene, "guard")["HFS6-3030-940"] == 4  # 1000 less the room for the feet and the top ring
    # A kind of foot is something only a pack that sells feet can answer.
    with pytest.raises(ValueError, match="a foot of kind 'adjuster_unit' needs a pack that sells its feet by kind"):
        bt.parts.frame_unit(scene, "other", (0.9, 0.8, 1.0), catalog=older, feet="adjuster_unit")
    # Without a catalog nothing is counted either way; a height still lifts the legs.
    bt.parts.frame_unit(scene, "plain", (0.6, 0.6, 0.7), (2.0, 0.0), section=0.03, feet=True, foot=0.05)
    lows = [scene.obstacle_bounds(n)[0][2] for n in scene.obstacle_names if n.startswith("plain/members/leg")]
    assert len(lows) == 4 and all(low == pytest.approx(0.05) for low in lows)


# ---------------------------------------------------------- enclosures


def test_an_enclosure_bolts_its_sheets_where_the_pack_sells_them(pack: Path) -> None:
    """A guard clad in PET — which the pack sells with holes — is bolted:
    each sheet a millimetre short of its bay all round, flush with the
    frame's face, on the tapped brackets in its four corners."""
    scene = bt.Scene()
    built = bt.parts.frame_unit(
        scene, "guard", (0.96, 1.0, 0.76), (0.0, 0.0, 0.74), catalog=pack, template="enclosure",
        panel_material="PET", finish="black",
    )
    models = bill(scene, "guard")
    # Bays of 900 x 700 (front, back), 940 x 700 (sides) and 900 x 940 (top).
    assert {m: q for m, q in models.items() if m.startswith("PYA")} == {
        "PYA4H-898-698-5-F876-G676-N5": 2, "PYA4H-938-698-5-F916-G676-N5": 2, "PYA4H-938-898-5-F916-G876-N5": 1,
    }
    # Twenty corners of five sheets: the joints' own brackets, tapped. The
    # lower ring's four rail-to-rail joints hold no sheet.
    assert (models["HBLFSN6-C-SET"], models["HBLFSN6-SET"], models["HCBM5-8"]) == (20, 4, 20)
    assert sum(1 for name in scene.obstacle_names if "/brackets/" in name) == 24
    # The sheets stand outside the brackets, their outer face on the frame's.
    lo, hi = scene.obstacle_bounds("guard/panels/PET-898x698/front")
    assert (lo[1], hi[1]) == pytest.approx((-0.5, -0.495))
    assert (hi[0] - lo[0], hi[2] - lo[2]) == pytest.approx((0.898, 0.698))
    lo, hi = scene.obstacle_bounds("guard/panels/PET-898x938/top")
    assert (lo[2], hi[2]) == pytest.approx((0.74 + 0.755, 0.74 + 0.76))
    frame_lo, frame_hi = zip(*(scene.obstacle_bounds(name) for name in built.obstacles if "/profiles/" in name))
    assert min(p[1] for p in frame_lo) == pytest.approx(-0.5) and max(p[2] for p in frame_hi) == pytest.approx(1.5)
    assert scene.part("guard")["generator"]["args"]["panel_mount"] is None  # the pack decided


def test_a_sheet_the_pack_does_not_sell_goes_into_the_slots(pack: Path) -> None:
    """Polycarbonate is not in the pack with holes, so a guard clad in it
    is what it was: sheets in the slots, a line by size without a number
    — unless the mounting is said."""
    scene = bt.Scene()
    bt.parts.frame_unit(scene, "guard", (0.96, 1.0, 0.76), catalog=pack, template="enclosure")
    models = bill(scene, "guard")
    assert models["PC panel 912x712 t5"] == 2 and models["HBLFSN6-SET"] == 24
    assert "HBLFSN6-C-SET" not in models and "HCBM5-8" not in models
    lo, hi = scene.obstacle_bounds("guard/panels/PC-912x712/front")
    assert (lo[1] + hi[1]) / 2 == pytest.approx(-0.485)  # on the members' centre line
    # Bolted all the same: the brackets and screws are the pack's, the
    # sheet is somebody else's and says how it is to be made.
    scene = bt.Scene()
    bt.parts.frame_unit(scene, "guard", (0.96, 1.0, 0.76), catalog=pack, template="enclosure", panel_mount="bracket")
    models = bill(scene, "guard")
    assert models["PC panel 898x698 t5, 4 holes"] == 2
    assert (models["HBLFSN6-C-SET"], models["HCBM5-8"]) == (20, 20)
    with pytest.raises(ValueError, match="panel_mount is one of slot/bracket"):
        bt.parts.frame_unit(scene, "other", (0.96, 1.0, 0.76), catalog=pack, template="enclosure", panel_mount="glue")


def test_a_sheet_outside_the_listed_sizes_keeps_its_holes_and_loses_its_number(pack: Path) -> None:
    """The pack lists the sizes its maker's own outputs show. A strip
    beside a window is narrower than any of them: it is still bolted —
    four tapped brackets, four screws — and its line says it is not a
    listed size, the way the design tool marks a non-standard panel."""
    scene = bt.Scene()
    bt.parts.frame_unit(
        scene, "guard", (0.96, 1.0, 0.76), catalog=pack, template="enclosure", panel_material="PET",
        panels=["front"], openings={"front": ((-0.3, 0.3), (0.15, 0.6))},
    )
    models = bill(scene, "guard")
    strips = {m: q for m, q in models.items() if "panel" in m}
    assert strips == {
        "PET panel 118x698 t5, 4 holes (not a size misumi/hfs/6-series/r4 lists)": 2,
        "PET panel 598x88 t5, 4 holes (not a size misumi/hfs/6-series/r4 lists)": 1,
        "PET panel 598x98 t5, 4 holes (not a size misumi/hfs/6-series/r4 lists)": 1,
    }
    assert models["HCBM5-8"] == 16
    # Sixteen corners; where two strips meet at one joint the second
    # takes a bracket of its own on the other side of the post.
    assert models["HBLFSN6-C-SET"] == 16
    assert scene.part("guard/panels/PET-118x698").get("catalog") is None


# ----------------------------------------------------- record and replay


def test_what_is_declared_survives_a_rebuild_and_a_project_file(pack: Path, tmp_path: Path) -> None:
    def cell():
        scene = bt.Scene()
        example.shelf(scene, pack).build()
        F = example.window(scene, pack)
        F.tap("left", "frm")
        F.load("top", 12.0, spread=True, ends="fixed")
        F.build()
        return scene

    scene = cell()
    record = scene.part("window")["generator"]
    assert record["name"] == "FrameUnit"
    assert record["args"]["loads"] == [["top", 12.0, True, "fixed"]]
    assert record["args"]["panels"][0][4:] == ["bracket", ["left", "right", "bottom", "top"]]
    assert ["left", "profile_3030", [-0.185, 0.0, 0.03], [-0.185, 0.0, 0.37], None, "frm"] in record["args"]["members"]
    shelf_record = scene.part("shelf")["generator"]["args"]
    assert ["low_front", "frm"] in shelf_record["feet"] and ["low_cross1", "low_front", [-0.54, 0.0, 0.14]] in shelf_record["joints"]

    path = tmp_path / "cell.botrail"
    scene.save_project(path)
    reloaded = bt.Scene.load_project(path)
    assert reloaded.parts() == scene.parts()
    for unit in ("shelf", "window"):
        bt.parts.rebuild(reloaded, unit)
    assert reloaded.parts() == scene.parts()
    assert sorted(reloaded.obstacle_names) == sorted(scene.obstacle_names)
    assert bill(reloaded, "shelf") == bill(scene, "shelf") and bill(reloaded, "window") == bill(scene, "window")
    assert bill(reloaded, "window")["HFS6-3030-340-LTP"] == 1
    assert [row["member"] for row in bt.assembly.frame_loads(reloaded)] == ["top"]

    # A template's call is its record: one argument changed builds it again.
    bt.parts.frame_unit(reloaded, "bench", (0.6, 0.6, 0.85), (2.0, 0.0), catalog=pack, feet="adjuster_pad", foot=0.05,
                        loads={"rail_top_x0": 15.0})
    args = reloaded.part("bench")["generator"]["args"]
    assert (args["feet"], args["foot"], args["loads"]) == ("adjuster_pad", 0.05, {"rail_top_x0": 15.0})
    bt.parts.rebuild(reloaded, "bench", feet="adjuster_unit", foot=0.08)
    models = bill(reloaded, "bench")
    assert models["HAJPS6"] == 4 and models["HFS6-3030-740"] == 4 and "NFJNS8-50" not in models


def test_a_record_written_before_taps_and_mounts_still_replays(pack: Path) -> None:
    """A unit recorded by an earlier botrail carries members without a
    tap, joints as pairs, feet as tags and panels without a mount."""
    scene = bt.Scene()
    bt.parts._frame_unit_replay(
        scene, "old", catalog=str(pack), params={"finish": "black"},
        members=[
            ["leg", None, [0.0, 0.0, 0.03], [0.0, 0.0, 0.5], None],
            ["beam", "profile_3060", [0.015, 0.0, 0.47], [0.6, 0.0, 0.47], None],
        ],
        joints=[["leg", "beam"]], caps=[["beam", "to"]], feet=["leg"],
        panels=[["sheet", [0.4, 0.005, 0.3], [0.3, 0.0, 0.2], "PC"]],
    )
    assert bill(scene, "old") == {
        "HFSB6-3030-470": 1, "HFSB6-3060-585": 1, "HBLFSN6-SET": 1, "HFC6-3060-B": 1, "HAJPS6": 1,
        "PC panel 400x300 t5": 1,
    }


# ------------------------------------------------------ deflection guide

# MISUMI's strength guide table, 6 series (N): a single frame — ends
# supported, the load at the middle — at 500 and at 1000 mm, then a frame
# unit's member — ends fixed — at 1000 mm, load at the middle and spread.
GUIDE = {
    ("3030", None): (381, 95, 380, 762),
    ("3060", 1): (716, 179, 716, 1433),      # lying flat: the 60 mm side across
    ("3060", 2): (2758, 689, 2758, 5516),    # on edge
    ("6060", None): (5555, 1388, 5555, 11110),
}


def test_the_deflection_guide_is_the_makers_table(pack: Path) -> None:
    """A member is rated as the maker rates a profile: the load that bends
    it by a thousandth of its length. Every figure of MISUMI's guide table
    for these sections comes out of the pack's E and I — and so does what
    its design tool shows for a frame (48 E I / 1000 L² at the middle,
    384 E I / 5000 L² spread)."""
    scene = bt.Scene()
    F = bt.parts.FrameUnit(scene, "rig", catalog=pack)
    expected = {}
    y = 0.0
    for (section, wide), (at_500, at_1000, fixed, fixed_spread) in GUIDE.items():
        for tag, length, spread, ends, newton in (
            ("s500", 0.5, False, "supported", at_500), ("s1000", 1.0, False, "supported", at_1000),
            ("f1000", 1.0, False, "fixed", fixed), ("fs1000", 1.0, True, "fixed", fixed_spread),
            ("ss1000", 1.0, True, "supported", at_1000 * 1.6),
        ):
            name = f"{section}_{wide}_{tag}"
            F.member(name, (0.0, y, 0.5), (length, y, 0.5), section=section, wide=wide)
            F.load(name, 10.0, spread=spread, ends=ends)
            expected[name] = (newton, length)
            y += 0.2
    F.build()
    rows = {row["member"]: row for row in bt.assembly.frame_loads(scene)}
    assert set(rows) == set(expected)
    for name, (newton, length) in expected.items():
        row = rows[name]
        # The table is rounded from figures of three or four digits.
        assert row["allowable_kg"] * G == pytest.approx(newton, rel=4e-3), name
        assert row["limit_mm"] == pytest.approx(length)  # 1 mm in a metre
        assert row["deflection_mm"] == pytest.approx(row["limit_mm"] * 10.0 / row["allowable_kg"])
        assert row["unit"] == "rig" and row["length_mm"] == length * 1000.0
    assert rows["3060_2_s1000"]["model"] == "HFS6-3060-1000"
    # A 30 x 30 metre carries 9.7 kg at its middle by the guide; 10 kg is over.
    findings = bt.assembly.check_frames(scene)
    over = {f.message.split(": ")[1].split(" ")[0] for f in findings if f.code == "frame_deflection_over"}
    assert "3030_None_s1000" in over and "3030_None_f1000" not in over and "6060_None_s1000" not in over
    assert all(f.severity == "warning" and f.target == "rig" for f in findings)
    message = next(f.message for f in findings if "3030_None_s1000" in f.message)
    assert message == (
        "rig: 3030_None_s1000 (HFS6-3030-1000) bends 1.03 mm under 10 kg at its middle — over the 1.00 mm "
        "its maker gives as the practical maximum (9.7 kg with its ends supported)"
    )


def test_what_the_frame_check_says_about_the_rest(pack: Path) -> None:
    scene = bt.Scene()
    bt.parts.frame_unit(scene, "bare", (0.6, 0.6, 0.7), catalog=pack)
    bt.parts.frame_unit(scene, "plain", (0.6, 0.6, 0.7), (2.0, 0.0), section=0.03, loads={"rail_top_x0": 5.0})
    bt.parts.frame_unit(
        scene, "base", (0.9, 0.7, 0.74), (4.0, 0.0), catalog=pack, legs="6060", rails="3060",
        loads={"rail_top_x0": 30.0, "rail_top_y0": {"kg": 60.0, "spread": True, "ends": "fixed"}},
    )
    found = {(f.code, f.target): f for f in bt.assembly.check_frames(scene)}
    assert set(found) == {("frame_load_unknown", "bare"), ("frame_not_rated", "plain")}
    assert found[("frame_load_unknown", "bare")].severity == "info"
    rows = {row["member"]: row for row in bt.assembly.frame_loads(scene)}
    # A 900 mm rail of 30 x 60 on edge: 48 E I / (1000 L²) = 851 N at its middle.
    assert rows["rail_top_x0"]["allowable_kg"] * G == pytest.approx(48 * 69972 * 205300 / (1000 * 900**2))
    assert rows["rail_top_x0"]["model"] == "HFS6-3060-900" and rows["rail_top_y0"]["ends"] == "fixed"
    # A member that has left the scene cannot be rated.
    scene.remove_obstacle("base/profiles/3060/l900/rail_top_x0")
    assert [f.code for f in bt.assembly.check_frames(scene) if f.target == "base"] == ["frame_unreadable"]
    # What cannot be declared.
    F = bt.parts.FrameUnit(bt.Scene(), "rig", catalog=pack)
    F.member("leg", (0.0, 0.0, 0.0), (0.0, 0.0, 0.5))
    F.member("beam", (0.015, 0.0, 0.485), (0.6, 0.0, 0.485))
    with pytest.raises(ValueError, match="member 'leg' is vertical — the deflection guide rates beams"):
        F.load("leg", 5.0)
    with pytest.raises(ValueError, match="a mass in kg"):
        F.load("beam", 0.0)
    with pytest.raises(ValueError, match="ends are supported/fixed"):
        F.load("beam", 5.0, ends="pinned")
    F.load("beam", 5.0)
    with pytest.raises(ValueError, match="already carries a declared load"):
        F.load("beam", 5.0)
    with pytest.raises(ValueError, match="takes kg, spread and ends"):
        bt.parts.frame_unit(bt.Scene(), "t", (0.6, 0.6, 0.7), catalog=pack, loads={"rail_top_x0": {"n": 5}})
    with pytest.raises(ValueError, match="no member 'shelf' to load"):
        bt.parts.frame_unit(bt.Scene(), "t", (0.6, 0.6, 0.7), catalog=pack, loads={"shelf": 5.0})
