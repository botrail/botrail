"""STEP import (.internal/design-part-level.md §15, C1). What these tests pin:

* `bt.cad.inspect` reads a STEP file as text: the product structure, the
  bodies, how the names are written — and says what the import will want
  to be told;
* `bt.cad.load_step` stands a read file in the scene as pictures and part
  records under the CAD's own names: one mesh per unit by default, taking
  no part in collision checks; a record per part or per body, an item
  where it is finer than the pictures; turned upright and stood on the
  floor when asked;
* the names hold: repeats are numbered, a `/` and a long name are tamed,
  `key=` takes a designer's revision notes off;
* the import is a generator: it survives a project file and
  `bt.parts.rebuild`, which reports what changed when the file has;
* `bt.cad.diff` pairs two exports in steps — name, place, shape — and
  tells moved from reshaped from renamed, without pairing strangers;
* a reader that is missing, crashes or runs out of time is an error that
  says so.

The kernel (OCCT) is an optional dependency and is not installed in CI, so
most of these tests stand a read in the cache by hand — the files the
reader would have left — and exercise everything this side of it. The
last group runs the real reader on the sample it can write itself, where
the Python that runs the reader has the kernel.
"""

import json
import math
import os
import stat
from pathlib import Path

import pytest

import botrail as bt

CUBE = """mtllib colors.mtl
v {x0} {y0} {z0}
v {x1} {y0} {z0}
v {x1} {y1} {z0}
v {x0} {y1} {z0}
v {x0} {y0} {z1}
v {x1} {y0} {z1}
v {x1} {y1} {z1}
v {x0} {y1} {z1}
usemtl c0
f 1 3 2
f 1 4 3
f 5 6 7
f 5 7 8
f 1 2 6
f 1 6 5
f 2 3 7
f 2 7 6
f 3 4 8
f 3 8 7
f 4 1 5
f 4 5 8
"""


@pytest.fixture(autouse=True)
def cache(tmp_path, monkeypatch):
    """Every test reads and writes its own cache, and none starts a reader by accident."""
    monkeypatch.setenv("BOTRAIL_CACHE_DIR", str(tmp_path / "cache"))
    return tmp_path / "cache"


def body(name, box, faces=6):
    return {"name": name, "surfaces": False, "faces": faces, "triangles": 12, "box": list(box), "color": 0, "v": [0, 8], "f": [0, 12]}


def machine(units, root="machine"):
    """A manifest as the reader writes it, from `units`: (name, [parts]) for an
    assembly or (name, offset, [bodies]) for a part; a part inside an
    assembly is (name, offset, [bodies]) too. A part's definition is told
    by its name and its bodies."""
    nodes = [{"id": 0, "parent": None, "name": root, "occurrence": None, "kind": "assembly", "matrix": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0], "color": None}]
    definitions: dict = {}
    unit_ids = []

    def part(name, offset, bodies, parent, unit):
        key = json.dumps([name, bodies])
        if key not in definitions:
            definitions[key] = {"k": len(definitions), "name": name, "bodies": bodies}
        nodes.append({"id": len(nodes), "parent": parent, "name": name, "occurrence": None, "kind": "part", "definition": definitions[key]["k"],
                      "matrix": [1, 0, 0, offset[0], 0, 1, 0, offset[1], 0, 0, 1, offset[2]], "color": None,
                      "unit": unit if unit is not None else len(nodes)})

    for unit in units:
        if len(unit) == 3:
            unit_ids.append(len(nodes))
            part(unit[0], unit[1], unit[2], 0, None)
            continue
        here = len(nodes)
        unit_ids.append(here)
        nodes.append({"id": here, "parent": 0, "name": unit[0], "occurrence": None, "kind": "assembly", "matrix": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0], "color": None})
        for name, offset, bodies in unit[1]:
            part(name, offset, bodies, here, here)
    lo, hi = [math.inf] * 3, [-math.inf] * 3
    by_k = {d["k"]: d for d in definitions.values()}
    for node in nodes:
        if node["kind"] != "part":
            continue
        for b in by_k[node["definition"]]["bodies"]:
            for i in range(3):
                lo[i] = min(lo[i], b["box"][i] + node["matrix"][4 * i + 3])
                hi[i] = max(hi[i], b["box"][i + 3] + node["matrix"][4 * i + 3])
    parts = [n for n in nodes if n["kind"] == "part"]
    return {
        "format": 1, "source": {"name": "machine.step", "bytes": 0, "sha256": ""},
        "header": {"schema": "AUTOMOTIVE_DESIGN", "originating_system": "a CAD", "preprocessor": None, "time_stamp": None},
        "reader": {"linear_deflection": 0.0002, "angular_deflection": 0.45, "codepage": None, "seconds": {"read_file": 1.0}, "peak_rss_mb": 512.0},
        "split": 0, "units": unit_ids, "box": [*lo, *hi],
        "counts": {"assemblies": sum(1 for n in nodes if n["kind"] == "assembly"), "parts": len(parts), "empty": 0, "definitions": len(definitions),
                   "bodies": sum(len(by_k[n["definition"]]["bodies"]) for n in parts), "triangles": 0},
        "nodes": nodes, "definitions": sorted(definitions.values(), key=lambda d: d["k"]), "empty": [], "notes": [],
    }


def model(manifest, name="machine.step"):
    manifest = json.loads(json.dumps(manifest))
    manifest["source"]["name"] = name
    return bt.cad.CadModel(Path(name), Path("."), manifest)


def stand_in_cache(path: Path, manifest: dict, content: bytes = b"ISO-10303-21; a stand-in\n") -> Path:
    """Writes `path` and, in the cache, what the reader would have left for it: the manifest and the
    pictures of all three granularities — one box per picture, where the manifest says its parts are."""
    path.write_bytes(content)
    sha = bt.cad._sha256(path)
    directory = bt.cad._cache(sha, 0.0002, 0.45, None)
    directory.mkdir(parents=True)
    manifest = json.loads(json.dumps(manifest))
    manifest["source"] = {"name": path.name, "bytes": len(content), "sha256": sha}
    (directory / "manifest.json").write_text(json.dumps(manifest))
    (directory / "mesh.npz").write_bytes(b"")
    definitions = {d["k"]: d for d in manifest["definitions"]}
    for level in bt.cad.PICTURES:
        folder = directory / "pictures" / level
        folder.mkdir(parents=True)
        (folder / "colors.mtl").write_text("newmtl c0\nKd 0.5 0.5 0.5\n")
        boxes: dict[str, list[float]] = {}
        meta: dict[str, tuple] = {}
        for node in manifest["nodes"]:
            if node["kind"] != "part":
                continue
            for j, b in enumerate(definitions[node["definition"]]["bodies"]):
                name = {"unit": f"u{node['unit']}", "part": f"p{node['id']}", "body": f"p{node['id']}_b{j}"}[level]
                world = [b["box"][i] + node["matrix"][4 * (i % 3) + 3] for i in range(6)]
                had = boxes.get(name)
                boxes[name] = world if had is None else [*(min(had[i], world[i]) for i in range(3)), *(max(had[i + 3], world[i + 3]) for i in range(3))]
                meta.setdefault(name, (node["unit"] if level == "unit" else node["id"], j if level == "body" else None))
        index = []
        for name, box in boxes.items():
            (folder / f"{name}.obj").write_text(CUBE.format(x0=box[0], y0=box[1], z0=box[2], x1=box[3], y1=box[4], z1=box[5]))
            index.append({"file": f"{name}.obj", "node": meta[name][0], "body": meta[name][1], "triangles": 12, "box": box})
        (folder / "index.json").write_text(json.dumps({"format": 1, "level": level, "pictures": index}))
    return path


RAIL = [body(None, (0, 0, 0, 0.6, 0.03, 0.03))]
BOLT = [body(None, (-0.003, -0.003, 0, 0.003, 0.003, 0.012), faces=3)]
PLATE = [body(None, (0, 0, 0, 0.6, 0.3, 0.01))]
SLIDE = [body("carriage_A5052_t20", (0, 0, 0, 0.12, 0.1, 0.02)), body("LWL12 R400", (-0.14, 0.04, -0.015, 0.26, 0.06, 0.0)),
         body("knob_M8", (0.052, 0.042, 0.02, 0.068, 0.058, 0.045), faces=3)]
BENCH = [
    ("base", [("HFS6-3030-600", (0, 0, 0), RAIL), ("HFS6-3030-600", (0, 0.27, 0), RAIL), ("top plate", (0, 0, 0.03), PLATE),
              ("CBM6-12", (0.02, 0.015, 0.04), BOLT), ("CBM6-12", (0.58, 0.015, 0.04), BOLT)]),
    ("slide_rev1 (first try)", (0.2, 0.1, 0.055), SLIDE),
]


@pytest.fixture
def bench(tmp_path) -> Path:
    return stand_in_cache(tmp_path / "bench.step", machine(BENCH, root="bench"))


# ----------------------------------------------------------------- the text


STEP_TEXT = b"""ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('bench.stp','2026-12-27T10:00:00',('someone'),('somewhere'),'ST-DEVELOPER v20','A CAD 2026','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 }'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#10=PRODUCT('bench','bench','',(#2));
#11=PRODUCT('rail','HFS6-3030-600','',(#2));
#12=PRODUCT('top','\\X2\\5929677F\\X0\\ A5052 t10','',(#2));
#13=PRODUCT('yoke','a name that is long enough for the writer to wrap it in the mid
dle of the string','',(#2));
#20=PRODUCT_DEFINITION_FORMATION('','',#10);
#21=PRODUCT_DEFINITION_FORMATION('','',#11);
#22=PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE('','',#12,.NOT_KNOWN.);
#23=PRODUCT_DEFINITION_FORMATION('','',#13);
#30=PRODUCT_DEFINITION('design','',#20,#3);
#31=PRODUCT_DEFINITION('design','',#21,#3);
#32=PRODUCT_DEFINITION('design','',#22,#3);
#33=PRODUCT_DEFINITION('design','',#23,#3);
#40=NEXT_ASSEMBLY_USAGE_OCCURRENCE('rail:1','rail:1','',#30,#31,$);
#41=NEXT_ASSEMBLY_USAGE_OCCURRENCE('rail:2','rail:2','',#30,#31,$);
#42=NEXT_ASSEMBLY_USAGE_OCCURRENCE('top:1','top:1','',#30,#32,$);
#43=NEXT_ASSEMBLY_USAGE_OCCURRENCE('yoke:1','yoke:1','',#30,#33,$);
#50=MANIFOLD_SOLID_BREP('',#100);
#51=MANIFOLD_SOLID_BREP('',#101);
#52=MANIFOLD_SOLID_BREP('P01 plate_A6061',#102);
#53=MANIFOLD_SOLID_BREP('M5x25_1',#103);
#54=BREP_WITH_VOIDS('M5x25_2',#104,(#105));
#60=ADVANCED_FACE('',(#200),#201,.T.);
#61=ADVANCED_FACE('',(#202),#203,.T.);
ENDSEC;
END-ISO-10303-21;
"""


def test_a_step_file_is_counted_as_text(tmp_path) -> None:
    """The product structure and the bodies are in the text: four occurrences
    of three kinds of part under one assembly, five bodies of which three
    carry names, lengths in millimetres — without a CAD kernel."""
    path = tmp_path / "bench.stp"
    path.write_bytes(STEP_TEXT)
    info = bt.cad.inspect(path)
    assert (info.schema, info.exporter, info.unit) == ("AUTOMOTIVE_DESIGN", "A CAD 2026", "mm")
    assert (info.assemblies, info.parts, info.definitions, info.depth) == (1, 4, 3, 1)
    assert (info.bodies, info.bodies_named, info.faces) == (5, 3, 2)
    assert info.names_beyond_ascii == 1 and not info.raw_bytes      # the plate's name is written with the STEP escape
    assert info.bodies_per_part == pytest.approx(5 / 3)
    text = info.summary()
    assert "4 part(s) of 3 kind(s) in 1 assembly, 1 deep" in text and "5 bodies (3 named), 2 faces" in text
    assert info.notes == ()
    # A string is one string however the writer broke its line, and the escapes are text.
    assert bt.cad._step_text(b"a name that is long enough for the writer to wrap it in the mid\r\ndle") == "a name that is long enough for the writer to wrap it in the middle"
    assert bt.cad._step_text(b"\\X2\\5929677F\\X0\\ A5052") == "天板 A5052"

    with pytest.raises(ValueError, match="not a STEP file"):
        bt.cad.inspect(tmp_path / "bench.usd")
    with pytest.raises(ValueError, match="no such file"):
        bt.cad.inspect(tmp_path / "missing.step")


def test_the_text_says_what_the_import_will_want_to_know(tmp_path) -> None:
    """Many bodies in a part, and names written in a code page rather than
    with the STEP escapes: both are notes, each with the argument to pass."""
    many = STEP_TEXT.replace(b"#50=MANIFOLD_SOLID_BREP", b"#70=MANIFOLD_SOLID_BREP('a',#1);\n#71=MANIFOLD_SOLID_BREP('b',#1);\n#50=MANIFOLD_SOLID_BREP")
    raw = many.replace(b"'HFS6-3030-600'", "'フレーム 600'".encode("cp932"))
    path = tmp_path / "bench.step"
    path.write_bytes(raw)
    info = bt.cad.inspect(path)
    assert info.bodies == 7 and info.raw_bytes
    assert any('parts="body"' in note for note in info.notes)
    assert any("codepage=" in note and "cp932" in note for note in info.notes)
    # Bytes that are UTF-8 are just names.
    path.write_bytes(many.replace(b"'HFS6-3030-600'", "'フレーム 600'".encode("utf-8")))
    assert not bt.cad.inspect(path).raw_bytes


# ------------------------------------------------------------- into the scene


def test_a_machine_comes_in_as_unit_pictures_and_part_records(bench: Path) -> None:
    """One mesh per unit, out of the collision checks; one record per part,
    under the CAD's names — the parts inside a unit's picture as items of
    that picture, a part that is a unit of its own pinned to its picture."""
    scene = bt.Scene()
    got = bt.cad.load_step(scene, "bench", bench)
    assert got.obstacles == ["bench/base", "bench/slide_rev1 (first try)"]
    assert not any(scene.obstacle_enabled(name) for name in got.obstacles)
    assert [p.target for p in got.parts] == [
        "bench/base/HFS6-3030-600", "bench/base/HFS6-3030-600#2", "bench/base/top plate",
        "bench/base/CBM6-12", "bench/base/CBM6-12#2", "bench/slide_rev1 (first try)",
    ]
    whole = scene.part("bench")
    assert (whole["kind"], whole["category"], whole["model"], whole["description"]) == ("group", "assembly.cad", "bench", "imported from bench.step")
    assert whole["attributes"] == {"parts": 6.0, "bodies": 8.0, "exporter": "a CAD"}
    assert whole["generator"]["name"] == "cad.load_step" and whole["generator"]["args"]["sha256"] == got.model.sha256
    bolt = scene.part("bench/base/CBM6-12#2")
    assert (bolt["kind"], bolt["parent"], bolt["description"], bolt["model"]) == ("item", "bench/base", "CBM6-12", None)
    assert scene.part("bench/slide_rev1 (first try)")["kind"] == "obstacle"
    # The pictures are where the file has them.
    lo, hi = scene.obstacle_bounds("bench/base")
    assert lo == pytest.approx((0.0, 0.0, 0.0), abs=1e-6) and hi == pytest.approx((0.6, 0.3, 0.052), abs=1e-6)
    assert "6 part(s) of 4 kind(s) in 2 unit(s), 8 bodies" in got.summary()
    # A name stands for one import.
    with pytest.raises(ValueError, match="`bench` is already in the scene"):
        bt.cad.load_step(scene, "bench", bench)


def test_the_granularity_of_pictures_and_of_records_are_chosen_apart(bench: Path) -> None:
    """Pictures per part or per body, records per body or none: a record is
    pinned to the picture of the same name where there is one, and is an
    item under the picture it is drawn in where there is not."""
    scene = bt.Scene()
    by_part = bt.cad.load_step(scene, "a", bench, picture="part", parts="body")
    assert len(by_part.obstacles) == 6 and "a/base/CBM6-12#2" in by_part.obstacles
    knob = scene.part("a/slide_rev1 (first try)/knob_M8")
    assert (knob["kind"], knob["parent"], knob["description"]) == ("item", "a/slide_rev1 (first try)", "knob_M8")
    # A body with no name of its own is its part's.
    assert scene.part("a/base/top plate/body")["description"] == "top plate"
    assert len(by_part.parts) == 8

    by_body = bt.cad.load_step(scene, "b", bench, picture="body")
    assert len(by_body.obstacles) == 8 and "b/slide_rev1 (first try)/LWL12 R400" in by_body.obstacles
    assert scene.part("b/slide_rev1 (first try)")["kind"] == "group"       # the part is the group of its bodies' pictures
    assert scene.part("b/base/CBM6-12")["description"] == "CBM6-12"

    bodies_in_units = bt.cad.load_step(scene, "c", bench, parts="body")
    assert len(bodies_in_units.obstacles) == 2 and len(bodies_in_units.parts) == 8
    assert scene.part("c/base/CBM6-12/body")["parent"] == "c/base"
    assert scene.part("c/slide_rev1 (first try)/carriage_A5052_t20")["parent"] == "c/slide_rev1 (first try)"

    bare = bt.cad.load_step(scene, "d", bench, parts=None, collide=True)
    assert bare.parts == [] and [p["target"] for p in scene.parts() if p["target"].startswith("d")] == ["d"]
    assert all(scene.obstacle_enabled(name) for name in bare.obstacles)

    for bad in ({"picture": "whole"}, {"parts": "face"}, {"up": "z"}):
        with pytest.raises(ValueError, match=next(iter(bad))):
            bt.cad.load_step(scene, "e", bench, **bad)


def test_a_file_that_is_y_up_and_below_its_origin_is_stood_up(tmp_path) -> None:
    """A STEP file does not say which way is up, and a CAD origin is where
    the designer put it. `up=` turns the file's axis onto +Z, `stand=` puts
    the lowest point at the position's height — and a machine left under
    the floor is said."""
    tall = [("column", (0.0, -0.5, 0.0), [body(None, (0, 0, 0, 0.2, 2.0, 0.3))])]        # 2 m along the file's Y, from 0.5 m below its origin
    path = stand_in_cache(tmp_path / "column.step", machine(tall))
    scene = bt.Scene()
    as_is = bt.cad.load_step(scene, "raw", path, up="+y")
    lo, hi = scene.obstacle_bounds("raw/column")
    assert (lo[2], hi[2]) == pytest.approx((-0.5, 1.5), abs=1e-6)        # the file's Y is up now
    assert (lo[1], hi[1]) == pytest.approx((-0.3, 0.0), abs=1e-6)        # … and its Z points to -Y
    assert any("500 mm below z = 0" in note and "stand=True" in note for note in as_is.notes)

    stood = bt.cad.load_step(scene, "stood", path, up="+y", stand=True, position=(2.0, 1.0, 0.1))
    lo, hi = scene.obstacle_bounds("stood/column")
    assert (lo[2], hi[2]) == pytest.approx((0.1, 2.1), abs=1e-6)
    assert lo[0] == pytest.approx(2.0, abs=1e-6) and stood.notes == []
    turned = bt.cad.load_step(scene, "turned", path, up="+y", stand=True, quaternion=(0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)))
    lo, hi = scene.obstacle_bounds("turned/column")
    assert (hi[1] - lo[1], hi[0] - lo[0]) == pytest.approx((0.2, 0.3), abs=1e-6)       # a quarter turn about the vertical, after standing up
    assert turned.obstacles == ["turned/column"]


def test_names_are_the_cads_made_safe_and_kept_by_a_key(tmp_path) -> None:
    """A `/` would start a new step and a paragraph is no name: slashes
    become `_` and a name stops at 48 characters, the whole of it staying
    in the description. What a designer edits from one export to the next
    comes off with `key=`, so the name holds."""
    long = "shoulder seat_rev9 (one-piece yoke / turning arm, two index pins, KB-36/37)"
    units = [("arm_rev3", [(long, (0, 0, 0), RAIL), ("pin\tKB-36/37", (0, 0.1, 0), BOLT)])]
    path = stand_in_cache(tmp_path / "arm.step", machine(units))
    scene = bt.Scene()
    got = bt.cad.load_step(scene, "m", path)
    assert got.obstacles == ["m/arm_rev3"]
    assert [p.target for p in got.parts] == ["m/arm_rev3/shoulder seat_rev9 (one-piece yoke _ turning arm", "m/arm_rev3/pin KB-36_37"]
    assert len(got.parts[0].target.rsplit("/", 1)[1]) == 48
    assert scene.part(got.parts[0].target)["description"] == long
    assert got.find("pin*") == ["m/arm_rev3/pin KB-36_37"]

    keyed = bt.cad.load_step(scene, "k", path, key=r"_rev\d+.*")
    assert keyed.obstacles == ["k/arm"] and [p.target for p in keyed.parts] == ["k/arm/shoulder seat", "k/arm/pin KB-36_37"]
    assert scene.part("k")["generator"]["args"]["key"] == r"_rev\d+.*"
    # A function is a key too — but it is not something a project file holds, so the unit is not recorded.
    by_function = bt.cad.load_step(scene, "f", path, key=lambda name: name.split("_")[0])
    assert by_function.obstacles == ["f/arm"] and scene.part("f")["generator"] is None


def test_parts_are_identified_by_their_cad_names(bench: Path) -> None:
    """A STEP file carries names, not part numbers. `identify` says what
    the parts of a name are — and a pattern that matches nothing is
    refused, so that a rename in the CAD does not pass in silence."""
    scene = bt.Scene()
    got = bt.cad.load_step(scene, "bench", bench)
    before = {row["model"]: row["qty"] for row in scene.bom().rows}
    assert "CBM6-12" not in before
    found = got.identify(scene, "CBM6-*", manufacturer="MISUMI", model="CBM6-12", category="fastener.bolt")
    assert found == ["bench/base/CBM6-12", "bench/base/CBM6-12#2"]
    row = next(row for row in scene.bom().rows if row["model"] == "CBM6-12")
    assert (row["qty"], row["manufacturer"]) == (2, "MISUMI")
    assert scene.part("bench/base/CBM6-12")["description"] == "CBM6-12" and scene.part("bench/base/CBM6-12")["parent"] == "bench/base"
    with pytest.raises(ValueError, match="no imported part is called 'M6 bolt\\*'"):
        got.identify(scene, "M6 bolt*", model="CBM6-12")


# ------------------------------------------------- the project file and rebuild


def test_an_import_survives_a_project_file_and_is_rebuilt(bench: Path, tmp_path) -> None:
    """The unit remembers how it was imported: a project opened again has
    the pictures, the records and the call, and `rebuild` imports it anew —
    at another granularity, say."""
    scene = bt.Scene()
    got = bt.cad.load_step(scene, "bench", bench, position=(1.0, 0.0, 0.0), parts="body")
    got.identify(scene, "CBM6-*", manufacturer="MISUMI", model="CBM6-12")
    scene.save_project(tmp_path / "cell.botrail")
    again = bt.Scene.load_project(tmp_path / "cell.botrail")
    assert sorted(again.obstacle_names) == sorted(scene.obstacle_names)
    assert len(again.parts()) == len(scene.parts()) == 9
    assert again.part("bench")["generator"]["args"]["position"] == [1.0, 0.0, 0.0]
    assert not again.obstacle_enabled("bench/base")

    rebuilt = bt.parts.rebuild(again, "bench", picture="part", parts="part")
    assert len(rebuilt.obstacles) == 6 and len(rebuilt.parts) == 6
    assert rebuilt.changes is None                                    # the file is the one that was imported
    assert again.obstacle_bounds("bench/base/HFS6-3030-600")[0][0] == pytest.approx(1.0, abs=1e-6)
    assert again.part("bench")["generator"]["args"]["picture"] == "part"
    # What was said about a part after the import is the import's output again: it has to be said again.
    assert again.part("bench/base/CBM6-12")["model"] is None


def test_a_rebuild_from_a_changed_file_reports_what_changed(tmp_path) -> None:
    """The design moves on and the file is exported again under the same
    name. `rebuild` imports what is there now and hands back the report:
    the slide moved and was renamed, a bolt is gone, a sensor is new."""
    path = stand_in_cache(tmp_path / "bench.step", machine(BENCH, root="bench"))
    scene = bt.Scene()
    bt.cad.load_step(scene, "bench", path, key=r"_rev\d+.*")
    later = [
        ("base", [*BENCH[0][1][:4], ("E3Z-T61", (0.1, 0.0, 0.042), [body(None, (0, 0, 0, 0.02, 0.011, 0.031))])]),
        ("slide_rev2 (second try)", (0.26, 0.1, 0.055), SLIDE),
    ]
    stand_in_cache(path, machine(later, root="bench"), content=b"ISO-10303-21; a week later\n")
    rebuilt = bt.parts.rebuild(scene, "bench")
    changes = rebuilt.changes
    assert changes is not None and not changes.same
    assert [c.old for c in changes.removed] == ["base/CBM6-12#2"] and [c.new for c in changes.added] == ["base/E3Z-T61"]
    assert [(c.new, c.moved_mm) for c in changes.moved] == [("slide", 60.0)]
    assert changes.renamed == [] and len(changes.unchanged) == 4       # the key took the revision note off: the name held
    assert "6 parts (were 6) — 4 unchanged, 1 moved, 0 reshaped, 0 renamed, 1 added, 1 removed" in str(changes)
    assert "bench/base/E3Z-T61" in [p.target for p in rebuilt.parts]
    assert scene.part("bench")["generator"]["args"]["sha256"] == rebuilt.model.sha256

    # The next export under a name of its own: the same call with `path=`, and the report is against what was in the scene.
    third = [("base", BENCH[0][1][:4]), ("slide_rev3", (0.26, 0.1, 0.055), SLIDE)]
    newer = stand_in_cache(tmp_path / "bench_rev3.step", machine(third, root="bench"), content=b"ISO-10303-21; a month later\n")
    moved_on = bt.parts.rebuild(scene, "bench", path=str(newer))
    assert [c.old for c in moved_on.changes.removed] == ["base/E3Z-T61"] and moved_on.changes.added == [] and moved_on.changes.moved == []
    assert scene.part("bench")["generator"]["args"]["path"] == str(newer) and scene.part("bench")["description"] == "imported from bench_rev3.step"
    # And an earlier read that is no longer in the cache is said, not guessed at.
    import shutil

    shutil.rmtree(bt.cad._cache(moved_on.model.sha256, 0.0002, 0.45, None))
    stand_in_cache(newer, machine(BENCH, root="bench"), content=b"ISO-10303-21; later still\n")
    lost = bt.parts.rebuild(scene, "bench")
    assert lost.changes is None and any("no longer cached" in note for note in lost.notes)


# -------------------------------------------------------------------- the diff


def test_two_exports_are_paired_in_steps(tmp_path) -> None:
    """Name first, then place, then shape. A part renamed where it stands is
    found by its place; one renamed and moved, by its shape if it is the
    only one of it; repeats pair with the nearest. What grew on one side
    was reshaped, not moved. What is left was removed, or added."""
    before = model(machine([
        ("frame", [("rail", (0, 0, 0), RAIL), ("rail", (0, 0.27, 0), RAIL), ("plate", (0, 0, 0.03), PLATE),
                   ("bolt", (0.02, 0.015, 0.04), BOLT), ("bolt", (0.58, 0.015, 0.04), BOLT), ("bolt", (0.3, 0.15, 0.04), BOLT)]),
        ("yoke_rev8", (0.2, 0.1, 0.06), SLIDE),
        ("cover", (0.0, 0.0, 0.2), [body(None, (0, 0, 0, 0.3, 0.3, 0.002))]),
    ]), "rev1.step")
    after = model(machine([
        ("frame", [("rail", (0, 0, 0), RAIL), ("rail", (0, 0.27, 0), RAIL),
                   ("plate", (0, 0, 0.03), [body(None, (0, 0, 0, 0.6, 0.3, 0.012))]),                 # 2 mm thicker, upwards
                   ("bolt", (0.58, 0.015, 0.04), BOLT), ("bolt", (0.02, 0.015, 0.04), BOLT),          # the file lists them the other way round
                   ("M6 bolt", (0.3, 0.15, 0.04), BOLT)]),                                            # renamed where it stands
        ("yoke_rev9", (0.25, 0.1, 0.06), SLIDE),                                                      # renamed and moved
        ("sensor", (0.1, 0.0, 0.05), [body(None, (0, 0, 0, 0.02, 0.011, 0.031))]),
    ]), "rev3.step")
    got = bt.cad.diff(before, after)
    assert (got.old, got.new, got.level) == ("rev1.step", "rev3.step", "part")
    by_new = {c.new: c for c in got.changes if c.new is not None}
    assert {c.old for c in got.removed} == {"cover"} and {c.new for c in got.added} == {"sensor"}
    # The bolts that swapped places in the file: each is the one that stands where it stood.
    assert by_new["frame/bolt"].old == "frame/bolt#2" and by_new["frame/bolt#2"].old == "frame/bolt"
    assert by_new["frame/bolt"].moved_mm == 0.0 and by_new["frame/bolt"].renamed
    renamed_in_place = by_new["frame/M6 bolt"]
    assert (renamed_in_place.old, renamed_in_place.by, renamed_in_place.was, renamed_in_place.moved_mm) == ("frame/bolt#3", "place", "bolt", 0.0)
    yoke = by_new["yoke_rev9"]
    assert (yoke.old, yoke.by, yoke.moved_mm, yoke.reshaped, yoke.kind) == ("yoke_rev8", "shape", 50.0, False, "renamed and moved")
    plate = by_new["frame/plate"]
    assert (plate.reshaped, plate.moved_mm, plate.kind) == (True, 0.0, "reshaped")
    assert len(got.unchanged) == 2 and not got.same
    report = got.summary()
    assert "rev3.step against rev1.step: 8 parts (were 8) — 2 unchanged, 1 moved, 1 reshaped, 4 renamed, 1 added, 1 removed" in report
    assert "yoke_rev8 -> yoke_rev9  (paired by shape)" in report

    # With the designer's note taken off, the yoke was never renamed — and with the bodies compared, its three moved.
    keyed = bt.cad.diff(before, after, key=r"_rev\d+")
    assert {c.new: c.kind for c in keyed.changes if c.new == "yoke"} == {"yoke": "moved"}
    bodies = bt.cad.diff(before, after, parts="body", key=r"_rev\d+")
    assert sorted(c.new for c in bodies.moved) == ["yoke/LWL12 R400", "yoke/carriage_A5052_t20", "yoke/knob_M8"]
    # Bodies without names are their parts': the cover's is not the sensor's.
    assert {c.old for c in bodies.removed} == {"cover/body"} and {c.new for c in bodies.added} == {"sensor/body"}
    assert bt.cad.diff(before, before).same
    with pytest.raises(ValueError, match="parts='face'"):
        bt.cad.diff(before, after, parts="face")


def test_the_report_folds_repeats_and_says_when_digits_are_in_the_way() -> None:
    """A real machine changes by the hundred. Twelve bolts of one name that
    went are one line; the bodies that follow a renamed unit are one line;
    and where what was removed and what was added differ only in a number
    — a copy's index, a revision — the report says that a key would pair
    them, and with the key it does."""
    finger = [body("pad", (0, 0, 0, 0.02, 0.01, 0.005)), body("M3x8", (0, 0, 0, 0.003, 0.003, 0.008), faces=3)]
    longer = [body("pad", (0, 0, 0, 0.03, 0.01, 0.005)), body("M3x8", (0, 0, 0, 0.003, 0.003, 0.008), faces=3)]
    before = model(machine([
        ("hand_rev3", [("finger (1)", (0.0, 0.0, 0), finger), ("finger (1)", (0.0, 0.05, 0), finger)]),
        ("rack", [("M5x25", (0.1 * i, 0.3, 0), BOLT) for i in range(12)]),
    ]), "rev1.step")
    after = model(machine([
        ("hand_rev4", [("finger (2)", (0.01, 0.0, 0), longer), ("finger (2)", (0.01, 0.05, 0), longer)]),
        ("rack", []),
    ]), "rev3.step")
    plain = bt.cad.diff(before, after)
    assert (len(plain.removed), len(plain.added)) == (14, 2)
    report = plain.summary()
    assert "    rack/M5x25   x12" in report and "    hand_rev3/finger (1)   x2" in report and "    hand_rev4/finger (2)   x2" in report
    assert "note: 2 of the removed and of the added have names that differ from one another only in their digits" in report

    keyed = bt.cad.diff(before, after, parts="body", key=r"_rev\d+| \(\d+\)")
    assert (len(keyed.added), len(keyed.moved), len(keyed.reshaped), len(keyed.renamed)) == (0, 4, 2, 0)
    assert "    hand/finger/…  10.0 mm   x4" in keyed.summary()     # the four bodies of the two fingers, moved together
    # Without the key the bodies still find each other — by their own names — and are told as following the renamed unit.
    followed = bt.cad.diff(before, after, parts="body")
    assert len(followed.renamed) == 4
    assert "    hand_rev3/finger (1)/… -> hand_rev4/finger (2)/…   x4" in followed.summary()
    assert "note:" not in followed.summary()


# ------------------------------------------------------------------ the reader


def stand_in_python(tmp_path, monkeypatch, script: str) -> None:
    fake = tmp_path / "python"
    fake.write_text("#!/bin/sh\n" + script + "\n")
    fake.chmod(fake.stat().st_mode | stat.S_IXUSR)
    monkeypatch.setenv("BOTRAIL_CAD_PYTHON", str(fake))
    bt.cad._AVAILABLE.clear()


@pytest.mark.skipif(os.name == "nt", reason="the stand-in for the reader's Python is a shell script")
def test_a_reader_that_is_missing_crashes_or_hangs_is_an_error_that_says_so(tmp_path, monkeypatch) -> None:
    """The kernel runs in a process of its own. Without it the import says
    what to install; a file that kills it, or takes too long, is an error
    in this process — not the end of it."""
    path = tmp_path / "machine.step"
    path.write_bytes(b"ISO-10303-21;\n")
    stand_in_python(tmp_path, monkeypatch, "echo 'missing: OCP' >&2; exit 3")
    assert not bt.cad.reader_available()
    with pytest.raises(ValueError, match=r"pip install botrail\[cad\]"):
        bt.cad.read_step(path)
    stand_in_python(tmp_path, monkeypatch, "echo 'the kernel could not read machine.step as a STEP file' >&2; exit 4")
    with pytest.raises(ValueError, match="machine.step: the kernel could not read machine.step as a STEP file"):
        bt.cad.read_step(path)
    stand_in_python(tmp_path, monkeypatch, "kill -SEGV $$")
    with pytest.raises(RuntimeError, match="killed by signal 11"):
        bt.cad.read_step(path)
    stand_in_python(tmp_path, monkeypatch, "exec sleep 30")      # exec: the timeout's kill reaches the sleep itself
    with pytest.raises(RuntimeError, match="stopped after 0.5 s"):
        bt.cad.read_step(path, timeout=0.5)
    # Nothing half-read is left to be taken for a result.
    assert not list((tmp_path / "cache" / "cad").glob("*"))
    with pytest.raises(ValueError, match="not a codec"):
        bt.cad.read_step(path, codepage="shift-jiss")


def test_the_reader_and_the_module_agree_on_what_a_read_looks_like() -> None:
    """The reader is a script of its own and imports nothing of botrail: the
    format number that keys the cache is written in both. They have to be
    the same — and the script has to import without the kernel, without
    numpy and on any platform, since it is where "missing" is found out."""
    import re

    script = bt.cad._READER.read_text(encoding="utf-8")
    assert int(re.search(r"^FORMAT = (\d+)$", script, re.M).group(1)) == bt.cad._FORMAT
    head = script.split("\ndef ", 1)[0]
    assert not re.search(r"^(?:import|from) (?:numpy|OCP|resource|botrail)", head, re.M)


# ------------------------------------------------------- with the real kernel

needs_kernel = pytest.mark.skipif(not bt.cad.reader_available(), reason="the STEP reader needs the CAD kernel and numpy (pip install botrail[cad])")


@pytest.fixture(scope="module")
def samples(tmp_path_factory) -> tuple[Path, Path]:
    """The sample machine the reader can write itself, and the same a week later."""
    folder = tmp_path_factory.mktemp("samples")
    return bt.cad.write_sample(folder / "sample.step"), bt.cad.write_sample(folder / "sample_later.step", revision=2)


@needs_kernel
def test_the_kernel_reads_the_sample(samples) -> None:
    """Eleven parts of six kinds in three units, thirteen bodies; Japanese
    names as they are, the bodies of the one multi-body part by their own
    names; pictures at the three granularities, with the file's colours."""
    first, _ = samples
    read = bt.cad.read_step(first)
    counts = read.manifest["counts"]
    assert (counts["parts"], counts["definitions"], counts["bodies"], counts["assemblies"], counts["empty"]) == (11, 6, 13, 3, 0)
    assert read.units == ["base", "スライド_rev1（仮）", "guard"] and read.root == "sample machine"
    assert read.box == pytest.approx((0.0, 0.0, 0.0, 0.6, 0.3, 0.29), abs=1e-6)        # written in millimetres, read in metres
    slide = next(p for p in read.parts if p.name.startswith("スライド"))
    assert [b.name for b in slide.bodies] == ["carriage_A5052_t20", "LWL12 R400 リニアガイド", "knob_M8"]
    assert read.notes == [] and read.exporter.startswith("Open CASCADE")
    assert read.manifest["unmeshed"] == {"faces": 0, "area_mm2": 0.0, "slivers": 0, "recovered": 0}      # every face got its triangles
    assert bt.cad.read_step(first).manifest == read.manifest                              # the second read is the cache's

    scene = bt.Scene()
    for picture, count in (("unit", 3), ("part", 11), ("body", 13)):
        got = bt.cad.load_step(scene, picture, first, picture=picture, stand=True)
        assert len(got.obstacles) == count
        lo = [min(scene.obstacle_bounds(n)[0][i] for n in got.obstacles) for i in range(3)]
        hi = [max(scene.obstacle_bounds(n)[1][i] for n in got.obstacles) for i in range(3)]
        assert (*lo, *hi) == pytest.approx((0.0, 0.0, 0.0, 0.6, 0.3, 0.29), abs=1e-4)
    colours = (read.directory / "pictures" / "unit" / "colors.mtl").read_text()
    assert "Kd 0.7000 0.7200 0.7400" in colours and "Kd 0.6000 0.0500 0.0300" in colours   # the aluminium, and the knob's red
    slide_picture = (read.directory / "pictures" / "unit" / f"u{slide.unit}.obj").read_text()
    assert slide_picture.count("usemtl") == 3 and "\nvn " in slide_picture


@needs_kernel
def test_the_kernel_reads_two_revisions_and_the_diff_tells_the_week(samples) -> None:
    first, second = samples
    got = bt.cad.diff(first, second)
    assert {c.old for c in got.removed} == {"base/CBM6-12#4"} and {c.new for c in got.added} == {"E3Z-T61 sensor"}
    assert [(c.old, c.new, c.by, c.moved_mm) for c in got.renamed] == [("スライド_rev1（仮）", "スライド_rev2（仮）", "shape", 60.0)]
    assert [c.new for c in got.reshaped] == ["base/天板 A5052 t10"] and len(got.unchanged) == 8
    bodies = bt.cad.diff(first, second, parts="body", key=r"_rev\d+.*")
    assert sorted(c.new for c in bodies.moved) == ["スライド/LWL12 R400 リニアガイド", "スライド/carriage_A5052_t20", "スライド/knob_M8"]
    assert bodies.renamed == []


@needs_kernel
def test_names_written_in_a_code_page_are_read_with_it(samples, tmp_path) -> None:
    """A CAD that writes Japanese names as Shift-JIS bytes: read as it is,
    the names are garbled and the read says why; told the code page, they
    are the names."""
    first, _ = samples
    raw = tmp_path / "sjis.step"
    raw.write_bytes(first.read_bytes().decode("utf-8").encode("cp932"))
    assert bt.cad.inspect(raw).raw_bytes
    garbled = bt.cad.read_step(raw)
    assert any("codepage=" in note for note in garbled.notes)
    assert "スライド_rev1（仮）" not in garbled.units
    told = bt.cad.read_step(raw, codepage="cp932")
    assert told.units == ["base", "スライド_rev1（仮）", "guard"] and told.notes == []
    slide = next(p for p in told.parts if p.name.startswith("スライド"))
    assert [b.name for b in slide.bodies] == ["carriage_A5052_t20", "LWL12 R400 リニアガイド", "knob_M8"]
    assert "天板 A5052 t10" in [p.name for p in told.parts]


@needs_kernel
def test_the_example_imports_the_sample_and_tells_the_week(monkeypatch, capsys) -> None:
    """`examples/cad/step_import.py` without a file: what is in the sample,
    the import, the bolts and rails identified, and what changed since the
    earlier export — with the designer's revision note keyed off."""
    import sys

    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2] / "examples" / "cad"))
    monkeypatch.setattr(sys, "argv", ["step_import.py"])
    import step_import

    assert step_import.main() == 0
    out = capsys.readouterr().out
    assert "11 part(s) of 7 kind(s) in 3 assemblies, 2 deep" in out                     # the text of the later export
    assert "machine: 4 picture(s), 11 part record(s)" in out
    assert "bill: 9 line(s), 3 identified" in out and "CBM6-12 x3" in out and "HFS6-3030-600 x2" in out
    assert "8 unchanged, 1 moved, 1 reshaped, 0 renamed, 1 added, 1 removed" in out
    assert "    スライド  60.0 mm" in out and "    base/CBM6-12\n" in out

