# STEP import

A machine that was designed in CAD arrives as a STEP file. `bt.cad` stands
it in the scene the way botrail holds everything else: **pictures** that are
drawn, and **parts** that are counted — under the CAD's own names, so a
script can say what each is, and so the names still mean the same thing
when the design is exported again.

```python
step = bt.cad.write_sample("sample.step")          # a small machine to try this with — or a file of your own
machine = bt.cad.load_step(scene, "machine", step, stand=True)
print(machine.summary())
# machine: 3 picture(s), 11 part record(s)
#   sample.step: 11 part(s) of 6 kind(s) in 3 unit(s), 13 bodies, 636 triangles — written by Open CASCADE 7.9
#     read in 0 s (0.3 GB at its peak); extent 600 x 300 x 290 mm in the file's frame
```

What a STEP file does not carry is not invented: it has names, not part
numbers; no joints; no materials worth trusting. Colours come along, and
lengths arrive in metres whatever the file was written in.

The examples on this page run on that sample: a base of two rails, a
plate and four bolts, a slide modelled as three bodies of one component,
a guard.

## Installing the reader

The file is read by a CAD kernel (OCCT), which the base wheel does not
depend on:

```bash
pip install botrail[cad]        # the kernel (cadquery-ocp-novtk, about 300 MB installed) and numpy; Python 3.10 or later
```

The kernel runs in a **process of its own** — it takes minutes and
gigabytes on a big assembly, and a file it cannot stand ends that process,
not your session. An environment that already has the module `OCP` in
that version (CadQuery's `cadquery-ocp` is the same kernel with VTK)
serves as it is. Where the kernel lives in another environment than the
cell's, point `BOTRAIL_CAD_PYTHON` at that Python; nothing but the reader
runs there.

## Look before you read

`inspect` reads the file as text — no kernel, a few seconds for a hundred
megabytes — and counts what is in it:

```python
print(bt.cad.inspect("sample.step").summary())
# sample.step: 0.1 MB, AUTOMOTIVE_DESIGN, written by Open CASCADE 7.9, lengths in mm
#   11 part(s) of 6 kind(s) in 3 assemblies, 2 deep
#   8 bodies (3 named), 42 faces — 1.3 bodies a part
```

It ends with notes where the import will want to be told something:

* **The parts hold many bodies each.** A CAD that models in place keeps
  bolts and plates as *bodies* of one component: a few dozen "parts" in
  the product structure can hold hundreds of bodies, and the bodies are
  what is ordered and made. The note says to pass `parts="body"`.
* **Names are written in a code page**, not with the STEP escapes: pass
  `codepage=` (below).

## Where it stands

```python
bt.cad.load_step(scene, "machine", "machine.step",
                 position=(2.0, 0.0, 0.0), quaternion=None,   # where the file's origin goes, and how it is turned
                 up="+y",                                      # the file's up axis — a STEP file does not say
                 stand=True)                                   # its lowest point at the position's height
```

A CAD origin is wherever the designer put it — often not on the floor.
Without `stand=True` the origin lands on `position`, and a machine that
reaches below `z = 0` there is said in `machine.notes` (the studio's floor
would hide it).

## Pictures and parts, chosen apart

| `picture=` | draws | `parts=` | records |
|---|---|---|---|
| `"unit"` (default) | one mesh per unit — a child of the first assembly that branches | `"part"` (default) | one per part of the product structure |
| `"part"` | one mesh per part | `"body"` | one per body inside the parts |
| `"body"` | one mesh per body | `None` | only the record of the whole |

The number of pictures is what a viewer pays for, not the number of
triangles: a machine of over a million triangles is drawn in 2 ms as
twenty meshes and in 32 ms — fifteen frames a second — as eight hundred.
So the default keeps the pictures few and the records fine: a record finer than the
pictures is a line of the bill with no body of its own (an
[item](parts-and-bom.md#items-what-is-bought-but-has-no-body)) under the
picture it is drawn in.

```python
machine = bt.cad.load_step(scene, "machine", "sample.step", parts="body")
machine.obstacles          # ['machine/base', 'machine/スライド_rev1（仮）', 'machine/guard']   — 3 meshes
len(machine.parts)         # 13 records, one per body …
machine.find("knob*")      # ['machine/スライド_rev1（仮）/knob_M8']                          … the slide's three by their own names
```

Pictures take **no part in collision checks** (`collide=False`): a CAD
mesh is more detail than a clearance check wants. Stand boxes where the
cell has to keep clear, or pass `collide=True`.

## Names

Everything is named by the CAD's names, from the unit down:
`machine/base/HFS6-3030-600`, and the second of that name under the same
parent `machine/base/HFS6-3030-600#2`. A `/` in a name becomes `_`, and a
name is cut at 48 characters — the whole name stays in the record's
description.

A name is still a name. `identify` says what the parts of a name are, and
the bill merges them:

```python
machine.identify(scene, "CBM6-12*", manufacturer="MISUMI", model="CBM6-12", category="fastener.bolt")
machine.find("HFS6-*")            # the scene names of the records whose CAD name matches
```

A pattern that matches nothing is refused, and so is `scene.set_part` on a
name that is not there — a rename in the CAD does not pass in silence.

Designers put what changes into names: `スライド_rev1（仮）`.
`key=` takes that off before the names are used, so they hold from one
export to the next — a pattern (everything it matches is removed) or a
function of the name:

```python
bt.cad.load_step(scene, "machine", "sample.step", key=r"_rev\d+.*").obstacles
# ['machine/base', 'machine/スライド', 'machine/guard']
```

## When the design is exported again

`diff` pairs the parts of two exports and says what changed. On the sample
machine and the same machine a week later:

```python
old = bt.cad.write_sample("sample.step")
new = bt.cad.write_sample("sample_later.step", revision=2)
print(bt.cad.diff(old, new, key=r"_rev\d+.*"))
# sample_later.step against sample.step: 11 parts (were 11) — 8 unchanged, 1 moved, 1 reshaped, 0 renamed, 1 added, 1 removed
#   removed:
#     base/CBM6-12
#   added:
#     E3Z-T61 sensor
#   moved:
#     スライド  60.0 mm
#   reshaped:
#     base/天板 A5052 t10
```

No one key says "the same part" across two exports — names repeat, a note
in a parent's name breaks every path below it, bolts share a shape, and
things move. So the pairing goes in steps, each over what the one before
left: the same names from the unit down (the nearest first, where several
share them); the same name under another parent; the same shape in the
same place; the same shape where there is one of it on each side. What is
left was removed, or added.

* **`renamed`** is what a script that names the old one has to follow: the
  scene name is no longer the same. Without the `key` above, the slide is
  `スライド_rev1（仮） -> スライド_rev2（仮）  (paired by shape)`.
* **`moved`** is past a tenth of a millimetre, by the middle and the
  corners of its box; **`reshaped`** is another face count or other
  extents. A part turned in place about its middle reads as neither.
* `parts="body"` compares the bodies.

On a real machine the changes come by the hundred, so the report folds
repeats — twelve bolts of one name that went are one line (`x12`), and
the bodies that follow a renamed unit are one
(`hand_rev3/… -> hand_rev4/…   x186`). Where what was removed and what
was added differ only in a number — a copy's index `(1)`, a revision —
the report ends with a note that a `key=` taking it off would pair them.
`CadDiff.changes` holds every pairing for a script to go through.

An imported unit remembers how it came in, so a project file opened again
can build it again — and when the file has changed since, what
[`rebuild`](standard-parts.md#building-a-unit-again) returns carries the
report:

```python
machine = bt.parts.rebuild(scene, "machine")                             # the file as it is now
machine = bt.parts.rebuild(scene, "machine", path="machine_rev3.step")   # … or another export
print(machine.changes)                                                   # what changed since the import in the project
```

The report needs the earlier read, which is in the cache; where that is
gone, `machine.notes` says so and `bt.cad.diff(old_file, new_file)`
compares two files.

What you said about a part after the import (`identify`, a box you stood
beside it) is the import's output again after a rebuild: apply it again,
by name.

## The read, and its cache

```python
model = bt.cad.read_step("sample.step", tolerance=0.0002, angle=0.45, codepage=None, timeout=1800.0)
model.units                               # ['base', 'スライド_rev1（仮）', 'guard']
[body.name for body in model.parts[7].bodies]   # ['carriage_A5052_t20', 'LWL12 R400 リニアガイド', 'knob_M8']
```

* **Once per file.** The result is cached by the file's hash under
  `~/.cache/botrail/cad/` (`BOTRAIL_CACHE_DIR`): the next run, and the
  next cell that uses the same file, do not read it again. A hundred
  megabytes of free-form surfaces is two to three minutes and one to two
  gigabytes, once. The cache holds the meshes as text, about as large as
  the STEP file for each granularity of pictures used; the folder can be
  deleted at any time — a saved project carries its pictures with it.
* **`tolerance` and `angle`** are how far the triangles may stray from the
  surfaces (metres, radians).
* **`codepage`.** STEP has its own escapes for characters beyond ASCII,
  and some CADs write the bytes of their code page instead. `inspect` and
  the read both say when a file does; name the code page (`"cp932"` for a
  Japanese export, `"gbk"`, `"cp1252"`, any Python codec) and the names
  are read with it.
* **What is left out is said**: parts the file names with no shape in
  them (`model.empty`), and faces the kernel could make no triangles for
  — a hole in the picture — with their area (`model.notes`). A face the
  mesher gives up on is tried once more on a rebuilt copy, which brings
  back the countersinks of one CAD's export; slivers thinner than the
  tolerance are dropped without a word.

A part modelled as surfaces rather than solids comes in as one body
called `surfaces`.

[`examples/cad/step_import.py`](https://github.com/botrail/botrail/blob/main/examples/cad/step_import.py)
runs the whole path on the sample and the same machine a week later, or
on a file you give it.
