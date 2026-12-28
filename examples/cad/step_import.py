r"""A machine designed in CAD, stood in a cell from its STEP file.

What an equipment builder has of a machine they designed is a STEP file
out of their CAD. `bt.cad` reads it — with a CAD kernel in a process of
its own, once per file — and stands it in the scene as botrail holds
everything else: pictures to look at, a record for every part, under the
CAD's own names.

    python examples/cad/step_import.py [machine.step] [--up +y] [--parts body] [--picture part]
                                       [--key REGEX] [--codepage cp932] [--against older.step] [--studio]

Without a file it imports the sample machine the reader can write itself
— a base of two rails, a plate and four bolts, a slide modelled as three
bodies of one component, a guard — and compares it with the same machine
"a week later": the slide moved and renamed, the plate thicker, a bolt
gone, a sensor new. With a file of your own it prints what is in it
(`bt.cad.inspect`, from the text alone), imports it, and — given
`--against` an earlier export — reports what changed.

What it shows:

- **Look first.** `inspect` counts the parts and the bodies from the text
  in seconds and says what the import will want to be told: that the CAD
  keeps its parts as bodies of a component (`--parts body`), that names
  are written in a code page (`--codepage`).
- **Pictures and parts are chosen apart.** One mesh per unit by default —
  what a viewer draws at full speed — and a record per part or per body:
  the bolts inside a unit's picture are lines of the bill with no body of
  their own.
- **A name is a name.** A STEP file carries no part numbers. `identify`
  says what the parts of a name are, and the bill merges them.
- **The names hold.** `--key` takes off what a designer edits from one
  export to the next (`_rev\d+.*`), and `bt.cad.diff` tells what really
  changed: moved, reshaped, renamed, added, removed.

Needs the kernel: `pip install botrail[cad]`.
"""

from __future__ import annotations

import argparse
import sys
import tempfile
from pathlib import Path

import botrail as bt


def sample(folder: Path) -> tuple[Path, Path]:
    """The sample machine, and the same a week later — written by the reader itself."""
    return bt.cad.write_sample(folder / "sample.step"), bt.cad.write_sample(folder / "sample_later.step", revision=2)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("step", nargs="?", help="a STEP file (default: the reader's own sample machine)")
    parser.add_argument("--up", default="+z", help="the file's up axis: +z (default), +y, …")
    parser.add_argument("--picture", default="unit", choices=bt.cad.PICTURES, help="one mesh per unit (default), part or body")
    parser.add_argument("--parts", default="part", choices=("part", "body"), help="one record per part (default) or per body")
    parser.add_argument("--key", default=None, help="a pattern to take off the names before they are used, e.g. '_rev\\d+.*'")
    parser.add_argument("--codepage", default=None, help="the code page the CAD wrote its names in, e.g. cp932")
    parser.add_argument("--against", default=None, help="an earlier export of the same design: report what changed")
    parser.add_argument("--studio", action="store_true")
    args = parser.parse_args()

    if not bt.cad.reader_available():
        print("the STEP reader needs the CAD kernel and numpy — pip install botrail[cad]", file=sys.stderr)
        return 2
    own = args.step is not None
    with tempfile.TemporaryDirectory() as scratch:
        path, earlier = (Path(args.step), Path(args.against) if args.against else None) if own else sample(Path(scratch))[::-1]
        key = args.key if own else r"_rev\d+.*"

        print(bt.cad.inspect(path).summary())
        scene = bt.Scene()
        machine = bt.cad.load_step(scene, "machine", path, up=args.up, stand=True, picture=args.picture, parts=args.parts,
                                   key=key, codepage=args.codepage)
        print(machine.summary())
        for part in machine.parts[:12]:
            print(f"  {part.target}" + (f"   ({part.name})" if part.name != part.target.rsplit('/', 1)[-1] else ""))
        if len(machine.parts) > 12:
            print(f"  … and {len(machine.parts) - 12} more")
        if not own:
            # Names are not part numbers: say what the bolts and the rails are, and the bill counts them.
            machine.identify(scene, "CBM6-12", manufacturer="MISUMI", model="CBM6-12", category="fastener.bolt")
            machine.identify(scene, "HFS6-3030-600", manufacturer="MISUMI", model="HFS6-3030-600", category="structure.frame.profile")
        rows = scene.bom().rows
        named = [row for row in rows if row["model"]]
        print(f"bill: {len(rows)} line(s), {len(named)} identified" + "".join(f"\n  {row['model']} x{row['qty']}" for row in named[:8]))
        if earlier is not None:
            print(bt.cad.diff(earlier, path, parts=args.parts, key=key, codepage=args.codepage))
        if args.studio:
            bt.studio(scene)
    return 0


if __name__ == "__main__":
    sys.exit(main())
