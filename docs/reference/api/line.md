# Lines of cells (`bt.line`)

A cell is authored where it is easiest to — at its own origin, its robot
called `arm`, its start button `desk/run` — baked alone, and tested
alone. A line is several such cells, some of them twice, and what runs
between them. `bt.line.assemble` stands cells that were built on their
own into one scene:

```python
cast = casting_cell()                       # a bt.Scene, built, taught and programmed
cut = machining_cell()
line = bt.line.assemble([
    bt.line.Placed("cast", cast, (4.0, 15.0), yaw=math.pi),
    bt.line.Placed("cut_a", cut),
    bt.line.Placed("cut_b", cut, (10.0, 0.0)),            # the same cell, twice
], shared=("part/", "line/"))
tl = line.simulate_sequences(["cast/arm", "cut_a/tend", "cut_b/tend", ...])
```

Every name of a placed cell — its robots, obstacles, frames, signals,
words, sensors, devices, programs, I/O nodes, scenarios, part programs —
is found again under the cell's name (`cut_a/arm`, `cut_a/desk/run`,
the word `cut_a/count.out`), and everything that stands in the world is
moved to the cell's place and turned by its `yaw`. A cell stood in a
line runs as it does alone: the same steps at the same times, until the
line makes it wait.

**What is the line's is said so.** A name that begins with one of the
`shared` prefixes is left as it is, and where several cells declare it
it is one thing — the first cell's that declares it. That is how cells
meet: the part one cell makes and the next one takes goes by one name in
both (`part/4124`), and a word the line writes and a cell reads
(`line/wip.pallets`: how many pallets the line has stood at the cell)
is one word.

**The scene that comes back is an ordinary scene.** What belongs to no
cell — the belts between them, the vehicles, the programs that answer
the cells' calls — is authored on it as on any other, and reads and
writes the cells' signals by their names in the line.

A cell is carried over as its project file is, so what a project keeps
is what a line keeps. What this module does not know how to move — a
taught Cartesian motion, a sensor mounted on a vehicle, an I/O map
already assigned to addresses — is refused by name
(`bt.line.LineError`) rather than stood wrong.

A long line's cycle goes to the studio at fewer samples a second than a
cell's (thirty up to ten minutes of plant, fifteen up to twenty, ten
beyond), a machine that stands still is sent with the two ends of its
wait, and poses go to the micron: the picture is the same, and twelve
minutes of a floor fit one message.

The worked line is `examples/casting/diecast_factory_demo.py`; the guide
is [Die casting](../../guides/die-casting.md#on-to-the-line).

::: botrail.line
