"""`examples/assembly/pallet_station_demo.py` — a station that stops, lifts,
locates and inspects a pallet, built from parts and asserted the way its
designer would. The cylinders, the slider, the guide, the sensor and its
brackets, the conveyor and the frame come from the catalog, so these tests
skip where it is unreachable. What they pin:

* the cycle: the pallet stops at the blade with its workpiece, the sensor
  sees it, the lifters take it 22 mm off the belt, the camera visits its
  three positions, and the pallet is back on the belt and gone;
* the units are what is ordered: the model numbers from what was chosen,
  what each cylinder takes as lines under it, the bill by unit;
* the linear units' figures come from their model numbers — the
  actuator's stroke, speed and load, the guide's travel — and the guide
  is held against the actuator's stroke;
* the controller's I/O is the coils, the switches and the position word;
* the acceptance test: each fault refuses the cycle at the step that
  reads it;
* the station is checked as it stands and as it runs: move the stopper
  and the pins no longer meet the bores, stand it over the belt's drive
  unit and it is refused, and so is a blade that leaves the raised plate
  in the pallet's way or comes back up under its tail.
"""

import re
import sys
from pathlib import Path

import pytest

import botrail as bt

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
sys.path.insert(0, str(EXAMPLES / "assembly"))

import pallet_station_demo as demo


def _or_skip(fn, *args, **kwargs):
    try:
        return fn(*args, **kwargs)
    except Exception as err:
        if "catalog" in str(err).lower() or "fetch" in str(err).lower() or "resolve" in str(err).lower():
            pytest.skip(f"catalog unavailable: {err}")
        raise


@pytest.fixture(scope="module")
def station():
    return _or_skip(demo.bake)


def rows(scene) -> dict:
    return {name: row for row in scene.bom().rows for name in row["names"]}


def test_the_pallet_is_stopped_lifted_inspected_and_released(station) -> None:
    scene, tl = station
    assert tl.duration == pytest.approx(7.60, abs=0.05)
    belt = demo.BELT[2] + demo.PALLET[2] / 2

    def at(name: str, t: float):
        return tl.object_pose(name, t)[0]

    def span(lane: str, i: int = 0):
        return tl.signal(lane).high_spans()[i]

    # The blade stops the pallet with its middle over the station, the
    # workpiece on it.
    seen = span("present")[0]
    assert at("pallet", seen + 0.15) == pytest.approx((demo.STATION_X, 0.0, belt), abs=1e-6)
    assert at("pallet/work", seen + 0.15)[0] == pytest.approx(demo.STATION_X, abs=1e-6)
    # It is lifted where it stopped: its bores over the pins.
    assert max(demo.located(scene, tl).values()) < 1e-6
    # Lifted: the stroke less the gap the plates wait at, off the belt.
    up = span("lift/left/up")
    assert span("lift/right/up") == pytest.approx(up, abs=1e-6)
    assert at("pallet", up[0])[2] - belt == pytest.approx(demo.LIFT_STROKE - demo.GAP, abs=1e-9)
    assert at("pallet/work", up[0])[2] - at("pallet", up[0])[2] == pytest.approx(0.016, abs=1e-9)
    assert at("pallet", up[1])[0] == pytest.approx(demo.STATION_X, abs=1e-9)      # the belt ran under it
    # The beam is under the lifted pallet: the sensor reads it again once it is down.
    assert span("present")[1] < up[0] and span("present", 1)[0] > up[1]
    # The camera stood at each position while it was triggered, the pallet up.
    shots = tl.signal("inspect/trigger").high_spans()
    assert len(shots) == len(demo.SHOTS)
    origin = demo.STATION_X - demo.SCAN["stroke"] / 2
    for (start, end), where in zip(shots, demo.SHOTS.values()):
        assert up[0] < start and end < up[1]
        assert at("gantry/camera", (start + end) / 2)[0] == pytest.approx(origin + where, abs=1e-6)
        assert at("gantry/guide/block_1", (start + end) / 2)[0] - at("gantry/camera", (start + end) / 2)[0] == (
            pytest.approx(scene.obstacle_pose("gantry/guide/block_1")[0][0] - origin, abs=1e-9))
    # Set down where it was taken, released, and gone; the stopper is up again.
    lowered = tl.signal("lift/left/down").high_spans()[-1][0]
    assert at("pallet", lowered) == pytest.approx((demo.STATION_X, 0.0, belt), abs=1e-9)
    assert at("pallet", tl.duration)[0] > demo.STATION_X + 0.15
    assert tl.signal("stopper/extended").high_spans()[-1][1] == pytest.approx(tl.duration, abs=1e-6)


def test_the_units_are_what_is_ordered(station) -> None:
    scene, _tl = station
    by = rows(scene)
    assert by["stopper"]["model"] == "MGPM20-20Z" and by["stopper"]["category"] == "actuator.stopper"
    lifters = by["lift/left"]
    assert (lifters["model"], lifters["qty"], sorted(lifters["names"])) == (
        "MGPL20-30Z", 2, ["lift/left", "lift/right"])
    # What the three cylinders take: two switches and two speed controllers
    # each, a valve each — single solenoid for the stopper.
    assert (by["lift/left/switches"]["model"], by["lift/left/switches"]["qty"]) == ("D-M9BWL", 6)
    assert (by["stopper/speed_controllers"]["model"], by["stopper/speed_controllers"]["qty"]) == (
        "AS2201FS-01-06S", 6)
    assert (by["stopper/valve"]["model"], by["lift/left/valve"]["model"]) == ("SY3120-5LZ-C6", "SY3220-5LZ-C6")
    assert by["lift/left/valve"]["qty"] == 2
    # A guided cylinder's switches sit in its grooves: no bracket line.
    assert not [name for name in by if name.endswith("switch_brackets")]
    assert by["gantry/scan"]["model"] == "LEFS16FA-150-S3C5H7"
    assert by["gantry/guide"]["model"] == "LWL 12 C1 R200 B H"
    assert (by["present"]["model"], by["present/bracket"]["model"], by["present/bracket"]["qty"]) == (
        "E3Z-T61A 2M", "E39-L104", 2)
    assert by["line"]["model"] == "Type34-S1-200-2000"
    # What the builder makes is on the bill as made parts.
    made = {name: row["model"] for name, row in by.items() if row["category"].startswith("fabricated")}
    assert made["pallet"] == "pallet (A5052 t12 340x300)" and made["gantry/beam"].startswith("beam (A6061")
    assert {made["lift/left/pin_round"], made["lift/right/pin_diamond"]} == {"pin_round (S45C)", "pin_diamond (S45C)"}
    # The bill by unit: each unit's own lines.
    units: dict[str, list[str]] = {}
    for row in scene.bom(group_by="unit").rows:
        units.setdefault(row["unit"], []).append(row["model"])
    assert list(units) == ["line", "stopper", "lift", "gantry", "present", "plc", "pallet", "base"]
    assert units["stopper"] == ["MGPM20-20Z", "D-M9BWL", "AS2201FS-01-06S", "SY3120-5LZ-C6"]
    assert "MGPL20-30Z" in units["lift"] and "LEFS16FA-150-S3C5H7" in units["gantry"]
    # The base: profiles by their cut, the brackets as sets with their bolts
    # and nuts, a plate adjuster under each leg — and its two loaded rails
    # inside the frame maker's deflection guide.
    assert (by["base/hardware/brackets/set"]["model"], by["base/hardware/brackets/set"]["qty"]) == ("HBLFSN6-SET", 24)
    assert (by["base/hardware/feet/3030"]["model"], by["base/hardware/feet/3030"]["qty"]) == ("HAJPS6", 4)
    assert not [name for name in by if name.endswith(("hardware/bolts", "hardware/nuts"))]
    rated = bt.assembly.frame_loads(scene)
    assert [row["member"] for row in rated] == ["rail_top_x0", "rail_top_x1"]
    assert all(row["load_kg"] == demo.ON_THE_PLATE / 2 and row["deflection_mm"] < row["limit_mm"] / 3 for row in rated)
    assert bt.assembly.check_frames(scene) == []


def test_the_linear_units_have_their_model_numbers_figures(station) -> None:
    scene, tl = station
    scan = scene.part("gantry/scan")["attributes"]
    assert (scan["stroke_mm"], scan["lead_mm"], scan["speed_max_mm_s"], scan["work_load_kg"]) == (
        150.0, 10.0, 800.0, 14.0)
    guide = scene.part("gantry/guide")["attributes"]
    assert (guide["rail_length_mm"], guide["travel_mm"]) == (200.0, 166.0)
    # The guide's travel takes the stroke, the cylinders their load.
    assert [f for f in demo.problems(scene) if f.severity != "info"] == []
    ratios = {c.name: c.load_ratio(demo.SUPPLY_MPA) for c in bt.pneumatics.cylinders(scene)}
    assert ratios["lift/left"][0] == pytest.approx(0.143, abs=0.005) and ratios["stopper"] is None
    air = bt.pneumatics.air_consumption(scene, tl, supply_mpa=demo.SUPPLY_MPA)
    assert {r["name"]: (r["out"], r["back"]) for r in air["rows"]} == {
        "stopper": (1, 1), "lift/left": (1, 1), "lift/right": (1, 1)}
    assert air["total_l"] == pytest.approx(0.83, abs=0.02)


def test_the_controller_reads_switches_and_writes_coils(station) -> None:
    scene, _tl = station
    points = {(p.name, p.direction, p.kind) for p in scene.io_points()}
    for lane in ("present", "stopper/extended", "stopper/retracted", "lift/left/up", "lift/left/down",
                 "lift/right/up", "lift/right/down", "gantry/scan/home", "gantry/scan/p1", "gantry/scan/p3"):
        assert (lane, "input", "DI") in points, lane
    for coil in ("stopper/extend", "lift/left/extend", "lift/left/retract", "lift/right/extend",
                 "lift/right/retract", "inspect/trigger"):
        assert (coil, "output", "DO") in points, coil
    assert ("stopper/retract", "output", "DO") not in points        # one coil: it springs back
    assert {("gantry/scan", "output", "Word"), ("gantry/scan", "input", "Word")} <= points
    assert all(p.status == "bound" for p in scene.io_points()), [p.name for p in scene.io_points() if p.status != "bound"]


def test_each_fault_refuses_the_cycle_where_it_is_read(station) -> None:
    scene, tl = station
    runs = scene.simulate_scenarios(["station"], max_duration=tl.duration + 20.0)
    assert runs.errors.get("baseline") is None
    refused = {name: runs.errors[name] for name in scene.scenario_names}
    assert "step 1 (`arrive`) — forced: present=false" in refused["sensor_dead"]
    assert "step 3 (`lift`) — forced: lift/left/up=false" in refused["lift_switch_dead"]
    assert "step 0 (`ready`) — forced: stopper/extended=false" in refused["stopper_not_up"]


def test_a_sensor_that_sees_the_pallet_too_early_lifts_it_off_its_pins(monkeypatch) -> None:
    # The beam 50 mm before the pallet's stop: the lifters take it on the way.
    monkeypatch.setattr(demo, "BEAM_X", 0.10)
    with pytest.raises(ValueError, match="the pallet is lifted off its pins: lift/left/pin_round") as refused:
        _or_skip(demo.bake)
    # 50 mm early, less what the belt runs while the cycle settles and the plates come up to it.
    off = float(re.search(r"pin_round ([0-9.]+) mm off its bore", str(refused.value)).group(1))
    assert 8.0 <= off <= 12.0


def test_what_runs_into_something_while_the_cycle_runs_is_refused(station, monkeypatch) -> None:
    scene, tl = station
    # As designed, only what is meant to meet does: the pins and their bores.
    assert demo.swept_clashes(scene, tl) == []
    # A short blade leaves the cylinder's own plate in the pallet's way: up, it stands 2 mm over the underside.
    monkeypatch.setattr(demo, "BLADE", (0.02, 0.03, 0.013))
    with pytest.raises(ValueError, match=r"pallet runs 2\.0 mm into stopper/plate at "):
        demo.bake()
    monkeypatch.undo()
    # A stopper raised the moment the beam clears comes up under the pallet's tail.
    monkeypatch.setattr(demo, "CLEAR", -demo.BLADE[0])
    with pytest.raises(ValueError, match=r"pallet runs [0-9.]+ mm into stopper/pad at "):
        demo.bake()


def test_a_station_over_the_conveyors_drive_unit_is_refused(monkeypatch) -> None:
    # The belt's drive unit hangs under its middle: a lifter cannot stand there.
    assert _or_skip(demo.build) is not None and demo.clashes(demo.build()) == []
    monkeypatch.setattr(demo, "STATION_X", 0.10)
    monkeypatch.setattr(demo, "START_X", -0.45)
    with pytest.raises(ValueError, match="lift/right/barrel stands 36.0 mm into line/drive"):
        demo.build()


def test_the_station_is_checked_as_it_stands() -> None:
    scene = _or_skip(demo.build)
    # A longer stroke on the gantry runs the guide's block off its rail.
    bt.parts.rebuild(scene, "gantry/scan", stroke=0.2, positions={"home": 0.0, "far": 0.2})
    found = {f.code: f.message for f in demo.problems(scene)}
    assert found["guide_overrun"] == (
        "gantry/guide: gantry/scan runs its blocks from 8 to 242 mm along a 200 mm rail")
    bt.parts.rebuild(scene, "gantry/guide", length=0.275)
    assert "guide_overrun" not in {f.code for f in demo.problems(scene)}
    # The stopper moved 5 mm down the line: the pallet no longer stops on the pins.
    (x, y, z) = scene.part("stopper")["generator"]["args"]["position"]
    bt.parts.rebuild(scene, "stopper", position=(x + 0.005, y, z))
    codes = [f.code for f in demo.problems(scene)]
    assert codes.count("pin_off_bore") == 2


def test_the_documents_come_from_the_one_source(station, tmp_path) -> None:
    scene, tl = station
    report, runs = demo.deliver(scene, tl, tmp_path)
    names = {p.name for p in tmp_path.iterdir()}
    assert {"pallet_station.botrail", "pallet_station.py", "pallet_station_bom.csv", "pallet_station_bom_by_unit.md",
            "pallet_station_io.csv", "pallet_station.plcopen.xml", "pallet_station_interlocks.md",
            "pallet_station_layout.svg", "pallet_station_report.md"} <= names
    assert len(report.deliverables) == 12 and sorted(runs.errors) == sorted(scene.scenario_names)
    by_unit = (tmp_path / "pallet_station_bom_by_unit.md").read_text()
    assert "| lift | actuator.cylinder | SMC | MGPL20-30Z |" in by_unit
    assert "Pneumatics" in (tmp_path / "pallet_station_report.md").read_text()
    # The generated Python builds the same station: the same bill, the same cycle.
    space: dict = {}
    exec((tmp_path / "pallet_station.py").read_text().replace("bt.studio(scene)", ""), space)
    again = space["scene"]
    assert [(r["model"], r["qty"]) for r in again.bom().rows] == [(r["model"], r["qty"]) for r in scene.bom().rows]
    assert again.simulate_sequence("station").duration == pytest.approx(tl.duration, abs=1e-6)
