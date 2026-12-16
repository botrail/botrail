"""Regenerates the studio screenshots used by the documentation.

Headless: serves the studio for each scene and captures it with Playwright
Chromium on SwiftShader (no GPU needed). Uses the same Franka factory cell as
the examples, so the first run downloads the asset (~10 MB, cached).

    .venv/bin/python scripts/docs_screenshots.py            # everything
    .venv/bin/python scripts/docs_screenshots.py io sfc     # named captures only

Writes docs/assets/studio/*.png — commit the results.
"""

import os
import re
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / "examples" / d)
                for d in ("assembly", "basics", "casting", "export", "home", "legged", "machining", "multi_robot",
                          "vehicles", "welding", "commissioning/openplc_pick_cell")]

import botrail as bt  # noqa: E402
from demo import build_scene  # noqa: E402
import export_urscript  # noqa: E402
import sfc_chart_demo  # noqa: E402
import weld_line_demo  # noqa: E402
from playwright.sync_api import sync_playwright  # noqa: E402
from sequence_demo import BOX, TOUCH, build_cycle  # noqa: E402
import agv_cell_demo  # noqa: E402
import dual_arm_demo  # noqa: E402
import legged_patrol_demo  # noqa: E402
import machine_tending_demo  # noqa: E402
import vf2_tending_demo  # noqa: E402
import cover_bolting_demo  # noqa: E402
import semi_humanoid_demo  # noqa: E402
import simready_demo  # noqa: E402
import diecast_cell_demo  # noqa: E402
import case_machining_cell_demo  # noqa: E402
import inspection_cell_demo  # noqa: E402
import diecast_factory_demo  # noqa: E402

OUT = ROOT / "docs" / "assets" / "studio"
CHROMIUM_ARGS = ["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"]
VIEWPORT = {"width": 1600, "height": 1000}

# Camera override: three.js reports its renderer to `__THREE_DEVTOOLS__`; we
# wrap `render()` and re-aim the camera each frame, which wins over the studio's
# own orbit controls. Aim with `window.__CAM = {pos: [...], look: [...]}`.
CAMERA_HOOK = """
window.__THREE_DEVTOOLS__ = new EventTarget();
window.__THREE_DEVTOOLS__.addEventListener('observe', (e) => {
  const obj = e.detail;
  if (obj && obj.isWebGLRenderer && !obj.__docsWrapped) {
    obj.__docsWrapped = true;
    const orig = obj.render.bind(obj);
    obj.render = (scene, camera) => {
      // Only the orbit camera: the studio draws its final output pass with
      // an orthographic screen-quad camera, and re-aiming that blanks the frame.
      if (window.__CAM && camera.isPerspectiveCamera) {
        camera.position.set(...window.__CAM.pos);
        camera.lookAt(...window.__CAM.look);
      }
      orig(scene, camera);
    };
  }
});
"""


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    only = set(sys.argv[1:])

    def want(name: str) -> bool:
        return not only or name in only

    with sync_playwright() as p:
        browser = p.chromium.launch(args=CHROMIUM_ARGS)
        page = browser.new_page(viewport=VIEWPORT)
        # SwiftShader takes ~a minute per capture on a loaded machine; the
        # default 30 s screenshot timeout flakes.
        page.set_default_timeout(180_000)
        page.add_init_script(CAMERA_HOOK)

        # ---- 1. the demo cell as it opens: viewport, panels, TCP gizmo -----
        if want("overview") or want("plan"):
            scene = build_scene()
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(3.0)  # meshes stream in
            if want("overview"):
                page.screenshot(path=OUT / "overview.png")
                print("wrote overview.png")

            # ---- 2. a planned trajectory, broadcast to the connected studio
            if want("plan"):
                page.locator(".tab", has_text="Motion").click()
                scene.plan_to_pose((0.45, -0.35, 0.75))
                time.sleep(1.5)
                page.screenshot(path=OUT / "plan.png")
                print("wrote plan.png")
            server.stop()

        if want("simready"):
            # ---- SimReady Central props in the cell: textures + MDL look ----
            scene = simready_demo.build_scene()
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            page.evaluate("() => { window.__CAM = {pos: [3.2, -3.0, 2.3], look: [0.2, 0.4, 0.5]}; }")
            time.sleep(12.0)  # the packages' 4k textures stream in
            page.screenshot(path=OUT / "simready.png")
            print("wrote simready.png")
            server.stop()

        if want("home"):
            # ---- a flat furnished from SimReady Central: the G1-D carrying
            # the two mugs from the coffee table to the kitchen, upright ------
            # The robot comes from the catalog and the 18 packages from their
            # publishers' datasets (about 0.5 GB on the first run, cached).
            import home_tidy_demo
            try:
                scene, _house, _poses, tl = home_tidy_demo.bake()
            except Exception as e:  # noqa: BLE001 — no packages, no picture
                print(f"skipping home: {e}")
            else:
                server = bt.studio(scene, block=False, open_browser=False)
                page.goto(server.url)
                page.wait_for_selector("canvas")
                page.wait_for_selector(".timeline-bands", timeout=120000)
                time.sleep(12.0)  # the packages' textures stream in
                page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
                span = tl.step_span("to the sink")
                t = span.start + 0.45 * span.duration
                bands = page.locator(".timeline-bands").bounding_box()
                page.mouse.click(bands["x"] + bands["width"] * (t / tl.duration), bands["y"] + bands["height"] / 2)
                page.evaluate("window.__CAM = {pos: [2.4, 0.25, 1.9], look: [4.8, 1.3, 0.8]}")
                page.mouse.move(VIEWPORT["width"] - 20, 300)  # off the canvas: no hover chip
                time.sleep(3.0)
                page.screenshot(path=OUT / "home_tidy.png")
                print("wrote home_tidy.png")
                server.stop()

        if want("sequence"):
            # ---- 3. the sequence cell: baked timeline dock + mid-cycle pose ----
            scene = build_scene()
            name = build_cycle(scene)
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            page.locator(".tab", has_text="Sequence").click()
            time.sleep(2.0)
            tl = scene.simulate_sequence(name)  # broadcasts the baked timeline
            page.wait_for_selector(".timeline-bands", timeout=20000)
            # Freeze a telling moment live: the tracked grasp, pads on the box.
            t = tl.step_span("close").end
            scene.set_joint_positions(list(tl.sample(t)))
            scene.set_obstacle_pose(BOX, *tl.object_pose(BOX, t))
            scene.attach(BOX, link="/panda/panda_hand", touch_links=TOUCH)
            # From inside the cell, south-east of the pick and clear of the
            # rack — its top deck stands at 1.35, exactly where this camera
            # used to sit.
            page.evaluate("window.__CAM = {pos: [1.25, -0.95, 1.30], look: [0.0, 0.62, 0.62]}")
            time.sleep(1.5)
            page.screenshot(path=OUT / "sequence.png")
            print("wrote sequence.png")
            server.stop()

        if want("follow"):
            # ---- the view staying on a part: the box followed as the arm
            # carries it, the follow chip up and the ◎ lit on the focus card ----
            scene = build_scene()
            name = build_cycle(scene)
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(2.0)
            tl = scene.simulate_sequence(name)
            page.wait_for_selector(".timeline-bands", timeout=20000)
            t = tl.step_span("close").end + 1.2
            page.evaluate(
                f"(() => {{ const s = window.__STUDIO__.getState(); s.setPlaying(false); s.seek({t});"
                f" s.selectObstacle('{BOX}'); s.setFollow('{BOX}', [1.25, -1.45, 0.85]); }})()"
            )
            time.sleep(2.0)
            page.screenshot(path=OUT / "follow.png")
            print("wrote follow.png")
            server.stop()

        if want("sfc"):
            # ---- 4. the SFC chart: the pick cell paused on its edge wait -----
            scene = sfc_chart_demo.build_cell()
            sfc_chart_demo.teach(scene)
            sfc_chart_demo.author_pick(scene)
            sfc_chart_demo.author_lamp(scene)
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            page.locator(".tab", has_text="Sequence").click()
            time.sleep(2.0)
            page.locator("button", has_text="SFC chart").click()
            scene.simulate_sequences(["pick", "lamp"], max_duration=120.0)
            page.wait_for_selector(".timeline-bands", timeout=30000)
            # Park the playhead where the chart tells its story: the arm posed
            # over the pick point, the belt feeding, the edge wait live —
            # ↑part_at_pick gray until the part arrives. Clicking the step is
            # the chart's own seek.
            page.locator(".sfc-box", has_text="await part").first.click()
            page.evaluate("window.__CAM = {pos: [1.9, -1.5, 1.75], look: [0.15, 0.25, 0.6]}")
            time.sleep(1.5)
            page.screenshot(path=OUT / "sfc.png")
            print("wrote sfc.png")
            server.stop()

        if want("ld"):
            # ---- 4b. the ladder view: the same cell, parked on the routing
            # decision — the latched `reject` verdict conducting through an
            # NC contact is the story told in ladder vocabulary.
            scene = sfc_chart_demo.build_cell()
            sfc_chart_demo.teach(scene)
            sfc_chart_demo.author_pick(scene)
            sfc_chart_demo.author_lamp(scene)
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            page.locator(".tab", has_text="Sequence").click()
            time.sleep(2.0)
            page.locator("button", has_text="Ladder").click()
            scene.simulate_sequences(["pick", "lamp"], max_duration=120.0)
            page.wait_for_selector(".timeline-bands", timeout=30000)
            # Seek to the good part's seat: the ◇ judge rung has just fired
            # (its coils flash), the token rides `S12 · to tray`.
            page.locator(".ld-comment", has_text="to tray").first.click()
            page.evaluate("window.__CAM = {pos: [1.9, -1.5, 1.75], look: [0.15, 0.25, 0.6]}")
            time.sleep(1.5)
            page.screenshot(path=OUT / "ld.png")
            print("wrote ld.png")
            server.stop()

        if want("vehicle"):
            # ---- 5. the transport cell: guide path, stations, load sensor -----
            scene = agv_cell_demo.build_scene()
            name = agv_cell_demo.build_cycle(scene)
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            page.locator(".tab", has_text="Sequence").click()
            time.sleep(2.0)
            tl = scene.simulate_sequence(name, max_duration=90.0)
            page.wait_for_selector(".timeline-bands", timeout=20000)
            page.evaluate("window.__CAM = {pos: [2.2, -4.6, 3.9], look: [-0.1, -1.2, 0.2]}")
            # Let the playhead reach the handover: the arm over the deck, the
            # gate zone lit, the signal lanes populated.
            time.sleep(20.5)
            page.screenshot(path=OUT / "vehicle.png")
            print("wrote vehicle.png")
            server.stop()

        if want("pcb_loop"):
            import playwright
            import pcb_loop_demo

            scene, timeline, _info = pcb_loop_demo.bake()
            server = bt.studio(scene, block=False, open_browser=False)
            try:
                # Node avoids Python Playwright's costly concatenation of
                # the full-lap WebSocket frame into its transport buffer.
                view = ",".join(str(v) for p in pcb_loop_demo.REFERENCE_VIEW for v in p)
                import json
                process_frames = {
                    "feed": timeline.step_span("magazine_lift0_4").end,
                    "aoi": timeline.step_span("inspect3").start + 0.2,
                    "electrical": timeline.step_span("inspect5").start + 0.2,
                    "sort": timeline.step_span("sort_reject_release9").start + 0.04,
                }
                subprocess.run([
                    "node", str(ROOT / "scripts" / "pcb_loop_screenshot.mjs"),
                    str(Path(playwright.__file__).parent / "driver" / "package"),
                    f"{server.url}?view={view}", str(OUT),
                    str(timeline.step_span("inspect7").start + 0.2),
                    json.dumps(process_frames),
                ], check=True, timeout=180)
            finally:
                server.stop()

        if want("warehouse"):
            # ---- the warehouse from the consultation sketch: a pallet AMR
            # carrying a received pallet down the main aisle, the racking
            # and the picking station behind it ---------------------------
            build_dir = Path(os.environ.get("BOTRAIL_CATALOG_BUILD")
                             or ROOT.parent / "botrail-catalog-builder" / "build")
            if not (build_dir / "mobile_industrial_robots/mir/mir1350/r1/manifest.yaml").is_file():
                print("skipping warehouse: set BOTRAIL_CATALOG_BUILD to a catalog build with the MiR1350 packages")
            else:
                import warehouse_demo
                warehouse_demo.CATALOG_ROOT = build_dir.resolve()
                scene, _machine, tl = warehouse_demo.bake()
                server = bt.studio(scene, block=False, open_browser=False)
                page.goto(server.url)
                page.wait_for_selector("canvas")
                time.sleep(4.0)
                page.wait_for_selector(".timeline-bands", timeout=60000)
                page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
                span = tl.step_span("receiving/to_pdA")
                t = span.start + 0.6 * span.duration
                bands = page.locator(".timeline-bands").bounding_box()
                page.mouse.click(bands["x"] + bands["width"] * (t / tl.duration), bands["y"] + bands["height"] / 2)
                page.evaluate("window.__CAM = {pos: [17.5, -1.5, 5.5], look: [10.0, 8.5, 0.8]}")
                time.sleep(3.0)
                page.screenshot(path=OUT / "warehouse.png")
                print("wrote warehouse.png")
                server.stop()

        if want("forklift"):
            # ---- the automated forklift: the truck driving forks first into
            # a bay with the received pallet raised to the upper level, the
            # racking across the aisle and the taped route behind it --------
            # The SAE160 and the racking are catalog products, on the hub; a
            # catalog builder's build/ is used when it has them.
            build_dir = Path(os.environ.get("BOTRAIL_CATALOG_BUILD")
                             or ROOT.parent / "botrail-catalog-builder" / "build")
            import forklift_demo
            if (build_dir / "toyota_material_handling/autopilot/sae160/r1/manifest.yaml").is_file():
                forklift_demo.CATALOG_ROOT = build_dir.resolve()
            try:
                scene, _truck, _info, tl = forklift_demo.bake()
            except Exception as e:  # noqa: BLE001 — no packages, no picture
                print(f"skipping forklift: {e}")
            else:
                server = bt.studio(scene, block=False, open_browser=False)
                page.goto(server.url)
                page.wait_for_selector("canvas")
                time.sleep(4.0)
                page.wait_for_selector(".timeline-bands", timeout=60000)
                page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
                span = tl.step_span("to_bay1")
                t = span.start + 0.6 * span.duration
                bands = page.locator(".timeline-bands").bounding_box()
                page.mouse.click(bands["x"] + bands["width"] * (t / tl.duration), bands["y"] + bands["height"] / 2)
                page.evaluate("window.__CAM = {pos: [16.5, 4.0, 5.0], look: [9.8, 8.0, 1.5]}")
                time.sleep(3.0)
                page.screenshot(path=OUT / "forklift.png")
                print("wrote forklift.png")
                server.stop()

        if want("cooperative"):
            # ---- cooperative transport: two KMP 3000P turning the machine bed
            # about its centre at the crossing, between the columns ---------
            build_dir = Path(os.environ.get("BOTRAIL_CATALOG_BUILD")
                             or ROOT.parent / "botrail-catalog-builder" / "build")
            import cooperative_transport_demo
            if (build_dir / "kuka/kmp/kmp-3000p/r1/manifest.yaml").is_file():
                cooperative_transport_demo.CATALOG_ROOT = build_dir.resolve()
            try:
                scene, tl = cooperative_transport_demo.bake()
            except Exception as e:  # noqa: BLE001 — no packages, no picture
                print(f"skipping cooperative: {e}")
            else:
                server = bt.studio(scene, block=False, open_browser=False)
                page.goto(server.url)
                page.wait_for_selector("canvas")
                time.sleep(4.0)
                page.wait_for_selector(".timeline-bands", timeout=60000)
                time.sleep(3.0)
                page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
                t = tl.step_span("carry/to_inspection").start + 4.5
                page.evaluate(f"window.__STUDIO__.getState().seek({t})")
                page.evaluate("window.__CAM = {pos: [19.6, -3.2, 3.6], look: [13.9, 0.6, 0.6]}")
                time.sleep(3.0)
                page.screenshot(path=OUT / "cooperative.png")
                print("wrote cooperative.png")
                server.stop()

        if want("legged"):
            # ---- 5b. the legged cell: a quadruped carrying a part out ----
            # The Go2 is fetched from Unitree's repository on first run
            # (~20 MB, cached); `--robot quad` would do without, but the
            # picture is the real machine.
            scene = legged_patrol_demo.build_scene("go2")
            names = legged_patrol_demo.build_cycle(scene)
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            page.locator(".tab", has_text="Sequence").click()
            time.sleep(2.0)
            scene.simulate_sequences(names, max_duration=90.0)
            page.wait_for_selector(".timeline-bands", timeout=60000)
            page.evaluate("window.__CAM = {pos: [4.6, -2.4, 1.7], look: [2.6, 0.4, 0.35]}")
            # Mid-walk to the bay with the part on its back, ~21 s in: wait
            # on the studio's own clock rather than ours.
            deadline = time.time() + 120
            while time.time() < deadline:
                text = page.locator(".timeline-bands").locator("xpath=..").inner_text()
                times = re.findall(r"(\d+\.\d+)s", text)
                if times and float(times[-1]) >= 21.0:
                    break
                time.sleep(0.1)
            page.screenshot(path=OUT / "legged.png")
            print("wrote legged.png")
            server.stop()

        # ---- 5b. what a thing is: the PART section and the focus card for
        # the catalog light curtain, then the bill over the viewport with the
        # arm's tool selected from a row.
        if want("part") or want("bom"):
            scene = build_scene()
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(3.0)
            page.locator(".tab", has_text="Layout").click()
            if want("part"):
                page.evaluate("window.__STUDIO__.getState().selectSensor('gate_curtain')")
                # The hub's manifest (picture, references) arrives asynchronously.
                deadline = time.time() + 20
                while time.time() < deadline:
                    block = page.locator(".part-block", has_text="references")
                    if block.count() and "fetching" not in block.first.inner_text():
                        break
                    time.sleep(0.3)
                # ... and so does its picture.
                try:
                    page.wait_for_function(
                        "document.querySelector('.part-body img.part-thumb')?.complete === true", timeout=20000
                    )
                except Exception:
                    pass
                page.evaluate("window.__CAM = {pos: [3.2, -3.4, 2.2], look: [0.3, -0.6, 0.8]}")
                time.sleep(1.0)
                page.screenshot(path=OUT / "part.png")
                print("wrote part.png")
            if want("bom"):
                page.locator(".panel-head-right button", has_text="▤").click()
                time.sleep(0.5)
                page.locator(".bom-overlay tbody tr", has_text="gate_curtain").first.click()
                time.sleep(0.5)
                page.evaluate("window.__CAM = {pos: [3.2, -3.4, 2.2], look: [0.3, -0.6, 0.8]}")
                time.sleep(1.0)
                page.screenshot(path=OUT / "bom.png")
                print("wrote bom.png")
            server.stop()

        # ---- 6. the I/O map: the wired pick cell, table over the viewport,
        # channel chips on the lanes, a fault scenario's diagnosis on the dock
        if want("io"):
            scene = export_urscript.build_cell()
            export_urscript.author_sequence(scene)
            export_urscript.wire_cell(scene)
            scene.add_scenario("beam_stuck", faults=[bt.io.stuck("part_at_pick", False)])
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            page.locator(".tab", has_text="Sequence").click()
            time.sleep(2.0)
            page.locator("button", has_text="I/O").click()
            scene.simulate_sequences(["pick"], max_duration=30.0)
            page.wait_for_selector(".timeline-bands", timeout=30000)
            # The stall under the stuck beam: pick the world, simulate — the
            # last good bake stays and the dock names the forced point.
            page.locator("select").last.select_option("beam_stuck")
            page.locator("button.plan-go").click()
            page.wait_for_selector(".timeline-diagnosis", timeout=60000)
            page.evaluate("window.__CAM = {pos: [1.6, -2.3, 2.1], look: [-0.25, 0.25, 0.55]}")
            time.sleep(1.5)
            page.screenshot(path=OUT / "io.png")
            print("wrote io.png")
            server.stop()

        # ---- 6b. the live plant: the OpenPLC demo's cell as the plant of
        # PLC1, botrail scanning the PLC's program in loopback paced to the
        # wall clock; the start button pressed, the beam forced low from the
        # I/O table, the PLC's timer running out — the plant bar on the dock,
        # the forced row, the fault lamp, the SFC token on the timeout arm.
        if want("vc"):
            import threading

            import run_demo as openplc_demo

            scene = openplc_demo.build()
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            page.locator(".tab", has_text="Sequence").click()
            time.sleep(2.0)
            session = bt.vc.loopback(scene, ["pick"], host="PLC1", pace="realtime")
            held = threading.Event()

            def drive() -> None:
                # The operator: start pressed half a second in, the run on
                # past the timeout (the beam is forced from the browser
                # meanwhile), then the plant held for the pictures — a
                # software renderer takes its time, and a held plant is
                # the same picture however long it takes. The loop keeps
                # serving the studio while held; its ▶ run lets the plant
                # go on to the end of the program.
                session.run(for_=openplc_demo.PRESS_AT_S)
                session.press("panel/cycle_start")
                print(f"vc: start pressed at t = {session.t:.2f} s", flush=True)
                session.run(for_=openplc_demo.TIMEOUT_S + 2.5)
                session.pause()
                print(f"vc: plant held at t = {session.t:.2f} s", flush=True)
                held.set()
                session.run()
                session.finish()

            thread = threading.Thread(target=drive, daemon=True)
            thread.start()
            page.wait_for_selector(".plant-bar", timeout=30000)
            page.locator("button", has_text="I/O").click()
            page.wait_for_selector(".io-force", timeout=30000)
            # The hand on the wire: the beam forced low from the table. The
            # row is found by its point cell — every channel select on the
            # host lists the point's name as a taken channel, so a text
            # match over the whole row hits the wrong one.
            beam = page.locator("tr.io-row").filter(
                has=page.locator("td.io-point", has_text="part_at_pick")
            ).first
            beam.locator("button[title='force the lane low']").click()
            page.locator("tr.io-row.io-forced").filter(
                has=page.locator("td.io-point", has_text="part_at_pick")
            ).first.wait_for(timeout=10000)
            page.evaluate("window.__CAM = {pos: [2.0, -2.1, 2.1], look: [-0.45, 0.25, 1.15]}")
            # The PLC's timer runs out: the fault lamp is on, the arm returns,
            # and the plant is held there.
            if not held.wait(timeout=180):
                raise RuntimeError(f"vc: the plant never reached its hold (t = {session.t:.2f} s)")
            # The studio learns of the hold with the next status message; on
            # a software renderer under load that can take a while.
            page.locator(".plant-bar button", has_text="run").wait_for(timeout=120000)
            time.sleep(1.0)
            page.screenshot(path=OUT / "vc_live.png")
            print("wrote vc_live.png")
            # The chart of the held plant: the timeout arm entered, the pick
            # arm dimmed, the token on the return home.
            page.locator(".overlay-tab", has_text="SFC").click()
            time.sleep(1.5)
            page.screenshot(path=OUT / "vc_sfc.png")
            print("wrote vc_sfc.png")
            # Let the plant go from the studio, as an operator would.
            page.locator(".plant-bar button", has_text="run").click()
            thread.join(timeout=120)
            server.stop()

        if want("tags"):
            # ---- the 3D I/O tags: the OpenPLC pick cell's reference run held
            # while the program waits for its part — the tags on the cell, the
            # beam in focus (table row, lane, tag), the dock's waiting line ----
            import run_demo as openplc_demo

            scene = openplc_demo.build()
            tl = openplc_demo.reference(scene)
            arrival = tl.step_span("arrival")
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(2.0)
            scene.show_timeline(tl)
            page.wait_for_selector(".timeline-bands", timeout=60000)
            page.evaluate(
                "(t) => { const s = window.__STUDIO__.getState(); s.setPlaying(false); s.seek(t);"
                " s.setIoTags('on'); s.setHighlightLane('part_at_pick'); }",
                arrival.start + 0.6 * (arrival.end - arrival.start),
            )
            page.evaluate("window.__CAM = {pos: [1.9, -2.2, 2.0], look: [-0.45, 0.2, 0.95]}")
            page.mouse.move(VIEWPORT["width"] - 20, 300)  # off the canvas: no hover chip
            time.sleep(3.0)
            page.screenshot(path=OUT / "io_tags.png")
            print("wrote io_tags.png")
            server.stop()

        if want("words"):
            # ---- words and an analog loop: the filter unit a moment after
            # its first warning — the ladder's comparisons with their values,
            # the transmitter's tag reading its loop ---------------------------
            import importlib.util

            spec = importlib.util.spec_from_file_location(
                "filter_unit_demo", ROOT / "examples" / "commissioning" / "filter_unit" / "run_demo.py")
            filter_demo = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(filter_demo)
            scene = filter_demo.build()
            tl = filter_demo.bake(scene)
            warned = tl.signal("warn").rising_edges()[0]
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(2.0)
            scene.show_timeline(tl)
            page.wait_for_selector(".timeline-bands", timeout=60000)
            page.evaluate(
                "(t) => { const s = window.__STUDIO__.getState(); s.setPlaying(false); s.seek(t);"
                " s.setIoTags('on'); s.setLdOpen(true); }",
                warned + 0.8,
            )
            page.evaluate("window.__CAM = {pos: [2.9, -3.4, 1.7], look: [0.3, -0.45, 0.3]}")
            page.mouse.move(VIEWPORT["width"] - 20, 300)  # off the canvas: no hover chip
            time.sleep(3.0)
            page.screenshot(path=OUT / "words.png")
            print("wrote words.png")
            page.evaluate("() => window.__STUDIO__.getState().setLdOpen(false)")
            server.stop()

        if want("monitor"):
            # ---- a machine's I/O log replayed: the ladder line's log with
            # one sensor's column half a second late — the readings as thin
            # traces under the model's lanes, the red bands where they part,
            # the tag that reads what the PLC read -----------------------------
            import importlib.util

            folder = ROOT / "examples" / "commissioning" / "monitor_line"
            spec = importlib.util.spec_from_file_location("monitor_line_demo", folder / "run_demo.py")
            monitor_demo = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(monitor_demo)
            scene = monitor_demo.line.build()
            log, _ = monitor_demo.record(scene)
            xc = bt.vc.exchange(scene, "PLC1", monitor_demo.line.PLC_PROGRAMS)
            late = bt.vc.IoLog.from_csv(log.to_csv(), xc, source="log line_io.csv").delayed("s2", 0.5)
            tl, deviations, _ = monitor_demo.replay(scene, late)
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(2.0)
            scene.show_timeline(tl)
            page.wait_for_selector(".timeline-bands", timeout=60000)
            page.evaluate(
                "(t) => { const s = window.__STUDIO__.getState(); s.setPlaying(false); s.seek(t);"
                " s.setIoTags('on'); s.setHighlightLane('s2'); }",
                deviations[0].start + 0.25,
            )
            # The relays fold away: the sensors' lanes carry the readings.
            page.locator("button[title=\"fold the signals lanes\"]").click()
            page.evaluate("window.__CAM = {pos: [1.1, -1.5, 1.75], look: [0.15, 0.0, 0.8]}")
            page.mouse.move(VIEWPORT["width"] - 20, 300)
            time.sleep(3.0)
            page.screenshot(path=OUT / "monitor_replay.png")
            print("wrote monitor_replay.png")
            server.stop()

        # ---- 7. the topology: the weld line in its three placements —
        # nothing declared, a PLC master with declared cabinets, and the
        # stations running their own programs (design-electrical.md demo 2)
        if want("topology"):
            scene, line, riders = weld_line_demo.build_line()
            poses = weld_line_demo.teach(scene, line, riders)
            for st in weld_line_demo.STATIONS:
                weld_line_demo.build_station_program(scene, st, poses, bodies=weld_line_demo.BODIES)
            weld_line_demo.build_transfer_program(scene, riders, gated=True)
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            page.locator(".tab", has_text="Sequence").click()
            time.sleep(3.0)
            page.locator("button", has_text="Topology").click()
            time.sleep(1.5)
            page.screenshot(path=OUT / "topology_stage1.png", clip={"x": 0, "y": 44, "width": 620, "height": 420})
            print("wrote topology_stage1.png")
            plc = bt.io.di16(base="%IX0.0") + bt.io.do16(base="%QX0.0")
            scene.add_io_node("PLC1", kind="plc", programs=["transfer", "st1", "st2"], channels=plc)
            scene.add_io_node("RIO1", kind="remote_io", uplink=("PLC1", "PROFINET"),
                              channels=bt.io.di8(base="%IX1.0"), model="ET200SP")
            scene.add_io_node("ST1", kind="robot_controller", robots=["st1_lh", "st1_rh"],
                              channels=bt.io.ur_standard())
            scene.add_io_node("ST2", kind="robot_controller", robots=["st2_lh", "st2_rh"],
                              channels=bt.io.ur_standard())
            scene.bind_input("body_at_head", "RIO1", "DI2", tag="BodyAtHead", field="-B1")
            scene.auto_assign_io()
            time.sleep(1.5)
            page.screenshot(path=OUT / "topology_stage2.png", clip={"x": 0, "y": 44, "width": 620, "height": 620})
            print("wrote topology_stage2.png")
            scene.add_io_node("PLC1", kind="plc", programs=["transfer"], channels=plc)
            scene.add_io_node("ST1", kind="robot_controller", robots=["st1_lh", "st1_rh"], programs=["st1"],
                              channels=bt.io.ur_standard())
            scene.add_io_node("ST2", kind="robot_controller", robots=["st2_lh", "st2_rh"], programs=["st2"],
                              channels=bt.io.ur_standard())
            scene.auto_assign_io(reassign=True)   # drop the placement's automatic channels, renumber
            scene.simulate_sequences(["st1", "st2", "transfer"], max_duration=400.0)
            page.wait_for_selector(".timeline-bands", timeout=60000)
            page.evaluate("window.__CAM = {pos: [6.5, -9.0, 4.5], look: [4.0, 0.0, 0.8]}")
            time.sleep(6.0)   # into the first index: moving high, wires lit
            page.screenshot(path=OUT / "topology.png")
            print("wrote topology.png")
            server.stop()

        if want("machine_tending"):
            # ---- the tending cell: the arm through the side door, mid-unload,
            # the door's and the buttons' lanes below ---------------------------
            scene, hs, tl = machine_tending_demo.bake()
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            page.locator(".tab", has_text="Sequence").click()
            time.sleep(3.0)
            scene.simulate_sequences(["tend", hs.program], max_duration=240.0)
            page.wait_for_selector(".timeline-bands", timeout=30000)
            # The grasp on the finished part, the door slid to its open end.
            t = tl.step_span("tend/grip").end
            scene.set_joint_positions(list(tl.sample(t, robot="arm")), robot="arm")
            for name in scene.obstacle_names:
                if name.startswith("vmc/side_door/"):
                    try:
                        scene.set_obstacle_pose(name, *tl.object_pose(name, t))
                    except ValueError:
                        pass  # the door's rails stay put; only the leaf and its trim ride the axis
            page.evaluate("window.__CAM = {pos: [3.6, -3.2, 2.6], look: [0.6, -0.4, 1.0]}")
            time.sleep(2.0)
            page.screenshot(path=OUT / "machine_tending.png")
            print("wrote machine_tending.png")
            server.stop()

        if want("machine_tending_hand"):
            # ---- Hand-E gripping the door, fixed panel actuators beside it ----
            scene, hs, tl = machine_tending_demo.bake()
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(3.0)
            # The baked cycle arrives with the connection and plays; a pose
            # set live would be overwritten by the next frame, so the studio
            # is paused and its own seek bar put mid-slide — arm and leaf
            # sampled together from the tracks.
            page.wait_for_selector(".timeline-bands", timeout=30000)
            page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
            span = tl.step_span("tend/slide_open")
            t = (span.start + span.end) / 2
            bands = page.locator(".timeline-bands").bounding_box()
            page.mouse.click(bands["x"] + bands["width"] * (t / tl.duration), bands["y"] + bands["height"] / 2)
            page.evaluate("window.__CAM = {pos: [1.4, -0.85, 1.45], look: [0.98, -0.3, 1.08]}")
            time.sleep(2.0)
            page.screenshot(path=OUT / "machine_tending_hand.png")
            print("wrote machine_tending_hand.png")
            server.stop()

        if want("nc_machining"):
            # ---- the VF-2 cell with its part cut: the block in the vise as
            # the part program leaves it — faced, pocketed, drilled — and the
            # drill still in the spindle. The machine is drawn as its
            # reference model where the catalog has it (as the envelopes
            # where it cannot be reached).
            scene, hs, tl = vf2_tending_demo.bake()
            shown, _ = vf2_tending_demo.cut(scene, tl)
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(3.0)
            scene.show_timeline(shown)
            page.wait_for_selector(".timeline-bands", timeout=30000)
            page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
            # The lanes folded away: the picture is the part.
            page.get_by_role("button", name="lanes", exact=True).click()
            time.sleep(0.5)
            t = tl.step_span("vf2/N25-N220").end + 0.3
            bands = page.locator(".timeline-bands").bounding_box()
            page.mouse.click(bands["x"] + bands["width"] * (t / tl.duration), bands["y"] + bands["height"] / 2)
            (px, py, pz), _ = scene.obstacle_pose("part")
            page.evaluate(f"window.__CAM = {{pos: [{px + 0.16}, {py - 0.36}, {pz + 0.25}], "
                          f"look: [{px + 0.02}, {py}, {pz - 0.02}]}}")
            time.sleep(2.0)
            page.screenshot(path=OUT / "nc_machining.png")
            print("wrote nc_machining.png")
            server.stop()

        if want("nc_panel"):
            # ---- the same cell's control: the NC panel standing at the M21
            # that calls the arm — the line marked, the position page, the
            # offsets, the tools and the machine's M codes -------------------
            scene, hs, tl = vf2_tending_demo.bake()
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(3.0)
            scene.show_timeline(tl)
            page.wait_for_selector(".timeline-bands", timeout=30000)
            page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
            page.get_by_role("button", name="lanes", exact=True).click()
            page.get_by_role("button", name="nc", exact=True).click()
            t = tl.step_span("tend/down").start + 0.2
            page.evaluate(f"window.__STUDIO__.getState().seek({t})")
            (px, py, pz), _ = scene.obstacle_pose("part")
            page.evaluate(f"window.__CAM = {{pos: [{px + 2.6}, {py - 2.2}, {pz + 0.9}], "
                          f"look: [{px - 0.9}, {py + 0.2}, {pz - 0.1}]}}")
            time.sleep(2.0)
            page.screenshot(path=OUT / "nc_panel.png")
            print("wrote nc_panel.png")
            server.stop()

        if want("machine_shape"):
            # ---- the same cell drawn with the machine's reference model
            # (`shape=`): the cut seen through the front doors' glass, the
            # arm waiting at the window. Needs the model — the published
            # catalog, or a local build named by BOTRAIL_CATALOG_BUILD -----
            if vf2_tending_demo.machine_shape() is None:
                print(f"skipped machine_shape.png: {vf2_tending_demo.MACHINE_SHAPE} is neither "
                      "published nor built locally")
            else:
                scene, _, tl = vf2_tending_demo.bake()
                server = bt.studio(scene, block=False, open_browser=False)
                page.goto(server.url)
                page.wait_for_selector("canvas")
                time.sleep(5.0)
                scene.show_timeline(tl)
                page.wait_for_selector(".timeline-bands", timeout=30000)
                page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
                page.get_by_role("button", name="lanes", exact=True).click()
                t = tl.step_span("vf2/N25-N220").start + 30.0
                page.evaluate(f"window.__STUDIO__.getState().seek({t})")
                (px, py, pz), _ = scene.obstacle_pose("part")
                page.evaluate(f"window.__CAM = {{pos: [{px + 0.9}, {py - 3.2}, {pz + 1.0}], "
                              f"look: [{px - 0.1}, {py}, {pz + 0.25}]}}")
                time.sleep(2.5)
                page.screenshot(path=OUT / "machine_shape.png")
                print("wrote machine_shape.png")
                server.stop()

        if any(want(name) for name in ("die_casting", "die_casting_trim", "die_casting_deburr", "die_casting_heat")):
            # ---- the die casting cell: the whole of it with a shot in the
            # quench and an ingot on its way to the tower; the shot seated
            # in the trim press; a casting's flange at the bur; the shot in
            # the arm's chuck just off the die. The metal is drawn in the
            # colour of its temperature, as the demo shows it. The machine
            # is drawn as its reference model where the catalog has it (as
            # the envelopes where it cannot be reached) ----------------------
            cell = diecast_cell_demo.build(run=3)
            tl = diecast_cell_demo.bake(cell)
            scene = cell.scene
            shots = diecast_cell_demo.temperatures(cell, tl)
            shown = diecast_cell_demo.heat(cell, tl, shots=shots)
            hot = shots[1]
            (hx, hy, hz), _ = tl.object_pose(hot["in"], hot["ejected"] + 2.5)
            spans: dict[str, list] = {}
            for name, a, b in sorted(tl.step_spans, key=lambda span: span[1]):
                spans.setdefault(name, []).append((a, b))
            sx, sy, sz = cell.press["seat"]
            bx, by, bz = diecast_cell_demo.BUR_AT
            edge = diecast_cell_demo.EDGES[0][0]
            views = {
                "die_casting": (spans["extract/quench"][1][0] + 1.0,
                                {"pos": [-9.0, -9.5, 8.0], "look": [-0.3, 1.0, 0.8]}),
                "die_casting_trim": (spans["extract/let go"][1][0],
                                     {"pos": [sx - 1.25, sy - 2.3, sz + 0.75], "look": [sx + 0.1, sy, sz - 0.1]}),
                "die_casting_deburr": (sum(spans[f"deburr/deburr {edge}"][1]) / 2,
                                       {"pos": [bx + 0.85, by + 0.95, bz + 0.6], "look": [bx + 0.08, by, bz]}),
                "die_casting_heat": (hot["ejected"] + 2.5,
                                     {"pos": [hx + 1.6, hy + 1.9, hz + 0.9], "look": [hx, hy, hz]}),
            }
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(5.0)
            scene.show_timeline(shown)
            page.wait_for_selector(".timeline-bands", timeout=60000)
            page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
            # The lanes folded away: eleven programs' worth would cover the cell.
            page.get_by_role("button", name="lanes", exact=True).click()
            for name, (t, cam) in views.items():
                if not want(name):
                    continue
                page.evaluate(f"window.__STUDIO__.getState().seek({t})")
                page.evaluate(f"window.__CAM = {cam}")
                time.sleep(3.0)
                page.screenshot(path=OUT / f"{name}.png")
                print(f"wrote {name}.png")
            server.stop()

        machining = ("case_machining_cell", "case_machining_exchange", "case_machining_turnover")
        if any(want(name) for name in machining):
            # ---- the machining cell of the same casting: the whole of it;
            # the double hand half round inside the first machine, the
            # finished part in one gripper and the next casting in the
            # other; the first operation's part turning over in the rotor.
            # The castings are shown machined: the first off the pallet cut
            # stage by stage, the others as each operation leaves them ------
            cell = case_machining_cell_demo.build()
            case_machining_cell_demo.teach(cell)
            case_machining_cell_demo.program(cell)
            tl = case_machining_cell_demo.bake(cell)
            shown, _, _ = case_machining_cell_demo.cut(cell, tl)
            scene = cell.scene
            spans = {}
            for name, a, b in sorted(tl.step_spans, key=lambda span: span[1]):
                spans.setdefault(name, []).append((a, b))
            swap = sum(spans["tend/1: a half a turn"][0]) / 2
            bx, by, _ = cell.base
            (ax, ay, az), _ = cell.seats["a"]
            (fx, fy, fz), _ = cell.seats["flip"]
            views = {
                "case_machining_cell": (swap, {"pos": [bx - 0.4, by - 8.2, 7.2], "look": [bx, by - 0.1, 0.7]}),
                "case_machining_exchange": (swap, {"pos": [ax - 0.60, ay - 0.50, az + 0.50],
                                                   "look": [ax + 0.15, ay, az + 0.14]}),
                "case_machining_turnover": (sum(spans["flip/turn over"][1]) / 2,
                                            {"pos": [fx - 1.05, fy - 0.55, fz + 0.85], "look": [fx, fy, fz - 0.05]}),
            }
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(5.0)
            scene.show_timeline(shown)
            page.wait_for_selector(".timeline-bands", timeout=180000)
            page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
            # The lanes folded away: six programs' worth would cover the cell.
            page.get_by_role("button", name="lanes", exact=True).click()
            for name, (t, cam) in views.items():
                if not want(name):
                    continue
                page.evaluate(f"window.__STUDIO__.getState().seek({t})")
                page.evaluate(f"window.__CAM = {cam}")
                time.sleep(4.0)
                page.screenshot(path=OUT / f"{name}.png")
                print(f"wrote {name}.png")
            server.stop()

        inspection = ("inspection_cell", "inspection_leak", "inspection_pack")
        if any(want(name) for name in inspection):
            # ---- the inspection and packing cell of the same part: the
            # whole of it; one leak test fixture under test, its seal head
            # down on the part just set there, as the arm takes the tested
            # part off the other; a marked part going down into its bin -----
            cell = inspection_cell_demo.build()
            inspection_cell_demo.teach(cell)
            inspection_cell_demo.program(cell)
            tl = inspection_cell_demo.bake(cell)
            scene = cell.scene
            ordered = sorted(tl.step_spans, key=lambda span: span[1])

            def at(what: str, k: int = 0) -> float:
                found = [(a, b) for name, a, b in ordered if what in name]
                return sum(found[k]) / 2

            views = {
                "inspection_cell": (at("leak_b/test", 1), {"pos": [-0.6, -6.4, 5.6], "look": [0.1, 0.2, 0.6]}),
                "inspection_leak": (at("arm/in a, out b: onto the part on b", 0),
                                    {"pos": [-1.05, -0.55, 2.0], "look": [0.05, 0.95, 0.95]}),
                "inspection_pack": (at("into the bin, seat 4", 0), {"pos": [1.6, -2.6, 1.7], "look": [0.1, -0.9, 0.3]}),
            }
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(5.0)
            scene.show_timeline(tl)
            page.wait_for_selector(".timeline-bands", timeout=180000)
            page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
            # The lanes folded away: thirteen programs' worth would cover the cell.
            page.get_by_role("button", name="lanes", exact=True).click()
            for name, (t, cam) in views.items():
                if not want(name):
                    continue
                page.evaluate(f"window.__STUDIO__.getState().seek({t})")
                page.evaluate(f"window.__CAM = {cam}")
                time.sleep(4.0)
                page.screenshot(path=OUT / f"{name}.png")
                print(f"wrote {name}.png")
            server.stop()

        line = ("die_casting_line", "die_casting_line_amr", "die_casting_line_dock")
        if any(want(name) for name in line):
            # ---- the three cells as one floor: the whole of it with the
            # hero's pallet on its way; the second AMR setting the empty
            # pallet in the casting cell's gate; the truck setting the
            # first shipping pallet down on the dock -----
            factory = diecast_factory_demo.build()
            tl = diecast_factory_demo.bake(factory)
            shown, _, _ = diecast_factory_demo.picture(factory, tl)
            scene = factory.scene
            ordered = sorted(tl.step_spans, key=lambda span: span[1])

            def at(what: str, k: int = 0) -> float:
                found = [(a, b) for name, a, b in ordered if what in name]
                return sum(found[k]) / 2

            # (Each looks a little short of its subject: forty programs' steps
            # fill the lower third of the view.)
            views = {
                "die_casting_line": (150.0, {"pos": [-16.0, -31.0, 31.0], "look": [4.0, -6.5, 0.0]}),
                "die_casting_line_amr": (at("line/amr2/lower the empty pallet"),
                                         {"pos": [-0.8, 3.4, 4.6], "look": [2.3, 6.9, -1.0]}),
                "die_casting_line_dock": (at("line/agf/land the full pallet"),
                                          {"pos": [8.5, -17.5, 6.0], "look": [2.7, -12.6, -1.0]}),
            }
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(8.0)
            scene.show_timeline(shown)
            page.wait_for_selector(".timeline-bands", timeout=600000)
            page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
            # The lanes folded away: forty programs' worth would cover the floor.
            page.get_by_role("button", name="lanes", exact=True).click()
            for name, (t, cam) in views.items():
                if not want(name):
                    continue
                page.evaluate(f"window.__STUDIO__.getState().seek({t})")
                page.evaluate(f"window.__CAM = {cam}")
                time.sleep(6.0)
                page.screenshot(path=OUT / f"{name}.png")
                print(f"wrote {name}.png")
            server.stop()

        if want("tool_change"):
            # ---- the reference model's tool changer at work, from inside
            # the chamber: the carousel shuttled in under the spindle,
            # turning from the end mill's pocket to the drill's, both
            # tools in their pockets. Needs the model, as above ------------
            if vf2_tending_demo.machine_shape() is None:
                print(f"skipped tool_change.png: {vf2_tending_demo.MACHINE_SHAPE} is neither "
                      "published nor built locally")
            else:
                scene, _, tl = vf2_tending_demo.bake()
                shown, _ = vf2_tending_demo.cut(scene, tl)
                server = bt.studio(scene, block=False, open_browser=False)
                page.goto(server.url)
                page.wait_for_selector("canvas")
                time.sleep(5.0)
                scene.show_timeline(shown)
                page.wait_for_selector(".timeline-bands", timeout=30000)
                page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
                page.get_by_role("button", name="lanes", exact=True).click()
                # The middle of the program's second tool change.
                second = [t for t, _, what, _ in vf2_tending_demo.dry_run(scene).events if what == "tool"][1]
                t = tl.step_span("vf2/N25-N220").start + second - 2.1
                page.evaluate(f"window.__STUDIO__.getState().seek({t})")
                (cx, cy, cz), _ = scene.obstacle_pose("vf2/shape/tool_carousel")
                page.evaluate(f"window.__CAM = {{pos: [{cx + 0.82}, {cy - 0.54}, {cz - 0.41}], "
                              f"look: [{cx + 0.27}, {cy}, {cz - 0.06}]}}")
                time.sleep(2.5)
                page.screenshot(path=OUT / "tool_change.png")
                print("wrote tool_change.png")
                server.stop()

        if want("assembly"):
            # ---- the cover bolting cell: the screwdriver on a screw, mid-rundown,
            # the driver's and the presenter's lanes below ------------------------
            scene, tl, joint, driver, feeder, placement, fastening = cover_bolting_demo.bake()
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            time.sleep(3.0)
            page.wait_for_selector(".timeline-bands", timeout=30000)
            page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
            span = tl.step_span(f"assemble/{fastening.steps[2]['run']}")
            t = (span.start + span.end) / 2
            bands = page.locator(".timeline-bands").bounding_box()
            page.mouse.click(bands["x"] + bands["width"] * (t / tl.duration), bands["y"] + bands["height"] / 2)
            page.evaluate("window.__CAM = {pos: [1.9, -1.6, 1.7], look: [0.55, 0.05, 0.85]}")
            time.sleep(2.0)
            page.screenshot(path=OUT / "assembly.png")
            print("wrote assembly.png")
            server.stop()

        if want("dual_arm"):
            # ---- one robot, two arms: the tray carried with both hands, the
            # timeline dock with a lane per arm ------------------------------
            scene, _rig, programs = dual_arm_demo.build("ur5e", carry=True)
            tl = dual_arm_demo.simulate(scene, programs)
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            page.locator(".tab", has_text="Sequence").click()
            time.sleep(3.0)
            page.wait_for_selector(".timeline-bands", timeout=30000)
            page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
            span = tl.step_span("left/left carry")
            t = (span.start + span.end) / 2
            bands = page.locator(".timeline-bands").bounding_box()
            page.mouse.click(bands["x"] + bands["width"] * (t / tl.duration), bands["y"] + bands["height"] / 2)
            page.evaluate("window.__CAM = {pos: [1.7, -1.3, 1.55], look: [0.35, 0.0, 0.85]}")
            time.sleep(2.0)
            page.screenshot(path=OUT / "dual_arm.png")
            print("wrote dual_arm.png")
            server.stop()

        if want("semi_humanoid"):
            # ---- a semi-humanoid at the bay: the column up, the left hand on
            # the top board's carton, the low one already in the right hand;
            # a lane per group and the two vision lanes below -------------------
            scene, _machine, _poses, tl = semi_humanoid_demo.bake("g1d")
            server = bt.studio(scene, block=False, open_browser=False)
            page.goto(server.url)
            page.wait_for_selector("canvas")
            page.locator(".tab", has_text="Sequence").click()
            time.sleep(3.0)
            page.wait_for_selector(".timeline-bands", timeout=30000)
            page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
            t = tl.step_span("pick top").end
            x, y, _ = tl.base_pose(t, semi_humanoid_demo.ROBOT)[0]
            # Leave room for the raised head, both decks and the wheeled base.
            page.evaluate(f"window.__CAM = {{pos: [{x + 2.9}, {y - 1.45}, 2.4], look: [{x - 0.15}, {y + 0.2}, 1.0]}}")
            bands = page.locator(".timeline-bands").bounding_box()
            page.mouse.click(bands["x"] + bands["width"] * (t / tl.duration), bands["y"] + bands["height"] / 2)
            time.sleep(2.0)
            page.screenshot(path=OUT / "semi_humanoid.png")
            print("wrote semi_humanoid.png")
            server.stop()

        if any(want(name) for name in ("connector_line", "connector_station", "connector_panel")):
            # ---- four dual-arm stations in a row, mid-takt: the panels between
            # the robots, the cover and the portal round them, a lane per arm ---
            # The robots, grippers and stops come from the catalog.
            import tht_insertion_line_demo
            try:
                line, tl = tht_insertion_line_demo.bake()
            except Exception as e:  # noqa: BLE001 — no catalog, no picture
                print(f"skipping connector_line: {e}")
            else:
                server = bt.studio(line.scene, block=False, open_browser=False)
                page.add_init_script("""localStorage.setItem('botrail-studio.lanes',
                    JSON.stringify({open: true, height: 155, folded: {}}));""")
                page.goto(server.url)
                page.wait_for_selector("canvas")
                page.locator(".tab", has_text="Sequence").click()
                time.sleep(3.0)
                page.wait_for_selector(".timeline-bands", timeout=60000)
                page.evaluate("window.__STUDIO__.getState().setPlaying(false)")
                page.evaluate("window.__STUDIO__.getState().seek(15.0)")
                page.keyboard.press("Escape")  # the part card of the robot the studio opens on
                panel, _ = tl.object_pose(line.panels[-1], 15.0)
                for name, (eye, target) in (
                    ("connector_line", tht_insertion_line_demo.VIEW),
                    ("connector_station", ((1.30, 1.00, 1.62), (0.12, 1.22, 0.98))),
                    ("connector_panel", ((panel[0] + 0.19, panel[1] + 0.29, panel[2] + 0.245),
                                         (panel[0], panel[1], panel[2] - 0.018))),
                ):
                    if want("connector_line") or want(name):
                        page.evaluate("camera => window.__CAM = camera", {"pos": eye, "look": target})
                        time.sleep(2.0)
                        page.screenshot(path=OUT / f"{name}.png")
                        print(f"wrote {name}.png")
                    if name == "connector_line":
                        page.locator("button", has_text="lanes").first.click()
                server.stop()

        browser.close()


if __name__ == "__main__":
    main()
