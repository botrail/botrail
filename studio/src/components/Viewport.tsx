import { Suspense, useEffect, useMemo, useRef, useState } from "react";
import { Canvas, useThree } from "@react-three/fiber";
import { Grid, OrbitControls } from "@react-three/drei";
import * as THREE from "three";
import { RoomEnvironment } from "three-stdlib";

import { isWasmMode } from "../backend";
import { useStudioStore } from "../store";
import { dropUsdScene } from "../ws";
import { ObstacleView } from "./ObstacleView";
import { ClothView } from "./ClothView";
import { RopeView } from "./RopeView";
import { RouteAidView, RouteView } from "./RouteView";
import { RoutingOverlay } from "./RoutingOverlay";
import { PlaybackDriver } from "./PlaybackDriver";
import { FollowCamera } from "./FollowCamera";
import { RobotBaseGizmo } from "./RobotBaseGizmo";
import { RouteViaGizmo } from "./RouteViaGizmo";
import { SceneView } from "./SceneView";
import { FlashView } from "./FlashView";
import { LampView } from "./LampView";
import { IoTagView } from "./IoTagView";
import { ContactMarkerView } from "./ContactMarkerView";
import { SensorView } from "./SensorView";
import { CameraView } from "./CameraView";
import { LidarView } from "./LidarView";
import { CameraPass } from "./CameraPass";
import { CameraPip } from "./CameraPip";
import { FocusCard } from "./FocusCard";
import { FollowChip } from "./FollowChip";
import { HoverChip } from "./HoverChip";
import { CameraExporter } from "./CameraExporter";
import { Aid, CameraRigBridge } from "../three/cameraRig";
import { CutTraceView } from "./CutTraceView";
import { ToolpathView } from "./ToolpathView";
import { LegendHud } from "./LegendHud";
import { SprayView } from "./SprayView";
import { VehiclePathView } from "./VehiclePathView";
import { TcpHandleView } from "./TcpHandleView";
import { DragLineView, PickBridge } from "./DragLineView";
import { IoOverlay } from "./IoOverlay";
import { BomOverlay } from "./BomOverlay";
import { IoTopologyOverlay } from "./IoTopologyOverlay";
import { LadderOverlay } from "./LadderChart";
import { NcOverlay } from "./NcOverlay";
import { SfcOverlay } from "./SfcChart";
import { TimelineDock } from "./TimelineDock";
import { UsdRobotView } from "./UsdRobotView";
import { WasmStageView } from "./WasmStageView";
import { floorFinish } from "../three/floorFinish";
import { initialView } from "../three/initialView";
import { XrSession } from "../xr/XrSession";

/**
 * Image-based lighting, so the robot's PBR materials (the Isaac Franka ships
 * real metalness/roughness maps) have something to reflect instead of
 * rendering dull under bare lights.
 *
 * `RoomEnvironment` is procedural — it builds the environment from emissive
 * boxes rather than fetching an HDRI, which keeps the studio working with no
 * network. Bare metal relies on this reflected light, so it must remain
 * readable alongside the painted surfaces lit by the key light.
 */
function IndoorLighting() {
  const gl = useThree((s) => s.gl);
  const scene = useThree((s) => s.scene);
  useEffect(() => {
    const pmrem = new THREE.PMREMGenerator(gl);
    const room = RoomEnvironment();
    room.rotation.x = Math.PI / 2; // RoomEnvironment is Y-up; botrail is Z-up.
    const target = pmrem.fromScene(room, 0.04);
    // three-stdlib's RoomEnvironment has no dispose() of its own, and the
    // baked cube map is all we keep.
    room.traverse((o) => {
      const mesh = o as THREE.Mesh;
      if (mesh.isMesh) {
        mesh.geometry.dispose();
        (Array.isArray(mesh.material) ? mesh.material : [mesh.material]).forEach(
          (m) => m.dispose(),
        );
      }
    });
    pmrem.dispose();
    scene.environment = target.texture;
    scene.environmentIntensity = 0.75;
    return () => {
      scene.environment = null;
      target.dispose();
    };
  }, [gl, scene]);
  return null;
}

export function Viewport() {
  const view = useMemo(() => initialView(window.location.search), []);
  const connected = useStudioStore((s) => s.connection === "connected");
  // WebXR (`.internal/design-vr.md` §3.2, §3.8). `supported` is decided
  // before this mounts and never changes; `presenting` flips with the
  // session, and while it is on the renderer draws the XR layer itself:
  // the camera pass (OutputPass, PiP) and the mouse-driven controls and
  // gizmos stand down until the session ends.
  const xrSupported = useStudioStore((s) => s.xr.supported);
  const presenting = useStudioStore((s) => s.xr.presenting);
  // The hover chip follows the pointer over this element.
  const [viewportEl, setViewportEl] = useState<HTMLDivElement | null>(null);

  // Wasm mode: drop a USD file to import it into the in-browser session
  // (collision + frames) and render the stage client-side.
  const onDrop = async (e: React.DragEvent) => {
    if (!isWasmMode()) return;
    e.preventDefault();
    const file = e.dataTransfer.files[0];
    if (!file || !/[.]usd[acz]?$/i.test(file.name)) return;
    const data = await file.arrayBuffer();
    if (await dropUsdScene(new Uint8Array(data), file.name)) {
      useStudioStore.getState().setDroppedStage({ data, name: file.name });
    }
  };

  return (
    <div
      ref={setViewportEl}
      className="viewport"
      onDragOver={(e) => {
        if (isWasmMode()) e.preventDefault();
      }}
      onDrop={onDrop}
    >
      <Canvas
        shadows="soft"
        // No canvas AA on the desktop: every pixel goes through the camera
        // pass's MSAA target and OutputPass. The XR layer's MSAA follows
        // this attribute (three r169 WebXRManager), so a headset turns it
        // on — the desktop pass still renders through its own target.
        gl={{ antialias: xrSupported }}
        dpr={[1, 2]}
        camera={{
          position: view.position,
          up: [0, 0, 1],
          fov: 45,
          near: 0.01,
          far: 100,
        }}
        onPointerMissed={() => useStudioStore.getState().selectTcp()}
      >
        <XrSession>
          <color attach="background" args={["#15171c"]} />
          <CameraRigBridge />
          {/* The environment map does the ambient work, so the lights below it
              are only the key and a fill; stacking a bright ambient on top of
              an IBL is what flattens a scene out. */}
          <IndoorLighting />
          <ambientLight intensity={0.12} />
          {/* Shadow bounds follow the cell. */}
          <ShadowFollow />
          {/* Broad factory lighting keeps faces below portal beams readable. */}
          <directionalLight position={[-3, -2, 2]} intensity={1.0} />
          <hemisphereLight position={[0, 0, 1]} args={["#8899aa", "#20242c", 0.25]} />

          {/* Something for the cell to stand on. A grid alone reads as graph
              paper, and a shadow with nothing to land on leaves every object
              floating; a plain matte floor under it is what turns a diagram
              into a room. It sits a hair below z = 0 so the grid still draws
              on top, and it only receives — a floor that cast shadows would
              shadow itself. Kept to a cell's worth of floor rather than a
              horizon: every pixel of it costs a shadow lookup, and a plane
              big enough to fill the view is what makes a soft renderer
              crawl. Beyond it the grid carries on. */}
          <Floor />

          {/* drei's Grid lies in the XZ plane; rotate it onto XY (Z-up floor).
              An authoring aid — wrapped so the camera pass hides it (the
              floor above stays: a camera does see the floor). */}
          <Aid>
            <Grid
              rotation={[Math.PI / 2, 0, 0]}
              infiniteGrid
              cellSize={0.1}
              cellThickness={0.6}
              cellColor="#50565a"
              sectionSize={1}
              sectionThickness={1}
              sectionColor="#626b71"
              fadeDistance={16}
              fadeStrength={1}
            />
          </Aid>
          <Aid>
            <axesHelper args={[0.3]} />
          </Aid>

          <OrbitControls makeDefault target={view.target} enabled={!presenting} />
          <PickBridge />

          <Suspense fallback={null}>
            <SceneView />
            <UsdRobotView />
            <WasmStageView />
            <ObstacleView />
            <ClothView />
            <RopeView />
            <RouteView />
            {/* Aids the camera pass hides: sensor volumes, camera gizmos,
                guide paths, toolpath overlays, contact markers, transform
                gizmos. Process light (flash/spray/trace) stays — a camera
                would see it. */}
            <Aid>
              <DragLineView />
            </Aid>
            <Aid>
              <SensorView />
            </Aid>
            <Aid>
              <CameraView />
            </Aid>
            <Aid>
              <LidarView />
            </Aid>
            <FlashView />
            <LampView />
            {/* The I/O tags: an annotation the camera pass hides, through
                its own registry (a video export may film them). */}
            <IoTagView />
            <Aid>
              <ContactMarkerView />
            </Aid>
            <SprayView />
            <Aid>
              <VehiclePathView />
            </Aid>
            <Aid>
              <RouteAidView />
            </Aid>
            <Aid>
              <ToolpathView />
            </Aid>
            <CutTraceView />
            {/* The TCP handle serves both inputs: the mouse gizmo on the
                desktop, the right grip in a headset. */}
            <Aid>
              <TcpHandleView />
            </Aid>
            {!presenting && (
              <>
                <Aid>
                  <RobotBaseGizmo />
                </Aid>
                <Aid>
                  <RouteViaGizmo />
                </Aid>
              </>
            )}
            <PlaybackDriver />
            {/* After the driver: it follows what this frame's poses say. */}
            <FollowCamera />
            {!presenting && <CameraPass />}
            <CameraExporter />
          </Suspense>
        </XrSession>
      </Canvas>

      <FocusCard />
      <FollowChip />
      <HoverChip viewport={viewportEl} />
      <CameraPip />
      <SfcOverlay />
      <LadderOverlay />
      <IoOverlay />
      <BomOverlay />
      <RoutingOverlay />
      <NcOverlay />
      <IoTopologyOverlay />
      <LegendHud />
      <TimelineDock />
      {!connected && <div className="overlay">connecting…</div>}
    </div>
  );
}

function Floor() {
  const gl = useThree((s) => s.gl);
  const maps = useMemo(() => floorFinish(gl.capabilities.getMaxAnisotropy()), [gl]);
  // R3F v8 assigns renderer.outputColorSpace to texture-valued JSX props,
  // including data maps. Own this material so normal/roughness stay raw.
  const material = useMemo(() => new THREE.MeshStandardMaterial({
    color: "#44484b", roughness: 0.92, metalness: 0, ...maps,
    // At warehouse scale, the depth buffer can no longer separate this
    // plane from an authored slab a few millimetres above it. Bias the
    // fallback floor behind that surface without moving the ground level.
    polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 4,
  }), [maps]);
  const geometry = useMemo(() => {
    const g = new THREE.PlaneGeometry(48, 48);
    const uv = g.getAttribute("uv");
    for (let i = 0; i < uv.count; i++) uv.setXY(i, uv.getX(i) * 48, uv.getY(i) * 48);
    return g;
  }, []);
  useEffect(() => () => {
    geometry.dispose();
    maps.normalMap.dispose();
    maps.roughnessMap.dispose();
    material.dispose();
  }, [geometry, maps, material]);
  return <mesh position={[0, 0, -0.002]} receiveShadow>
    <primitive object={geometry} attach="geometry" />
    <primitive object={material} attach="material" />
  </mesh>;
}

/** One shadow map resolution for every machine: the frustum below is
 * clamped to at most a 52 m square, and 2048 px keeps a robot-sized
 * shadow crisp across that range. */
const SHADOW_MAP_SIZE = 2048;
/** In a headset the shadow pass runs for both eyes at 72 Hz; half the
 * resolution is a quarter of its fill, and at arm's length from a robot
 * a 4 mm texel still reads as a shadow. */
const XR_SHADOW_MAP_SIZE = 1024;

/** The key light, with its shadow frustum resized to the scene.
 *
 * Obstacles change rarely (authoring), so this recomputes on the obstacle
 * list rather than per frame: the XY extent of everything in the cell,
 * padded for the arms, clamped so a lone robot keeps a crisp map and a
 * 25 m line still lands entirely inside the frustum. */
function ShadowFollow() {
  const light = useRef<THREE.DirectionalLight | null>(null);
  const obstacles = useStudioStore((s) => s.obstacles);
  const robots = useStudioStore((s) => s.robots);
  const presenting = useStudioStore((s) => s.xr.presenting);
  const mapSize = presenting ? XR_SHADOW_MAP_SIZE : SHADOW_MAP_SIZE;

  const frame = useMemo(() => {
    let minX = -1;
    let maxX = 1;
    let minY = -1;
    let maxY = 1;
    for (const o of obstacles) {
      minX = Math.min(minX, o.pose.position[0]);
      maxX = Math.max(maxX, o.pose.position[0]);
      minY = Math.min(minY, o.pose.position[1]);
      maxY = Math.max(maxY, o.pose.position[1]);
    }
    for (const r of robots) {
      const p = r.basePose?.position;
      if (!p) continue;
      minX = Math.min(minX, p[0]);
      maxX = Math.max(maxX, p[0]);
      minY = Math.min(minY, p[1]);
      maxY = Math.max(maxY, p[1]);
    }
    const cx = (minX + maxX) / 2;
    const cy = (minY + maxY) / 2;
    const half = Math.min(
      Math.max((Math.max(maxX - minX, maxY - minY) + 6) / 2, 4),
      26,
    );
    return { cx, cy, half };
  }, [obstacles, robots]);

  useEffect(() => {
    const l = light.current;
    if (!l) return;
    l.position.set(frame.cx + 5, frame.cy - 4, 8 + frame.half * 0.5);
    l.target.position.set(frame.cx, frame.cy, 0);
    l.target.updateMatrixWorld();
    const cam = l.shadow.camera;
    cam.left = -frame.half;
    cam.right = frame.half;
    cam.top = frame.half;
    cam.bottom = -frame.half;
    cam.far = 40 + frame.half;
    cam.updateProjectionMatrix();
    l.shadow.needsUpdate = true;
  }, [frame]);

  // A resized map is a new render target: drop the old one so three
  // allocates at the new size on the next shadow pass.
  useEffect(() => {
    const l = light.current;
    if (!l || l.shadow.mapSize.x === mapSize) return;
    l.shadow.mapSize.set(mapSize, mapSize);
    l.shadow.map?.dispose();
    l.shadow.map = null;
    l.shadow.needsUpdate = true;
  }, [mapSize]);

  return (
    <directionalLight
      ref={light}
      position={[6, 5, 9]}
      intensity={1.35}
      castShadow
      shadow-mapSize={[SHADOW_MAP_SIZE, SHADOW_MAP_SIZE]}
      shadow-bias={-0.00015}
      // Offset by a fraction of a shadow texel in world units. A fixed
      // 3 mm offset leaves self-shadow stripes on warehouse-scale panels.
      shadow-normalBias={Math.max(0.003, 1.5 * frame.half / mapSize)}
      shadow-camera-near={0.1}
      shadow-camera-far={40}
    />
  );
}
