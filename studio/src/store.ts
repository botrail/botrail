import { create } from "zustand";
import type {
  BranchTakenMsg,
  CollisionPairMsg,
  ContactMsg,
  FlashMsg,
  PlantStatusMsg,
  FrameMsg,
  SceneryJointMsg,
  GroupMsg,
  ToolpathOverlayMsg,
  NcMachineMsg,
  NcProgramMsg,
  IkStatusMsg,
  IoFindingMsg,
  IoMap,
  IoPointMsg,
  MotionMsg,
  BomLineMsg,
  ObstacleMsg,
  PartTargetKind,
  PoseMsg,
  RobotDescMsg,
  CameraMsg,
  LidarMsg,
  DeviceMsg,
  ScenarioMsg,
  SensorMsg,
  SequenceMsg,
  ServerMessage,
  SignalDefMsg,
  WordDefMsg,
  AnalogMsg,
  SignalTrackMsg,
  WordTrackMsg,
  StepSpanMsg,
  TopologyMsg, RouteSupportMsg, RouteCandidate } from "./protocol";
import {
  samplePlayback,
  tracksFromTimeline,
  tracksFromTrajectory,
  type PlaybackSample,
  type PlaybackTracks,
} from "./playback";
import { appendTracks, forgetLive } from "./playback";
import { initialFollow, type Point } from "./follow";
import { applySample } from "./playbackRig";
import { hasTarget, indexBom, type BomIndex } from "./partIdentity";
import type { HoverTarget } from "./hoverChip";
import { cacheKey, hubUrl, parseManifest, type CatalogInfo } from "./catalogHub";
import { reconcileOverlays, setOverlay, type Overlays } from "./overlays";
import { selectionForTarget } from "./bomTable";
import type { BomTarget, ReadingsMsg, RouteFindingMsg, RouteMsg } from "./protocol";

/** What the studio knows of a catalog product beyond the wire: read from
 * the hub once per reference (the id at the revision the cell resolved),
 * kept for the session. */
export type CatalogEntry =
  | { status: "loading" }
  | { status: "ok"; info: CatalogInfo }
  | { status: "failed"; error: string };

/** The focus card's shape at the viewport's bottom-left, remembered. */
export type FocusCardMode = "chip" | "card";
const FOCUS_CARD_KEY = "botrail-studio.focus-card";

function initialFocusCard(): FocusCardMode {
  try {
    return localStorage.getItem(FOCUS_CARD_KEY) === "chip" ? "chip" : "card";
  } catch {
    return "card";
  }
}

/** The thing the launch link asks the view to stay on (`?follow=`). */
function launchFollow(): string | null {
  try {
    return initialFollow(window.location.search);
  } catch {
    return null;
  }
}

function persistFocusCard(mode: FocusCardMode): FocusCardMode {
  try {
    localStorage.setItem(FOCUS_CARD_KEY, mode);
  } catch {
    // Private-mode storage failures only cost persistence.
  }
  return mode;
}
import { attributionIssues } from "./sfc";
import * as THREE from "three";
import {
  aimSensorCamera,
  cameraRig,
  hideAids,
  readColor,
  readDepth,
  restoreAids,
} from "./three/cameraRig";

export type ConnectionStatus = "connecting" | "connected" | "disconnected";
export type GizmoMode = "translate" | "rotate";
export type SidebarTab = "layout" | "motion" | "sequence";

const TAB_KEY = "botrail-studio.tab";

function initialTab(): SidebarTab {
  try {
    const v = localStorage.getItem(TAB_KEY);
    if (v === "layout" || v === "motion" || v === "sequence") return v;
  } catch {
    // Private-mode storage failures only cost persistence.
  }
  return "layout";
}

function persistTab(tab: SidebarTab): SidebarTab {
  try {
    localStorage.setItem(TAB_KEY, tab);
  } catch {
    // Persistence only.
  }
  return tab;
}

const SFC_KEY = "botrail-studio.sfc";

function initialSfcOpen(): boolean {
  try {
    return localStorage.getItem(SFC_KEY) === "1";
  } catch {
    return false;
  }
}

function persistSfcOpen(open: boolean): boolean {
  try {
    localStorage.setItem(SFC_KEY, open ? "1" : "0");
  } catch {
    // Persistence only.
  }
  return open;
}

const IO_KEY = "botrail-studio.io";

function initialIoOpen(): boolean {
  try {
    return localStorage.getItem(IO_KEY) === "1";
  } catch {
    return false;
  }
}

function persistIoOpen(open: boolean): boolean {
  try {
    localStorage.setItem(IO_KEY, open ? "1" : "0");
  } catch {
    // Persistence only.
  }
  return open;
}

const TOPO_KEY = "botrail-studio.topo";

function initialTopoOpen(): boolean {
  try {
    return localStorage.getItem(TOPO_KEY) === "1";
  } catch {
    return false;
  }
}

function persistTopoOpen(open: boolean): boolean {
  try {
    localStorage.setItem(TOPO_KEY, open ? "1" : "0");
  } catch {
    // Persistence only.
  }
  return open;
}

const LD_KEY = "botrail-studio.ld";

function initialLdOpen(): boolean {
  try {
    return localStorage.getItem(LD_KEY) === "1";
  } catch {
    return false;
  }
}

function persistLdOpen(open: boolean): boolean {
  try {
    localStorage.setItem(LD_KEY, open ? "1" : "0");
  } catch {
    // Persistence only.
  }
  return open;
}

const ROUTING_KEY = "botrail-studio.routing";

function initialRoutingOpen(): boolean {
  try {
    return localStorage.getItem(ROUTING_KEY) === "1";
  } catch {
    return false;
  }
}

function persistRoutingOpen(open: boolean): boolean {
  try {
    localStorage.setItem(ROUTING_KEY, open ? "1" : "0");
  } catch {
    // Persistence only.
  }
  return open;
}

const NC_KEY = "botrail-studio.nc";

function initialNcOpen(): boolean {
  try {
    return localStorage.getItem(NC_KEY) === "1";
  } catch {
    return false;
  }
}

function persistNcOpen(open: boolean): boolean {
  try {
    localStorage.setItem(NC_KEY, open ? "1" : "0");
  } catch {
    // Persistence only.
  }
  return open;
}

const ROUTE_DESIGN_KEY = "botrail-studio.route-design-line";

function initialRouteDesignLine(): boolean {
  try {
    return localStorage.getItem(ROUTE_DESIGN_KEY) === "1";
  } catch {
    return false;
  }
}

function persistRouteDesignLine(on: boolean): boolean {
  try {
    localStorage.setItem(ROUTE_DESIGN_KEY, on ? "1" : "0");
  } catch {
    // Persistence only.
  }
  return on;
}

/** The 3D I/O tags: `auto` shows them once the cell has a wiring plan
 * (any bound point), `on` / `off` override. */
export type IoTagsMode = "auto" | "on" | "off";

const IO_TAGS_KEY = "botrail-studio.ioTags";

function initialIoTags(): IoTagsMode {
  try {
    const v = localStorage.getItem(IO_TAGS_KEY);
    return v === "on" || v === "off" ? v : "auto";
  } catch {
    return "auto";
  }
}

function persistIoTags(mode: IoTagsMode): IoTagsMode {
  try {
    localStorage.setItem(IO_TAGS_KEY, mode);
  } catch {
    // Persistence only.
  }
  return mode;
}

/** Whether the tags show under `mode` for these points. */
export function ioTagsShown(mode: IoTagsMode, points: { status: string }[]): boolean {
  return mode === "on" || (mode === "auto" && points.some((p) => p.status === "bound"));
}

const BOM_KEY = "botrail-studio.bom";

function initialBomOpen(): boolean {
  try {
    return localStorage.getItem(BOM_KEY) === "1";
  } catch {
    return false;
  }
}

function persistBomOpen(open: boolean): boolean {
  try {
    localStorage.setItem(BOM_KEY, open ? "1" : "0");
  } catch {
    // Persistence only.
  }
  return open;
}

/**
 * The SFC chart, the ladder, the I/O table, the topology and the bill
 * share the one panel over the viewport (they overlapped when several
 * were open, and none was readable), so at most one is open: opening one
 * closes the others, and the panel's tab strip switches (`overlays.ts`).
 * Older stored flags may say several were open — the newest feature wins.
 */
function initialOverlays(): Overlays {
  return reconcileOverlays({
    sfcOpen: initialSfcOpen(),
    ldOpen: initialLdOpen(),
    ioOpen: initialIoOpen(),
    topoOpen: initialTopoOpen(),
    bomOpen: initialBomOpen(),
    routingOpen: initialRoutingOpen(),
    ncOpen: initialNcOpen(),
  });
}

function persistOverlays(o: Overlays) {
  persistSfcOpen(o.sfcOpen);
  persistLdOpen(o.ldOpen);
  persistIoOpen(o.ioOpen);
  persistTopoOpen(o.topoOpen);
  persistBomOpen(o.bomOpen);
  persistRoutingOpen(o.routingOpen);
  persistNcOpen(o.ncOpen);
  return o;
}

/** The I/O map as the server sends it: the authored assignment layer,
 * the points derived from the sequences, the report, and the topology
 * graph. Re-sent in full whenever sequences, sensors, devices or the
 * layer itself change. */
export interface IoState {
  /** The authored layer, with every list present (the wire omits empty
   * ones) so selectors return stable references. */
  io: Required<IoMap>;
  points: IoPointMsg[];
  findings: IoFindingMsg[];
  topology: TopologyMsg;
}

function emptyIo(): IoState {
  return {
    io: { nodes: [], bindings: [], decls: [] },
    points: [],
    findings: [],
    topology: { nodes: [], edges: [] },
  };
}


/**
 * Selection steps for a viewport click on `name`, outermost first, ending
 * at the obstacle itself: `/World/Pedestal` then `/World/Pedestal/Column`.
 *
 * The stage root is skipped when every obstacle sits under it — selecting
 * "everything" is never what a click on one machine means. A scene with
 * several roots keeps them all, since there each root *is* a machine.
 */
export function drillChain(name: string, allNames: string[]): string[] {
  const parts = name.split("/").filter(Boolean);
  const chain: string[] = [];
  for (let i = 1; i < parts.length; i++) {
    const path = `/${parts.slice(0, i).join("/")}`;
    if (i === 1 && allNames.every((n) => n.startsWith(`${path}/`))) continue;
    chain.push(path);
  }
  chain.push(name);
  return chain;
}

/** What the viewport gizmo (or the Layout inspector) is currently editing. */
export type Selection =
  | { type: "tcp"; robot: string }
  | { type: "obstacle"; name: string }
  /** An imported subtree (`/World/Pedestal`), moved as one rigid body. */
  | { type: "group"; path: string }
  | { type: "robot"; robot: string }
  /** Fixtures have no gizmo; selecting one opens its form. */
  | { type: "sensor"; name: string }
  | { type: "device"; name: string }
  /** A camera; a world-mounted one gets a move gizmo. */
  | { type: "camera"; name: string }
  /** A LiDAR scanner; a world-mounted one gets a move gizmo. */
  | { type: "lidar"; name: string }
  /** An I/O node (controller / station); read-only details in Layout. */
  | { type: "io_node"; name: string }
  /** A route's way point (ROUTING › edit); a point gets a move gizmo. */
  | { type: "route_via"; route: string; index: number }
  /** A line of the bill with no scene object of its own — a tool welded
   * to an arm (`arm/tool`), the controller an arm needs
   * (`arm/controller`); no gizmo, its identity in Layout. */
  | { type: "line"; kind: PartTargetKind; name: string };

/** Per-robot UI state: the description plus the live server state. */
export interface RobotUiState {
  desc: RobotDescMsg;
  /** Joint position vector, indexed by q_index (length = robot DOF). */
  jointPositions: number[];
  /** World pose of the robot's root link. */
  basePose: PoseMsg;
  /** World pose per link, aligned with desc.links. */
  linkPoses: PoseMsg[];
  /** Outcome of the last server-side IK solve for this robot. */
  ikStatus: IkStatusMsg | null;
  /** Link the TCP gizmo is attached to. */
  tcpLink: string | null;
  /** The arm (planning group) the gizmo and panels drive; null on a
   * single-arm robot, which has nothing to choose. */
  selectedGroup: string | null;
}

/** Actuated joints (those with a q_index), in q_index order. */
function actuatedDof(desc: RobotDescMsg): number {
  return desc.joints.filter((j) => j.q_index !== null).length;
}

/** The arms of a robot, when it has several to tell apart; a single-arm
 * robot (one group over its whole DOF) gets no arm UI. */
export function robotArms(desc: RobotDescMsg): GroupMsg[] {
  return desc.groups.length > 1 ? desc.groups : [];
}

/** The tip link of `group`, or null when the robot has no such arm. */
export function groupTip(
  desc: RobotDescMsg,
  group: string | null,
): string | null {
  if (group === null) return null;
  return desc.groups.find((g) => g.name === group)?.tip_link ?? null;
}

/** The arm a freshly described robot starts on: the one it was on, else
 * its first. */
function initialGroup(
  desc: RobotDescMsg,
  previous: string | null,
): string | null {
  const arms = robotArms(desc);
  if (arms.length === 0) return null;
  return arms.some((g) => g.name === previous) ? previous : arms[0].name;
}

/** `r` switched to arm `group`, its gizmo at that arm's tip; unchanged
 * when the robot has no such arm or is on it already. */
function withGroup(r: RobotUiState, group: string): RobotUiState {
  if (r.selectedGroup === group) return r;
  if (!robotArms(r.desc).some((g) => g.name === group)) return r;
  return {
    ...r,
    selectedGroup: group,
    tcpLink: groupTip(r.desc, group) ?? r.tcpLink,
    ikStatus: null,
  };
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.min(Math.max(v, lo), hi);
}

/** The robot named `name`, or null. */
export function robotByName(
  robots: RobotUiState[],
  name: string | null,
): RobotUiState | null {
  if (name === null) return null;
  return robots.find((r) => r.desc.name === name) ?? null;
}

/** Names of `robot`'s links involved in at least one collision pair. */
export function collidingLinkNames(
  collisions: CollisionPairMsg[],
  robot: string,
): Set<string> {
  const set = new Set<string>();
  for (const pair of collisions) {
    for (const ref of [pair.a, pair.b]) {
      if (ref.kind === "link" && ref.robot === robot) set.add(ref.name);
    }
  }
  return set;
}

/** Names of obstacles involved in at least one collision pair. */
export function collidingObstacleNames(
  collisions: CollisionPairMsg[],
): Set<string> {
  const set = new Set<string>();
  for (const pair of collisions) {
    for (const ref of [pair.a, pair.b]) {
      if (ref.kind === "obstacle") set.add(ref.name);
    }
  }
  return set;
}

/** Robot-scoped selections (tcp, base) retarget on a robot switch;
 * object-scoped ones (obstacle, group, sensor, device) persist. */
function retargetSelection(sel: Selection, robot: string): Selection {
  if (sel.type === "tcp") return { type: "tcp", robot };
  if (sel.type === "robot") return { type: "robot", robot };
  return sel;
}

/** Whether the viewport shows the live head of a stream: the stream is
 * live, playing, and the playhead has reached its live part — where it
 * pins to the head. Only then may a hand take a body: what is drawn is
 * what the world is doing now. Paused, or reviewing the programs before
 * the live part, the picture is the past. */
export function followsLive(
  s: Pick<StudioState, "bakeStream" | "playing" | "playbackTime">,
): boolean {
  const from = s.bakeStream?.liveFrom;
  return from != null && s.playing && s.playbackTime >= from - 1e-6;
}

/** Seconds of a live stream the studio holds: the viewport draws the
 * head, so a moment's slack is all it needs (design-physics-pick.md §8). */
const LIVE_KEEP_SECONDS = 2;

/** Counts the playbacks started (see `playbackEpoch`). */
let playbackEpochs = 0;

/** Playback + first-sample overrides, spread into a store update. */
function startPlayback(tracks: PlaybackTracks) {
  const sample = samplePlayback(tracks, 0);
  playbackEpochs += 1;
  return {
    playback: tracks,
    playbackTime: 0,
    playing: true,
    playbackEpoch: playbackEpochs,
    overridePoses: sample.poses,
    overrideJoints: sample.joints,
    overrideBases: sample.bases,
    overrideVehiclePoses: sample.vehicles,
    overrideObstaclePoses: sample.objects,
    clothSamples: sample.cloths,
    ropeSamples: sample.ropes ?? null,
    stowedObstacles: sample.stowed,
  };
}

/** A bake as the studio asked for it — what the physics toggle re-sends
 * with the bit flipped (design-world-physics.md §3.6). */
export type BakeRequest =
  | {
      kind: "sequences";
      names: string[];
      scenario?: string;
      /** The bake's time cap (s). */
      cap: number;
      physics: boolean;
    }
  | {
      kind: "physics";
      /** Seconds of the world under gravity, no program. */
      duration: number;
      scenario?: string;
    };

export interface StudioState {
  /** Robot instances, in server (scene) order. */
  robots: RobotUiState[];
  /** Robot the panels operate on (instance name). */
  selectedRobot: string | null;
  connection: ConnectionStatus;
  gizmoMode: GizmoMode;
  /** Obstacles in the scene; re-sent in full by the server on every change. */
  obstacles: ObstacleMsg[];
  /** Named world frames (mount points); re-sent in full on every change. */
  frames: FrameMsg[];
  /** Doors, drawers and racks — scenery on a hinge or a slide; re-sent in
   * full whenever one is declared, removed or moved. */
  sceneryJoints: SceneryJointMsg[];
  /** Cable / tube routes resolved at the current poses; re-sent in full
   * whenever the plan or a resident they hang on changes. */
  routes: RouteMsg[];
  /** The ducts, clamps and carriers a way may pass (for the editor). */
  routeSupports: RouteSupportMsg[];
  /** The ways a route could take, per route, as the host last answered. */
  routeCandidates: Record<string, RouteCandidate[]>;
  /** The route lit in the viewport (a row picked in ROUTING or the tree). */
  routeFocus: string | null;
  /** ROUTING › design line: during a playback, draw the routes as designed
   * (thin, at the scene's pose) where a rope or the motion hides them. */
  routeDesignLine: boolean;
  /** Toolpath overlays (world-resolved polylines); re-sent in full on
   * every toolpath or part-frame change. */
  toolpaths: ToolpathOverlayMsg[];
  /** The machine tools' controls — axes and the tables an operator fills
   * in — and the part programs; re-sent in full on every change. */
  ncMachines: NcMachineMsg[];
  ncPrograms: NcProgramMsg[];
  /** Colliding pairs at the current configuration (empty when clear). */
  collisions: CollisionPairMsg[];
  /** Minimum robot-obstacle distance; null without obstacles. */
  minDistance: number | null;
  /** Which object the viewport gizmo edits; defaults to the first TCP. */
  selection: Selection;
  /** Which sidebar tab is up. */
  activeTab: SidebarTab;
  /** Motion the Motion tab edits; null adopts the selected robot's first
   * motion (or the conventional fresh name when it has none yet). */
  selectedMotion: string | null;
  /** "Upright" (a 30° cone) on the waypoints the panel or the headset adds. */
  motionUpright: boolean;
  /** Last playable result (plan/motion/sequence/recording tracks). */
  playback: PlaybackTracks | null;
  playbackTime: number;
  playing: boolean;
  /** Bumped whenever a new playback starts from the top (a bake, a
   * stream's first window, a recording): the driver's clock restarts
   * even when it was already playing the one before. */
  playbackEpoch: number;
  /** Playback rate multiplier (1, 2, 4, 8). */
  playbackSpeed: number;
  /** Restart from 0 when the end is reached. */
  playbackLoop: boolean;
  /** The thing the orbit view stays on — an obstacle's name or a robot's
   * — or `null`: the view moves as it moves (`FollowCamera`). */
  follow: string | null;
  /** Where the eye was last asked to stand from the followed thing
   * (`setFollow(name, offset)`), and a count of the askings: each puts
   * the view there once, and it is the viewer's again from then on. */
  followOffset: Point | null;
  followView: number;
  /** Robot name -> link poses shown instead of the live state (playback). */
  overridePoses: Record<string, PoseMsg[]> | null;
  /** Robot name -> joint-space playback override (USD robots, client FK). */
  overrideJoints: Record<string, number[]> | null;
  /** Robot name -> base pose during playback, for robots riding a vehicle.
   * Their base is not a scene constant, so the views cannot read it from
   * the description while a timeline plays. */
  overrideBases: Record<string, PoseMsg> | null;
  /** Vehicle name -> reference-frame pose during playback — what places
   * its mounted sensors while it drives. */
  overrideVehiclePoses: Record<string, PoseMsg> | null;
  /** Playback poses of attached objects, keyed by obstacle name. */
  overrideObstaclePoses: Record<string, PoseMsg> | null;
  /** Cloth name -> interpolated vertex positions during playback. */
  clothSamples: Record<string, Float32Array> | null;
  ropeSamples: Record<string, Float32Array> | null;
  /** Objects stowed at the current playback instant — waiting in a
   * magazine or off the line — and therefore not drawn. */
  stowedObstacles: Set<string>;
  /** All motions in the scene; re-sent in full by the server on every change. */
  motions: MotionMsg[];
  /** PLC-style sequences; re-sent in full by the server on every change. */
  sequences: SequenceMsg[];
  /** Declared internal signals. */
  signalDefs: SignalDefMsg[];
  /** Internal words (data registers) and analog inputs. */
  wordDefs: WordDefMsg[];
  analogs: AnalogMsg[];
  /** Pseudo-sensors; re-sent in full by the server on every change. */
  sensors: SensorMsg[];
  /** Weld-flash bindings (signal -> flash at a robot's TCP). */
  flashes: FlashMsg[];
  /** The live plant session streaming to this studio (`bt.vc.Session`),
   * or `null`: its hosts and links, pace, what is forced, broken on,
   * recorded — the dock's plant bar and the I/O table's force column. */
  plant: PlantStatusMsg | null;
  /** Auxiliary devices; re-sent in full by the server on every change. */
  devices: DeviceMsg[];
  /** Cameras; re-sent in full by the server on every change. */
  cameras: CameraMsg[];
  /** LiDAR scanners; re-sent in full by the server on every change. */
  lidars: LidarMsg[];
  /** Simulated-sweep overlays by scanner: flat world-frame xyz of the
   * last `scan_lidar` reply — a snapshot of the scene as it stood at
   * the request (the Scan button refreshes it). */
  scanClouds: Record<string, Float32Array>;
  /** The camera whose picture the PiP shows; `null` = PiP closed (and the
   * second render pass does not run at all). */
  pipCamera: string | null;
  /** What the PiP shows: the camera's picture, or its depth as a turbo
   * colormap (design/design-camera.md §12). */
  pipMode: "rgb" | "depth";
  /** A running camera video export; the exporter component owns the
   * canvas and the frame stepping while this is set. `viz` picks what
   * the video shows (the camera picture, or its depth colormap);
   * `depthData` additionally captures metric float32 depth per frame
   * and downloads it as a second file — the RGBD recording path
   * (design/design-camera.md §12.4 DEP2). */
  camExport: {
    camera: string;
    fps: number;
    viz: "rgb" | "depth";
    depthData: boolean;
    /** Film the 3D I/O tags too (a presentation clip, not what the
     * camera sees). */
    labels: boolean;
  } | null;
  /** Export progress in [0, 1] — separate from `camExport` so per-frame
   * updates don't remount the exporter. */
  camExportProgress: number;
  /** WebXR (`.internal/design-vr.md` §3.8): whether an immersive-vr session
   * can start here — probed before the canvas is created (xr/probe.ts) —
   * and whether one is presenting now, during which the camera pass, the
   * orbit controls, the PiP and the transform gizmos stand down. */
  xr: { supported: boolean; presenting: boolean };
  /** Scenarios (named initial-state deltas); re-sent in full on change. */
  scenarios: ScenarioMsg[];
  /** The bill of materials as the host derives it (`Scene::bom`): every
   * equipment line with the residents, groups and derived lines it stands
   * for; re-sent in full on change. Display only — the tree badges, the
   * focus chip — and never re-derived here. */
  bom: BomLineMsg[];
  /** `kind:name` → its line, rebuilt with each `bom` message. */
  bomIndex: BomIndex;
  /** Σ qty × attribute per numeric attribute key (`mass_kg`, ...). */
  bomTotals: Record<string, number>;
  /** The viewport body under the pointer — enter and leave only; the
   * hover chip follows the pointer imperatively. */
  hover: HoverTarget | null;
  /** The focus card at the viewport's bottom-left: the one-line chip, or
   * the card with the selection's identity (persisted). */
  focusCard: FocusCardMode;
  /** Bumped by `details ▸` on the focus card: Layout's PART section
   * opens and scrolls into view. */
  partReveal: number;
  /** The hub's manifests, by `cacheKey` of the catalog reference. */
  catalog: Record<string, CatalogEntry>;
  /** The I/O map (see `IoState`); re-sent in full on change. */
  io: IoState;
  /** The SFC chart overlay over the viewport (persisted). */
  sfcOpen: boolean;
  /** The SET/RST ladder overlay over the viewport (persisted). */
  ldOpen: boolean;
  /** The I/O table overlay over the viewport (persisted). */
  ioOpen: boolean;
  /** The topology diagram overlay over the viewport (persisted). */
  topoOpen: boolean;
  /** The bill of materials overlay over the viewport (persisted). */
  bomOpen: boolean;
  /** The cable list and route findings overlay over the viewport (persisted). */
  routingOpen: boolean;
  /** The machine tools' controls overlay over the viewport (persisted). */
  ncOpen: boolean;
  /** The point in focus across the studio — its label, which is its
   * lane's name when it has one: picked in the I/O table, the ladder,
   * the SFC chart or the topology diagram, lit in all of them, on the
   * dock and on its 3D tag. */
  highlightLane: string | null;
  /** The 3D I/O tags (persisted). */
  ioTags: IoTagsMode;
  /** True while a sequence rollout is in flight. */
  sequenceSimulating: boolean;
  /** The physics toggle: whether the next bake (and the one the toggle
   * re-sends) runs under the host's physics. */
  physicsOn: boolean;
  /** The last bake as it was requested — what the toggle sends again. */
  lastBake: BakeRequest | null;
  /** The request in flight, so a failure can be told apart by kind. */
  bakePending: BakeRequest | null;
  /** A streaming bake in progress — a physics bake on a host with a
   * thread: its programs (or the world under gravity), sent as the tracks
   * grow (`bake_chunk`) until the programs end or the toggle stops it.
   * `request` is what asked for it, the last bake once it is done. */
  bakeStream: {
    /** The id this studio started the stream under, echoed on its
     * chunks: the chunks of a stream it has moved on from are dropped.
     * `null` for a stream another studio started, taken up from its
     * chunks. */
    id: number | null;
    from: number;
    request: BakeRequest;
    /** From when the stream is live — paced to the clock and watched as
     * it runs, the world open to a hand: `0` for the world under
     * gravity, the programs' end for a physics run that goes on after
     * them, `null` while programs run. Once the playhead reaches it, it
     * pins to the head (see `followsLive`). */
    liveFrom: number | null;
  } | null;
  /** The hand on a body of the live physics stream: what the viewport is
   * dragging, for the line it draws (design-physics-pick.md). */
  drag: {
    name: string;
    local: [number, number, number];
    target: [number, number, number];
  } | null;
  /** The host's answer to the current grab: whether the body is held. */
  grab: { name: string; held: boolean } | null;
  sequenceError: string | null;
  /** The scenario the failed run was asked for (`sequenceError` set),
   * so the diagnosis can say which world did not complete. */
  sequenceErrorScenario: string | null;
  setDrag: (
    drag: {
      name: string;
      local: [number, number, number];
      target: [number, number, number];
    } | null,
  ) => void;
  /** Step bands, robot lanes + signal lanes of the last baked timeline. */
  timeline: {
    duration: number;
    stepSpans: StepSpanMsg[];
    /** What the routes' moving spans did over this cycle (bt.routing),
     * each finding with the time to seek to; empty without a replay. */
    routeFindings: RouteFindingMsg[];
    /** A controller's own I/O image read over this run (a replayed
     * machine log, a monitor) and where it parted from the model. */
    readings?: ReadingsMsg | null;
    /** Per-robot move intervals (motion/ramp bands), in scene order. */
    robots: { name: string; moves: StepSpanMsg[] }[];
    signals: SignalTrackMsg[];
    /** Word lanes — encoders, identification readers — sampled on change. */
    words: WordTrackMsg[];
    /** Which arm each branching step took (recordings have none). */
    branches: BranchTakenMsg[];
    /** Scenario the bake ran under; null = the unmodified scene. */
    scenario: string | null;
    /** Touch episodes of a physics bake (empty on a kinematic one) —
     * what the contact markers annotate during playback. */
    contacts: ContactMsg[];
    /** The engine this bake stepped under (`"rapier"`); null when
     * kinematic. */
    physics: string | null;
    /** Where the programs of a physics run ended when the world ran on
     * live after them: the cycle, the rest is the world under the hand. */
    cycleEnd?: number | null;
    /** `false` when the host keeps nothing of this bake to export — the
     * world streamed live with no program. Absent: kept. */
    kept?: boolean;
  } | null;
  /** The USD recording behind the current playback, when there is one. */
  recording: { source: string; mode: string; warnings: string[] } | null;
  recordingError: string | null;
  /** True while a motion plan request is in flight. */
  motionPlanning: boolean;
  motionError: string | null;
  /** Time at which each planned segment ends (playback boundary markers). */
  segmentEnds: number[];
  /** Timing of the last successful motion plan. */
  motionStats: { planningTimeMs: number } | null;
  /** A USD file dropped in wasm mode, rendered client-side as the stage. */
  droppedStage: { data: ArrayBuffer; name: string } | null;
  /** Obstacles hidden in the viewport (display only; collision unaffected). */
  hiddenObstacles: Set<string>;

  setConnection: (c: ConnectionStatus) => void;
  applyServerMessage: (msg: ServerMessage) => void;
  /** Optimistic local update of a single DOF on one robot. */
  setJointPosition: (robot: string, qIndex: number, value: number) => void;
  /** Reset a robot's DOFs to 0 (clamped into limits when present). */
  resetJoints: (robot: string) => void;
  setTcpLink: (robot: string, link: string) => void;
  /** Switch a dual-arm robot's gizmo and panels to one of its arms. */
  setSelectedGroup: (robot: string, group: string) => void;
  setGizmoMode: (mode: GizmoMode) => void;
  /** Focus a robot's TCP (also makes it the panel-selected robot). */
  selectTcp: (robot?: string) => void;
  selectObstacle: (name: string) => void;
  selectGroup: (path: string) => void;
  selectSensor: (name: string) => void;
  selectDevice: (name: string) => void;
  selectCamera: (name: string) => void;
  selectLidar: (name: string) => void;
  /** Drops a scanner's sweep overlay from the viewport. */
  clearScanCloud: (name: string) => void;
  setPipCamera: (name: string | null) => void;
  setPipMode: (mode: "rgb" | "depth") => void;
  /** Captures the named camera's metric depth image, synchronously:
   * view-space Z in meters, 0 = no return, row 0 = the top of the
   * picture, base64-encoded float32 (little endian), plus the
   * intrinsics' ingredients and the camera's world pose at capture time
   * (position + xyzw quaternion — the extrinsics a point-cloud
   * unprojection needs). `t` seeks the baked cycle to that time first
   * (through the deterministic driver path the video exporter uses) and
   * puts the display back at the playhead after; omitted, the scene is
   * captured as it stands. The automation handle (`__STUDIO__`) is the
   * intended caller (design/design-camera.md §12). */
  captureDepth: (
    camera: string,
    t?: number | null,
    rgb?: boolean,
  ) => {
    width: number;
    height: number;
    near: number;
    far: number;
    fov_deg: number;
    position: number[];
    quaternion: number[];
    data: string;
    /** With `rgb`: the same view's color image, base64 of w*h*3 bytes
     * (sRGB rows top-down) — depth and color share one seek and one
     * camera pose, so an RGBD pair never tears. */
    rgb?: string;
  };
  beginCamExport: (
    camera: string,
    fps: number,
    opts?: { viz?: "rgb" | "depth"; depthData?: boolean; labels?: boolean },
  ) => void;
  setCamExportProgress: (p: number) => void;
  endCamExport: () => void;
  setXrSupported: (supported: boolean) => void;
  setXrPresenting: (presenting: boolean) => void;
  selectIoNode: (name: string) => void;
  /** A derived line of the bill (`arm/tool`, `arm/controller`) from the
   * scene tree: no gizmo, its identity in Layout. */
  selectLine: (kind: PartTargetKind, name: string) => void;
  /** Motion-tab list click; an existing motion also retargets the robot
   * to its owner, so added waypoints always fit the motion's DOF. */
  selectMotion: (name: string) => void;
  setMotionUpright: (upright: boolean) => void;
  /** Viewport click: the machine first, a further click drills in. */
  selectFromViewport: (name: string) => void;
  /** Focus a robot's base for placement (also panel-selects it). */
  selectRobot: (robot: string) => void;
  /** Panel robot selector; retargets a robot-scoped gizmo selection. */
  setSelectedRobot: (robot: string) => void;
  setActiveTab: (tab: SidebarTab) => void;
  setHover: (hover: HoverTarget | null) => void;
  setFocusCard: (mode: FocusCardMode) => void;
  /** `details ▸`: raise Layout and open its PART section. */
  revealPart: () => void;
  /** Reads a product's manifest from the hub, once per reference; `force`
   * tries again after a failure. A local package has nothing to read. */
  loadCatalog: (ref: { id: string; revision?: string | null }, force?: boolean) => void;
  setSfcOpen: (open: boolean) => void;
  setLdOpen: (open: boolean) => void;
  setIoOpen: (open: boolean) => void;
  setTopoOpen: (open: boolean) => void;
  setBomOpen: (open: boolean) => void;
  setRoutingOpen: (open: boolean) => void;
  setNcOpen: (open: boolean) => void;
  setRouteFocus: (name: string | null) => void;
  setRouteDesignLine: (on: boolean) => void;
  /** A row of the bill: select what it stands for (as the tree would)
   * and raise Layout, so the PART card follows. */
  selectTarget: (target: BomTarget) => void;
  setHighlightLane: (lane: string | null) => void;
  setIoTags: (mode: IoTagsMode) => void;
  /**
   * Viewport pick: raise the tab holding the picked thing's tools
   * (robot → Motion, obstacle → Layout). The Sequence tab is sticky —
   * picking a part or an arm there is how grasp steps are authored, so
   * it must not lose its place.
   */
  focusTab: (target: "robot" | "obstacle") => void;
  beginSequenceSim: () => void;
  /** A bake request is on its way: the dock waits, and the request is
   * kept so the toggle can send it again. */
  beginBake: (req: BakeRequest) => void;
  setPhysicsOn: (on: boolean) => void;
  /** A streaming bake has been asked for under stream id `id`; its
   * first window starts playback. */
  beginBakeStream: (req: BakeRequest, id: number) => void;
  /** Drops the bake and its playback: the cell as authored. */
  clearBake: () => void;
  beginMotionPlanning: () => void;
  /** Scrub/advance playback; the sample becomes the display override. */
  setPlayback: (t: number, sample: PlaybackSample) => void;
  setPlaying: (playing: boolean) => void;
  /** Playhead only — the driver applies poses imperatively while playing
   * and syncs the full sample into state on pause/seek/end. */
  setPlaybackTime: (t: number) => void;
  /** Pauses and shows the baked cycle at `t` (clamped to the bake): the
   * playhead and the sample there. What a click on the timeline, the
   * sequence chart or the ladder does — and the one call a script makes
   * through `window.__STUDIO__` (setting `playbackTime` moves no pose). */
  seek: (t: number) => void;
  setPlaybackSpeed: (speed: number) => void;
  setPlaybackLoop: (loop: boolean) => void;
  /** Keeps the view on `name` (an obstacle or a robot) as it moves, or
   * lets go with `null`. With `offset` the eye is put that far from it
   * (world metres); without, it stays where it was from its target. */
  setFollow: (name: string | null, offset?: Point) => void;
  /** Ends playback and returns the display to the live state. */
  stopPlayback: () => void;
  setDroppedStage: (stage: { data: ArrayBuffer; name: string } | null) => void;
  toggleObstacleHidden: (name: string) => void;
}

export const useStudioStore = create<StudioState>((set, get) => ({
  robots: [],
  selectedRobot: null,
  connection: "connecting",
  gizmoMode: "translate",
  obstacles: [],
  frames: [],
  sceneryJoints: [],
  routes: [],
  routeSupports: [],
  routeCandidates: {},
  routeFocus: null,
  routeDesignLine: initialRouteDesignLine(),
  toolpaths: [],
  ncMachines: [],
  ncPrograms: [],
  collisions: [],
  minDistance: null,
  selection: { type: "tcp", robot: "" },
  activeTab: initialTab(),
  ...initialOverlays(),
  selectedMotion: null,
  motionUpright: false,
  playback: null,
  playbackTime: 0,
  playing: false,
  playbackEpoch: 0,
  playbackSpeed: 1,
  playbackLoop: false,
  follow: launchFollow(),
  followOffset: null,
  followView: 0,
  overridePoses: null,
  overrideJoints: null,
  overrideBases: null,
  overrideVehiclePoses: null,
  overrideObstaclePoses: null,
  clothSamples: null,
  ropeSamples: null,
  stowedObstacles: new Set<string>(),
  motions: [],
  sequences: [],
  signalDefs: [],
  wordDefs: [],
  analogs: [],
  sensors: [],
  flashes: [],
  plant: null,
  devices: [],
  cameras: [],
  lidars: [],
  scanClouds: {},
  pipCamera: null,
  pipMode: "rgb",
  camExport: null,
  camExportProgress: 0,
  xr: { supported: false, presenting: false },
  scenarios: [],
  bom: [],
  bomIndex: new Map(),
  bomTotals: {},
  hover: null,
  focusCard: initialFocusCard(),
  partReveal: 0,
  catalog: {},
  io: emptyIo(),
  highlightLane: null,
  ioTags: initialIoTags(),
  sequenceSimulating: false,
  physicsOn: false,
  lastBake: null,
  bakePending: null,
  bakeStream: null,
  drag: null,
  grab: null,
  sequenceError: null,
  sequenceErrorScenario: null,
  timeline: null,
  recording: null,
  recordingError: null,
  motionPlanning: false,
  motionError: null,
  segmentEnds: [],
  motionStats: null,
  droppedStage: null,
  hiddenObstacles: new Set(),

  setConnection: (c) => set({ connection: c }),

  applyServerMessage: (msg) => {
    if (msg.type === "scene_init") {
      set((s) => {
        // A re-handshake (e.g. a robot was added) keeps the user's TCP link
        // and selection for robots that survive by name.
        const prev = new Map(s.robots.map((r) => [r.desc.name, r]));
        const robots = msg.scene.robots.map((desc): RobotUiState => {
          const before = prev.get(desc.name);
          // A dual-arm robot starts on its first arm, the gizmo at that
          // arm's tip rather than at the robot's deepest leaf.
          const selectedGroup = initialGroup(
            desc,
            before?.selectedGroup ?? null,
          );
          return {
            desc,
            jointPositions: new Array(actuatedDof(desc)).fill(0),
            basePose: desc.base_pose,
            linkPoses: [],
            ikStatus: null,
            tcpLink:
              (before && JSON.stringify(before.desc) === JSON.stringify(desc) ? before.tcpLink : null) ??
              groupTip(desc, selectedGroup) ??
              desc.tcp_link,
            selectedGroup,
          };
        });
        const surviving =
          s.selectedRobot !== null &&
          robots.some((r) => r.desc.name === s.selectedRobot);
        const selected = surviving
          ? s.selectedRobot
          : (robots[0]?.desc.name ?? null);
        return {
          robots,
          selectedRobot: selected,
          obstacles: [],
          frames: [],
          sceneryJoints: [],
          routes: [],
          routeSupports: [],
          routeCandidates: {},
          routeFocus: null,
          toolpaths: [],
          ncMachines: [],
          ncPrograms: [],
          collisions: [],
          minDistance: null,
          selection: { type: "tcp", robot: selected ?? "" },
          selectedMotion: null,
          playback: null,
          playbackTime: 0,
          playing: false,
          overridePoses: null,
          overrideJoints: null,
          overrideBases: null,
          overrideVehiclePoses: null,
          overrideObstaclePoses: null,
          clothSamples: null,
          ropeSamples: null,
          stowedObstacles: new Set<string>(),
          motions: [],
          sequences: [],
          signalDefs: [],
          wordDefs: [],
          analogs: [],
          sensors: [],
          devices: [],
          cameras: [],
          lidars: [],
          pipCamera: null,
          pipMode: "rgb",
          camExport: null,
          camExportProgress: 0,
          scenarios: [],
          bom: [],
          bomIndex: new Map(),
          bomTotals: {},
          hover: null,
          io: emptyIo(),
          highlightLane: null,
          sequenceSimulating: false,
          sequenceError: null,
          sequenceErrorScenario: null,
          timeline: null,
          motionPlanning: false,
          motionError: null,
          segmentEnds: [],
          motionStats: null,
        };
      });
    } else if (msg.type === "obstacles") {
      set((s) => {
        // Drop the selection if the obstacle it pointed at is gone.
        const sel = s.selection;
        const gone =
          sel.type === "obstacle" &&
          !msg.obstacles.some((o) => o.name === sel.name);
        return {
          obstacles: msg.obstacles,
          selection: gone
            ? { type: "tcp", robot: s.selectedRobot ?? "" }
            : sel,
        };
      });
    } else if (msg.type === "plan_result") {
      // Python-side `plan_to_pose` against a live session broadcasts its
      // trajectory here; preview it. Failures surface on the caller's side
      // (an exception in the notebook), not in the studio.
      if (msg.ok && msg.trajectory) {
        set({
          ...startPlayback(tracksFromTrajectory(msg.robot, msg.trajectory)),
          segmentEnds: [],
          motionStats: null,
          motionError: null,
          timeline: null,
          recording: null,
        });
      }
    } else if (msg.type === "frames") {
      set({ frames: msg.frames });
    } else if (msg.type === "scenery_joints") {
      set({ sceneryJoints: msg.joints });
    } else if (msg.type === "routes") {
      set((s) => ({
        routes: msg.routes,
        routeSupports: msg.supports ?? [],
        // A new resolution: the ways on offer were for the old one.
        routeCandidates: {},
        routeFocus: s.routeFocus && msg.routes.some((r) => r.name === s.routeFocus) ? s.routeFocus : null,
        selection:
          s.selection.type === "route_via" &&
          !msg.routes.some((r) => r.name === (s.selection as { route: string }).route && r.via.length > (s.selection as { index: number }).index)
            ? { type: "tcp", robot: "" }
            : s.selection,
      }));
    } else if (msg.type === "route_candidates") {
      set((s) => ({ routeCandidates: { ...s.routeCandidates, [msg.route]: msg.candidates } }));
    } else if (msg.type === "toolpaths") {
      set({ toolpaths: msg.toolpaths });
    } else if (msg.type === "nc") {
      set({ ncMachines: msg.machines, ncPrograms: msg.programs });
    } else if (msg.type === "motions") {
      set((s) => {
        // A motion that was listed and no longer is was deleted: forget the
        // pick, or the panel offers the dead name as a new motion. (A fresh
        // name — picked, not created yet — was never listed, and stays.)
        const gone =
          s.selectedMotion !== null &&
          s.motions.some((m) => m.name === s.selectedMotion) &&
          !msg.motions.some((m) => m.name === s.selectedMotion);
        return gone
          ? { motions: msg.motions, selectedMotion: null }
          : { motions: msg.motions };
      });
    } else if (msg.type === "sequences") {
      set({
        sequences: msg.sequences,
        signalDefs: msg.signals,
        wordDefs: msg.words ?? [],
        analogs: msg.analogs ?? [],
      });
    } else if (msg.type === "sensors") {
      set((s) => {
        const sel = s.selection;
        const gone =
          sel.type === "sensor" && !msg.sensors.some((x) => x.name === sel.name);
        return {
          sensors: msg.sensors,
          selection: gone
            ? { type: "tcp", robot: s.selectedRobot ?? "" }
            : sel,
        };
      });
    } else if (msg.type === "effects") {
      set({ flashes: msg.flashes });
    } else if (msg.type === "plant") {
      set({ plant: msg.status ?? null });
    } else if (msg.type === "devices") {
      set((s) => {
        const sel = s.selection;
        const gone =
          sel.type === "device" && !msg.devices.some((x) => x.name === sel.name);
        return {
          devices: msg.devices,
          selection: gone
            ? { type: "tcp", robot: s.selectedRobot ?? "" }
            : sel,
        };
      });
    } else if (msg.type === "cameras") {
      set((s) => {
        const sel = s.selection;
        const gone =
          sel.type === "camera" && !msg.cameras.some((x) => x.name === sel.name);
        const pipGone =
          s.pipCamera !== null &&
          !msg.cameras.some((x) => x.name === s.pipCamera);
        return {
          cameras: msg.cameras,
          selection: gone
            ? { type: "tcp", robot: s.selectedRobot ?? "" }
            : sel,
          pipCamera: pipGone ? null : s.pipCamera,
        };
      });
    } else if (msg.type === "lidars") {
      set((s) => {
        const sel = s.selection;
        const gone =
          sel.type === "lidar" && !msg.lidars.some((x) => x.name === sel.name);
        // A removed scanner takes its sweep overlay with it.
        const scanClouds = Object.fromEntries(
          Object.entries(s.scanClouds).filter(([name]) =>
            msg.lidars.some((x) => x.name === name),
          ),
        );
        return {
          lidars: msg.lidars,
          scanClouds,
          selection: gone
            ? { type: "tcp", robot: s.selectedRobot ?? "" }
            : sel,
        };
      });
    } else if (msg.type === "scan_result") {
      if (msg.ok) {
        const flat = new Float32Array(msg.points.length * 3);
        msg.points.forEach((p, i) => flat.set(p, i * 3));
        set((s) => ({ scanClouds: { ...s.scanClouds, [msg.lidar]: flat } }));
      } else {
        console.warn(`scan_lidar ${msg.lidar}: ${msg.error}`);
      }
    } else if (msg.type === "scenarios") {
      set({ scenarios: msg.scenarios });
    } else if (msg.type === "bom") {
      set((s) => {
        const sel = s.selection;
        // A selected derived line the bill no longer has (the tool came
        // off, a cabinet was declared for the arm) falls back to the TCP.
        const gone =
          sel.type === "line" && !hasTarget(msg.lines, sel.kind, sel.name);
        return {
          bom: msg.lines,
          bomIndex: indexBom(msg.lines),
          bomTotals: msg.totals,
          selection: gone
            ? { type: "tcp", robot: s.selectedRobot ?? "" }
            : sel,
        };
      });
    } else if (msg.type === "io") {
      set((s) => {
        const sel = s.selection;
        const gone =
          sel.type === "io_node" &&
          !(msg.io.nodes ?? []).some((n) => n.name === sel.name);
        return {
          io: {
            io: {
              nodes: msg.io.nodes ?? [],
              bindings: msg.io.bindings ?? [],
              decls: msg.io.decls ?? [],
            },
            points: msg.points,
            findings: msg.findings,
            topology: msg.topology,
          },
          selection: gone
            ? { type: "tcp", robot: s.selectedRobot ?? "" }
            : sel,
        };
      });
    } else if (msg.type === "sequence_result") {
      if (msg.ok && msg.timeline) {
        // The SFC chart's flatten mirror must agree with the rollout's —
        // any drift shows up on the first bake, as warnings, not as a
        // silently wrong chart (see sfc.ts).
        for (const issue of attributionIssues(get().sequences, {
          stepSpans: msg.timeline.step_spans,
          branches: msg.timeline.branches,
        })) {
          console.warn(`sfc chart: ${issue}`);
        }
        // The baked cycle plays through the shared playback machinery;
        // step ends double as the seek-bar tick marks.
        const tl = msg.timeline;
        set((s) => ({
          sequenceSimulating: false,
          sequenceError: null,
          sequenceErrorScenario: null,
          lastBake: s.bakePending ?? s.lastBake,
          bakePending: null,
          timeline: {
            duration: tl.duration,
            stepSpans: tl.step_spans,
            routeFindings: tl.route_findings ?? [],
            readings: tl.readings ?? null,
            robots: tl.robots.map((r) => ({
              name: r.name,
              moves: r.moves,
            })),
            signals: tl.signals,
            words: tl.words ?? [],
            branches: tl.branches,
            scenario: msg.scenario ?? null,
            contacts: tl.contacts ?? [],
            physics: tl.physics ?? null,
          },
          segmentEnds: tl.step_spans.map((s) => s.end),
          ...startPlayback(tracksFromTimeline(tl)),
          motionStats: null,
          motionError: null,
          recording: null,
        }));
      } else {
        // The failure of a stream this studio has moved on from is not
        // news: the stream it runs now is still running.
        const current = get().bakeStream;
        if (msg.stream != null && current?.id != null && current.id !== msg.stream) return;
        // The last good bake stays on the dock; the diagnosis (a stall
        // under a fault scenario names the step and the forced point)
        // is shown beside it, not as a broken screen. A refused physics
        // bake (a host without an engine) puts the toggle back.
        set((s) => {
          const pending = s.bakePending ?? s.bakeStream?.request ?? null;
          const wasPhysics =
            pending?.kind === "physics" ||
            (pending?.kind === "sequences" && pending.physics);
          // A stream that failed (a program still waiting at its cap)
          // has already landed its last chunk under the toggle: only a
          // refused physics bake puts the toggle back.
          const refused = (msg.error ?? "").includes("not available");
          return {
            sequenceSimulating: false,
            sequenceError: msg.error ?? "simulation failed",
            sequenceErrorScenario: msg.scenario ?? null,
            bakePending: null,
            bakeStream: null,
            drag: null,
            grab: null,
            physicsOn: wasPhysics && refused ? false : s.physicsOn,
          };
        });
      }
    } else if (msg.type === "grab") {
      set({ grab: { name: msg.name, held: msg.held } });
    } else if (msg.type === "bake_chunk") {
      // A streaming bake: the first window starts playback from the top,
      // every later one grows the tracks under the playhead. The step
      // bands, branches and signal lanes come whole each time (an open
      // step's band grows with the clock), the touches by window. `done`
      // closes the stream and the request becomes the last bake (the host
      // retains the bake too).
      const chunk = msg.timeline;
      set((s) => {
        const stream = s.bakeStream;
        const id = msg.stream ?? null;
        // A chunk of a stream this studio has moved on from — the one a
        // new bake stopped, its closing chunk included — is not ours.
        if (stream && stream.id !== null && id !== null && stream.id !== id) return s;
        const fresh = msg.from === 0 || !s.playback || !stream;
        const tracks = appendTracks(fresh ? null : s.playback, chunk, msg.from);
        const before = fresh ? null : s.timeline;
        // The live part keeps no past (design-physics-pick.md §8): the
        // last moments stay for the viewport, the final frame once the
        // stream ends — to see it again is to run it again.
        const liveFrom = msg.live_from ?? null;
        const keepFrom = msg.done ? chunk.duration : chunk.duration - LIVE_KEEP_SECONDS;
        if (liveFrom !== null) forgetLive(tracks, liveFrom, keepFrom);
        const touches = chunk.contacts?.length
          ? [...(before?.contacts ?? []), ...chunk.contacts]
          : (before?.contacts ?? []);
        const request: BakeRequest = stream?.request ?? {
          kind: "physics",
          duration: chunk.duration,
          scenario: before?.scenario ?? undefined,
        };
        const scenario = request.scenario ?? null;
        return {
          ...(fresh ? startPlayback(tracks) : { playback: tracks }),
          timeline: {
            duration: chunk.duration,
            stepSpans: chunk.step_spans,
            routeFindings: [],
            robots: chunk.robots.map((r) => ({ name: r.name, moves: r.moves })),
            signals: chunk.signals,
            words: chunk.words ?? [],
            branches: chunk.branches,
            scenario,
            // Touches come by the window they began in: most windows bring
            // none. Those of the live part go with its past.
            contacts:
              liveFrom === null
                ? touches
                : touches.filter((c) => c.start <= liveFrom || c.end >= keepFrom),
            physics: chunk.physics ?? null,
            cycleEnd: liveFrom ? liveFrom : null,
            // The world with no program is watched, not kept: the host
            // retains nothing of it to export.
            kept: request.kind !== "physics",
          },
          segmentEnds: chunk.step_spans.map((span) => span.end),
          sequenceError: null,
          sequenceErrorScenario: null,
          bakeStream: msg.done
            ? null
            : {
                id: stream?.id ?? id,
                from: chunk.duration,
                request,
                liveFrom,
              },
          drag: msg.done ? null : s.drag,
          grab: msg.done ? null : s.grab,
          lastBake: msg.done
            ? request.kind === "physics"
              ? { ...request, duration: chunk.duration }
              : request
            : s.lastBake,
          motionStats: null,
          motionError: null,
          recording: null,
        };
      });
    } else if (msg.type === "recording_result") {
      if (msg.ok && msg.timeline) {
        // A baked USD recording (Isaac capture or botrail export) plays
        // through the shared playback machinery. Joint-state recordings
        // carry joint_positions; transform recordings carry link_poses,
        // which USD robots apply via setLinkTransforms (baked mode).
        set({
          recording: {
            source: msg.source,
            mode: msg.mode ?? "",
            warnings: msg.warnings,
          },
          recordingError: null,
          timeline: {
            duration: msg.timeline.duration,
            stepSpans: msg.timeline.step_spans,
            routeFindings: msg.timeline.route_findings ?? [],
            readings: msg.timeline.readings ?? null,
            robots: msg.timeline.robots.map((r) => ({
              name: r.name,
              moves: r.moves,
            })),
            signals: msg.timeline.signals,
            words: msg.timeline.words ?? [],
            branches: msg.timeline.branches,
            scenario: null,
            contacts: msg.timeline.contacts ?? [],
            physics: null,
          },
          segmentEnds: [],
          ...startPlayback(tracksFromTimeline(msg.timeline)),
          motionStats: null,
          motionError: null,
        });
      } else {
        set({
          recording: null,
          recordingError: msg.error ?? "recording import failed",
        });
      }
    } else if (msg.type === "usd_document") {
      // The baked layer arrives as text; hand it straight to the browser
      // as a file download. Warnings and refusals surface on the
      // sequence-error line — that is where the export button lives.
      if (msg.ok && msg.text) {
        const blob = new Blob([msg.text], { type: "text/plain" });
        const url = URL.createObjectURL(blob);
        const a = document.createElement("a");
        a.href = url;
        a.download = msg.name || "cell.usda";
        a.click();
        URL.revokeObjectURL(url);
        set({
          sequenceError:
            msg.warnings.length > 0 ? msg.warnings.join("\n") : null,
        });
      } else {
        set({ sequenceError: msg.error ?? "usd export failed" });
      }
    } else if (msg.type === "motion_result") {
      if (msg.ok && msg.trajectory) {
        // Auto-start the preview through the shared playback state.
        set({
          motionPlanning: false,
          motionError: null,
          motionStats: { planningTimeMs: msg.planning_time_ms ?? 0 },
          segmentEnds: msg.segment_ends,
          ...startPlayback(tracksFromTrajectory(msg.robot, msg.trajectory)),
          timeline: null,
          recording: null,
        });
      } else {
        set({
          motionPlanning: false,
          motionError: msg.error ?? "planning failed",
        });
      }
    } else if (msg.type === "state") {
      set((s) => ({
        robots: s.robots.map((r) => {
          const st = msg.robots.find((x) => x.name === r.desc.name);
          return st
            ? {
                ...r,
                jointPositions: st.joint_positions,
                basePose: st.base_pose,
                linkPoses: st.link_poses,
                ikStatus: st.ik_status,
                // The solve names the arm it spent; the chips follow it
                // when the picked link belongs to the other arm.
                selectedGroup: st.ik_status?.group ?? r.selectedGroup,
              }
            : r;
        }),
        collisions: msg.collisions,
        minDistance: msg.min_distance,
      }));
    }
    // Message types this build doesn't know (a newer server) fall through
    // untouched — a stale bundle must degrade, not crash to a black screen.
  },

  setJointPosition: (robot, qIndex, value) =>
    set((s) => ({
      robots: s.robots.map((r) => {
        if (r.desc.name !== robot) return r;
        const next = r.jointPositions.slice();
        next[qIndex] = value;
        return { ...r, jointPositions: next };
      }),
    })),

  resetJoints: (robot) =>
    set((s) => ({
      robots: s.robots.map((r) => {
        if (r.desc.name !== robot) return r;
        const next = r.jointPositions.slice();
        for (const j of r.desc.joints) {
          if (j.q_index === null) continue;
          next[j.q_index] = j.limits ? clamp(0, j.limits[0], j.limits[1]) : 0;
        }
        return { ...r, jointPositions: next };
      }),
    })),

  setTcpLink: (robot, link) =>
    set((s) => ({
      robots: s.robots.map((r) => {
        if (r.desc.name !== robot) return r;
        // Picking an arm's tip picks the arm.
        const arm = robotArms(r.desc).find((g) => g.tip_link === link);
        return {
          ...r,
          tcpLink: link,
          ikStatus: null,
          selectedGroup: arm?.name ?? r.selectedGroup,
        };
      }),
    })),
  setSelectedGroup: (robot, group) =>
    set((s) => ({
      robots: s.robots.map((r) =>
        r.desc.name === robot ? withGroup(r, group) : r,
      ),
      // A motion of the other arm stops being the edit target; the arm's
      // own first motion (or a fresh name) takes over in the panel.
      selectedMotion:
        s.selectedMotion !== null &&
        s.motions.some(
          (m) =>
            m.name === s.selectedMotion &&
            ((m.robot ?? s.robots[0]?.desc.name) !== robot ||
              (m.group ?? group) === group),
        )
          ? s.selectedMotion
          : null,
    })),
  setGizmoMode: (mode) => set({ gizmoMode: mode }),
  selectTcp: (robot) =>
    set((s) => {
      const name = robot ?? s.selectedRobot ?? s.robots[0]?.desc.name ?? "";
      return { selection: { type: "tcp", robot: name }, selectedRobot: name };
    }),
  selectObstacle: (name) => set({ selection: { type: "obstacle", name } }),
  selectGroup: (path) => set({ selection: { type: "group", path } }),
  selectSensor: (name) => set({ selection: { type: "sensor", name } }),
  selectDevice: (name) => set({ selection: { type: "device", name } }),
  // Selecting a camera also opens its picture — "what does it see" is why
  // one gets selected.
  selectCamera: (name) =>
    set({ selection: { type: "camera", name }, pipCamera: name }),
  selectLidar: (name) => set({ selection: { type: "lidar", name } }),
  clearScanCloud: (name) =>
    set((s) => {
      const { [name]: _, ...rest } = s.scanClouds;
      return { scanClouds: rest };
    }),
  setPipCamera: (name) => set({ pipCamera: name }),
  setPipMode: (mode) => set({ pipMode: mode }),
  captureDepth: (camera, t, rgb) => {
    const s = get();
    if (s.camExport)
      throw new Error("depth capture: a video export owns the canvas");
    if (s.xr.presenting)
      throw new Error("depth capture: a VR session owns the renderer");
    const msg = s.cameras.find((c) => c.name === camera);
    if (!msg) throw new Error(`depth capture: no camera named "${camera}"`);
    const ctx = cameraRig.ctx;
    const node = cameraRig.nodes.get(camera);
    if (!ctx || !node)
      throw new Error("depth capture: the viewport is not ready");
    // A seek walks the baked tracks through the driver's imperative path
    // (applySample — the same route the video exporter takes), so the
    // camera node itself is already moved when it is aimed below.
    let restore: (() => void) | null = null;
    if (t != null) {
      const tracks = s.playback;
      if (!tracks)
        throw new Error(
          "depth capture: t given but no baked cycle — simulate first",
        );
      applySample(
        samplePlayback(tracks, Math.min(Math.max(t, 0), tracks.duration)),
      );
      restore = () =>
        applySample(samplePlayback(tracks, get().playbackTime));
    }
    const cam = new THREE.PerspectiveCamera();
    aimSensorCamera(cam, msg, node);
    const saved = hideAids();
    let depth: Float32Array;
    let color: Uint8Array | null = null;
    try {
      depth = readDepth(
        ctx.gl,
        ctx.scene,
        cam,
        msg.resolution[0],
        msg.resolution[1],
      );
      // Color inside the same seek/hide window: an RGBD pair from one
      // instant and one pose, never torn.
      if (rgb) {
        color = readColor(
          ctx.gl,
          ctx.scene,
          cam,
          msg.resolution[0],
          msg.resolution[1],
        );
      }
    } finally {
      restoreAids(saved);
      restore?.();
    }
    const b64 = (bytes: Uint8Array) => {
      let bin = "";
      for (let i = 0; i < bytes.length; i += 0x8000) {
        bin += String.fromCharCode(...bytes.subarray(i, i + 0x8000));
      }
      return btoa(bin);
    };
    return {
      width: msg.resolution[0],
      height: msg.resolution[1],
      near: msg.near,
      far: msg.far,
      fov_deg: msg.fov_deg,
      position: [cam.position.x, cam.position.y, cam.position.z],
      quaternion: [
        cam.quaternion.x,
        cam.quaternion.y,
        cam.quaternion.z,
        cam.quaternion.w,
      ],
      data: b64(new Uint8Array(depth.buffer)),
      ...(color ? { rgb: b64(color) } : {}),
    };
  },
  // Deterministic seek export: playback is paused for the duration; the
  // exporter steps the clock itself (design/design-camera.md 判断 8).
  beginCamExport: (camera, fps, opts) =>
    set({
      camExport: {
        camera,
        fps,
        viz: opts?.viz ?? "rgb",
        depthData: opts?.depthData ?? false,
        labels: opts?.labels ?? false,
      },
      camExportProgress: 0,
      playing: false,
    }),
  setCamExportProgress: (p) => set({ camExportProgress: p }),
  endCamExport: () => set({ camExport: null, camExportProgress: 0 }),
  setXrSupported: (supported) =>
    set((s) => ({ xr: { ...s.xr, supported } })),
  setXrPresenting: (presenting) =>
    set((s) => (s.xr.presenting === presenting ? {} : { xr: { ...s.xr, presenting } })),
  selectIoNode: (name) => set({ selection: { type: "io_node", name } }),
  selectLine: (kind, name) => set({ selection: { type: "line", kind, name } }),
  selectMotion: (name) =>
    set((s) => {
      const motion = s.motions.find((m) => m.name === name);
      const owner = motion
        ? (motion.robot ?? s.robots[0]?.desc.name ?? null)
        : null;
      // A motion of one arm brings that arm's gizmo along.
      const group = motion?.group ?? null;
      const robots =
        owner !== null && group !== null
          ? s.robots.map((r) =>
              r.desc.name === owner ? withGroup(r, group) : r,
            )
          : s.robots;
      if (owner === null || owner === s.selectedRobot) {
        return { selectedMotion: name, robots };
      }
      return {
        selectedMotion: name,
        robots,
        selectedRobot: owner,
        selection: retargetSelection(s.selection, owner),
      };
    }),
  selectFromViewport: (name) => {
    const { obstacles, selection } = get();
    const chain = drillChain(
      name,
      obstacles.map((o: ObstacleMsg) => o.name),
    );
    // Already somewhere in this obstacle's chain? Step one level in.
    // Anything else — empty space, another machine — starts over at the top.
    const current =
      selection.type === "group"
        ? selection.path
        : selection.type === "obstacle" && selection.name === name
          ? name
          : null;
    const at = current === null ? -1 : chain.indexOf(current);
    const next = chain[Math.min(at + 1, chain.length - 1)];
    set({
      selection:
        next === name
          ? { type: "obstacle", name }
          : { type: "group", path: next },
    });
    get().focusTab("obstacle");
  },
  selectRobot: (robot) =>
    set({ selection: { type: "robot", robot }, selectedRobot: robot }),
  setSelectedRobot: (robot) =>
    set((s) => ({
      selectedRobot: robot,
      selection: retargetSelection(s.selection, robot),
      // A motion follows its owner; anything else (another robot's motion,
      // a not-yet-created name) falls back to the new robot's own.
      selectedMotion:
        s.selectedMotion !== null &&
        s.motions.some(
          (m) =>
            m.name === s.selectedMotion &&
            (m.robot ?? s.robots[0]?.desc.name) === robot,
        )
          ? s.selectedMotion
          : null,
    })),
  setActiveTab: (tab) => set({ activeTab: persistTab(tab) }),
  setMotionUpright: (motionUpright) => set({ motionUpright }),
  setHover: (hover) => set({ hover }),
  setFocusCard: (mode) => set({ focusCard: persistFocusCard(mode) }),
  revealPart: () =>
    set((s) => ({ activeTab: persistTab("layout"), partReveal: s.partReveal + 1 })),
  loadCatalog: (ref, force = false) => {
    const url = hubUrl(ref.id, ref.revision, "manifest.json");
    if (!url) return;
    const key = cacheKey(ref);
    if (!force && get().catalog[key]) return;
    const put = (entry: CatalogEntry) =>
      set((s) => ({ catalog: { ...s.catalog, [key]: entry } }));
    put({ status: "loading" });
    fetch(url)
      .then(async (res) => {
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        return (await res.json()) as unknown;
      })
      .then((json) => put({ status: "ok", info: parseManifest(json, ref) }))
      .catch((e: unknown) => put({ status: "failed", error: String(e) }));
  },
  setSfcOpen: (open) => set((s) => persistOverlays(setOverlay(s, "sfc", open))),
  setLdOpen: (open) => set((s) => persistOverlays(setOverlay(s, "ld", open))),
  setIoOpen: (open) => set((s) => persistOverlays(setOverlay(s, "io", open))),
  setTopoOpen: (open) => set((s) => persistOverlays(setOverlay(s, "topo", open))),
  setBomOpen: (open) => set((s) => persistOverlays(setOverlay(s, "bom", open))),
  setRoutingOpen: (open) => set((s) => persistOverlays(setOverlay(s, "routing", open))),
  setNcOpen: (open) => set((s) => persistOverlays(setOverlay(s, "nc", open))),
  setRouteFocus: (name) => set({ routeFocus: name }),
  setRouteDesignLine: (on) => set({ routeDesignLine: persistRouteDesignLine(on) }),
  selectTarget: (target) => {
    const s = get();
    const declared = new Set(s.io.io.nodes.map((n) => n.name));
    const sel = selectionForTarget(target, declared);
    if (sel.type === "tcp") s.selectTcp(sel.robot);
    else if (sel.type === "camera") s.selectCamera(sel.name);
    else set({ selection: sel });
    // The bill is a Layout thing: the PART card follows the row.
    s.focusTab("obstacle");
  },
  setHighlightLane: (lane) => set({ highlightLane: lane }),
  setIoTags: (mode) => set({ ioTags: persistIoTags(mode) }),
  focusTab: (target) =>
    set((s) =>
      s.activeTab === "sequence"
        ? {}
        : { activeTab: persistTab(target === "robot" ? "motion" : "layout") },
    ),

  beginSequenceSim: () =>
    set({ sequenceSimulating: true, sequenceError: null, sequenceErrorScenario: null }),
  beginBake: (req) =>
    set({
      sequenceSimulating: true,
      sequenceError: null,
      sequenceErrorScenario: null,
      bakePending: req,
    }),
  setPhysicsOn: (on) => set({ physicsOn: on }),
  setDrag: (drag) => set(drag ? { drag } : { drag: null, grab: null }),
  beginBakeStream: (req, id) =>
    set({
      // The world under gravity is paced to the clock and watched live;
      // a program bake runs as fast as it can and is played back, and
      // goes live when its programs end (the host says when).
      bakeStream: { id, from: 0, request: req, liveFrom: req.kind === "physics" ? 0 : null },
      drag: null,
      grab: null,
      sequenceError: null,
      sequenceErrorScenario: null,
    }),
  clearBake: () =>
    set({
      timeline: null,
      lastBake: null,
      bakePending: null,
      bakeStream: null,
      drag: null,
      grab: null,
      sequenceError: null,
      sequenceErrorScenario: null,
      segmentEnds: [],
      playback: null,
      playing: false,
      playbackTime: 0,
      overridePoses: null,
      overrideJoints: null,
      overrideBases: null,
      overrideVehiclePoses: null,
      overrideObstaclePoses: null,
      clothSamples: null,
      ropeSamples: null,
      stowedObstacles: new Set<string>(),
    }),
  beginMotionPlanning: () => set({ motionPlanning: true, motionError: null }),

  setPlayback: (t, sample) =>
    set({
      playbackTime: t,
      overridePoses: sample.poses,
      overrideJoints: sample.joints,
      overrideBases: sample.bases,
      overrideVehiclePoses: sample.vehicles,
      overrideObstaclePoses: sample.objects,
      clothSamples: sample.cloths,
      ropeSamples: sample.ropes ?? null,
      stowedObstacles: sample.stowed,
    }),
  setPlaying: (playing) => set({ playing }),
  setPlaybackTime: (t) => set({ playbackTime: t }),
  seek: (t) => {
    const tracks = get().playback;
    if (!tracks) return;
    const at = Math.min(Math.max(t, 0), tracks.duration);
    set({ playing: false });
    const sample = samplePlayback(tracks, at);
    get().setPlayback(at, sample);
    // The driver moves the objects behind React's back: a seek to a
    // moment React last rendered — the top, after playing from it — is no
    // change to React, and would leave them where the driver did.
    applySample(sample);
  },
  setPlaybackSpeed: (speed) => set({ playbackSpeed: speed }),
  setPlaybackLoop: (loop) => set({ playbackLoop: loop }),
  setFollow: (name, offset) =>
    set((s) =>
      offset
        ? { follow: name, followOffset: offset, followView: s.followView + 1 }
        : { follow: name },
    ),
  stopPlayback: () =>
    set({
      playing: false,
      overridePoses: null,
      overrideJoints: null,
      overrideBases: null,
      overrideVehiclePoses: null,
      overrideObstaclePoses: null,
      clothSamples: null,
      ropeSamples: null,
    }),
  setDroppedStage: (stage) => set({ droppedStage: stage }),
  toggleObstacleHidden: (name) =>
    set((s) => {
      const next = new Set(s.hiddenObstacles);
      if (next.has(name)) {
        next.delete(name);
      } else {
        next.add(name);
      }
      return { hiddenObstacles: next };
    }),
}));
