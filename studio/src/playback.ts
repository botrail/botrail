// Pure helpers for trajectory playback interpolation.
//
// Playback is normalized into `PlaybackTracks` — per-robot trajectories on
// one clock plus world-pose object tracks — whatever produced it (a plan
// preview, a motion, a sequence timeline, a USD recording). Sampling yields
// the per-robot display overrides the viewport applies.

import type {
  ObjectTrackMsg,
  ClothTrackMsg,
  RopeTrack,
  PoseMsg,
  TimelineMsg,
  TrajectoryMsg,
  VehicleTrackMsg,
} from "./protocol";

/** Per-robot trajectories on a single clock. */
export interface PlaybackTracks {
  duration: number;
  /** One track per moving robot; robots not listed stay at their live state.
   *  `base` is present only for a robot riding a vehicle, sampled on the
   *  trajectory's own times. */
  robots: { name: string; trajectory: TrajectoryMsg; base?: PoseMsg[] }[];
  /** World-pose tracks of moving scene objects, sampled on `times`. */
  objects: { times: number[]; tracks: ObjectTrackMsg[] } | null;
  /** Vehicle reference-frame tracks — what places mounted sensors. */
  vehicles: { times: number[]; tracks: VehicleTrackMsg[] } | null;
  /** Simulated cloth tracks, each on its own sample times. */
  cloths: ClothTrackMsg[] | null;
  ropes?: RopeTrack[] | null;
}

/** Display overrides at one playback instant. */
export interface PlaybackSample {
  /** Robot name -> world pose per link (legacy link-visual robots). */
  poses: Record<string, PoseMsg[]> | null;
  /** Robot name -> joint values (USD robots, client-side FK). */
  joints: Record<string, number[]> | null;
  /** Obstacle name -> world pose (attached objects riding along). */
  objects: Record<string, PoseMsg> | null;
  /** Objects stowed at this instant; not drawn. */
  stowed: Set<string>;
  /** Robot name -> base pose, for robots riding a vehicle. */
  bases: Record<string, PoseMsg> | null;
  /** Vehicle name -> reference-frame pose (places mounted sensors). */
  vehicles: Record<string, PoseMsg> | null;
  /** Cloth name -> interpolated vertex positions (x, y, z per vertex). */
  cloths: Record<string, Float32Array> | null;
  /** Cloth name -> the vertices a gripper holds. */
  clothHeld: Record<string, number[]> | null;
  ropes?: Record<string, Float32Array> | null;
  ropeHeld?: Record<string, number[]> | null;
  ropeBodies?: Record<string, PoseMsg[]> | null;
}

/** Tracks for a single-robot result trajectory (plan / motion preview). */
export function tracksFromTrajectory(
  robot: string,
  traj: TrajectoryMsg,
): PlaybackTracks {
  return {
    duration: traj.duration,
    robots: [{ name: robot, trajectory: traj }],
    objects:
      traj.object_tracks && traj.object_tracks.length > 0
        ? { times: traj.times, tracks: traj.object_tracks }
        : null,
    vehicles: null,
    cloths: null,
    ropes: null,
  };
}

/** The shared sample grid of a timeline's tracks. Robot trajectories carry
 * it explicitly; a robot-less cell (an AGV loop, a conveyor line) ships
 * only per-sample poses, so the clock is rebuilt from the duration and the
 * densest track — the same uniform grid the server sampled on. */
function timelineTimes(timeline: TimelineMsg): number[] {
  const fromRobot = timeline.robots[0]?.trajectory.times;
  if (fromRobot && fromRobot.length > 0) return fromRobot;
  const n = Math.max(
    0,
    ...timeline.objects.map((o) => o.poses.length),
    ...(timeline.vehicles ?? []).map((v) => v.poses.length),
  );
  if (n <= 1) return [0];
  return Array.from({ length: n }, (_, k) => (k / (n - 1)) * timeline.duration);
}

/** Tracks for a baked timeline (sequence rollout / USD recording). */
export function tracksFromTimeline(timeline: TimelineMsg): PlaybackTracks {
  const times = timelineTimes(timeline);
  return {
    duration: timeline.duration,
    robots: timeline.robots.map((r) => ({
      name: r.name,
      trajectory: r.trajectory,
      base: r.base && r.base.length > 0 ? r.base : undefined,
    })),
    objects:
      timeline.objects.length > 0
        ? {
            times,
            tracks: timeline.objects,
          }
        : null,
    vehicles:
      timeline.vehicles && timeline.vehicles.length > 0
        ? {
            times,
            tracks: timeline.vehicles,
          }
        : null,
    cloths: clothTracks(timeline.cloths, timeline.duration),
    ropes: timeline.ropes?.length ? timeline.ropes : null,
  };
}

/** Cloth tracks with a usable clock: one that arrives without sample
 * times gets an even spread over the cycle. */
function clothTracks(
  cloths: ClothTrackMsg[] | undefined,
  duration: number,
): ClothTrackMsg[] | null {
  if (!cloths || cloths.length === 0) return null;
  return cloths.map((c) => {
    if (c.times && c.times.length === c.points.length) return c;
    const last = Math.max(c.points.length - 1, 1);
    return { ...c, times: c.points.map((_, k) => (duration * k) / last) };
  });
}

/** The vertices a gripper holds at `t`: those of the sample at or before
 * it. */
export function clothHeldAt(track: Pick<ClothTrackMsg, "times" | "held">, t: number): number[] {
  const held = track.held;
  if (!held || held.length === 0 || held.length !== track.times.length) return [];
  return held[bracket(track.times, t)[0]] ?? [];
}

/** The 30 Hz lattice a streamed window was sampled on: the `n` points
 * after `from` (the server's `timeline_window_msg`). */
function windowTimes(from: number, n: number): number[] {
  const first = Math.floor((from + 1e-9) * 30) + 1;
  return Array.from({ length: n }, (_, k) => (first + k) / 30);
}

/** `poses` stretched to `n` samples: a one-pose (constant) track repeats,
 * a full track passes through. */
function expandPoses(poses: PoseMsg[], n: number): PoseMsg[] {
  if (poses.length === n) return poses;
  if (poses.length === 1) return Array.from({ length: n }, () => poses[0]);
  return poses;
}

/** `flags` (empty = all visible) stretched to `n` samples. */
function expandFlags(flags: boolean[] | null | undefined, n: number): boolean[] {
  if (!flags || flags.length === 0) return Array.from({ length: n }, () => true);
  return flags;
}

/** Tracks built by `appendTracks`: theirs to grow in place. */
const streamTracks = new WeakSet<PlaybackTracks>();

/** Appends `items` to `target` in place and returns it. */
function pushAll<T>(target: T[], items: readonly T[]): T[] {
  for (const item of items) target.push(item);
  return target;
}

/** The tracks so far plus a streamed window (`bake_chunk`): every
 * array grows by the window's samples, on the shared lattice. A track the
 * window brings for the first time stood still until now, so it is padded
 * back to the start with its first pose. `prev` null starts the tracks
 * from the window. Tracks this function built grow in place — a long
 * stream appends each window at the window's cost, not the recording's —
 * under a new wrapper, so the store sees the change; any other `prev` is
 * copied first. */
export function appendTracks(
  prev: PlaybackTracks | null,
  chunk: TimelineMsg,
  from: number,
): PlaybackTracks {
  const n = Math.max(
    chunk.robots[0]?.trajectory.times.length ?? 0,
    ...chunk.objects.map((o) => o.poses.length),
    ...(chunk.vehicles ?? []).map((v) => v.poses.length),
  );
  const times = chunk.robots[0]?.trajectory.times.length
    ? chunk.robots[0].trajectory.times
    : windowTimes(from, n);
  const own = prev !== null && streamTracks.has(prev);
  const grow = <T>(before: T[] | null | undefined, now: readonly T[]): T[] =>
    own && before ? pushAll(before, now) : [...(before ?? []), ...now];
  const prevTimes =
    prev?.robots[0]?.trajectory.times ?? prev?.objects?.times ?? prev?.vehicles?.times ?? [];
  const m = prevTimes.length;
  // One lattice for every track: the robots', the objects' and the
  // vehicles' `times` are this same array.
  const allTimes = grow(prevTimes, times);

  const robots = chunk.robots.map((r) => {
    const before = prev?.robots.find((p) => p.name === r.name);
    const traj = r.trajectory;
    const old = before?.trajectory;
    const linkPoses =
      old?.link_poses && traj.link_poses
        ? grow(old.link_poses, traj.link_poses)
        : traj.link_poses && !old
          ? traj.link_poses
          : old?.link_poses ?? traj.link_poses;
    const base = r.base && r.base.length > 0 ? grow(before?.base, r.base) : before?.base;
    return {
      name: r.name,
      trajectory: {
        duration: chunk.duration,
        times: allTimes,
        joint_positions: grow(old?.joint_positions, traj.joint_positions),
        link_poses: linkPoses,
        object_tracks: null,
      },
      base: base && base.length > 0 ? base : undefined,
    };
  });

  const extend = <T extends { name: string; poses: PoseMsg[]; visible?: boolean[] | null }>(
    prevTracks: T[] | undefined,
    tracks: T[],
    withVisible: boolean,
  ): T[] => {
    const earlier = new Map((prevTracks ?? []).map((t) => [t.name, t]));
    return tracks.map((track) => {
      const before = earlier.get(track.name);
      const now = expandPoses(track.poses, n);
      const poses =
        before && before.poses.length === m
          ? grow(before.poses, now)
          : [
              ...(before ? expandPoses(before.poses, m) : Array.from({ length: m }, () => now[0])),
              ...now,
            ];
      const grown = { ...track, poses };
      if (withVisible) {
        const flagsBefore = before?.visible ?? [];
        const flagsNow = track.visible ?? [];
        grown.visible =
          flagsBefore.length === 0 && flagsNow.length === 0
            ? []
            : flagsBefore.length === m
              ? grow(flagsBefore, expandFlags(flagsNow, n))
              : [...expandFlags(flagsBefore, m), ...expandFlags(flagsNow, n)];
      }
      return grown;
    });
  };

  const objects = extend(prev?.objects?.tracks, chunk.objects, true);
  const vehicles = extend(prev?.vehicles?.tracks, chunk.vehicles ?? [], false);
  // Cloth tracks keep their own clocks: a window's samples follow the
  // ones already there, and a track the window does not mention stays.
  const windowCloths = new Map(
    (clothTracks(chunk.cloths, chunk.duration) ?? []).map((c) => [c.name, c]),
  );
  const heldPer = (c: ClothTrackMsg): number[][] =>
    c.held && c.held.length === c.points.length ? c.held : c.points.map(() => []);
  const cloths = (prev?.cloths ?? []).map((before) => {
    const now = windowCloths.get(before.name);
    if (!now) return before;
    windowCloths.delete(before.name);
    const held = before.held?.length || now.held?.length ? [...heldPer(before), ...heldPer(now)] : [];
    return {
      ...now,
      times: [...before.times, ...now.times],
      points: [...before.points, ...now.points],
      held,
    };
  });
  cloths.push(...windowCloths.values());
  const tracks: PlaybackTracks = {
    duration: chunk.duration,
    robots,
    objects: objects.length > 0 ? { times: allTimes, tracks: objects } : null,
    vehicles: vehicles.length > 0 ? { times: allTimes, tracks: vehicles } : null,
    cloths: cloths.length > 0 ? cloths : null,
    ropes: mergeRopes(prev?.ropes, chunk.ropes),
  };
  streamTracks.add(tracks);
  return tracks;
}

/** The first index of `times` (sorted) at or after `t`. */
function firstFrom(times: number[], t: number): number {
  let lo = 0;
  let hi = times.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (times[mid] < t) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

/** A live stream keeps no past (design-physics-pick.md §8): drops, in
 * place, every sample after `liveFrom` and before `keepFrom` from every
 * array of `tracks` — the programs' part before the live part stays, and
 * so does what the viewport draws now: the last sample is never dropped,
 * however late `keepFrom` (a stream's end falls between lattice points).
 * For the tracks a stream built (`appendTracks`), which share one
 * lattice. Returns whether anything was dropped. */
export function forgetLive(tracks: PlaybackTracks, liveFrom: number, keepFrom: number): boolean {
  const times =
    tracks.robots[0]?.trajectory.times ?? tracks.objects?.times ?? tracks.vehicles?.times;
  if (!times) return false;
  const first = firstFrom(times, liveFrom + 1e-9);
  const count = Math.min(firstFrom(times, keepFrom - 1e-9), times.length - 1) - first;
  if (count <= 0) return false;
  // Every per-sample array once (the lattice is shared by all tracks).
  const arrays = new Set<unknown[]>();
  const add = (a: unknown[] | null | undefined) => {
    if (a && a.length === times.length) arrays.add(a);
  };
  for (const r of tracks.robots) {
    add(r.trajectory.times);
    add(r.trajectory.joint_positions);
    add(r.trajectory.link_poses);
    add(r.base);
  }
  if (tracks.objects) {
    add(tracks.objects.times);
    for (const o of tracks.objects.tracks) {
      add(o.poses);
      add(o.visible);
    }
  }
  if (tracks.vehicles) {
    add(tracks.vehicles.times);
    for (const v of tracks.vehicles.tracks) add(v.poses);
  }
  if (tracks.cloths) {
    // Cloth has its own clock: the same stretch of time goes from it,
    // its last sample never.
    const t0 = times[first];
    const t1 = times[first + count - 1];
    for (const c of tracks.cloths) {
      const keep = c.times.map((t, k) => k === c.times.length - 1 || t < t0 - 1e-9 || t > t1 + 1e-9);
      if (keep.every(Boolean)) continue;
      const pick = <T>(a: T[]): T[] => a.filter((_, k) => keep[k]);
      if (c.held && c.held.length === c.times.length) c.held = pick(c.held);
      c.points = pick(c.points);
      c.times = pick(c.times);
    }
  }
  for (const a of arrays) a.splice(first, count);
  return true;
}

/** Every robot's override + object poses at time `t` (clamped). */
export function samplePlayback(
  tracks: PlaybackTracks,
  t: number,
): PlaybackSample {
  let poses: Record<string, PoseMsg[]> | null = null;
  let joints: Record<string, number[]> | null = null;
  let bases: Record<string, PoseMsg> | null = null;
  for (const { name, trajectory, base } of tracks.robots) {
    if (base && base.length > 0) {
      (bases ??= {})[name] = samplePose(trajectory.times, base, t);
    }
    // Transform recordings carry link poses without joint samples. Leave
    // their joint override unset; the recorded world poses drive playback.
    if (trajectory.joint_positions.length > 0) {
      (joints ??= {})[name] = sampleJoints(trajectory, t);
    }
    if (trajectory.link_poses) {
      (poses ??= {})[name] = samplePoses(
        { ...trajectory, link_poses: trajectory.link_poses },
        t,
      );
    }
  }
  let vehicles: Record<string, PoseMsg> | null = null;
  if (tracks.vehicles) {
    for (const { name, poses: vposes } of tracks.vehicles.tracks) {
      // A one-pose track is constant (the collapsed form off the wire).
      (vehicles ??= {})[name] =
        vposes.length === 1
          ? vposes[0]
          : samplePose(tracks.vehicles.times, vposes, t);
    }
  }
  return {
    poses,
    joints,
    bases,
    vehicles,
    objects: sampleObjectPoses(tracks.objects, t),
    stowed: sampleStowedObjects(tracks.objects, t),
    cloths: sampleCloths(tracks.cloths, t),
    ropes: sampleCloths(tracks.ropes ?? null, t),
    ropeHeld: tracks.ropes ? Object.fromEntries(tracks.ropes.map((r) => [r.name, clothHeldAt(r, t)])) : null,
    ropeBodies: tracks.ropes ? Object.fromEntries(tracks.ropes.map((r) => [r.name, r.connectors.map((c) => samplePose(r.times, c.poses, t))])) : null,
    clothHeld: tracks.cloths
      ? Object.fromEntries(tracks.cloths.map((c) => [c.name, clothHeldAt(c, t)]))
      : null,
  };
}

/** Every cloth's vertices at time `t`, linearly blended between the two
 * samples of its own clock around it (a one-sample track is constant). */
function sampleCloths(
  cloths: { name: string; times: number[]; points: number[][][] }[] | null,
  t: number,
): Record<string, Float32Array> | null {
  if (!cloths) return null;
  const out: Record<string, Float32Array> = {};
  for (const track of cloths) {
    const frames = track.points;
    if (frames.length === 0) continue;
    const [i, j, u] =
      frames.length === 1 ? [0, 0, 0] : bracket(track.times, t);
    const a = frames[Math.min(i, frames.length - 1)];
    const b = frames[Math.min(j, frames.length - 1)] ?? a;
    const positions = new Float32Array(a.length * 3);
    for (let k = 0; k < a.length; k++) {
      const p = a[k];
      const q = b[k] ?? p;
      positions[3 * k] = lerp(p[0], q[0], u);
      positions[3 * k + 1] = lerp(p[1], q[1], u);
      positions[3 * k + 2] = lerp(p[2], q[2], u);
    }
    out[track.name] = positions;
  }
  return out;
}

/** One sample of a rope (or cloth) track at `t`, interpolated the way
 * `sampleCloths` interpolates the whole: where a finding read off the
 * rope is as the cycle plays. */
export function sampleRopePoint(
  track: { times: number[]; points: number[][][] },
  t: number,
  index: number,
): [number, number, number] | null {
  const frames = track.points;
  if (frames.length === 0) return null;
  const [i, j, u] = frames.length === 1 ? [0, 0, 0] : bracket(track.times, t);
  const a = frames[Math.min(i, frames.length - 1)]?.[index];
  const b = frames[Math.min(j, frames.length - 1)]?.[index] ?? a;
  if (!a || !b) return null;
  return [lerp(a[0], b[0], u), lerp(a[1], b[1], u), lerp(a[2], b[2], u)];
}

/** One interpolated pose from a pose track sampled on `times`. */
function samplePose(times: number[], poses: PoseMsg[], t: number): PoseMsg {
  const [i, j, u] = bracket(times, t);
  const a = poses[i];
  const b = poses[j] ?? a;
  return {
    position: [
      lerp(a.position[0], b.position[0], u),
      lerp(a.position[1], b.position[1], u),
      lerp(a.position[2], b.position[2], u),
    ],
    quaternion: nlerpQuat(a.quaternion, b.quaternion, u),
  };
}

function lerp(a: number, b: number, u: number): number {
  return a + (b - a) * u;
}

/** Normalized linear quaternion interpolation (shortest arc). */
function nlerpQuat(
  a: [number, number, number, number],
  b: [number, number, number, number],
  u: number,
): [number, number, number, number] {
  const dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  const sign = dot < 0 ? -1 : 1;
  const q: [number, number, number, number] = [
    lerp(a[0], sign * b[0], u),
    lerp(a[1], sign * b[1], u),
    lerp(a[2], sign * b[2], u),
    lerp(a[3], sign * b[3], u),
  ];
  const norm = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm];
}

/** Index pair + blend factor around time `t` (clamped). */
export function bracket(times: number[], t: number): [number, number, number] {
  const last = times.length - 1;
  if (t <= times[0]) return [0, 0, 0];
  if (t >= times[last]) return [last, last, 0];
  let lo = 0;
  let hi = last;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (times[mid] <= t) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return [lo, hi, (t - times[lo]) / (times[hi] - times[lo])];
}

function lerpPose(a: PoseMsg, b: PoseMsg, u: number): PoseMsg {
  return {
    position: [
      lerp(a.position[0], b.position[0], u),
      lerp(a.position[1], b.position[1], u),
      lerp(a.position[2], b.position[2], u),
    ],
    quaternion: nlerpQuat(a.quaternion, b.quaternion, u),
  };
}

/** The last of the rising `values` that is not after `k` (-1: none). */
function lastAtOrBefore(values: number[], k: number): number {
  let lo = 0;
  let hi = values.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (values[mid] <= k) lo = mid + 1;
    else hi = mid;
  }
  return lo - 1;
}

/** A track's pose at sample `k` of the playback grid: its own sample, or
 * — a sparse track (`at`) — the last one it lists up to there: nothing
 * moved in between, or the object was not drawn. */
export function trackPoseAt(track: ObjectTrackMsg, k: number): PoseMsg {
  const at = track.at ?? [];
  if (at.length === 0) return track.poses[k];
  return track.poses[Math.max(lastAtOrBefore(at, k), 0)];
}

/** Whether a track's object is drawn at sample `k`: the per-sample flags,
 * or — a sparse track — the stretches it is shown for. */
export function trackShownAt(track: ObjectTrackMsg, k: number): boolean {
  const shown = track.shown ?? [];
  if (shown.length > 0) return shown.some(([first, last]) => first <= k && k <= last);
  const flags = track.visible ?? [];
  return flags.length === 0 || flags[k];
}

/**
 * World poses of moving objects at time `t`, keyed by obstacle name.
 * `null` when there are no object tracks.
 */
export function sampleObjectPoses(
  objects: PlaybackTracks["objects"],
  t: number,
): Record<string, PoseMsg> | null {
  if (!objects || objects.tracks.length === 0 || objects.times.length === 0) {
    return null;
  }
  const [lo, hi, u] = bracket(objects.times, t);
  const out: Record<string, PoseMsg> = {};
  for (const track of objects.tracks) {
    // A single-pose track is a constant: the object never moves, its
    // whole animation is whether it is drawn (a carve stage).
    if (track.poses.length === 1) {
      out[track.name] = track.poses[0];
      continue;
    }
    // An object is drawn where it is, never part-way to where it waits
    // unseen. Between a sample at which it is drawn and one at which it is
    // stowed the pose is the drawn sample's: a stage of a part being cut
    // on a moving table hands over to the next in place, instead of
    // setting off for its rest for the frames in between.
    const drawnLo = trackShownAt(track, lo);
    out[track.name] =
      drawnLo === trackShownAt(track, hi)
        ? lerpPose(trackPoseAt(track, lo), trackPoseAt(track, hi), u)
        : trackPoseAt(track, drawnLo ? lo : hi);
  }
  return out;
}

/**
 * Objects that are stowed at time `t` — waiting in a magazine or taken off
 * the line — and so should not be drawn. A track with no `visible` flags
 * (and, sparse, no `shown` stretches) is on the line throughout, which is
 * every track a cell without magazines produces.
 */
export function sampleStowedObjects(
  objects: PlaybackTracks["objects"],
  t: number,
): Set<string> {
  const stowed = new Set<string>();
  if (!objects || objects.times.length === 0) return stowed;
  const [lo, , ] = bracket(objects.times, t);
  for (const track of objects.tracks) {
    if (!trackShownAt(track, lo)) stowed.add(track.name);
  }
  return stowed;
}

/** Joint positions at time `t`, linearly interpolated. */
export function sampleJoints(traj: TrajectoryMsg, t: number): number[] {
  const [lo, hi, u] = bracket(traj.times, t);
  return traj.joint_positions[lo].map((a, i) =>
    lerp(a, traj.joint_positions[hi][i], u),
  );
}

/**
 * Link poses at time `t`, interpolated between the trajectory's ~30Hz
 * samples (linear positions, nlerp orientations). `t` is clamped. Only
 * valid for trajectories that carry precomputed poses (legacy robots).
 */
export function samplePoses(
  traj: TrajectoryMsg & { link_poses: PoseMsg[][] },
  t: number,
): PoseMsg[] {
  const [lo, hi, u] = bracket(traj.times, t);
  return traj.link_poses[lo].map((pa, link) =>
    lerpPose(pa, traj.link_poses[hi][link], u),
  );
}

/** Reconcile overlapping window predecessors on each rope's own clock. */
function mergeRopes(before: RopeTrack[] | null | undefined, window: RopeTrack[] | undefined): RopeTrack[] | null {
  const tracks = new Map((before ?? []).map((r) => [r.name, r]));
  for (const r of window ?? []) {
    const old = tracks.get(r.name);
    if (!old || !r.times.length) { tracks.set(r.name, r); continue; }
    const cut = old.times.findIndex((t) => t >= r.times[0]);
    const n = cut < 0 ? old.times.length : cut;
    tracks.set(r.name, { ...r, times: [...old.times.slice(0,n), ...r.times],
      points: [...old.points.slice(0,n), ...r.points], held: [...old.held.slice(0,n), ...r.held],
      connectors: r.connectors.map((c,i) => ({ ...c, poses: [...(old.connectors[i]?.poses.slice(0,n) ?? []), ...c.poses] })) });
  }
  return tracks.size ? [...tracks.values()] : null;
}
