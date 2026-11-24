// Following: the orbit view stays on one thing as it goes through the
// cell — a part from the die to the dock. Where that thing is comes from
// what moves it: the playback's tracks while a cycle is shown (an object
// a display stands in for is not drawn itself, and still has its track),
// the scene otherwise.

import type { PlaybackTracks } from "./playback";
import type { PoseMsg } from "./protocol";
import { bracket, trackPoseAt, trackShownAt } from "./playback.ts";

export type Point = [number, number, number];

/** `?follow=<name>` on the launch link: the thing to stay on (an
 * obstacle's name or a robot's), `null` without one. */
export function initialFollow(search: string): string | null {
  const name = new URLSearchParams(search).get("follow");
  return name && name.trim() ? name : null;
}

function mix(a: Point, b: Point, u: number): Point {
  return [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u];
}

/**
 * Where the playback has `name` at time `t`:
 *
 * - an object: on its track — `null` while it is stowed (waiting in a
 *   feeder, taken off the line: nowhere to look);
 * - a robot: its first link, or the base it rides for one drawn from its
 *   joints;
 * - `undefined` when the playback does not move it: it stands where the
 *   scene has it.
 */
export function trackedPosition(
  tracks: PlaybackTracks,
  name: string,
  t: number,
): Point | null | undefined {
  const objects = tracks.objects;
  const track = objects?.tracks.find((o) => o.name === name);
  if (objects && track && objects.times.length > 0) {
    const [lo, hi, u] = bracket(objects.times, t);
    if (!trackShownAt(track, lo)) return null;
    if (track.poses.length === 1) return track.poses[0].position;
    // Drawn where it is, never part-way to where it waits unseen (the
    // sampler's own rule).
    return trackShownAt(track, hi)
      ? mix(trackPoseAt(track, lo).position, trackPoseAt(track, hi).position, u)
      : trackPoseAt(track, lo).position;
  }
  const robot = tracks.robots.find((r) => r.name === name);
  if (robot) {
    const { times, link_poses } = robot.trajectory;
    const [lo, hi, u] = bracket(times, t);
    if (link_poses && link_poses.length > 0 && link_poses[lo].length > 0) {
      return mix(link_poses[lo][0].position, link_poses[hi][0].position, u);
    }
    if (robot.base && robot.base.length > 0) {
      return mix(robot.base[lo].position, (robot.base[hi] ?? robot.base[lo]).position, u);
    }
  }
  return undefined;
}

/** Where the followed thing is: on the playback's tracks when one is
 * shown and moves it, else where the scene has it — `null` when it is
 * nowhere (stowed, or no such thing). */
export function followedPosition(
  state: {
    playback: PlaybackTracks | null;
    obstacles: { name: string; pose: PoseMsg }[];
    robots: { desc: { name: string }; basePose?: PoseMsg | null }[];
  },
  name: string,
  t: number,
): Point | null {
  if (state.playback) {
    const tracked = trackedPosition(state.playback, name, t);
    if (tracked !== undefined) return tracked;
  }
  const obstacle = state.obstacles.find((o) => o.name === name);
  if (obstacle) return obstacle.pose.position;
  const robot = state.robots.find((r) => r.desc.name === name);
  return robot?.basePose?.position ?? null;
}

/** What of a selection can be followed: an obstacle by its name, a robot
 * (its base, or through its TCP's selection) by its own. */
export function followable(
  selection:
    | { type: "obstacle"; name: string }
    | { type: "robot" | "tcp"; robot: string }
    | { type: string },
): string | null {
  if (selection.type === "obstacle") return (selection as { name: string }).name || null;
  if (selection.type === "robot" || selection.type === "tcp") {
    return (selection as { robot: string }).robot || null;
  }
  return null;
}
