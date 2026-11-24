import assert from "node:assert/strict";
import { test } from "node:test";
import { followable, followedPosition, initialFollow, trackedPosition } from "../src/follow.ts";

const pose = (x, y, z) => ({ position: [x, y, z], quaternion: [0, 0, 0, 1] });
const times = [0, 1, 2, 3, 4];

/** A part that rides from x = 0 to x = 4, one that a feeder holds back
 * until sample 2, a fixture that never moves, and an arm. */
const tracks = {
  duration: 4,
  robots: [
    {
      name: "arm",
      trajectory: {
        duration: 4, times, joint_positions: times.map((t) => [t]),
        link_poses: times.map((t) => [pose(1, t, 0.5), pose(1, t, 1.0)]),
      },
    },
    {
      // Drawn from its joints (no link poses): it is where its base rides.
      name: "rider",
      trajectory: { duration: 4, times, joint_positions: times.map(() => [0]), link_poses: null },
      base: times.map((t) => pose(t, 5, 0)),
    },
  ],
  objects: {
    times,
    tracks: [
      { name: "part", poses: times.map((t) => pose(t, 0, 1)) },
      // Sparse: the samples that say something, and the stretch it is drawn for.
      { name: "fed", poses: [pose(9, 9, -1), pose(2, 2, 1), pose(4, 2, 1)], at: [0, 2, 4], shown: [[2, 4]] },
      { name: "fixture", poses: [pose(7, 7, 0)] },
    ],
  },
  vehicles: null,
  cloths: null,
};

test("a launch link may say what to stay on", () => {
  assert.equal(initialFollow("?view=1,2,3,4,5,6&follow=part%2F4124"), "part/4124");
  assert.equal(initialFollow("?follow="), null);
  assert.equal(initialFollow(""), null);
});

test("an object is where its track has it, between samples too", () => {
  assert.deepEqual(trackedPosition(tracks, "part", 0), [0, 0, 1]);
  assert.deepEqual(trackedPosition(tracks, "part", 2.5), [2.5, 0, 1]);
  assert.deepEqual(trackedPosition(tracks, "part", 99), [4, 0, 1]);
  assert.deepEqual(trackedPosition(tracks, "fixture", 3.3), [7, 7, 0]);
});

test("a thing a feeder holds back is nowhere until it is out", () => {
  assert.equal(trackedPosition(tracks, "fed", 0.5), null);
  assert.equal(trackedPosition(tracks, "fed", 1.9), null);
  assert.deepEqual(trackedPosition(tracks, "fed", 2), [2, 2, 1]);
  // A sparse track lists the samples that say something: one it leaves
  // out has the pose of the last it lists (nothing moved until then).
  assert.deepEqual(trackedPosition(tracks, "fed", 3), [2, 2, 1]);
  assert.deepEqual(trackedPosition(tracks, "fed", 3.5), [3, 2, 1]);
});

test("a robot is its first link, or the base it rides", () => {
  assert.deepEqual(trackedPosition(tracks, "arm", 1.5), [1, 1.5, 0.5]);
  assert.deepEqual(trackedPosition(tracks, "rider", 3), [3, 5, 0]);
  assert.equal(trackedPosition(tracks, "nobody", 1), undefined);
});

test("without a playback, or for what it does not move, the scene says where", () => {
  const scene = {
    playback: null,
    obstacles: [{ name: "part", pose: pose(-1, -2, -3) }, { name: "bench", pose: pose(5, 5, 0) }],
    robots: [{ desc: { name: "arm" }, basePose: pose(0, 0, 0.3) }],
  };
  assert.deepEqual(followedPosition(scene, "part", 2), [-1, -2, -3]);
  assert.deepEqual(followedPosition(scene, "arm", 2), [0, 0, 0.3]);
  assert.equal(followedPosition(scene, "nobody", 2), null);
  const playing = { ...scene, playback: tracks };
  // The playback's word for what it moves — even where the scene draws
  // nothing of it (a part a display stands in for) —, the scene's for the rest.
  assert.deepEqual(followedPosition(playing, "part", 2), [2, 0, 1]);
  assert.deepEqual(followedPosition(playing, "bench", 2), [5, 5, 0]);
  assert.equal(followedPosition(playing, "fed", 1), null);
});

test("an obstacle or a robot can be followed, a sensor cannot", () => {
  assert.equal(followable({ type: "obstacle", name: "part/3" }), "part/3");
  assert.equal(followable({ type: "robot", robot: "arm" }), "arm");
  assert.equal(followable({ type: "tcp", robot: "arm" }), "arm");
  assert.equal(followable({ type: "tcp", robot: "" }), null);
  assert.equal(followable({ type: "sensor", name: "eye" }), null);
  assert.equal(followable({ type: "group", path: "/World/Rack" }), null);
});
