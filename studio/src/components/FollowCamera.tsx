import { useRef } from "react";
import { useFrame, useThree } from "@react-three/fiber";
import * as THREE from "three";

import { followedPosition } from "../follow";
import { playbackRig } from "../playbackRig";
import { useStudioStore } from "../store";

type Orbit = { target: THREE.Vector3; update: () => void };

const AT = new THREE.Vector3();
const STEP = new THREE.Vector3();

/**
 * Keeps the orbit view on the followed thing (`store.follow`): each frame
 * the view's target and the eye move by what the thing moved, so it stays
 * where it is on the screen while the cell goes by — and the orbit, the
 * zoom and the pan stay the viewer's. Taking a thing up puts the target
 * on it, the eye where it was from the old target (or where the caller
 * asked: `setFollow(name, offset)`). While the thing is nowhere — stowed
 * in a feeder — the view holds, and goes to it where it comes out.
 *
 * Mounted after the playback driver: the frame's poses are written first.
 */
export function FollowCamera() {
  const camera = useThree((s) => s.camera);
  const controls = useThree((s) => s.controls) as unknown as Orbit | null;
  const held = useRef<{ name: string; at: THREE.Vector3; view: number } | null>(null);

  useFrame(() => {
    const s = useStudioStore.getState();
    const name = s.follow;
    if (!name || !controls || s.xr.presenting) {
      held.current = null;
      return;
    }
    const t = s.playing && playbackRig.now !== null ? playbackRig.now : s.playbackTime;
    const p = followedPosition(s, name, t);
    if (!p) return;
    AT.set(p[0], p[1], p[2]);
    const last = held.current;
    if (!last || last.name !== name || last.view !== s.followView) {
      const offset =
        s.followOffset && (!last || last.view !== s.followView)
          ? STEP.set(s.followOffset[0], s.followOffset[1], s.followOffset[2])
          : STEP.copy(camera.position).sub(controls.target);
      controls.target.copy(AT);
      camera.position.copy(AT).add(offset);
      held.current = { name, at: AT.clone(), view: s.followView };
    } else {
      STEP.copy(AT).sub(last.at);
      if (STEP.lengthSq() === 0) return;
      controls.target.add(STEP);
      camera.position.add(STEP);
      last.at.copy(AT);
    }
    controls.update();
  });
  return null;
}
