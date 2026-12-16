import { useCallback, useMemo, useRef } from "react";
import type { ThreeEvent } from "@react-three/fiber";
import * as THREE from "three";

import type { HoverTarget } from "../hoverChip";
import { linkTarget } from "../partIdentity";
import { linkKey, playbackRig } from "../playbackRig";
import type { GeometryMsg, LinkMsg, MaterialMsg, PoseMsg, RobotDescMsg, VisualMsg } from "../protocol";
import {
  collidingLinkNames,
  useStudioStore,
  type RobotUiState,
} from "../store";
import { cursorEnter, cursorLeave } from "../three/cursor";
import { hoverEnter, hoverLeave } from "../three/hover";
import { beginPick, swallowsClick } from "../physicsPick";
import { authoredColor, COLLISION_COLOR, UNPAINTED } from "../three/palette";
import { MeshVisual } from "./MeshVisual";
import { UsdVisual } from "./UsdVisual";
import { UNIT_BOX, UNIT_CYLINDER, UNIT_SPHERE } from "../three/primitiveGeometry";

const IDENTITY_POS: [number, number, number] = [0, 0, 0];
const IDENTITY_QUAT: [number, number, number, number] = [0, 0, 0, 1];

/** Link-visual rendering of every non-USD robot (one instance per robot). */
export function SceneView() {
  const robots = useStudioStore((s) => s.robots);
  return (
    <>
      {robots
        .filter((r) => !r.desc.usd_asset)
        .map((r) => (
          <LinkVisualRobot key={r.desc.name} robot={r} />
        ))}
    </>
  );
}

/** What the pointer is on when it is on `object`, a mesh of this robot:
 * the tool line the link came with (`arm/tool2` — the gripper, not the
 * arm it hangs off), else the robot. */
function hoverTargetAt(desc: RobotDescMsg, object: THREE.Object3D): HoverTarget {
  let link: LinkMsg | undefined;
  for (let o: THREE.Object3D | null = object; o && !link; o = o.parent) {
    if (typeof o.userData.link === "number") link = desc.links[o.userData.link];
  }
  return linkTarget(useStudioStore.getState().bomIndex, desc.name, link);
}

function LinkVisualRobot({ robot }: { robot: RobotUiState }) {
  const name = robot.desc.name;
  const overridePoses = useStudioStore(
    (s) => s.overridePoses?.[name] ?? null,
  );
  const collisions = useStudioStore((s) => s.collisions);
  const collidingLinks = useMemo(
    () => collidingLinkNames(collisions, name),
    [collisions, name],
  );

  // During trajectory playback this robot renders at its override poses;
  // collision coloring refers to the live state, so it is suppressed.
  // Robots the playback doesn't drive stay live (their colors are valid).
  const poses = overridePoses ?? robot.linkPoses;
  const playback = overridePoses !== null;
  // What this robot last put under the hover chip. Over and out alternate
  // mesh by mesh, so the leave takes back exactly what the enter named —
  // whatever the bill says by then.
  const hovered = useRef<HoverTarget | null>(null);

  // The click handler makes the robot opaque to picking: without it, R3F
  // ignores handler-less meshes and a click on the arm would select
  // whatever obstacle lies behind it. Clicking a robot focuses its TCP
  // and raises the posing tab.
  return (
    <group
      onClick={(e) => {
        e.stopPropagation();
        // Letting go of a link taken in hand under physics is not a click.
        if (swallowsClick()) return;
        const s = useStudioStore.getState();
        s.selectTcp(name);
        s.focusTab("robot");
      }}
      onPointerOver={(e) => {
        e.stopPropagation();
        cursorEnter();
        const target = hoverTargetAt(robot.desc, e.object);
        hovered.current = target;
        hoverEnter(target.kind, target.name);
      }}
      onPointerOut={() => {
        cursorLeave();
        const target = hovered.current ?? { kind: "robot", name };
        hovered.current = null;
        hoverLeave(target.kind, target.name);
      }}
    >
      {robot.desc.links.map((link, i) => (
        <LinkGroup
          key={i}
          robot={name}
          link={link}
          index={i}
          pose={poses[i]}
          colliding={!playback && collidingLinks.has(link.name)}
        />
      ))}
    </group>
  );
}

function LinkGroup({
  robot,
  link,
  index,
  pose,
  colliding,
}: {
  robot: string;
  link: LinkMsg;
  index: number;
  pose: PoseMsg | undefined;
  colliding: boolean;
}) {
  const color = colliding ? COLLISION_COLOR : authoredColor(UNPAINTED);
  const position = pose ? pose.position : IDENTITY_POS;
  const quaternion = pose ? pose.quaternion : IDENTITY_QUAT;
  // Registered so the playback driver can move this link without a React
  // pass; React remains the source of truth whenever nothing is playing.
  const register = useCallback(
    (group: THREE.Group | null) => {
      const key = linkKey(robot, index);
      if (group) {
        playbackRig.links.set(key, group);
      } else {
        playbackRig.links.delete(key);
      }
    },
    [robot, index],
  );

  // Under a live physics stream, pointer-down takes the link in hand
  // (design-physics-pick.md): the body is named `robot/link`, as the
  // rollout names it.
  const onPointerDown = useCallback(
    (e: ThreeEvent<PointerEvent>) => {
      const node = playbackRig.links.get(linkKey(robot, index));
      if (node) beginPick(e, `${robot}/${link.name}`, node);
    },
    [robot, index, link.name],
  );

  // Which link a hit mesh belongs to: the hover reads it back up the tree.
  const userData = useMemo(() => ({ link: index }), [index]);

  return (
    <group ref={register} position={position} quaternion={quaternion} userData={userData}
      onPointerDown={onPointerDown}>
      {link.visuals.map((visual, j) => (
        // Three shades, most specific first: the collision highlight is
        // the message and always wins; then the color the robot file
        // authored for this visual; then the unpainted neutral, which is
        // what the exported stage uses for the same geometry. A mesh
        // carrying its own materials keeps them unless one of the first
        // two speaks.
        <VisualNode key={j} visual={visual} color={color} forceColor={colliding} />
      ))}
    </group>
  );
}

function VisualNode({
  visual,
  color,
  forceColor,
  material,
}: {
  visual: VisualMsg;
  color: string | THREE.Color;
  forceColor: boolean;
  material?: MaterialMsg;
}) {
  const { origin } = visual;
  const own = useMemo(
    () => (visual.color ? authoredColor(visual.color) : null),
    [visual.color],
  );
  return (
    <group position={origin.position} quaternion={origin.quaternion}>
      {visual.visual_asset ? <UsdVisual source={visual.visual_asset}
        color={!forceColor && own ? own : color}
        forceColor={forceColor || !!visual.visual_asset.color_override} material={material} /> : <GeometryMesh
        geometry={visual.geometry}
        color={!forceColor && own ? own : color}
        forceColor={forceColor || own !== null}
        material={material}
      />}
    </group>
  );
}

function GeometryMesh({
  geometry,
  color,
  forceColor = false,
  material,
}: {
  geometry: GeometryMsg;
  color: string | THREE.Color;
  forceColor?: boolean;
  material?: MaterialMsg;
}) {
  switch (geometry.kind) {
    case "box":
      return (
        <mesh castShadow receiveShadow scale={geometry.size}>
          <primitive object={UNIT_BOX} attach="geometry" />
          <StandardMaterial color={color} material={material} />
        </mesh>
      );
    case "cylinder":
      // URDF cylinders point along +Z; three's CylinderGeometry points along
      // +Y, so rotate +90deg about X to align them.
      return (
        <mesh rotation={[Math.PI / 2, 0, 0]} castShadow receiveShadow
          scale={[geometry.radius, geometry.length, geometry.radius]}>
          <primitive object={UNIT_CYLINDER} attach="geometry" />
          <StandardMaterial color={color} material={material} />
        </mesh>
      );
    case "sphere":
      return (
        <mesh castShadow receiveShadow scale={geometry.radius}>
          <primitive object={UNIT_SPHERE} attach="geometry" />
          <StandardMaterial color={color} material={material} />
        </mesh>
      );
    case "mesh":
      return (
        <MeshVisual geometry={geometry} color={color} forceColor={forceColor} material={material} castShadow receiveShadow />
      );
    default:
      return null;
  }
}

function StandardMaterial({ color, material }: { color: string | THREE.Color; material?: MaterialMsg }) {
  return <meshStandardMaterial color={color} roughness={material?.roughness ?? 0.85} metalness={material?.metalness ?? 0.05}
    opacity={material?.opacity ?? 1} transparent={(material?.opacity ?? 1)<1} depthWrite={(material?.opacity ?? 1)>=1} />;
}
