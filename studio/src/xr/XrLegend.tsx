import { useEffect, useMemo } from "react";
import * as THREE from "three";

import { type KeyRow, legendRows, legendsOf, swatchCss } from "../legend";
import { useStudioStore } from "../store";
import { KEY_CARD, PANEL_MOUNT, PANEL_PX, PANEL_SIZE, keyCardSize } from "./panel";
import { xrRig } from "./rig";
import { roundRect } from "./TextLabel";

/**
 * The colour keys in the headset: what the desktop's corner cards
 * (`LegendHud`) say — a film map's microns, a casting's temperature
 * bands — as one card standing on the hand panel's top edge, there only
 * while something that is shown carries a key. A canvas-textured quad
 * like the panel under it; it never answers a ray (a card over the hand
 * must not shadow what the ray points at).
 */
export function XrLegend() {
  const obstacles = useStudioStore((s) => s.obstacles);
  // The card is made of its lines alone: redrawn when the words or the
  // colours change, not on every scene edit.
  const lines = useMemo(() => JSON.stringify(legendRows(legendsOf(obstacles))), [obstacles]);
  const card = useMemo(() => {
    const rows = JSON.parse(lines) as KeyRow[];
    return rows.length > 0 ? createCard(rows) : null;
  }, [lines]);
  useEffect(() => {
    if (!card) return;
    const shown = { mesh: card.mesh, lines: card.lines };
    xrRig.legend = shown;
    return () => {
      if (xrRig.legend === shown) xrRig.legend = null;
      card.dispose();
    };
  }, [card]);
  if (!card) return null;
  return (
    <group position={PANEL_MOUNT.position} rotation={PANEL_MOUNT.rotation}>
      <primitive object={card.mesh} position={[0, PANEL_SIZE.height / 2 + KEY_CARD.gap + card.height / 2, 0]} />
    </group>
  );
}

function createCard(rows: KeyRow[]) {
  const titles = rows.filter((row) => row.kind === "title").length;
  const { px, height } = keyCardSize(titles, rows.length - titles);
  const canvas = document.createElement("canvas");
  canvas.width = PANEL_PX.width;
  canvas.height = px;
  const ctx = canvas.getContext("2d")!;
  const W = canvas.width;
  ctx.fillStyle = "rgba(20, 22, 28, 0.88)";
  roundRect(ctx, 2, 2, W - 4, px - 4, 20);
  ctx.fill();
  ctx.textBaseline = "middle";
  ctx.textAlign = "left";
  let y = KEY_CARD.pad;
  for (const row of rows) {
    if (row.kind === "title") {
      ctx.fillStyle = "#c9d2e0";
      ctx.font = "600 30px system-ui, sans-serif";
      ctx.fillText(row.text, 24, y + KEY_CARD.title / 2, W - 48);
      y += KEY_CARD.title;
    } else {
      ctx.fillStyle = swatchCss(row.color);
      roundRect(ctx, 24, y + 5, 56, KEY_CARD.row - 10, 6);
      ctx.fill();
      ctx.fillStyle = "#eef2f8";
      ctx.font = "500 30px system-ui, sans-serif";
      ctx.fillText(row.text, 100, y + KEY_CARD.row / 2, W - 124);
      y += KEY_CARD.row;
    }
  }
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 4;
  const material = new THREE.MeshBasicMaterial({
    map: texture,
    transparent: true,
    depthTest: false,
    toneMapped: false,
    side: THREE.DoubleSide,
  });
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(PANEL_SIZE.width, height), material);
  mesh.name = "xr-legend";
  mesh.renderOrder = 100;
  mesh.raycast = () => {};
  return {
    mesh,
    height,
    lines: rows.map((row) => row.text),
    dispose() {
      mesh.geometry.dispose();
      material.dispose();
      texture.dispose();
    },
  };
}
