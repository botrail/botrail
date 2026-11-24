// Colour keys: what an obstacle whose colours mean something says they
// mean — a film map's micron ramp, a casting's temperature bands. The
// cards in the viewport's corner (`LegendHud`) and the card over the
// headset's hand panel (`XrLegend`) are two drawings of this one list.

import type { LegendMsg } from "./protocol";

/** What a key is read off: an obstacle that is shown and carries one. */
type Keyed = { name: string; visible: boolean; legend?: LegendMsg | null };

export type KeyCard = { name: string; legend: LegendMsg };

/**
 * The keys that are up, in scene order: one per distinct key among the
 * obstacles that are shown. Identical keys collapse into one — a
 * progressive film map, or a casting drawn in the bands of its
 * temperature, is a stack of stage obstacles that all carry the same key.
 */
export function legendsOf(obstacles: readonly Keyed[]): KeyCard[] {
  const seen = new Set<string>();
  const out: KeyCard[] = [];
  for (const o of obstacles) {
    if (!o.legend || !o.visible) continue;
    const key = JSON.stringify(o.legend);
    if (seen.has(key)) continue;
    seen.add(key);
    out.push({ name: o.name, legend: o.legend });
  }
  return out;
}

/** Wire colours are linear RGB; CSS and a canvas want sRGB. */
export function swatchCss(rgb: readonly [number, number, number]): string {
  const channel = (v: number) => {
    const c = Math.min(Math.max(v, 0), 1);
    const s = c <= 0.0031308 ? 12.92 * c : 1.055 * Math.pow(c, 1 / 2.4) - 0.055;
    return Math.round(s * 255)
      .toString(16)
      .padStart(2, "0");
  };
  return `#${channel(rgb[0])}${channel(rgb[1])}${channel(rgb[2])}`;
}

/** One line of a key as the headset draws it: a title, or a swatch and
 * its label. */
export type KeyRow =
  | { kind: "title"; text: string }
  | { kind: "stop"; color: [number, number, number]; text: string };

/**
 * The lines of the headset's card, top to bottom: each key's title over
 * its stops. A card on the back of a hand is small: it is cut at `limit`
 * lines, and never ends on a title with nothing under it.
 */
export function legendRows(cards: readonly KeyCard[], limit = 12): KeyRow[] {
  const rows: KeyRow[] = [];
  for (const { name, legend } of cards) {
    if (rows.length + 2 > limit) break;
    rows.push({ kind: "title", text: legend.title || name });
    for (const stop of legend.stops) {
      if (rows.length >= limit) break;
      rows.push({ kind: "stop", color: stop.color, text: stop.label });
    }
  }
  return rows;
}
