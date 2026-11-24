import assert from "node:assert/strict";
import { test } from "node:test";
import { legendRows, legendsOf, swatchCss } from "../src/legend.ts";
import { KEY_CARD, PANEL_PX, PANEL_SIZE, keyCardSize } from "../src/xr/panel.ts";

const heat = {
  title: "casting temperature [°C]",
  stops: [
    { color: [0.65, 0.04, 0.005], label: "over 300" },
    { color: [1.0, 0.24, 0.013], label: "200 – 300" },
    { color: [0.02, 0.68, 0.55], label: "60 – 80" },
  ],
};
const film = { title: "", stops: [{ color: [0, 0, 1], label: "20 µm" }, { color: [1, 0, 0], label: "" }] };
const obstacle = (name, legend, visible = true) => ({ name, visible, legend });

test("one key per distinct key among what is shown, in scene order", () => {
  const cards = legendsOf([
    obstacle("table", null),
    obstacle("part/0_cut/m000", heat),
    obstacle("part/0_cut/m001", heat),                    // the same key on the next stage: one card
    obstacle("door/film", film),
    obstacle("part/1_cut/m000", { ...heat, title: "another" }, false),   // not shown: no key
    { name: "fence", visible: true },                     // files written before keys existed
  ]);
  assert.deepEqual(cards.map((card) => card.name), ["part/0_cut/m000", "door/film"]);
  assert.equal(cards[0].legend, heat);
  assert.deepEqual(legendsOf([]), []);
});

test("a wire colour is linear; the swatch is its sRGB", () => {
  assert.equal(swatchCss([0, 0, 0]), "#000000");
  assert.equal(swatchCss([1, 1, 1]), "#ffffff");
  assert.equal(swatchCss([0.2159, 0.2159, 0.2159]), "#808080");      // mid grey is 0.216 linear
  assert.equal(swatchCss([1.4, -0.2, 0.0031308]), "#ff000a");        // out of range clamps
});

test("the headset's card: each key's title over its stops, cut where the hand ends", () => {
  const cards = legendsOf([obstacle("part/0_cut/m000", heat), obstacle("door/film", film)]);
  const rows = legendRows(cards);
  assert.deepEqual(rows.map((row) => row.kind), ["title", "stop", "stop", "stop", "title", "stop", "stop"]);
  assert.equal(rows[0].text, "casting temperature [°C]");
  assert.deepEqual(rows[1], { kind: "stop", color: [0.65, 0.04, 0.005], text: "over 300" });
  assert.equal(rows[4].text, "door/film", "a key without a title is named by its obstacle");
  assert.equal(rows[6].text, "", "a stop without a label is its swatch alone");
  // Five lines: the first key whole, and no title left alone at the bottom.
  assert.deepEqual(legendRows(cards, 5).map((row) => row.kind), ["title", "stop", "stop", "stop"]);
  assert.deepEqual(legendRows(cards, 6).map((row) => row.text), [heat.title, "over 300", "200 – 300", "60 – 80", "door/film", "20 µm"]);
  assert.deepEqual(legendRows([]), []);
});

test("the card is as wide as the panel and as tall as its lines", () => {
  const { px, height } = keyCardSize(1, 6);
  assert.equal(px, 2 * KEY_CARD.pad + KEY_CARD.title + 6 * KEY_CARD.row);
  assert.ok(Math.abs(height - (px / PANEL_PX.width) * PANEL_SIZE.width) < 1e-12, "the panel's pixels a metre");
  assert.ok(height > 0.08 && height < 0.14, `a temperature key is about a hand wide: ${height}`);
  assert.ok(keyCardSize(2, 10).height < 0.22, "the most the card grows to");
});
