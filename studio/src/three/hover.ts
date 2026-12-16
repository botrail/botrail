import { useStudioStore } from "../store";
import { HOVER_LEAVE_MS, type HoverTarget } from "../hoverChip";

/**
 * Pointer-over bookkeeping for the hover chip, next to the cursor
 * feedback in `cursor.ts`. Only enter and leave reach the store — the
 * chip's position follows the pointer imperatively — and a leave only
 * clears the hover it entered, so overlapping bodies (a link in front of
 * a crate) hand over cleanly. A leave is believed a beat later
 * (`HOVER_LEAVE_MS`): the next mesh of the same body enters within it,
 * and the hover never drops between the two.
 */
let leaving: number | null = null;

function stay(): void {
  if (leaving !== null) window.clearTimeout(leaving);
  leaving = null;
}

export function hoverEnter(kind: HoverTarget["kind"], name: string): void {
  stay();
  const s = useStudioStore.getState();
  if (s.hover?.kind !== kind || s.hover.name !== name) s.setHover({ kind, name });
}

export function hoverLeave(kind: HoverTarget["kind"], name: string): void {
  const is = (hover: HoverTarget | null) => hover !== null && hover.kind === kind && hover.name === name;
  if (!is(useStudioStore.getState().hover)) return;
  stay();
  leaving = window.setTimeout(() => {
    leaving = null;
    const s = useStudioStore.getState();
    if (is(s.hover)) s.setHover(null);
  }, HOVER_LEAVE_MS);
}
