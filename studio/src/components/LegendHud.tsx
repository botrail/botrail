import { useMemo } from "react";

import { legendsOf, swatchCss } from "../legend";
import { useStudioStore } from "../store";

/**
 * Colour keys for obstacles whose colours mean something — a film map's
 * micron ramp. One card per obstacle carrying a legend, stacked in the
 * viewport's top-right corner, gone when the obstacle goes. Swatches top
 * to bottom as authored; a stop with an empty label draws its swatch and
 * nothing else, which is how a banded ramp labels every other step. (In
 * the headset the same keys are a card over the hand panel: `XrLegend`.)
 */
export function LegendHud() {
  const obstacles = useStudioStore((s) => s.obstacles);
  const legends = useMemo(() => legendsOf(obstacles), [obstacles]);
  if (legends.length === 0) return null;
  return (
    <div className="legend-hud">
      {legends.map(({ name, legend }) => (
        <div className="legend-card" key={name}>
          <div className="legend-title">{legend.title || name}</div>
          <div className="legend-stops">
            {legend.stops.map((stop, i) => (
              <div className="legend-stop" key={i}>
                <span
                  className="legend-swatch"
                  style={{ background: swatchCss(stop.color) }}
                />
                <span className="legend-label">{stop.label}</span>
              </div>
            ))}
          </div>
        </div>
      ))}
    </div>
  );
}
