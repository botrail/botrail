import { useStudioStore } from "../store";

/**
 * Says what the view is staying on, at the viewport's top-left, and lets
 * go of it: the follow outlives the selection that began it (a part is
 * followed while something else is looked up), so its off-switch is its
 * own.
 */
export function FollowChip() {
  const follow = useStudioStore((s) => s.follow);
  const setFollow = useStudioStore((s) => s.setFollow);
  const presenting = useStudioStore((s) => s.xr.presenting);
  if (!follow || presenting) return null;
  return (
    <div className="follow-chip" title="the view stays on it as it moves">
      <span className="follow-mark">◎</span>
      <span className="follow-name">following {follow}</span>
      <button title="stop following" onClick={() => setFollow(null)}>
        ✕
      </button>
    </div>
  );
}
