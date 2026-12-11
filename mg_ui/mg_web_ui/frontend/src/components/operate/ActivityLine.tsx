import { NavigationActivity } from "../../types";
import Pill from "../ui/Pill";
import { formatActivity } from "./activityText";
import StatusLamp from "./StatusLamp";
import { lampFor } from "./statusLamp";

/**
 * 走行の「いまの活動」を、状態ランプと 1 行の文で出す。
 * シーケンサのゴールを走行している間は、そのゴールのナビゲーションモード (normal / queue_wait など) を並べる。
 * 届いていない・古いときは、通信途絶のランプ (赤) を出す。
 */
export default function ActivityLine({
  activity,
  lampSize = 22,
  className = "",
}: {
  activity: NavigationActivity | null;
  lampSize?: number;
  className?: string;
}) {
  const mode = activity?.navigation_mode ?? "";
  return (
    <div className={`flex items-center gap-3 ${className}`}>
      <StatusLamp lamp={lampFor(activity)} size={lampSize} />
      <p className="min-w-0">
        {activity ? formatActivity(activity) : "活動が届いていません"}
      </p>
      {mode !== "" && (
        <span className="ml-auto shrink-0">
          <Pill title="走行中のゴールのナビゲーションモード">{mode}</Pill>
        </span>
      )}
    </div>
  );
}
