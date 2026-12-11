import { FoxgloveClientHandle } from "../../hooks/useFoxgloveClient";
import { useNavigationActivity } from "../../hooks/useNavigationActivity";
import { useTopicSubscriber } from "../../hooks/useTopicSubscriber";
import { useWaypointControl } from "../../hooks/useWaypointControl";
import { SequencerStatus, WaypointListMsg } from "../../types";
import { TOPICS } from "../../ros/interfaces";
import Card from "../ui/Card";
import IconButton from "../ui/IconButton";
import { CloseIcon } from "../ui/icons";
import OpsButton from "../ui/OpsButton";
import ActivityLine from "./ActivityLine";
import RecentActivity from "./RecentActivity";
import WaypointBar from "./WaypointBar";

interface Props {
  client: FoxgloveClientHandle;
  control: ReturnType<typeof useWaypointControl>;
  /** 切断中は操作を受け付けない */
  connected: boolean;
  onClose: () => void;
}

/**
 * Waypoint シーケンサの状態ランプ・直近の状態の変化・地点の進み具合と、開始・停止・一時停止の操作。
 * 状態の変化を見逃さないよう、status は間引かずに受ける(10Hz で、この部品だけが再描画される)。
 */
export default function WaypointProgress({
  client,
  control,
  connected,
  onClose,
}: Props) {
  const status = useTopicSubscriber<SequencerStatus>(
    client,
    TOPICS.WAYPOINT_STATUS,
    "mg_msgs/msg/SequencerStatus",
  );
  // 地点ごとの種類と予定のアクション (読み込み・reload のときだけ届く latched のトピック)
  const waypointList = useTopicSubscriber<WaypointListMsg>(
    client,
    TOPICS.WAYPOINT_LIST,
    "mg_msgs/msg/WaypointList",
  );
  const activity = useNavigationActivity(client);
  const busy = control.loading || !connected;

  return (
    <Card className="w-[34rem] max-w-full p-4">
      <div className="mb-3 flex items-center gap-2">
        <h2 className="text-sm font-bold">Waypoint 走行</h2>
        <span className="ml-auto" />
        <IconButton icon={<CloseIcon />} title="閉じる" onClick={onClose} />
      </div>
      {/* いま何をしているかは状態ランプと文言だけで表す。進み具合は下の地点のバー */}
      <div className="rounded-lg border border-line bg-surface-sunken p-3">
        <ActivityLine
          activity={activity}
          lampSize={28}
          className="text-base font-medium"
        />
        <RecentActivity activity={activity} />
      </div>
      {status && (
        <div className="mt-3">
          <WaypointBar
            currentIndex={status.current_index}
            total={status.total_waypoints}
            goalReached={status.state === "GOAL_REACHED"}
            distanceRemaining={status.distance_remaining}
            waypoints={waypointList?.waypoints ?? null}
          />
        </div>
      )}
      <div className="mt-4 flex flex-wrap items-center justify-center gap-4">
        <OpsButton tone="primary" disabled={busy} onClick={control.start}>
          START
        </OpsButton>
        <OpsButton
          tone="primary"
          disabled={busy}
          onClick={control.startImmediate}
          title="出発までの待ちなしで開始する"
        >
          即時 START
        </OpsButton>
        <OpsButton tone="danger" disabled={busy} onClick={control.stop}>
          STOP
        </OpsButton>
        {status?.is_paused ? (
          <OpsButton tone="primary" disabled={!connected} onClick={control.resume}>
            RESUME
          </OpsButton>
        ) : (
          <OpsButton tone="warn" disabled={!connected} onClick={control.pause}>
            PAUSE
          </OpsButton>
        )}
      </div>
      <div className="mt-3 flex items-center justify-between">
        <div className="flex items-center gap-2 text-xs tabular-nums">
          <span className="text-muted">走行距離</span>
          <span>
            {status ? `${status.distance_traveled.toFixed(1)} m` : "--"}
          </span>
          <button
            type="button"
            title="走行距離を 0 に戻す"
            disabled={busy}
            onClick={control.resetDistance}
            className="rounded-md border border-line px-2 py-1 hover:bg-line disabled:cursor-not-allowed disabled:opacity-40"
          >
            リセット
          </button>
        </div>
        <label className="flex items-center gap-1.5 text-xs text-muted">
          出発までの待ち
          <input
            type="number"
            min={0}
            step={500}
            value={control.countdownMs}
            onChange={(e) => control.setCountdownMs(Number(e.target.value))}
            className="w-20 rounded-md border border-line bg-surface-sunken px-2 py-1 text-xs text-content"
          />
          ms
        </label>
      </div>
      {control.error && (
        <p className="mt-2 text-xs text-error">{control.error}</p>
      )}
    </Card>
  );
}
