import { useState } from "react";
import { FoxgloveClientHandle } from "../../hooks/useFoxgloveClient";
import { useActionRunner } from "../../hooks/useActionRunner";
import { useTopicSubscriber } from "../../hooks/useTopicSubscriber";
import { SERVICES } from "../../ros/services";
import { TOPICS } from "../../ros/topics";
import type { Float64Msg, StringMsg } from "../../types";
import {
  describeServiceResponse,
  formatSpeedLimit,
  isSequenceMode,
  parseNavigationMode,
  parseSpeedLimit,
  SEQUENCE_MODE_OPTIONS,
  SequenceMode,
} from "../../utils/waypointActions";
import ActionButton from "../ui/ActionButton";
import LabeledValue from "../ui/LabeledValue";
import ActionResultText from "./ActionResultText";

const INPUT_CLASS =
  "mt-1 block w-full rounded bg-surface-sunken px-2 py-1 text-sm text-content";

interface Props {
  client: FoxgloveClientHandle;
}

/**
 * シーケンスの走行モードと速度の上限 (ウェイポイントの set_navigation_mode・set_speed_limit と同じ)。
 * 途中の地点から走り直すときに、区間の入口のアクションを通らない分を手で合わせる。
 */
export default function SequenceSettingsActions({ client }: Props) {
  const modeMsg = useTopicSubscriber<StringMsg>(
    client,
    TOPICS.WAYPOINT_NAVIGATION_MODE,
    "std_msgs/msg/String",
  );
  const speedMsg = useTopicSubscriber<Float64Msg>(
    client,
    TOPICS.WAYPOINT_SPEED_LIMIT,
    "std_msgs/msg/Float64",
  );
  const current = modeMsg ? parseNavigationMode(modeMsg.data) : null;
  const [mode, setMode] = useState<SequenceMode>("normal");
  const [speedText, setSpeedText] = useState("");
  const modeRunner = useActionRunner();
  const speedRunner = useActionRunner();

  const applyMode = () =>
    void modeRunner.run(async () =>
      describeServiceResponse(
        await client.callService(SERVICES.WAYPOINT_SET_NAVIGATION_MODE, { mode }),
      ),
    );
  const applySpeed = (text: string) =>
    void speedRunner.run(async () => {
      const parsed = parseSpeedLimit(text);
      if (!parsed.ok) return { ok: false, text: parsed.error };
      return describeServiceResponse(
        await client.callService(SERVICES.WAYPOINT_SET_SPEED_LIMIT, {
          speed_mps: parsed.value,
        }),
      );
    });

  return (
    <div className="space-y-3">
      <div className="grid grid-cols-2 gap-2">
        <LabeledValue label="走行モード" value={current?.mode ?? "不明"} />
        <LabeledValue
          label="速度の上限 (WP)"
          value={formatSpeedLimit(speedMsg ? speedMsg.data : null)}
        />
      </div>
      <div className="space-y-1">
        <div className="flex items-end gap-2">
          <label className="block flex-1 text-xs text-muted">
            走行モード
            <select
              value={mode}
              onChange={(e) => {
                if (isSequenceMode(e.target.value)) setMode(e.target.value);
              }}
              className={INPUT_CLASS}
            >
              {SEQUENCE_MODE_OPTIONS.map((option) => (
                <option key={option.value} value={option.value}>
                  {option.label}
                </option>
              ))}
            </select>
          </label>
          <ActionButton
            label="変更"
            size="sm"
            disabled={modeRunner.busy}
            onClick={applyMode}
          />
        </div>
        <ActionResultText result={modeRunner.result} />
      </div>
      <div className="space-y-1">
        <div className="flex items-end gap-2">
          <label className="block flex-1 text-xs text-muted">
            速度の上限 [m/s]
            <input
              type="number"
              min={0}
              step={0.05}
              value={speedText}
              onChange={(e) => setSpeedText(e.target.value)}
              className={INPUT_CLASS}
            />
          </label>
          <ActionButton
            label="設定"
            size="sm"
            disabled={speedRunner.busy}
            onClick={() => applySpeed(speedText)}
          />
          <ActionButton
            label="上限なし"
            size="sm"
            disabled={speedRunner.busy}
            onClick={() => applySpeed("0")}
          />
        </div>
        <ActionResultText result={speedRunner.result} />
      </div>
      <p className="text-xs text-muted">
        ウェイポイントの set_navigation_mode・set_speed_limit と同じ設定です。途中の地点から走り直すときは、
        区間の入口のアクションを通らないので、ここで合わせてから始めます。走行モードは、ゴールを走っていないとき
        (一時停止・停止中) だけ変えられ、次のゴールから効きます。速度の上限はすぐ効きます。
      </p>
    </div>
  );
}
