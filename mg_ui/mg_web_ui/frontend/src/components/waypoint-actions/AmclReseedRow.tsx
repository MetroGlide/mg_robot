import { useState } from "react";
import { FoxgloveClientHandle } from "../../hooks/useFoxgloveClient";
import { useActionRunner } from "../../hooks/useActionRunner";
import { SERVICES } from "../../ros/services";
import {
  DEFAULT_RESEED_STD_XY_M,
  DEFAULT_RESEED_STD_YAW_RAD,
  describeServiceResponse,
  parseReseedRequest,
} from "../../utils/waypointActions";
import ActionButton from "../ui/ActionButton";
import ActionResultText from "./ActionResultText";

const INPUT_CLASS =
  "mt-1 block w-full rounded bg-surface-sunken px-2 py-1 text-sm text-content";

interface Props {
  client: FoxgloveClientHandle;
}

/**
 * ウェイポイントの amcl_reseed と同じ手順 (sequencer の ~/amcl_reseed)。今の推定姿勢の周りに AMCL を
 * 撒き直して戻し、GNSS を主に使う状態を戻す。地図と合わない区間の出口を手で通すときに使う。
 */
export default function AmclReseedRow({ client }: Props) {
  const runner = useActionRunner();
  const [xyText, setXyText] = useState(String(DEFAULT_RESEED_STD_XY_M));
  const [yawText, setYawText] = useState(String(DEFAULT_RESEED_STD_YAW_RAD));

  const reseed = () => {
    const parsed = parseReseedRequest(xyText, yawText);
    if (!parsed.ok) {
      void runner.run(async () => ({ ok: false, text: parsed.error }));
      return;
    }
    void runner.run(async () =>
      describeServiceResponse(
        await client.callService(SERVICES.WAYPOINT_AMCL_RESEED, parsed.request),
      ),
    );
  };

  return (
    <div className="space-y-1">
      <div className="flex items-end gap-2">
        <label className="block flex-1 text-xs text-muted">
          撒く広さ [m]
          <input
            type="number"
            min={0}
            step={0.5}
            value={xyText}
            onChange={(e) => setXyText(e.target.value)}
            className={INPUT_CLASS}
          />
        </label>
        <label className="block flex-1 text-xs text-muted">
          向きの広さ [rad]
          <input
            type="number"
            min={0}
            step={0.05}
            value={yawText}
            onChange={(e) => setYawText(e.target.value)}
            className={INPUT_CLASS}
          />
        </label>
        <ActionButton
          label="Reseed AMCL here"
          size="sm"
          variant="yellow"
          disabled={runner.busy}
          onClick={reseed}
        />
      </div>
      <ActionResultText result={runner.result} />
      <p className="text-xs text-muted">
        Same as the waypoint amcl_reseed: spreads AMCL around the current
        estimate, turns AMCL on, and turns GNSS primary off.
      </p>
    </div>
  );
}
