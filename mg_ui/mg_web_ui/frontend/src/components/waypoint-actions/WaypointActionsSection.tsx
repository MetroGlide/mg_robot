import { ReactNode } from "react";
import { FoxgloveClientHandle } from "../../hooks/useFoxgloveClient";
import { useActionRunner } from "../../hooks/useActionRunner";
import { useLocalizationGates } from "../../hooks/useLocalizationGates";
import { useNavigationMaps } from "../../hooks/useNavigationMaps";
import { SERVICES } from "../../ros/services";
import {
  describeAmclGate,
  describeGnssGate,
  describeServiceResponse,
  describeVerifyResponse,
  relocalizeService,
} from "../../utils/waypointActions";
import SectionCard from "../layout/SectionCard";
import ActionButton from "../ui/ActionButton";
import ActionResultText from "./ActionResultText";
import AmclReseedRow from "./AmclReseedRow";
import GateRow from "./GateRow";
import GenericServiceCaller from "./GenericServiceCaller";
import GenericTopicPublisher from "./GenericTopicPublisher";
import MapSwitchPanel from "./MapSwitchPanel";
import SequenceSettingsActions from "./SequenceSettingsActions";

interface ActionsProps {
  client: FoxgloveClientHandle;
}

/** AMCL と GNSS の入切、AMCL の初期化。ウェイポイントの on_reached_actions と同じ操作を手動で行う。 */
export function LocalizationActions({ client }: ActionsProps) {
  const gates = useLocalizationGates(client);
  const amclRunner = useActionRunner();
  const gnssRunner = useActionRunner();
  const gnssPrimaryRunner = useActionRunner();
  const resetRunner = useActionRunner();

  const relocalize = async () => {
    const service = relocalizeService(client.listServices());
    if (service === null) {
      return {
        ok: false,
        text: `${SERVICES.GNSS_AMCL_REINIT} and ${SERVICES.LOCALIZATION_REQUEST_VERIFY} are not available`,
      };
    }
    if (service === SERVICES.LOCALIZATION_REQUEST_VERIFY) {
      return describeVerifyResponse(
        await client.callService(service, { requester: "web_ui" }),
      );
    }
    return describeServiceResponse(await client.callService(service, {}));
  };

  const setGate = (service: string, enable: boolean) => async () =>
    describeServiceResponse(
      await client.callService(service, { data: enable }),
    );

  return (
    <div className="space-y-3">
      <GateRow
        title="AMCL"
        view={describeAmclGate(gates.amcl)}
        busy={amclRunner.busy}
        result={amclRunner.result}
        onSet={(enable) =>
          void amclRunner.run(setGate(SERVICES.AMCL_GATE_WAYPOINT, enable))
        }
      />
      <p className="text-xs text-muted">
        Uses the same requester as the waypoint amcl_on / amcl_off actions, so
        the next waypoint action overrides it.
      </p>
      <GateRow
        title="GNSS"
        view={describeGnssGate(gates.gnssPublishing)}
        busy={gnssRunner.busy}
        result={gnssRunner.result}
        onSet={(enable) =>
          void gnssRunner.run(
            setGate(SERVICES.GNSS_CHANGE_PUBLISH_STATE, enable),
          )
        }
      />
      <GateRow
        title="GNSS primary"
        view={describeGnssGate(gates.gnssPrimary)}
        busy={gnssPrimaryRunner.busy}
        result={gnssPrimaryRunner.result}
        onSet={(enable) =>
          void gnssPrimaryRunner.run(setGate(SERVICES.GNSS_SET_PRIMARY, enable))
        }
      />
      <p className="text-xs text-muted">
        GNSS primary also uses single-point fixes (for sections where the map
        does not match). It is turned off when AMCL is turned back on.
      </p>
      <AmclReseedRow client={client} />
      <div className="flex flex-wrap gap-2">
        <ActionButton
          label="Reset AMCL (global)"
          variant="yellow"
          disabled={resetRunner.busy}
          onClick={() =>
            void resetRunner.run(async () =>
              describeServiceResponse(
                await client.callService(
                  SERVICES.AMCL_REINITIALIZE_GLOBAL,
                  {},
                ),
              ),
            )
          }
        />
        <ActionButton
          label="Re-localize (GNSS / map matching)"
          variant="yellow"
          disabled={resetRunner.busy}
          onClick={() => void resetRunner.run(relocalize)}
        />
      </div>
      <p className="text-xs text-muted">
        Re-localize calls the GNSS initializer when it runs; with the AMCL
        verification gate (localization_gate:=true) it asks the gate to verify
        by map matching instead.
      </p>
      <ActionResultText result={resetRunner.result} />
    </div>
  );
}

/** map_list.txt の地図の切り替え */
export function MapActions({ client }: ActionsProps) {
  const maps = useNavigationMaps(client);
  return <MapSwitchPanel client={client} maps={maps} />;
}

function Section({ title, children }: { title: string; children: ReactNode }) {
  return <SectionCard title={title}>{children}</SectionCard>;
}

/** ウェイポイントの on_reached_actions と同じ操作を、手動で実行する(旧 UI の Actions)。 */
export default function WaypointActionsSection({ client }: ActionsProps) {
  return (
    <div className="space-y-2">
      <Section title="Localization">
        <LocalizationActions client={client} />
      </Section>
      <Section title="Sequence">
        <SequenceSettingsActions client={client} />
      </Section>
      <Section title="Map">
        <MapActions client={client} />
      </Section>
      <Section title="Call service">
        <GenericServiceCaller client={client} />
      </Section>
      <Section title="Publish topic">
        <GenericTopicPublisher client={client} />
      </Section>
    </div>
  );
}
