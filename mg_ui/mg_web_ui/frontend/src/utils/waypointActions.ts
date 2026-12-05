import { normalizeType, parse } from "@foxglove/rosmsg";
import { SERVICES } from "../ros/services";
import type { GateState } from "../types";

type MessageDefinition = ReturnType<typeof parse>[number];

export type JsonObjectResult =
  { ok: true; value: Record<string, unknown> } | { ok: false; error: string };

/** 入力欄の JSON を解析する。オブジェクト以外 (配列・数値など) は受け付けない。 */
export function parseJsonObject(text: string): JsonObjectResult {
  const trimmed = text.trim();
  if (trimmed === "") return { ok: true, value: {} };
  let value: unknown;
  try {
    value = JSON.parse(trimmed);
  } catch (e) {
    return { ok: false, error: e instanceof Error ? e.message : String(e) };
  }
  if (typeof value !== "object" || value === null || Array.isArray(value)) {
    return { ok: false, error: "JSON object ({...}) is required" };
  }
  return { ok: true, value: value as Record<string, unknown> };
}

const TIME_TYPES = new Set(["time", "duration"]);

function primitiveDefault(type: string): unknown {
  if (type === "string" || type === "wstring") return "";
  if (type === "bool") return false;
  if (TIME_TYPES.has(type)) return { sec: 0, nanosec: 0 };
  return 0;
}

function buildFromDefinition(
  definition: MessageDefinition,
  byName: Map<string, MessageDefinition>,
): Record<string, unknown> {
  const result: Record<string, unknown> = {};
  for (const field of definition.definitions) {
    if (field.isConstant) continue;
    const nested = field.isComplex
      ? byName.get(normalizeType(field.type))
      : undefined;
    const makeOne = (): unknown =>
      nested
        ? buildFromDefinition(nested, byName)
        : primitiveDefault(field.type);
    result[field.name] = field.isArray
      ? Array.from({ length: field.arrayLength ?? 0 }, makeOne)
      : makeOne();
  }
  return result;
}

/** メッセージ定義 (スキーマの文字列) から、すべてのフィールドを初期値で埋めた JSON のひな形を作る。 */
export function buildMessageTemplate(
  schemaText: string,
): Record<string, unknown> {
  const definitions = parse(schemaText, { ros2: true });
  const byName = new Map<string, MessageDefinition>();
  for (const definition of definitions) {
    if (definition.name) byName.set(normalizeType(definition.name), definition);
  }
  const [root] = definitions;
  return root ? buildFromDefinition(root, byName) : {};
}

export interface NavigationModeInfo {
  mode: string;
  behavior_tree: string;
}

/** sequencer の ~/navigation_mode (std_msgs/String の JSON) を解釈する。形式が違えば null。 */
export function parseNavigationMode(data: string): NavigationModeInfo | null {
  let value: unknown;
  try {
    value = JSON.parse(data);
  } catch {
    return null;
  }
  if (typeof value !== "object" || value === null) return null;
  const { mode, behavior_tree: behaviorTree } = value as Record<
    string,
    unknown
  >;
  if (typeof mode !== "string" || typeof behaviorTree !== "string") return null;
  return { mode, behavior_tree: behaviorTree };
}

/** 手動の Nav2 Goal で使う BT。default は BT を指定せず、Nav2 の既定の BT に任せる。 */
export type GoalBtMode = "default" | "normal" | "queue_wait" | "keep_moving";

export const GOAL_BT_OPTIONS: { value: GoalBtMode; label: string }[] = [
  { value: "default", label: "Nav2 default" },
  { value: "normal", label: "Normal" },
  { value: "queue_wait", label: "Queue wait" },
  { value: "keep_moving", label: "Keep moving" },
];

export function isGoalBtMode(value: string): value is GoalBtMode {
  return GOAL_BT_OPTIONS.some((option) => option.value === value);
}

/** シーケンスの走行モード (ウェイポイントの set_navigation_mode と同じ)。 */
export type SequenceMode = "normal" | "queue_wait" | "keep_moving";

export const SEQUENCE_MODE_OPTIONS: { value: SequenceMode; label: string }[] = [
  { value: "normal", label: "Normal" },
  { value: "queue_wait", label: "Queue wait" },
  { value: "keep_moving", label: "Keep moving" },
];

export function isSequenceMode(value: string): value is SequenceMode {
  return SEQUENCE_MODE_OPTIONS.some((option) => option.value === value);
}

export type SpeedLimitInput =
  { ok: true; value: number } | { ok: false; error: string };

/** 速度の上限の入力 [m/s] を数にする。0 は上限なし。空・負・数でないものは受け付けない。 */
export function parseSpeedLimit(text: string): SpeedLimitInput {
  const trimmed = text.trim();
  const value = Number(trimmed);
  if (trimmed === "" || !Number.isFinite(value) || value < 0) {
    return { ok: false, error: "0 以上の数 [m/s] を入れてください (0 は上限なし)" };
  }
  return { ok: true, value };
}

/** AMCL の撒き直しの広さの初期値 (ウェイポイントの amcl_reseed の省略時と同じ) */
export const DEFAULT_RESEED_STD_XY_M = 2.5;
export const DEFAULT_RESEED_STD_YAW_RAD = 0.3;

export interface ReseedRequest {
  std_xy_m: number;
  std_yaw_rad: number;
  nomotion_updates: number;
}

export type ReseedInput =
  | { ok: true; request: ReseedRequest }
  | { ok: false; error: string };

/** 撒き直しの広さの入力欄を、sequencer の ~/amcl_reseed の要求にする。どちらも正の数。 */
export function parseReseedRequest(xyText: string, yawText: string): ReseedInput {
  const xy = Number(xyText.trim());
  const yaw = Number(yawText.trim());
  if (xyText.trim() === "" || !Number.isFinite(xy) || xy <= 0) {
    return { ok: false, error: "撒く広さ [m] は正の数を入れてください" };
  }
  if (yawText.trim() === "" || !Number.isFinite(yaw) || yaw <= 0) {
    return { ok: false, error: "向きの広さ [rad] は正の数を入れてください" };
  }
  return { ok: true, request: { std_xy_m: xy, std_yaw_rad: yaw, nomotion_updates: 0 } };
}

/** 速度の上限 [m/s] の表示。0 以下は上限なし。 */
export function formatSpeedLimit(limit: number | null): string {
  if (limit === null) return "不明";
  return limit > 0 ? `${limit.toFixed(2)} m/s` : "上限なし";
}

export interface ActionResult {
  ok: boolean;
  text: string;
}

/**
 * サービスの応答を表示用にまとめる。{success, message} 形式なら success で成否を判断し、
 * それ以外 (Empty など) は応答の JSON をそのまま見せて成功とする。
 */
export function describeServiceResponse(response: unknown): ActionResult {
  if (typeof response === "object" && response !== null) {
    const { success, message } = response as Record<string, unknown>;
    if (typeof success === "boolean") {
      return {
        ok: success,
        text:
          typeof message === "string" && message !== ""
            ? message
            : String(success),
      };
    }
  }
  return { ok: true, text: JSON.stringify(response) ?? "ok" };
}

/** 自己位置監視の ~/request_verify の応答を、結果の表示にする */
export function describeVerifyResponse(response: unknown): ActionResult {
  const { supported, accepted, id, message } = (response ?? {}) as Record<
    string,
    unknown
  >;
  const detail =
    typeof message === "string" && message !== "" ? `: ${message}` : "";
  if (supported === false) return { ok: false, text: `not supported${detail}` };
  if (accepted !== true) return { ok: false, text: `not accepted${detail}` };
  return { ok: true, text: `verify requested (id ${String(id)})${detail}` };
}

/**
 * 自己位置の取り直しに使うサービス。GNSS による初期化ノード (AMCL 検証ゲートのない構成) があればそれを、
 * なければ AMCL 検証ゲートの地図照合を使う。どちらも公開されていなければ null。
 */
export function relocalizeService(available: readonly string[]): string | null {
  if (available.includes(SERVICES.GNSS_AMCL_REINIT))
    return SERVICES.GNSS_AMCL_REINIT;
  if (available.includes(SERVICES.LOCALIZATION_REQUEST_VERIFY)) {
    return SERVICES.LOCALIZATION_REQUEST_VERIFY;
  }
  return null;
}

export type GateLabel = "ON" | "OFF" | "PENDING" | "UNKNOWN";

export interface GateView {
  label: GateLabel;
  detail: string;
}

/** AMCL のゲートの状態を、表示用のラベルと補足にする。 */
export function describeAmclGate(state: GateState | null): GateView {
  if (state === null) return { label: "UNKNOWN", detail: "" };
  const holders = state.holders.join(", ");
  if (!state.applied) {
    return {
      label: "PENDING",
      detail: `${state.desired ? "ON" : "OFF"} requested, not applied to the gate yet`,
    };
  }
  if (state.desired) return { label: "ON", detail: "" };
  return { label: "OFF", detail: holders ? `held by: ${holders}` : "" };
}

/** GNSS ブリッジの配信状態 (/odom/gps) を、表示用のラベルにする。 */
export function describeGnssGate(publishing: boolean | null): GateView {
  if (publishing === null) return { label: "UNKNOWN", detail: "" };
  return { label: publishing ? "ON" : "OFF", detail: "" };
}

/** 地図の YAML のパスから、一覧に出す短い名前を作る。 */
export function mapDisplayName(path: string): string {
  return path === "" ? "—" : (path.split("/").pop() ?? path);
}
