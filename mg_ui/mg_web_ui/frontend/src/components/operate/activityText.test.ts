import { describe, expect, it } from "vitest";
import { NavigationActivity } from "../../types";
import { formatActivity, showsDetail } from "./activityText";

function activity(overrides: Partial<NavigationActivity>): NavigationActivity {
  return {
    stamp: { sec: 0, nanosec: 0 },
    code: "idle",
    text: "Waypoint 走行なし",
    detail: "",
    elapsed_sec: 0,
    index: -1,
    total: -1,
    remaining: -1,
    navigation_mode: "",
    lamp_response: "none",
    lamp_motion: "moving",
    ...overrides,
  };
}

describe("formatActivity", () => {
  it("該当しない数値は並べない", () => {
    expect(formatActivity(activity({}))).toBe("Waypoint 走行なし");
  });

  it("走行中は地点と残り距離を並べる", () => {
    expect(
      formatActivity(
        activity({
          code: "navigating",
          text: "地点へ走行中",
          index: 3,
          total: 10,
          remaining: 12.34,
        }),
      ),
    ).toBe("地点へ走行中 ・ 地点 4 / 10 ・ 残り 12.3 m");
  });

  it("外部指定のゴールは text だけを並べる", () => {
    expect(
      formatActivity(
        activity({ code: "external_goal", text: "外部指定のゴールへ走行中" }),
      ),
    ).toBe("外部指定のゴールへ走行中");
  });

  it("出発待ちの残りは秒で並べる", () => {
    expect(
      formatActivity(
        activity({ code: "departure_wait", text: "出発待ち", remaining: 2 }),
      ),
    ).toBe("出発待ち ・ 2.0 秒");
  });

  it("障害物での停止は、ポリゴン名と続いている秒数を並べる", () => {
    expect(
      formatActivity(
        activity({
          code: "obstacle_stop",
          text: "障害物で停止中",
          detail: "stop_front",
          elapsed_sec: 5.7,
        }),
      ),
    ).toBe("障害物で停止中 ・ stop_front ・ 5 秒");
  });

  it("遠回りの棄却は、経路の長さと上限、続いている秒数を並べる", () => {
    expect(
      formatActivity(
        activity({
          code: "detour_rejected",
          text: "遠回りの経路を棄却して待機中",
          detail: "経路 152 m / 上限 45 m",
          elapsed_sec: 30.2,
        }),
      ),
    ).toBe("遠回りの経路を棄却して待機中 ・ 経路 152 m / 上限 45 m ・ 30 秒");
  });

  it("1 秒未満は秒数を並べない", () => {
    expect(
      formatActivity(
        activity({ code: "recovery", text: "リカバリー: 後退", elapsed_sec: 0.4 }),
      ),
    ).toBe("リカバリー: 後退");
  });

  it("アクションの detail (type) は並べない", () => {
    expect(
      formatActivity(
        activity({ code: "action", text: "地図切り替えを実行中", detail: "load_map" }),
      ),
    ).toBe("地図切り替えを実行中");
  });

  it("一時停止は要求元を並べる", () => {
    expect(
      formatActivity(
        activity({ code: "paused", text: "一時停止中", detail: "web" }),
      ),
    ).toBe("一時停止中 ・ web");
  });

  it("自己位置の活動は補足 (状態・速度の上限) を並べる", () => {
    expect(
      formatActivity(
        activity({
          code: "localization_slowdown",
          text: "自己位置の不確かさで減速中",
          detail: "SUSPECT, suspect, 上限 0.40 m/s",
        }),
      ),
    ).toBe("自己位置の不確かさで減速中 ・ SUSPECT, suspect, 上限 0.40 m/s");
  });

  it("リカバリーは段階と結果の補足と、続いている秒数を並べる", () => {
    expect(
      formatActivity(
        activity({
          code: "recovery",
          text: "リカバリー: 後退",
          detail: "2 回目 ・ この回の 4 段目 ・ これまで: 経路を引き直し=計画失敗",
          index: 3,
          total: 10,
          elapsed_sec: 2.4,
        }),
      ),
    ).toBe(
      "リカバリー: 後退 ・ 地点 4 / 10 ・ 2 回目 ・ この回の 4 段目 ・ これまで: 経路を引き直し=計画失敗 ・ 2 秒",
    );
  });

  it("経路が塞がっての待機は続いている秒数を並べる", () => {
    expect(
      formatActivity(
        activity({
          code: "path_blocked_wait",
          text: "経路が塞がっていて待機中",
          elapsed_sec: 5.2,
        }),
      ),
    ).toBe("経路が塞がっていて待機中 ・ 5 秒");
  });

  it("自己位置のずれの疑いは補足を並べる", () => {
    expect(
      formatActivity(
        activity({
          code: "localization_suspect_drive",
          text: "自己位置のずれを確認しながら走行中",
          detail: "SUSPECT, suspect, 異常: amcl_gnss",
        }),
      ),
    ).toBe("自己位置のずれを確認しながら走行中 ・ SUSPECT, suspect, 異常: amcl_gnss");
  });

  it("showsDetail は内部の値の detail を見せない", () => {
    expect(showsDetail("recovery")).toBe(true);
    expect(showsDetail("action")).toBe(false);
  });
});
