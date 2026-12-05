import { describe, expect, it } from "vitest";
import {
  buildMessageTemplate,
  describeAmclGate,
  describeGnssGate,
  parseReseedRequest,
  describeServiceResponse,
  describeVerifyResponse,
  GOAL_BT_OPTIONS,
  formatSpeedLimit,
  isGoalBtMode,
  isSequenceMode,
  mapDisplayName,
  parseJsonObject,
  parseNavigationMode,
  parseSpeedLimit,
  relocalizeService,
} from "./waypointActions";
import { SERVICES } from "../ros/services";

describe("parseJsonObject", () => {
  it("treats empty input as an empty object", () => {
    expect(parseJsonObject("  ")).toEqual({ ok: true, value: {} });
  });

  it("parses an object", () => {
    expect(parseJsonObject('{"data": true}')).toEqual({
      ok: true,
      value: { data: true },
    });
  });

  it("rejects broken JSON and non-objects", () => {
    expect(parseJsonObject("{data:").ok).toBe(false);
    expect(parseJsonObject("[1]").ok).toBe(false);
    expect(parseJsonObject("3").ok).toBe(false);
    expect(parseJsonObject("null").ok).toBe(false);
  });
});

describe("buildMessageTemplate", () => {
  it("fills primitive fields with defaults", () => {
    expect(buildMessageTemplate("bool data")).toEqual({ data: false });
    expect(
      buildMessageTemplate("string requester_id\nbool active\nint32 n"),
    ).toEqual({ requester_id: "", active: false, n: 0 });
  });

  it("skips constants", () => {
    expect(buildMessageTemplate("uint8 NORMAL=0\nuint8 state")).toEqual({
      state: 0,
    });
  });

  it("expands nested messages and arrays", () => {
    const schema = `geometry_msgs/Vector3 linear
string[] names
float64[3] fixed
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z`;
    expect(buildMessageTemplate(schema)).toEqual({
      linear: { x: 0, y: 0, z: 0 },
      names: [],
      fixed: [0, 0, 0],
    });
  });

  it("resolves nested types written with and without the msg segment", () => {
    const schema = `geometry_msgs/msg/Vector3 v
================================================================================
MSG: geometry_msgs/msg/Vector3
float64 x`;
    expect(buildMessageTemplate(schema)).toEqual({ v: { x: 0 } });
  });

  it("returns an empty object for an empty request", () => {
    expect(buildMessageTemplate("")).toEqual({});
  });
});

describe("parseNavigationMode", () => {
  it("reads mode and behavior tree", () => {
    expect(
      parseNavigationMode('{"mode":"normal","behavior_tree":"a.xml"}'),
    ).toEqual({ mode: "normal", behavior_tree: "a.xml" });
  });

  it("returns null for anything else", () => {
    expect(parseNavigationMode("normal")).toBeNull();
    expect(parseNavigationMode('{"mode":"normal"}')).toBeNull();
    expect(parseNavigationMode("null")).toBeNull();
  });
});

describe("goal BT options", () => {
  it("offers the modes the sequencer accepts, Nav2 default first", () => {
    expect(GOAL_BT_OPTIONS.map((o) => o.value)).toEqual([
      "default",
      "normal",
      "queue_wait",
      "keep_moving",
    ]);
  });

  it("recognizes only those modes", () => {
    expect(isGoalBtMode("queue_wait")).toBe(true);
    expect(isGoalBtMode("keep_moving")).toBe(true);
    expect(isGoalBtMode("fast")).toBe(false);
    expect(isGoalBtMode("")).toBe(false);
  });
});

describe("describeServiceResponse", () => {
  it("uses success and message when present", () => {
    expect(
      describeServiceResponse({ success: true, message: "attached" }),
    ).toEqual({
      ok: true,
      text: "attached",
    });
    expect(
      describeServiceResponse({ success: false, message: "failed" }),
    ).toEqual({
      ok: false,
      text: "failed",
    });
  });

  it("falls back to the success flag when the message is empty", () => {
    expect(describeServiceResponse({ success: true, message: "" })).toEqual({
      ok: true,
      text: "true",
    });
  });

  it("shows other responses as JSON and treats them as success", () => {
    expect(describeServiceResponse({})).toEqual({ ok: true, text: "{}" });
    expect(describeServiceResponse({ result: 1 })).toEqual({
      ok: true,
      text: '{"result":1}',
    });
  });
});

describe("describeAmclGate", () => {
  it("is unknown until the state arrives", () => {
    expect(describeAmclGate(null).label).toBe("UNKNOWN");
  });

  it("is ON when applied and wanted", () => {
    expect(
      describeAmclGate({ desired: true, applied: true, holders: [] }),
    ).toEqual({ label: "ON", detail: "" });
  });

  it("names who holds the gate closed", () => {
    expect(
      describeAmclGate({
        desired: false,
        applied: true,
        holders: ["supervisor", "waypoint"],
      }),
    ).toEqual({ label: "OFF", detail: "held by: supervisor, waypoint" });
  });

  it("is pending while the wanted value is not applied", () => {
    expect(
      describeAmclGate({
        desired: false,
        applied: false,
        holders: ["waypoint"],
      }),
    ).toEqual({
      label: "PENDING",
      detail: "OFF requested, not applied to the gate yet",
    });
  });
});

describe("describeGnssGate", () => {
  it("maps the published flag", () => {
    expect(describeGnssGate(null).label).toBe("UNKNOWN");
    expect(describeGnssGate(true).label).toBe("ON");
    expect(describeGnssGate(false).label).toBe("OFF");
  });
});

describe("parseReseedRequest", () => {
  it("accepts positive widths", () => {
    expect(parseReseedRequest("2.5", "0.3")).toEqual({
      ok: true,
      request: { std_xy_m: 2.5, std_yaw_rad: 0.3, nomotion_updates: 0 },
    });
  });
  it("rejects empty, zero and negative widths", () => {
    expect(parseReseedRequest("", "0.3").ok).toBe(false);
    expect(parseReseedRequest("0", "0.3").ok).toBe(false);
    expect(parseReseedRequest("2.5", "-1").ok).toBe(false);
    expect(parseReseedRequest("abc", "0.3").ok).toBe(false);
  });
});

describe("mapDisplayName", () => {
  it("shows the file name", () => {
    expect(mapDisplayName("/root/ros2_data/map/localization_1.yaml")).toBe(
      "localization_1.yaml",
    );
  });

  it("shows a dash when nothing is loaded", () => {
    expect(mapDisplayName("")).toBe("—");
  });
});

describe("relocalizeService", () => {
  it("prefers the GNSS initializer, then the gate's map matching", () => {
    expect(
      relocalizeService([
        SERVICES.GNSS_AMCL_REINIT,
        SERVICES.LOCALIZATION_REQUEST_VERIFY,
      ]),
    ).toBe(SERVICES.GNSS_AMCL_REINIT);
    expect(relocalizeService([SERVICES.LOCALIZATION_REQUEST_VERIFY])).toBe(
      SERVICES.LOCALIZATION_REQUEST_VERIFY,
    );
    expect(relocalizeService([])).toBeNull();
  });
});

describe("describeVerifyResponse", () => {
  it("reports support and acceptance", () => {
    expect(
      describeVerifyResponse({
        supported: false,
        accepted: false,
        id: 0,
        message: "",
      }).ok,
    ).toBe(false);
    expect(
      describeVerifyResponse({
        supported: true,
        accepted: false,
        id: 0,
        message: "too early",
      }),
    ).toEqual({ ok: false, text: "not accepted: too early" });
    expect(
      describeVerifyResponse({
        supported: true,
        accepted: true,
        id: 7,
        message: "",
      }),
    ).toEqual({
      ok: true,
      text: "verify requested (id 7)",
    });
  });
});

describe("isSequenceMode", () => {
  it("accepts only the sequence modes (not the Nav2 default)", () => {
    expect(isSequenceMode("keep_moving")).toBe(true);
    expect(isSequenceMode("default")).toBe(false);
  });
});

describe("parseSpeedLimit", () => {
  it("accepts zero and positive numbers", () => {
    expect(parseSpeedLimit(" 0.3 ")).toEqual({ ok: true, value: 0.3 });
    expect(parseSpeedLimit("0")).toEqual({ ok: true, value: 0 });
  });

  it("rejects empty, negative and non-numbers", () => {
    for (const text of ["", "-0.1", "slow", "Infinity"]) {
      expect(parseSpeedLimit(text).ok).toBe(false);
    }
  });
});

describe("formatSpeedLimit", () => {
  it("shows no limit for zero and unknown before the first message", () => {
    expect(formatSpeedLimit(0)).toBe("上限なし");
    expect(formatSpeedLimit(0.3)).toBe("0.30 m/s");
    expect(formatSpeedLimit(null)).toBe("不明");
  });
});
