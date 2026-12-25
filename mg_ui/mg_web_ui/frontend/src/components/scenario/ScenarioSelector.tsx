import { useMemo, useState } from "react";
import { useOpsValue } from "../../hooks/useOpsValue";
import type { ScenarioInfo } from "../../types/scenarioTest";
import {
  collectGroups,
  collectTags,
  filterScenarios,
  REGRESSION_GROUP,
  type ScenarioTier,
  tierScenarios,
} from "../../utils/scenarioTest";

/** 回帰テストの層(ショートカットボタンの対象) */
const TIERS: ScenarioTier[] = ["smoke", "full"];

interface ScenarioSelectorProps {
  scenarios: readonly ScenarioInfo[];
  selected: ReadonlySet<string>;
  onChange: (next: Set<string>) => void;
  onReload: () => void;
  disabled?: boolean;
}

export default function ScenarioSelector({
  scenarios,
  selected,
  onChange,
  onReload,
  disabled = false,
}: ScenarioSelectorProps) {
  const [group, setGroup] = useState("");
  const [tag, setTag] = useState("");
  const [showExcluded, setShowExcluded] = useState(false);
  const [showDescriptions, setShowDescriptions] = useOpsValue<boolean>(
    "scenario.showDescriptions",
    true,
  );

  const groups = useMemo(() => collectGroups(scenarios), [scenarios]);
  const tags = useMemo(() => collectTags(scenarios), [scenarios]);
  const visible = useMemo(
    () => filterScenarios(scenarios, { group, tag, showExcluded }),
    [scenarios, group, tag, showExcluded],
  );

  const toggle = (name: string) => {
    const next = new Set(selected);
    if (next.has(name)) next.delete(name);
    else next.add(name);
    onChange(next);
  };

  // 説明の全文を開いているシナリオ(名前)
  const [expanded, setExpanded] = useState<ReadonlySet<string>>(new Set());
  const toggleExpanded = (name: string) => {
    const next = new Set(expanded);
    if (next.has(name)) next.delete(name);
    else next.add(name);
    setExpanded(next);
  };

  // make scenario-test-all の TIER と同じシナリオだけを選択する(それまでの選択は置き換える)
  const selectTier = (tier: ScenarioTier) => {
    setGroup(REGRESSION_GROUP);
    setTag(tier === "smoke" ? "smoke" : "");
    setShowExcluded(false);
    onChange(new Set(tierScenarios(scenarios, tier).map((s) => s.name)));
  };

  const selectVisible = () => {
    onChange(new Set([...selected, ...visible.map((s) => s.name)]));
  };

  const selectClass =
    "bg-surface-sunken text-content text-xs rounded px-2 py-1 disabled:opacity-50";

  return (
    <div className="space-y-2">
      <div className="flex flex-wrap items-center gap-2">
        <select
          value={group}
          onChange={(e) => setGroup(e.target.value)}
          className={selectClass}
        >
          <option value="">すべてのグループ</option>
          {groups.map((g) => (
            <option key={g} value={g}>
              {g}
            </option>
          ))}
        </select>
        <select
          value={tag}
          onChange={(e) => setTag(e.target.value)}
          className={selectClass}
        >
          <option value="">すべてのタグ</option>
          {tags.map((t) => (
            <option key={t} value={t}>
              {t}
            </option>
          ))}
        </select>
        <label className="flex items-center gap-1 text-xs text-content select-none">
          <input
            type="checkbox"
            checked={showExcluded}
            onChange={(e) => setShowExcluded(e.target.checked)}
          />
          known_issue・measurement も表示
        </label>
        <label className="flex items-center gap-1 text-xs text-content select-none">
          <input
            type="checkbox"
            checked={showDescriptions}
            onChange={(e) => setShowDescriptions(e.target.checked)}
          />
          説明を表示
        </label>
      </div>

      <div className="flex items-center gap-2 text-xs">
        <span className="text-muted">ショートカット:</span>
        {TIERS.map((t) => (
          <button
            key={t}
            type="button"
            onClick={() => selectTier(t)}
            disabled={disabled || tierScenarios(scenarios, t).length === 0}
            title={`回帰テストの ${t} 層のシナリオだけを選択する(known_issue・measurement は除く。make scenario-test-all TIER=${t} と同じ)`}
            className="rounded bg-surface-sunken px-2 py-0.5 font-semibold text-accent hover:opacity-80 disabled:opacity-50"
          >
            {t} を選択
          </button>
        ))}
      </div>

      <div className="flex items-center gap-3 text-xs">
        <button
          type="button"
          onClick={selectVisible}
          disabled={disabled || visible.length === 0}
          className="text-accent hover:opacity-80 disabled:opacity-50"
        >
          表示中をすべて選択
        </button>
        <button
          type="button"
          onClick={() => onChange(new Set())}
          disabled={disabled || selected.size === 0}
          className="text-content hover:text-content disabled:opacity-50"
        >
          選択を解除
        </button>
        <button
          type="button"
          onClick={onReload}
          className="text-content hover:text-content"
        >
          一覧を再読み込み
        </button>
        <span className="ml-auto text-muted">{selected.size} 件選択</span>
      </div>

      <ul className="max-h-80 overflow-y-auto divide-y divide-line rounded bg-surface-sunken">
        {visible.length === 0 && (
          <li className="px-2 py-3 text-xs text-muted">
            シナリオがありません(system_manager
            に接続できているか確認してください)
          </li>
        )}
        {visible.map((s) => (
          <li key={`${s.group}/${s.name}`}>
            <label className="flex items-start gap-2 px-2 py-1.5 hover:bg-surface-sunken cursor-pointer">
              <input
                type="checkbox"
                className="mt-0.5"
                checked={selected.has(s.name)}
                onChange={() => toggle(s.name)}
                disabled={disabled}
              />
              <span className="min-w-0 flex-1">
                <span className="block text-sm text-content break-all">
                  {s.name}
                  <span className="ml-2 text-[10px] text-muted">
                    {s.group}
                  </span>
                </span>
                {s.error ? (
                  <span className="block text-[10px] text-error">
                    YAML を読めません: {s.error}
                  </span>
                ) : (
                  <>
                    {showDescriptions && s.description && (
                      <span
                        className={`block whitespace-pre-line text-xs text-muted ${
                          expanded.has(s.name) ? "" : "line-clamp-2"
                        }`}
                      >
                        {s.description}
                      </span>
                    )}
                    <span className="flex flex-wrap gap-1 mt-0.5">
                      {s.tags.map((t) => (
                        <span
                          key={t}
                          className="rounded bg-surface-sunken px-1 text-[10px] text-content"
                        >
                          {t}
                        </span>
                      ))}
                    </span>
                  </>
                )}
              </span>
              {showDescriptions && s.description && (
                <button
                  type="button"
                  aria-expanded={expanded.has(s.name)}
                  title={expanded.has(s.name) ? "説明を閉じる" : "説明の全文を開く"}
                  onClick={() => toggleExpanded(s.name)}
                  className="px-1 text-xs text-muted hover:text-content"
                >
                  {expanded.has(s.name) ? "▾" : "▸"}
                </button>
              )}
            </label>
          </li>
        ))}
      </ul>
    </div>
  );
}
