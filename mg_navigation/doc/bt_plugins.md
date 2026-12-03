# BT プラグイン

`bt_navigator` が読み込む BT ノード (`params/nav2_params.yaml` の `plugin_lib_names`)。一覧は [README](../README.md#bt-プラグイン)、使い方と BT 全体の動きは [mg_waypoint_navigation](../../mg_waypoint_navigation/README.md#behavior-tree)。BT の XML を書く人のため、ポートの既定値も載せる (ソースの `providedPorts()` が正)。

## IsPathClear

RPP (Humble 1.1.20 の `RegulatedPurePursuitController`) の衝突判定と同等以上に厳しく判定する。次のどこかで、フットプリントのコストが致死 (`LETHAL_OBSTACLE`) 以上ならブロックとする (Nav2 の `FootprintCollisionChecker` を使う。未知のセルの扱いも RPP と同じ)。

1. 現在の姿勢
2. 最小・最大の先読み距離のキャロットへ向かう動き。向きのずれが `rotate_to_heading_min_angle` を超えればその場の回転の掃引、そうでなければピュアパーシュートの円弧
3. 経路の、ロボットの最近傍点から `max_lookahead_dist + margin` までの範囲

- 設定値は持たない。RPP のパラメータ (`<controller_id>.lookahead_dist` など) を `controller_server` から、フットプリント・`footprint_padding`・`track_unknown_space`・`robot_base_frame` を `local_costmap` から取得する。tick の間隔が一定時間以上空いたら新しいリカバリーとみなし、取得し直す (パラメータの変更は次のリカバリーから効く)。取得できない間は FAILURE (再開しない)
- コストマップは `local_costmap/costmap_raw` を購読する。判定は、新しいコストマップか経路が届いたとき、または一定の周期ごと (姿勢の変化を反映する) に行い、tick では結果を返すだけ
- SUCCESS は、そのリカバリーの間に一度ブロックを観測し、その後、空いた状態が `clear_duration` 以上、かつコストマップ複数枚続いたとき。最初から空いている場合 (スリップなど障害物以外が原因の失敗) は SUCCESS にしない。ブロックはリカバリーに入る直前のコストマップでも記録するが、空いたことはリカバリーが始まってから届いたコストマップでだけ記録する (コストマップのクリア直後の空の地図で誤判定しない)。コストマップが一定時間届かなければ、空いたとはみなさない
- `local_costmap` の `publish_frequency` を下げると、「複数枚・一定時間以上」に時間がかかり、再開が遅れる
- RPP の `use_collision_detection` が false なら、常に FAILURE
- ログ (bt_navigator): リカバリーごとに最初の判定の結果 (`first check of this recovery: blocked=...`。コストマップの古さと経路の終点も出す)、塞がっていることを観測したとき (`path is blocked`)、空いて SUCCESS を返したとき (`path became clear, resuming`) に INFO を出す。経路がない、ロボットの姿勢や経路を変換できない、コストマップが古い、で判定できないときは WARN (間引いて出す)。リカバリーで早く再開しなかった理由は、最初の判定が `blocked=0` (障害物以外が原因と判断) か、判定できなかったかで見分ける
- Nav2 を更新するときは、RPP の判定 (`isCollisionImminent` など) の変更に合わせて見直す

| ポート | 既定値 | 内容 |
| :--- | :--- | :--- |
| `path` | なし | 判定する経路 |
| `margin` | `0.3` | 経路に沿って `max_lookahead_dist` の先まで見る距離 [m] |
| `clear_duration` | `1.0` | 空いた状態が続く必要のある時間 [s] |
| `controller_node` / `controller_id` | `controller_server` / `FollowPath` | RPP のパラメータの取得先 |
| `costmap_node` / `costmap_topic` | `local_costmap/local_costmap` / `local_costmap/costmap_raw` | コストマップのパラメータの取得先と購読するトピック |
| `transform_tolerance` | `0.2` | TF の許容時間 [s] |

## IsPathBlocked

経路の近くが今塞がっているかを判定する。判定は `IsPathClear` と同じ (RPP の衝突判定と同等以上)。パラメータの取得、コストマップの購読、評価は両者で共通のクラス (`PathClearanceMonitor`) が行う。

`mg_navigate_to_pose.xml` では 3 つの使い方をする。

- 走行中の定期的な再計画のゲート (`Inverter` で包む): 塞がっている間は再計画しない
- リカバリーで引き直した経路の確かめ (`Inverter` で包む): 塞がっていなければ走行へ戻る
- リカバリーの後退の条件 (そのまま): 今の経路が塞がっているときだけ後退する

判定の扱い:

- SUCCESS は、塞がっていると確定したときだけ。判定できないとき (パラメータの未取得、コストマップが古い、経路がない、`use_collision_detection` が false) は FAILURE。ゲートでは再計画を止めず、確かめでは走行へ戻して RPP に判定を任せ、後退の条件では後退しない
- リカバリーの段階の中のノードは、その段階で初めて tick される。最初の tick から判定できるよう、パラメータの応答を tick の中で短い上限まで待つ (サービスが見つからないときは待たない)
- `IsPathClear` と違い、tick の間隔でパラメータを取り直さない。パラメータは一度取得し、変更は拾わない
- ログ (bt_navigator): 塞がり始めと解消のときに INFO を出す (`holding periodic replanning` / `resuming periodic replanning`)
- ポートは `IsPathClear` から `clear_duration` を除いたもの (`path`, `margin`, `controller_node`, `controller_id`, `costmap_node`, `costmap_topic`, `transform_tolerance`)

## FindFreeStart

ロボットが、グローバルコストマップ (計画用地図) の障害物にめり込んでいるとき、その領域の外の最も近い位置を `free_start` に出す。
計画用地図にだけある進入禁止の領域に入ると、プランナが「始点が致死」で計画できず、リカバリーをくり返す。`ComputePathToPose` の `start` に `free_start` を渡せば、領域の外から計画でき、走行はローカルコストマップ (センサだけ) が見ながら領域から出る。

自己位置が跳ばずに縁へ浅く入ったときは、`global_costmap` の `keepout_escape_layer` が縁の帯を下げるので、プランナはその場で計画でき、この段階は働かない (フットプリントが致死にかからない)。この段階が扱うのは、跳んで入ったとき、深く入ったとき、自己位置監視がいないとき ([costmap_and_collision.md](./costmap_and_collision.md#計画用地図の障害物の縁からの脱出-keepout_escape_layer))。

- 衝突の判定は RPP と同じ (フットプリントのコストが致死以上。`IsPathClear` と同じ `PathClearanceChecker`)。フットプリントとコストマップは `global_costmap` から取得する (設定値は持たない)
- 探し方: ロボットの姿勢が衝突しているとき、衝突している領域の中だけを通る最短の道のり (ダイクストラ法。8 近傍) で、衝突しない最初の位置を選ぶ。領域の外に出てから進入禁止の線をまたぐことはしない。出口は、`margin` 以内に衝突する位置がない場所にする (出た直後に衝突へ戻らないため)。向きはロボットの今の向きのまま
- SUCCESS は `free_start` を出したときだけ。ロボットがめり込んでいない (探す必要がない)、`max_distance` 以内に出られない、判定できない (フットプリントの未取得、コストマップが未受信・古い、TF が取れない) ときは FAILURE (`free_start` は変えない)
- 自己位置が疑わしいときに領域から出ようとしても、誤った場所へ出るだけなので、`VerifyLocalization` と組み合わせて使う
- ログ (bt_navigator): 最初に見つけたとき INFO (`the robot is inside an obstacle of the global costmap`)、出られないとき WARN

| ポート | 既定値 | 内容 |
| :--- | :--- | :--- |
| `free_start` | なし | (出力) 領域の外の最も近い姿勢 |
| `max_distance` | `3.0` | 出口を探す距離の上限 [m] |
| `margin` | `0.1` | 出口に求める、衝突からの余裕 [m] |
| `controller_node` / `controller_id` | `controller_server` / `FollowPath` | `PathClearanceMonitor` の設定取得先 (RPP の設定は判定に使わない) |
| `costmap_node` / `costmap_topic` | `global_costmap/global_costmap` / `global_costmap/costmap_raw` | コストマップのパラメータの取得先と購読するトピック |
| `transform_tolerance` | `0.2` | TF の許容時間 [s] |

## VerifyLocalization

自己位置監視 (`localization_supervisor_node`) に検証要求 (`~/request_verify`。地図照合を 1 回) を出し、結果を状態 `/localization/status` の `verify_id`・`verify_result` で待つ (枠組みの [motion_gate.md](../../localization_supervisor/doc/motion_gate.md#検証要求))。

- SUCCESS は、今の推定 (AMCL) をそのまま確かめたとき。走行側は自己位置を頼りに動いてよい (障害物の領域からの脱出など)
- FAILURE は、別の姿勢へ補正した (次の段階で計画し直す)、決まらない (自己位置監視が AMCL 検証ゲートを閉じ、止めて照合する)、要求を受け付けられない (間隔の下限より早い・待っている要求がある)、`timeout` 秒以内に結果が来ないとき
- 自己位置監視が確かめを扱えない (自己位置監視がいない、AMCL 検証ゲートのない構成) ときは、従来どおり、直近の状態が `NORMAL` なら SUCCESS (構成 `legacy` など)
- 結果を INFO で出す

| ポート | 既定値 | 内容 |
| :--- | :--- | :--- |
| `service` | `/localization_supervisor_node/request_verify` | 検証要求のサービス |
| `topic` | `/localization/status` | 状態のトピック |
| `timeout` | `15.0` | 結果を待つ時間の上限 [s] |
| `requester` | `bt` | 要求元の名前 (記録用) |

## IsLocalizationHealthy

自己位置監視 (`localization_supervisor_node`) の状態 `/localization/status` (`localization_supervisor_msgs/LocalizationStatus`) が `NORMAL` なら SUCCESS。
自己位置が疑わしいとき (`SUSPECT`・`ISOLATED`・`RECOVERING`・`DEGRADED`) は、復旧に任せて、走行側の対処 (障害物の領域からの脱出など) を止める。

- 状態を受け取っていない、`max_age` 秒より古い (自己位置監視がいない、止まっている) ときは FAILURE。つまり、監視が `none` のときや、状態を配信するノードがないときは SUCCESS にならない
- 状態の変化 (信頼できる ↔ 信頼できない) のときに INFO を出す
- GNSS だけを除外している間 (`ISOLATED`) も FAILURE になる。将来の拡張: [doc/ideas](../../doc/ideas/localization_pose_trust.md)

| ポート | 既定値 | 内容 |
| :--- | :--- | :--- |
| `topic` | `/localization/status` | 状態のトピック |
| `max_age` | `3.0` | 状態を信頼する古さの上限 [s] |

## CommitPath

計画の結果 (`candidate`) を、追従する経路 (`path`) に反映する。計画が失敗しても今のゴールへの経路があれば保ち、なければ `path` を空にして FAILURE を返す。

遠回りの上限: プランナには経路長の上限がなく、前方が塞がると逆走して建物の反対側から回り込むような極端な経路を引くことがある。ゴールへ届く `candidate` の長さが「始点からゴールまでの直線距離 × `max_detour_ratio` + `max_detour_margin`」を超えるとき、その `candidate` は計画の失敗と同じに扱い、乗らない (今の `path` を保つ。保てなければ FAILURE でリカバリーに入り、塞がりが解けるまで待つ)。今追従している `path` には上限を掛けない。

- 目的は極端な逆走・大回りを止めることで、通常の迂回を細かく制限するものではない。比率と余裕は緩めに置く
- 基準は直線距離なので、正常な経路でも直線距離より大きく長い区間 (間隔の粗いウェイポイント、建物の向こう側への手動ゴール) では棄却して待ち続ける。ウェイポイントは経路に沿って置くか、上限を緩める
- 基準の直線距離は、その時点の始点 (ロボットの位置) から測る。採用した遠回りの経路を進んでゴールから離れると、上限もそれに合わせて広がる。「一気に逆走へ切り替わる」経路は防ぐが、少しずつ延びる遠回りは防がない (ゴールごとに基準を固定すれば防げるが、状態を持つことになるので採っていない)
- 通過点などで、新しいゴールへの最初の計画結果を棄却すると、追従する経路が空になって FAILURE を返す。RPP の待ちを挟まずにリカバリーへ入り、後退・首振りの段階を毎周期くり返す (到達できないゴールのときと同じ動き)
- `max_detour_ratio` を 0 にすると判定しない
切り替えの保留 (ヒステリシス): `switch_hold_time` が正のとき、候補と今の `path` がどちらも今のゴールへ届くなら、今と別のルートの候補にすぐは乗らない。真正面のコーンを左右どちらで避けるかが再計画のたびに入れ替わる振れと、横切る人の進む向きへ迂回し続ける追いかけを抑える。

- 同じルートかは、候補の始点 (計画したときのロボットの位置) から `route_compare_distance` の範囲で、2 つの経路の横方向のずれの最大が `same_route_distance` 未満かで判定する (今の経路は、候補の始点に最も近い点から先を比べる)
- すぐ採用する: 同じルートの候補 (ルートの中の更新)、今の経路の残り (ロボットからゴールまで) より `switch_shorter_margin` 以上短い候補、ロボットが今の経路から `max_path_deviation` より離れているとき (自己位置の飛び、経路からの逸脱)
- 保留する: それ以外の別のルートの候補。今の `path` を保って SUCCESS を返し、配信もしない。保留した候補は、候補どうしが同じルートのまま `switch_hold_time` 以上出続けたら採用する。候補が出るたびにルートが変わる間 (横切る人を追う候補、人混み) は数え直すので採用しない
- 判定の間隔が `switch_reset_gap` より空いたら (経路の近くが塞がって再計画のゲートが閉じた、リカバリーに入った、計画が失敗し続けた)、または別の `CommitPath` が今の `path` を入れ替えたら、保留を数え直す。`switch_reset_gap` は再計画の周期より長くする
- 判定はロボットの姿勢やコストマップを使わず、経路の形 (長さと横方向のずれ) だけで行う。今の経路が塞がっているかは見ない。塞がっていても別のルートの候補は保留するので、近づけば RPP が止め、居座ればリカバリーが迂回の経路に乗る
- 副作用: 遠くで見つけた静止物への迂回が最大 `switch_hold_time` 遅れる。その間に近づいて経路の近くが塞がる (`IsPathBlocked` のゲートが閉じる) と、走りながらの迂回ではなく、RPP の停止 → `failure_tolerance` の待ち → リカバリーで迂回、になる。近くでしか見えない低い物 (深度カメラだけが見る) で起きやすい。また、障害物が消えても、短縮が `switch_shorter_margin` 未満なら迂回の経路を保つ
- 定期の再計画の `CommitPath` だけで使う。ゴールの更新とリカバリーの `CommitPath` では使わない (塞がった経路を保ってリカバリーが進まなくなる)。`mg_waypoint_navigation` のテストが、XML でそうなっていることを確かめる
- 状態 (保留の始まりと、出続けている候補) はその `CommitPath` が持つ。`switch_hold_time` が 0 以下なら判定しない (従来どおり、ゴールへ届く候補はすぐ採用する)
- ログ (bt_navigator): 保留を始めたとき INFO (`evt=nav.path_switch_held`。ずれ・候補の長さ・今の経路の残りの長さ)、終わったとき INFO (`evt=nav.path_switch_resolved`。`result` は終わり方、`held_sec` は保留した時間、`alternatives` は保留の間に出た互いに別のルートの候補の数)。`result` は `same_route` (今のルートの候補に戻った。横切った人が去ったなど)、`persisted` (出続けたので採用した)、`shorter`、`off_path`、`interrupted` (数え直した)。`switch_hold_time` の調整では、`same_route` で終わった保留の `held_sec` (待てば戻った時間) と、`persisted` の件数を見る

- 採用した経路を `/navigation/committed_path` (`nav_msgs/Path`、transient local) に配信する。`candidate` を採用したときと、経路を空にしたときに配信し、今の経路を保つときは配信しない。planner_server の `/plan` は棄却した候補も含むので、経路の表示 (Web UI、RViz) とシーケンサの通過点の判定はこちらを使う。棄却した候補は RViz の `Plan Candidate` (既定は非表示) で `/plan` を見る
- 判定のたびに `/navigation/path_candidate_check` (`mg_msgs/PathCandidateCheck`、`rejected`・経路の長さ・直線距離・上限) を配信する。シーケンサが「いまの活動」の `detour_rejected` に使う ([architecture](../../mg_waypoint_navigation/doc/architecture.md#いまの活動-activity))
- ログ (bt_navigator): 棄却が始まったとき WARN (`evt=nav.detour_rejected`)、採用に戻ったとき INFO (`evt=nav.detour_accepted`)。変化のときだけ出す
- 配信とイベントログは、同じ木 (blackboard) の `CommitPath` で 1 つを共有する `CommitPathReporter` が行う。配信者が `CommitPath` ごとにあると、transient local の `/navigation/committed_path` を後から購読した表示 (Web UI・RViz) に、それぞれが最後に配信した古い経路が届いてしまうため

| ポート | 既定値 | 内容 |
| :--- | :--- | :--- |
| `candidate` | なし | 計画の結果 (`ComputePathToPose` の出力。失敗すると空になる) |
| `goal` | なし | 今のゴール |
| `path` | なし | 追従する経路 (入出力) |
| `goal_tolerance` | `0.6` | 経路の終点とゴールの距離がこれ以内なら、そのゴールへの経路とみなす [m] |
| `max_detour_ratio` | `2.0` | 直線距離に掛ける倍率。0 以下で遠回りの判定をしない |
| `max_detour_margin` | `10.0` | 上限に足す余裕 [m]。近いゴールへの通常の迂回を棄却しないため |
| `switch_hold_time` | `0.0` | 別のルートの候補を、出続けるまで採用しない時間 [s]。0 以下で切り替えの保留をしない |
| `same_route_distance` | `0.4` | 横方向のずれがこれ未満なら同じルートとみなす [m] |
| `route_compare_distance` | `5.0` | ルートを比べる、始点からの経路の長さ [m] |
| `switch_shorter_margin` | `0.5` | 今の経路の残りよりこれ以上短い別のルートは、保留せずに採用する [m] |
| `max_path_deviation` | `0.5` | ロボットが今の経路からこれより離れていれば、保留せずに採用する [m] |
| `switch_reset_gap` | `2.5` | 判定の間隔がこれより空いたら保留を数え直す [s] |
