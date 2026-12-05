# localization_supervisor_node

設定ファイルに書いた情報源・判定・総合・状態遷移・復旧の組み合わせで、自己位置推定が地図やほかの情報源と合っているかを周期ごとに確かめ、状態・診断・イベントを出す。`state_machine.recovery_enabled` が `true` なら、異常を確認したときに除外・再初期化して復旧する。
判定と状態遷移と復旧の計画は中核 (`core/`、[design.md](./design.md)) にあり、ノード (`ros/supervisor_node.py`) は、入力を標本にして中核に渡し、結果を出して、中核の指示を再初期化の送り先と出力部に渡すだけにする。

## パラメータ (ROS)

| 名前 | 内容 |
| :--- | :--- |
| `config_file` | 設定ファイルのパス (必須。[parameters.md](./parameters.md)) |
| `profile` | 重ねるプロファイル (空は基本設定。カンマで区切ると左から順に重ねる) |
| `use_gate` | 設定の `gate` 節の AMCL 検証ゲートを使う (起動時だけ。[motion_gate.md](./motion_gate.md)) |
| `gate_observe_only` | AMCL 検証ゲートを判定と照合だけにする (`use_gate` のとき。AMCL 検証ゲートも自己位置監視も何もせず、イベントと状態だけ出す) |

`profile` は走行中に変えられる (`ros2 param set`)。知らない名前は拒否する。変えると、判定・総合・状態遷移・復旧を作り直す (状態は `NORMAL` から)。AMCL 検証ゲートは作り直さない (状態を保つ)。

設定ファイルは起動時にすべて検証する (プロファイルも)。入力のアダプタ・再初期化の送り先・出力部・ AMCL 検証ゲートは起動時に基本設定で作るので、プロファイルで `sources`・`recovery.resetters`・`recovery.actuators`・`gate` は変えられない。`recovery_enabled` にした設定 (プロファイルを含む) には、`recovery.resetters` が要る。

### AMCL 検証ゲートを使うとき

- 周期は AMCL 検証ゲートの周期 (`gate.period_sec`) にし、判定・総合・状態遷移は `period_sec` ごとに回す。AMCL 検証ゲートの照合は、周期の処理と別のスレッドで回す。
- 姿勢補正・推定器を融合に入れるかの AMCL 検証ゲート・一時停止は、AMCL 検証ゲートが決める。自己位置監視の復旧も、AMCL 検証ゲートを閉じさせて AMCL 検証ゲートの照合で決める (分担は [design.md](./design.md#amcl-検証ゲートを入れたとき))。
- `external_reinit.topics` は購読しない。外からの `/initialpose` は、推定器の飛びとして AMCL 検証ゲートが判定する。手動の初期姿勢は `gate.manual_pose_topic` で受ける。

## 入出力

| 種類 | 名前 | 型 | 内容 |
| :--- | :--- | :--- | :--- |
| 購読 | 設定の `sources.<名前>.input` | アダプタごと | 情報源の標本 ([plugins.md](./plugins.md#入力のアダプタ-sourceadapter)) |
| TF | アダプタが引く座標 | | センサの取り付け位置など |
| 購読 | 設定 (基本設定とすべてのプロファイル) の `external_reinit.topics` | `geometry_msgs/PoseWithCovarianceStamped` | 外からの再初期化 (下記)。AMCL 検証ゲートを使うときは購読しない |
| 購読 | 設定の `gate.manual_pose_topic`・`gate.manual_pose_as_given_topic` | `geometry_msgs/PoseWithCovarianceStamped` | 手動の初期姿勢 (照合する・照合しない。AMCL 検証ゲートを使うとき) |
| 購読 | 設定の `suspension.topic` | `localization_supervisor_msgs/GateState` | ゲートの調停ノードの状態。推定器を外から止めている間を知る (下記) |
| 配信 | 設定の `output.status_topic` | `localization_supervisor_msgs/LocalizationStatus` | 周期ごとの状態 |
| 配信 | 設定の `recovery.resetters` | 送り先ごと | 選んだ姿勢 ([plugins.md](./plugins.md#再初期化の送り先-poseresetter)) |
| 配信・サービス | 設定の `recovery.actuators` | 出力部ごと | ゲートの開閉、停止要求など ([plugins.md](./plugins.md#出力部-actuator)) |
| サービス | `~/set_profile` | `localization_supervisor_msgs/SetProfile` | プロファイルの切り替え (`profile` パラメータを変えるのと同じ) |
| サービス | `~/request_verify` | `localization_supervisor_msgs/RequestVerify` | 走行側からの検証要求 ([motion_gate.md](./motion_gate.md#検証要求))。番号を返し、結果は状態の `verify_id`・`verify_result` に出す。AMCL 検証ゲートがなければ `supported` が偽 |
| サービス | `~/reseed_estimator` | `localization_supervisor_msgs/ReseedEstimator` | 走行の手順からの推定器の撒き直し ([motion_gate.md](./motion_gate.md#撒き直して戻す))。休止の間なら予約し、やめたときに照合の代わりに撒き直す。AMCL 検証ゲートがなければ `success` が偽 |

## 状態のメッセージ

`LocalizationStatus` の各フィールドの意味は `.msg` のコメントを参照。中身は `core/status.py` で周期の結果から作る (自己位置監視以外の監視も、同じ形で出せる)。

- `blame` / `contaminated`: 疑わしい独立の情報源と、汚れていると見なす融合の結果 ([design.md](./design.md#疑わしい情報源の切り分け-blamecontaminated))
- `checks`: 有効な判定のインスタンスごとの状態・`score`・累積・記録用の値
- `hold_requested`: 除外してから戻すまで、走行を止めてほしい
- `footprint_in_lethal` / `lethal_depth_m`: 安全の信号 ([design.md](./design.md#安全の信号))。設定に `safety` が無いか、地図・姿勢が無いときは、`false` / `-1`
- `pose_continuous`: 姿勢の連続性 ([design.md](./design.md#姿勢の連続性))。設定に `continuity` が無いか、判定できないときは `false`。診断の値にも出す
- `suspended_by`: 推定器を外から止めている要求元 (下記)。空なら止めていない。診断の値にも出す

## 復旧

異常を確認すると (`recovery_enabled`)、状態が `ISOLATED` になり、対処が除外する (`gate` など) と同時に、`hold_requested` で走行を止めてほしいと知らせる (`pause_request` など)。`isolate_hold_sec` 待って `RECOVERING` になり、復旧の計画を `retry_sec` ごとに繰り返す。
候補が選べたら、イベント `<prefix>.reinit_requested` を出して、再初期化の送り先にすべて送る。収束 (`recovery.convergence`) を確認したら `NORMAL` に戻り、除外を戻す。
候補を選べない (`<prefix>.reinit_skipped` の `reason`)、または収束しない時間切れが続くと `DEGRADED` になる (走行を止めてほしいまま、一定の間隔で再び試す)。
`blame` が `state_machine.isolate_only` の情報源のときは、`ISOLATED` のまま、走行を止めず、再初期化もしない (出力部 `variance_scale` が、その情報源の分散を上限にするだけ)。異常がなくなれば `NORMAL` に戻る。
出力部は起動時に作るので、プロファイルでは変えられない。プロファイルを切り替えると、自己位置監視は作り直されて `NORMAL` から始まり、対処は次の周期の結果に従って働きかけを戻す (一時停止を解く、ゲートを開けるなど)。

- **自己位置監視自身の再初期化**: 送った再初期化のメッセージは、トピックとヘッダの時刻で見分けて、外からの再初期化として扱わない。
- **戻し方**: `recovery_enabled: false` にする (通知だけ)、プロファイルを替える、対処の設定を外す。

## 推定器を外から止めている間

設定の `suspension` があるとき、`suspension.topic` (ゲートの調停ノードの状態) で、`suspension.requesters` のどれかが推定器のゲートを閉じている間を、走行の手順が推定器を意図して止めている間とする。止めると決めた区間では推定器がずれてよいので、その間は自己位置監視が推定器を疑って止めたり補正したりしない。

- `suspension.disabled_detectors` の判定を外す (判定できないとして出す)。残した判定は判定とイベント (`check_changed`) だけ出し、総合を進めない。状態は `NORMAL` のまま (止めた時点で復旧の途中なら、`NORMAL` に戻して復旧をやめる)。
- 信頼できる周期としない。アンカーと残差の標本を残さないので、残差の分散の倍率は止める前の値のまま保つ (融合の結果が、止めていない情報源に引かれて動く間の差を学ばない)。
- 走行制約の自己位置状況は正常 (照合で確かめないまま走った距離では未観測にしない)。
- AMCL 検証ゲートは休止する ([motion_gate.md](./motion_gate.md#推定器を外から止めている間))。やめたら、AMCL 検証ゲートが照合で決めてから推定器を戻し、決着を検証要求の結果として状態に出す。自己位置監視は、外した判定の内部状態と累積を捨てて `grace.after_reset_sec` の猶予を置く。
- 自己位置監視自身の窓口は、止めた要求元と別に、休止の間も閉じる (やめた直後に、照合の前の推定器を融合に入れない)。ゲートの調停ノードのイベント `gate.changed` は、自己位置監視が閉じるので warn になる。
- イベント: `<prefix>.estimator_suspended` (`by`、`state`: 止める前の状態)、`<prefix>.estimator_resumed`。
- 戻し方: 設定の `suspension` を消す。

## 想定外への対処

- **外からの再初期化**: `external_reinit.topics` に、自己位置監視以外から届いたら、人やほかのノードによる上書きとして扱う。状態を `NORMAL` に戻し (復旧は中断)、累積・判定の内部状態・アンカーを捨てて、`grace.after_reset_sec` の間は総合しない。イベント `<prefix>.external_reinit`。購読は起動時に作るので、どのプロファイルのトピックも購読し、今のプロファイルの `external_reinit.topics` にないトピックからのものは無視する (シナリオ試験で `/initialpose` から故障を注入するときに外す)。
- **地図の切り替え**: 判定が使う地図が替わったら (最初に届いたときは除く)、同じように捨てて猶予を置く。イベント `<prefix>.map_changed`。
- **時刻**: 周期の時刻はノードの時計 (`use_sim_time` に従う)。標本の時刻はメッセージの header。

## 診断とイベント

- 診断 `<ノード名>: <output.diagnostic_name>` (ハードウェア ID は `output.hardware_id`)。`NORMAL` は OK、`DEGRADED` は ERROR、それ以外は WARN。値は `blame`・`fusion_level`・`profile`・`last_event` などと、判定のインスタンスごとの `check.<名前>` (`<状態> <score>`)。
- イベントは `events.sink` のプラグインで出す (標準は logfmt の 1 行)。名前の前置きは `events.prefix`。

| イベント | レベル | 値 |
| :--- | :--- | :--- |
| `node.started` | info | `name`、`config`、`profile`、`detectors` |
| `<prefix>.state_changed` | 状態による (`NORMAL` へは info、`DEGRADED` へは error、ほかは warn) | `from`、`to`、`reason`、`blame`、`fusion_level` |
| `<prefix>.external_reinit` | warn | `topic`、`state` (そのときの状態) |
| `<prefix>.map_changed` | info | `sources` |
| `<prefix>.lethal` | 入ったら warn、出たら info | `in_lethal`、`fraction`、`depth_m` |
| `<prefix>.profile_changed` | info | `from`、`to` |
| `<prefix>.estimator_suspended` | info | 推定器を外から止めた: `by` (止めた要求元)、`state` (止める前の状態) |
| `<prefix>.estimator_resumed` | info | 推定器を外から止めるのをやめた |
| `<prefix>.check_changed` | info | 判定のインスタンスが正常と異常の間で変わったとき(判定できない周期は飛ばす): `check`、`to` (`normal` / `anomaly`)、`score`、判定の値 `v_<名前>` |
| `<prefix>.residual_changed` | 大きくなったら warn、戻ったら info | 残差から求めた分散の倍率が `notify_scale` 以上になった・戻った: `residual`、`high`、`scale`、`mean_d2`、`count` |
| `<prefix>.recovery_candidate` | info | 計画ごと・候補ごとに `origin`、`x`、`y`、`yaw`、`total`、`vetoed_by`、評価ごとの `score_<名前>` |
| `<prefix>.reinit_requested` | warn | 選んだ候補の `origin`、`x`、`y`、`yaw`、`reason`、`margin`、`blame`、`attempt`、`candidates`、`elapsed_ms`、`generators` (候補を作るものごとの結果の理由) |
| `<prefix>.reinit_skipped` | warn | 選べなかった `reason` (`no_candidates`・`all_vetoed`・`low_score`・`ambiguous`)、`attempt`、`candidates`、`elapsed_ms`、`generators`。観測が増えるまで撒き直さないときは `reason` が `no_new_observation` で、`attempt`、最後の再初期化からの `distance_m`、`rotation_rad` |
| `<prefix>.observe_requested` | warn | 観測を増やす動作を求めた (`recovery.observe`): 再初期化も収束の確認もできなかった時間 `waited_sec`、`blame` |
