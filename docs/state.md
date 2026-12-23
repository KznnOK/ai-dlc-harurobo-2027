# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-23
- **フェーズ**: 評価基盤・可視化レポート完了 → 機構モデル・得点タスク評価へ

## 現行資産
- **フィールド**: 公式図面準拠パラメトリック SDF（`sim/worlds/field_map.py` → `generate_field_sdf.py`）
  - `field.sdf` / `field_with_robot.sdf` / `field_with_objects.sdf` を一元生成
  - 7000×7000 mm、スタート 700×700 mm、木枠 38×89 mm、白線 50 mm、スラローム・雑草仕切り再現
- **競技オブジェクト**: `sim/worlds/objects_spec.py` に 4 種（サイコロ・桜/除草剤/雑草ボトル）を一元定義
  - 赤・青コート線対称配置（計 48 個）、簡易 SDF 生成＋2 秒静止安定性評価（`sim/eval/objects_runner.py`）
- **ロボット**: 4輪45° X配置オムニ、車輪径125 mm、500×500 mm、10 kg
  - `sim/robot/harurobo.urdf.xacro` と `sim/robot/harurobo/model.sdf`
- **ROS 2**: `src/harurobo_control/`（オムニ運動学、ウェイポイント制御、`area2_navigator`）
  - `ros_gz_bridge` 経由でエリア2進入を自律走行
- **CI 可視化レポート**: `sim/eval/eval_metrics.py` + `sim/eval/generate_report.py`（標準ライブラリのみ）
  - `sim-ci.yml` で Job Summary 表と 2D 俯瞰図・時系列 SVG を自動出力・Artifacts 保存（`if: always()`）
- **テスト**: `tests/`（軽量 pytest 36件＋Gazebo 統合 2件）／`features/`（Gazebo BDD、CIのみ）
- **ドキュメント**: `docs/rules.md`（ルール要約）、`.agent/skills/`（pr-ci-loop / sync-docs / sim-ros2-dev）

## 運用メモ
- 重い Gazebo 評価は GitHub Actions の Docker のみ。Antigravity では実行しない
- 寸法・オブジェクト変更は `field_map.py` / `objects_spec.py` を編集し `generate_field_sdf.py` を再実行
- 外部原本（公式 PDF）はリポジトリに置かない
- 最新の完了作業: PR #11（Issue #10 競技オブジェクト）、Issue #12（CI サマリー表＋SVG レポート）

## 次のタスク
1. サイコロ操作・桜ボトル回収・共通ゾーン配置の機構モデルと得点評価（通常 pytest 中心）
2. 競技オブジェクトの暫定寸法・物理パラメータ（`objects_spec.py` 内 `[PROVISIONAL]`）の実測値反映
3. 実機 I/F 設計（マイコン通信、エンコーダ/IMU、非常停止インタロック）

## ブロッカー（なければ「なし」）
- なし
