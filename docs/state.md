# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-22
- **フェーズ**: フィールド・ロボット・ROS 2 制御の基盤完了（PR #8 時点）→ 競技オブジェクト・得点評価へ

## 現行資産
- **フィールド**: 公式図面準拠のパラメトリック SDF（`sim/worlds/field_map.py` → `generate_field_sdf.py` → `field.sdf` / `field_with_robot.sdf`）
  - 7000×7000 mm、スタート 700×700 mm、木枠 38×89 mm、白線 50 mm
  - 外周・中央共通ゾーン・エリア1/2仕切り・スラローム・雑草ゾーン仕切りを再現
- **ロボット**: 4輪45° X配置オムニ、車輪径125 mm、500×500 mm、10 kg
  - `sim/robot/harurobo.urdf.xacro` と `sim/robot/harurobo/model.sdf`
- **ROS 2**: `src/harurobo_control/`（オムニ運動学、ウェイポイント制御、`area2_navigator`）
  - `ros_gz_bridge` 経由でエリア2進入を自律走行
- **テスト**: `tests/`（軽量 pytest、26件）／`features/`（Gazebo BDD、CIのみ）
- **CI**: `build-sim-image.yml`（GHCR イメージ）/ `sim-ci.yml`（colcon build + pytest）
- **ドキュメント**: `docs/rules.md`（ルール要約）、`.agent/skills/`（pr-ci-loop / sync-docs / sim-ros2-dev）

## 運用メモ
- 重い Gazebo 評価は GitHub Actions の Docker のみ。Antigravity では実行しない
- 寸法変更は `field_map.py` を編集し SDF を再生成する
- 外部原本（公式 PDF）はリポジトリに置かない
- 最新の完了 PR: #8（スラローム・仕切り木枠の復元）

## 次のタスク
1. フィールド上オブジェクト（サイコロ150 mm角、桜・雑草・除草剤ボトル各150 g）の簡易 SDF 追加
2. サイコロ操作・桜ボトル回収・共通ゾーン配置の機構モデルと得点評価（通常 pytest 中心）
3. 実機 I/F 設計（マイコン通信、エンコーダ/IMU、非常停止インタロック）

## ブロッカー（なければ「なし」）
- なし
