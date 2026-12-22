# プロジェクト状態（State）

- **最終更新日**: 2026-12-22
- **現在のフェーズ**: 簡易ロボット基本走行評価フェーズ完了 → ROS 2 制御ノード／オブジェクト評価へ移行

## 完了済み
- リポジトリの初期土台を作成（`AGENTS.md`, `.gitignore`, `docs/`, `features/`, `sim/`, `docker/`）
- 自作フィールド STL（`sim/worlds/meshes/field.stl`）の配置および読み込み用 `sim/worlds/field.sdf`（床面 `Z=0.000m` 正規化済み）を作成
- ROS 2 Humble + Gazebo Fortress 軽量ヘッドレス `docker/Dockerfile`、最小 BDD 評価（`features/world_sanity.feature` / `sim/eval/world_runner.py`）、ローカル単体テスト（`tests/`）、GitHub Actions ワークフロー（`build-sim-image.yml` / `sim-ci.yml`）を作成
- GitHub Actions にて GHCR へのシミュレーションイメージ初回ビルドおよび `Headless Gazebo Simulation CI` のグリーンを確認
- 関西春ロボコン 2027「SAKURA AVENUE」ver.1.0.0 のルール要点を自分の言葉で `docs/rules.md` に整理
- フィールド座標定義（`sim/worlds/field_map.py`）、簡易全方向移動ロボットモデル（`sim/robot/harurobo/model.sdf`：`500×500×300 mm` / `10 kg`）、およびロボットのスポーン静止安定性・エリア 2 進入（+10 点条件）を検証するヘッドレス Gazebo BDD 評価（`features/robot_basic_drive.feature` / `sim/eval/robot_runner.py`）を作成

## 次のタスク
1. （必要に応じて）正確な寸法に修正したフィールド STL への差し替えと `sim/worlds/field_map.py` の座標同期
2. ROS 2 制御ノード（`ros_gz_bridge` 連携による `/cmd_vel`・`/odom` 制御と自律移動ロジック）の最小実装と BDD 評価
3. フィールド上オブジェクト（サイコロ・桜ボトル・雑草ボトル等）の簡易 SDF 追加と、得点・反則判定（サイコロ操作・桜ボトル配置）への拡張

## 進行中の作業
- なし

## ブロッカー・懸案事項
- 現行の `sim/worlds/meshes/field.stl` に一部寸法誤差が含まれる可能性がある（`docs/memory.md` に詳細記録済み）。正確な CAD 確定後に `field_map.py` を同期予定。
