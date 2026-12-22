# プロジェクト状態（State）

- **最終更新日**: 2026-12-22
- **現在のフェーズ**: 基盤構築完了 → 機体モデル・基本走行評価フェーズへ移行

## 完了済み
- リポジトリの初期土台を作成（`AGENTS.md`, `.gitignore`, `docs/`, `features/`, `sim/`, `docker/`）
- 自作フィールド STL（`sim/worlds/meshes/field.stl`）の配置および読み込み用 `sim/worlds/field.sdf` を作成
- ROS 2 Humble + Gazebo Fortress 軽量ヘッドレス `docker/Dockerfile`、最小 BDD 評価（`features/world_sanity.feature` / `sim/eval/world_runner.py`）、ローカル単体テスト（`tests/`）、GitHub Actions ワークフロー（`build-sim-image.yml` / `sim-ci.yml`）を作成
- GitHub Actions にて GHCR へのシミュレーションイメージ初回ビルドおよび `Headless Gazebo Simulation CI` のグリーンを確認
- 関西春ロボコン 2027「SAKURA AVENUE」ver.1.0.0 のルール要点を自分の言葉で `docs/rules.md` に整理

## 次のタスク
1. `sim/worlds/field.sdf`（7m × 7m）上の赤／青コートおよびスタートゾーン・各ゾーンの座標対応を定義する
2. 初期制限（700 × 700 × 700 mm / 20 kg 以下）に収まる機体の簡易 3D モデル（URDF/Xacro/SDF）を `sim/robot/` に作成する
3. フィールド上でのスポーン・接地安定・基本移動（例：スタートゾーン → エリア 2 進入）を BDD シナリオ化し、ヘッドレス Gazebo CI で自動評価する

## 進行中の作業
- なし

## ブロッカー・懸案事項
- なし
