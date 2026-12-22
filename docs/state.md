# プロジェクト状態（State）

- **最終更新日**: 2026-12-22
- **現在のフェーズ**: 初期セットアップ中（ヘッドレスGazebo CI 最小土台構築）

## 完了済み
- リポジトリの初期土台を作成（`AGENTS.md`, `.gitignore`, `docs/`, `features/`, `sim/`, `docker/`）
- 自作フィールド STL（`sim/worlds/meshes/field.stl`）の配置および読み込み用 `sim/worlds/field.sdf` を作成
- ROS 2 Humble + Gazebo Fortress 軽量ヘッドレス `docker/Dockerfile`、最小 BDD 評価（`features/world_sanity.feature` / `sim/eval/world_runner.py`）、ローカル単体テスト（`tests/`）、GitHub Actions ワークフロー（`build-sim-image.yml` / `sim-ci.yml`）を作成

## 次のタスク
1. PR マージ後、`build-sim-image.yml` で GHCR へ初回イメージをビルド・プッシュし、`sim-ci.yml` を手動実行（`workflow_dispatch`）してヘッドレス Gazebo 評価の初回グリーンを確認する
2. 機体の簡易 3D モデル（URDF/Xacro/SDF）を `sim/robot/` に作成し、フィールド上でのスポーン・基本挙動評価へ拡張する
3. 大会公式ルールの要点を自分の言葉で `docs/rules.md` に整理する

## 進行中の作業
- なし

## ブロッカー・懸案事項
- 初回 PR マージ前は GHCR にシミュレーションイメージが未作成のため、初回グリーン確認はマージ後のイメージビルド完了後に `sim-ci.yml` を手動実行して行う
