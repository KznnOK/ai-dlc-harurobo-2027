# プロジェクト状態（State）

- **最終更新日**: 2026-12-22
- **現在のフェーズ**: ROS 2 制御＋4輪オムニURDF連携フェーズ完了 → 競技オブジェクト・得点タスク評価へ移行

## 完了済み
- リポジトリの初期土台を作成（`AGENTS.md`, `.gitignore`, `docs/`, `features/`, `sim/`, `docker/`）
- ROS 2 Humble + Gazebo Fortress 軽量ヘッドレス `docker/Dockerfile`（`ros-humble-xacro`・`colcon` 追加済み）と GitHub Actions（`build-sim-image.yml` / `sim-ci.yml`）を構築・GHCR 連携確認
- 関西春ロボコン 2027「SAKURA AVENUE」ver.1.0.0 のルール要点を自分の言葉で `docs/rules.md` に整理
- 暫定 `field.stl`（スタートゾーン内寸・木枠高さに誤差あり）を廃止し、公式図面（図4）完全準拠のパラメトリック SDF フィールド（7000×7000 mm・スタートゾーン 700×700 mm・木枠 38×89 mm・白線 50 mm）を `sim/worlds/field_map.py` + `generate_field_sdf.py` で構築
- 車輪径 125 mm・4 輪 45° X 配置オムニロボットの URDF/Xacro（`sim/robot/harurobo.urdf.xacro`）および SDF（`sim/robot/harurobo/model.sdf`）を作成
- ROS 2 パッケージ `src/harurobo_control/`（4 輪オムニ逆/順運動学・安全クランプ付きウェイポイント制御器・`area2_navigator` ノード）を実装し、`ros_gz_bridge` 経由の自律エリア 2 進入 BDD テスト（`features/ros2_area2_drive.feature`）を構築

## 次のタスク
1. フィールド上オブジェクト（サイコロ 150 mm 角、桜ボトル 150 g、雑草ボトル 150 g、除草剤ボトル 150 g）の簡易 SDF を追加する
2. サイコロ操作（+20 点・同時把持上限更新）や桜ボトル回収・共通ゾーン配置（+30 点/本・五分咲き・満開）の機構モデルと BDD 評価へ拡張する
3. 実機ハードウェア（マイコン通信・エンコーダ／IMU・非常停止インタロック）とのインタフェース設計を進める

## 進行中の作業
- なし

## ブロッカー・懸案事項
- なし
