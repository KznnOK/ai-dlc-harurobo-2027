# 開発メモリ・制約・罠（Memory）

人間からの訂正、開発上の制約、Gazebo・Docker・実機などで踏んだ罠を蓄積するファイルです。
作業開始前に必ず確認し、新しい知見が得られたら追記します。

> **追記フォーマット例**
> - **[YYYY-MM-DD] 要約**: 詳細（原因・回避策・関連ファイル）

---

## 1. 人間からの訂正・開発上の制約
- **[2026-12-22] フィールドは公式図面準拠のパラメトリック SDF を正本とする**: 当初の暫定 `field.stl`（スタートゾーン内寸 624 mm・木枠高さ 38 mm 等の誤差あり）は廃止し、`sim/worlds/field_map.py` + `generate_field_sdf.py` から生成する公式図面準拠の `<box>` プリミティブ SDF（外周・中央共通ゾーン列・エリア 1/2 仕切り・エリア 2 スラローム縦壁＆横突起 3 本・雑草ゾーン仕切り 2 本のすべてを 38×89 mm 木枠で再現）を正本とした。今後寸法を変更する場合は `field_map.py` を編集して `python3 sim/worlds/generate_field_sdf.py` を再実行すること（`tests/test_world_assets.py` が差分を自動検知する）。
- **[2026-12-22] 足回り仕様（確定）**: 4 輪 45° X 配置オムニ、**車輪径 125 mm（半径 62.5 mm）**、機体外形 500×500×300 mm 以内・質量 10 kg クラス。

## 2. Gazebo / シミュレーション固有の罠
- **[2026-12-22] Gazebo Fortress（Ignition Gazebo 6）の CLI・プラグイン名**: Fortress では `gz sim` / `gz sdf` ではなく **`ign gazebo` / `ign sdf`** を使用し、SDF プラグインも `ignition-gazebo-*-system` / `ignition::gazebo::systems::*` 形式を使う。また `model://harurobo` 解決のため `IGN_GAZEBO_RESOURCE_PATH`・`SDF_PATH`・`GAZEBO_MODEL_PATH` に `sim/worlds` と `sim/robot` の両方を含めて実行する。
- **[2026-12-22] ヘッドレス連続テスト時の `IGN_PARTITION` / `ROS_DOMAIN_ID` 分離と `real_time_factor`**: 閉ループ制御テストでは `<real_time_factor>1.0</real_time_factor>` とし、テスト毎に一意な `IGN_PARTITION` と `ROS_DOMAIN_ID` を割り当て、プロセス出力はパイプ詰まり防止のため一時ファイルへリダイレクトする。
- **[2026-12-22] `ign topic -e -n 1` をループ内で毎回起動すると約 1 秒遅延する**: Ruby CLI 起動＋ディスカバリで約 1 秒かかるため、`stdbuf -oL ign topic -e -t <topic>` を 1 プロセスで常時ストリーミング受信（50 Hz）する構成にする。
- **[2026-12-22] `ros_gz_bridge` のトピック方向記号**: `]` は ROS 2 → Ignition Gazebo（例：`/model/harurobo/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist`）、`[` は Ignition Gazebo → ROS 2（例：`/model/harurobo/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry`）。

## 3. ROS 2 / Docker / CI 固有の罠
- **[2026-12-22] ローカル単体テストと Gazebo 結合テストの分離**: Antigravity リモートエージェントには Gazebo / `pytest-bdd` / `rclpy` が無いため、プッシュ前は `pytest tests/` で軽量単体テストを検証し、`features/steps/` 配下の Gazebo + ROS 2 BDD テスト（`@pytest.mark.gazebo`）は GitHub Actions 上の Docker コンテナで `colcon build` 後に `pytest -v` として実行する。
- **[2026-12-22] Docker ビルド時の `xacro` / `colcon` 検証**: `Dockerfile` の `RUN` は `/ros_entrypoint.sh` を通らないため、`xacro` などの確認は `source /opt/ros/humble/setup.bash` を明示して実行する。
- **[2026-12-22] ROS 2 `setup.bash` に `set -u` を併用しない**: `/opt/ros/humble/setup.bash` や `install/setup.bash` は未定義変数（`AMENT_TRACE_SETUP_FILES` 等）を参照するため、CI スクリプト内で `source` する場合は `set -eo pipefail`（`-u` なし）を使う。
- **[2026-12-22] GHCR のイメージ名は小文字必須**: GitHub リポジトリ名に大文字（例：`KznnOK/...`）が含まれる場合、GHCR では小文字化（`${GITHUB_REPOSITORY,,}` または `docker/metadata-action`）が必要。
- **[2026-12-22] Docker Hub の ROS ベースイメージ名**: `humble-ros-base` / `humble-ros-core` は Docker Official Image の **`ros:humble-ros-base`** にあり、`osrf/ros:humble-ros-base` は存在しない（`osrf/ros` は `desktop` / `desktop-full` / `simulation` 等のみ）。
- **[2026-12-27] `build123d` の `.move()` は in-place 破壊的変更**: `RobotAssembly` に保持した `PartItem.shape` へ `.move()` を呼ぶと元ソリッドの座標が書き換わり、後続の STEP / 慣性 / SVG 出力がワープする。非破壊変換には必ず `.moved()` を使い、STEP ラベル付与時も `copy.copy()` を使う（関連: `cad/assembly.py`, `cad/export.py`）。

## 4. 実機・ハードウェア固有の制約
- （例：センサノイズ、アクチュエータ上限、実機とシミュレーションの差分など）
