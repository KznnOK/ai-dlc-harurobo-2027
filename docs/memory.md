# 開発メモリ・制約・罠（Memory）

人間からの訂正、開発上の制約、Gazebo・Docker・実機などで踏んだ罠を蓄積するファイルです。
作業開始前に必ず確認し、新しい知見が得られたら追記します。

> **追記フォーマット例**
> - **[YYYY-MM-DD] 要約**: 詳細（原因・回避策・関連ファイル）

---

## 1. 人間からの訂正・開発上の制約
- （まだ記録はありません）

## 2. Gazebo / シミュレーション固有の罠
- **[2026-12-22] `field.stl` の単位と座標軸（m 単位・Y-up）**: `sim/worlds/meshes/field.stl` は mm ではなく **m 単位**（`7.0m × 7.0m × 0.118m`）かつ **Y-up**（`X:[0,7], Y:[0,0.118], Z:[-7,0]`）で出力されている。`sim/worlds/field.sdf` では `scale 1 1 1` とし、X軸まわりに `+90°`（`roll = 1.5707963267948966`）回転して Gazebo の Z-up（`X:[0,7], Y:[0,7], Z:[0,0.118]`）へ変換すること（`0.001` 倍すると 7mm になるため注意）。
- **[2026-12-22] Gazebo Fortress（Ignition Gazebo 6）の CLI・プラグイン名**: Fortress では `gz sim` / `gz sdf` ではなく **`ign gazebo` / `ign sdf`** を使用し、SDF プラグインも `ignition-gazebo-*-system` / `ignition::gazebo::systems::*` 形式を使う。また相対パス URI 解決のため `IGN_GAZEBO_RESOURCE_PATH` と `SDF_PATH` にワールド親ディレクトリを含めて実行する。

## 3. ROS 2 / Docker / CI 固有の罠
- **[2026-12-22] ローカル単体テストと Gazebo 結合テストの分離**: Antigravity リモートエージェントには Gazebo / `pytest-bdd` が無いため、プッシュ前は `pytest tests/` で軽量単体テストを検証し、`features/steps/` 配下の Gazebo BDD テスト（`@pytest.mark.gazebo`）は GitHub Actions 上の Docker コンテナで `pytest -v` として実行する。
- **[2026-12-22] GHCR のイメージ名は小文字必須**: GitHub リポジトリ名に大文字（例：`KznnOK/...`）が含まれる場合、GHCR では小文字化（`${GITHUB_REPOSITORY,,}` または `docker/metadata-action`）が必要。
- **[2026-12-22] Docker Hub の ROS ベースイメージ名**: `humble-ros-base` / `humble-ros-core` は Docker Official Image の **`ros:humble-ros-base`** にあり、`osrf/ros:humble-ros-base` は存在しない（`osrf/ros` は `desktop` / `desktop-full` / `simulation` 等のみ）。

## 4. 実機・ハードウェア固有の制約
- （例：センサノイズ、アクチュエータ上限、実機とシミュレーションの差分など）
