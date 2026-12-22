# 開発メモリ・制約・罠（Memory）

人間からの訂正、開発上の制約、Gazebo・Docker・実機などで踏んだ罠を蓄積するファイルです。
作業開始前に必ず確認し、新しい知見が得られたら追記します。

> **追記フォーマット例**
> - **[YYYY-MM-DD] 要約**: 詳細（原因・回避策・関連ファイル）

---

## 1. 人間からの訂正・開発上の制約
- **[2026-12-22] 現行 `field.stl` には一部寸法誤差の可能性あり**: ユーザーより共有。現在の `sim/worlds/meshes/field.stl` は暫定モデルであり一部数値に公式ルールとの差異がある（確認済み：床面上面が STL 内で `Y=0.080 m`、木枠突起高さが 38 mm（公式は 89 mm）、エリア 1 内側 Y 境界が 0.662 m など）。ゾーン座標は `sim/worlds/field_map.py` に集約し、将来の STL 差し替え時に 1 箇所で修正できるように維持すること。

## 2. Gazebo / シミュレーション固有の罠
- **[2026-12-22] `field.stl` の単位・座標軸・床面高さ（m 単位・Y-up・床面 Y=0.080m）**: `sim/worlds/meshes/field.stl` は mm ではなく **m 単位**（`7.0m × 7.0m × 0.118m`）かつ **Y-up**（`X:[0,7], Y:[0,0.118], Z:[-7,0]`）で、上向き床面が `Y = 0.080 m` にある。`sim/worlds/field.sdf` / `field_with_robot.sdf` では `scale 1 1 1`・`<pose>0 0 -0.080 1.5707963267948966 0 0</pose>` として床面上面を `Z = 0.000 m`（壁上端 `Z = +0.038 m`）に正規化すること。
- **[2026-12-22] Gazebo Fortress（Ignition Gazebo 6）の CLI・プラグイン名**: Fortress では `gz sim` / `gz sdf` ではなく **`ign gazebo` / `ign sdf`** を使用し、SDF プラグインも `ignition-gazebo-*-system` / `ignition::gazebo::systems::*` 形式を使う。また相対パス URI・`model://harurobo` 解決のため `IGN_GAZEBO_RESOURCE_PATH`・`SDF_PATH`・`GAZEBO_MODEL_PATH` に `sim/worlds` と `sim/robot` の両方を含めて実行する。
- **[2026-12-22] ヘッドレス連続テスト時の `IGN_PARTITION` 分離と `real_time_factor`**: 閉ループ速度指令テストでは `<real_time_factor>1.0</real_time_factor>` にしないと無制限高速実行でロボットが暴走・壁衝突する。また複数テスト間の `ign-transport` 混線を防ぐため、実行ごとに一意な `IGN_PARTITION` を設定し、プロセス出力はパイプ詰まり防止のため一時ファイルへリダイレクトする。
- **[2026-12-22] `ign topic -e -n 1` をループ内で毎回起動すると約 1 秒遅延する**: Ruby CLI 起動＋ディスカバリで約 1 秒かかるため、高速移動中に毎回呼び出すと大きくオーバーシュートする。`stdbuf -oL ign topic -e -t <topic>` を 1 プロセスで常時ストリーミング受信（50 Hz）し、`cmd_vel` は切替時のみ送信する構成にする。

## 3. ROS 2 / Docker / CI 固有の罠
- **[2026-12-22] ローカル単体テストと Gazebo 結合テストの分離**: Antigravity リモートエージェントには Gazebo / `pytest-bdd` が無いため、プッシュ前は `pytest tests/` で軽量単体テストを検証し、`features/steps/` 配下の Gazebo BDD テスト（`@pytest.mark.gazebo`）は GitHub Actions 上の Docker コンテナで `pytest -v` として実行する。
- **[2026-12-22] GHCR のイメージ名は小文字必須**: GitHub リポジトリ名に大文字（例：`KznnOK/...`）が含まれる場合、GHCR では小文字化（`${GITHUB_REPOSITORY,,}` または `docker/metadata-action`）が必要。
- **[2026-12-22] Docker Hub の ROS ベースイメージ名**: `humble-ros-base` / `humble-ros-core` は Docker Official Image の **`ros:humble-ros-base`** にあり、`osrf/ros:humble-ros-base` は存在しない（`osrf/ros` は `desktop` / `desktop-full` / `simulation` 等のみ）。

## 4. 実機・ハードウェア固有の制約
- （例：センサノイズ、アクチュエータ上限、実機とシミュレーションの差分など）
