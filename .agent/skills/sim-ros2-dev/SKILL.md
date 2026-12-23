---
name: sim-ros2-dev
description: Gazebo Fortress / パラメトリック SDF / Xacro / ros_gz_bridge / ROS 2 CI の再利用知見。シミュレーション・ロボット・ROS 2 関連の作業時のみ参照する。
---

# sim-ros2-dev

## Gazebo Fortress（Ignition Gazebo 6）
- CLI は `ign gazebo` / `ign sdf`（`gz` ではない）。プラグインは `ignition-gazebo-*-system` / `ignition::gazebo::systems::*`。
- `model://harurobo` 解決のため `IGN_GAZEBO_RESOURCE_PATH` / `SDF_PATH` / `GAZEBO_MODEL_PATH` に `sim/worlds` と `sim/robot` を含める。
- CI はヘッドレス。ローカル GUI 確認は WSL 等で `colcon build --base-paths src` → `ign gazebo sim/worlds/field_with_robot.sdf`。

## パラメトリック SDF フィールド
- 正本は `sim/worlds/field_map.py`。変更後 `python3 sim/worlds/generate_field_sdf.py` で `field.sdf` / `field_with_robot.sdf` を再生成（`tests/test_world_assets.py` が同期を検査）。
- 寸法：床上面 Z=0、7000×7000 mm、スタートゾーン 700×700 mm、木枠 38×89 mm、白線 50 mm。STL は使わない。

## Xacro / ロボット
- `sim/robot/harurobo.urdf.xacro` と `sim/robot/harurobo/model.sdf`：4輪45° X 配置オムニ、車輪径 125 mm、外形 500×500 mm、10 kg。
- プラグイン：`VelocityControl` + `OdometryPublisher`。

## ros_gz_bridge
- 方向記号：`]` = ROS→Ignition、`[` = Ignition→ROS。
  例 `/model/harurobo/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist`、
  `/model/harurobo/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry`。

## 閉ループテスト / CI
- `real_time_factor` 1.0、テスト毎に一意な `IGN_PARTITION` / `ROS_DOMAIN_ID`、出力は一時ファイルへ。
- `ign topic -e -n 1` のループ呼び出しは約1秒遅延。`stdbuf -oL ign topic -e -t <topic>` で常時ストリーミングする。
- ROS 2 の `setup.bash` は `set -u` と併用不可（`set -eo pipefail`）。Dockerfile の `RUN` では `source /opt/ros/humble/setup.bash` を明示。
- GHCR イメージ名は小文字、ベースは `ros:humble-ros-base`。
- Antigravity 環境では実行しない。`features/steps`（`@pytest.mark.gazebo`）は GitHub Actions 上で実行される。
