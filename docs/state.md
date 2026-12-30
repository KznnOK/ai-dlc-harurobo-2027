# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-30
- **フェーズ**: フル試合シーケンス完全版（Phase B：全 3 機構統合・センサベース自律移動、Issue #41）

## 現行資産
- **センサベース自己位置推定 (`sim/localization/`)**:
  - `field_segments.py`: 公式 38×89 mm 木枠から 2D 壁線分マップを生成し高速レイキャスト・最近傍壁マッチングを提供
  - `sensor_sim.py`: 直交 2 輪計測輪（Ø38 mm / 1024 PPR 量子化・スケール誤差・微小スリップ）＋IMU（バイアス・白色ノイズ）＋前面 1 台 2D LiDAR（z=70 mm・±100°・200° FOV・8 mm ノイズ・動的障害物込み）のプラント側シミュレータ
  - `ekf_localizer.py`: 真値を完全遮断した計測輪＋IMU デッドレコニング＋2D LiDAR 木枠スキャンマッチング IEKF（`SensorFusionLocalization`）と推定誤差評価（`LocalizationMetrics`）
- **審判・自動採点モジュール (`sim/referee/`)**: 純 Python ルール評価基盤（`models.py`, `scorer.py`, `report.py`）＋満開宣言 ROS 2 トピック契約（`/referee/mankai_declaration`）
- **統合自動運転・機構物理コントローラ (`sim/controllers/`)**:
  - `full_match.py`: Phase B 完全版フル試合自動運転（全 17 軸アクティブ・真値遮断センサベース自己位置推定で、サイコロ「6」変更 → 左右桜 6 本回収・共通ゾーン 1〜5・12 配置 → 除草剤回収・相手コート雑草 `blue_weed_03` 投擲転倒 → 満開宣言 480 点・違反ゼロ）＋ `--gui` リアルタイム再生（完了/タイムアウト時ゼロ速度完全停止）＋ JSON/Markdown レポート
  - `herbicide_thrower.py` / `sakura_hand.py` / `dice_rotator.py`: 全 3 機構の単体物理検証＆再利用可能な制御プロファイル
- **Python CAD (`cad/`) & ロボット URDF**: `build123d` 2 段レイアウトに下段直交計測輪×2・IMU・前面 1 台 2D LiDAR（z=70 mm・200° FOV）を統合（下段 464×452 mm ≤ 480 mm・全 16 姿勢 3D 干渉ゼロ・`harurobo_cad.urdf.xacro` 連携）
- **フィールド・ROS 2・CI・ドキュメント**: `sim/worlds/`, `src/harurobo_control/`, `sim-ci.yml`, `cad-ci.yml`, `docs/wsl2_gazebo_gui.md`, `docs/rules.md`, `docs/decisions.md`, `docs/memory.md`

## 運用メモ
- 重い Gazebo 評価は GitHub Actions の Docker（または WSL2 直接 / Docker GUI）のみ。Antigravity では実行しない
- 寸法・センサ配置変更時は `cad/spec.py` 等を編集し `python3 -m cad.export --output-dir cad/build` を再実行

## 次のタスク
1. Phase B 完全版フル試合（Issue #41）の CI（`cad-verify` / `sim-eval`）結果確認・WSL2 GUI 再生確認
2. 競技オブジェクト暫定パラメータ（`objects_spec.py` 内 `[PROVISIONAL]`）の実測値反映と実機 I/F 設計

## ブロッカー（なければ「なし」）
- なし
