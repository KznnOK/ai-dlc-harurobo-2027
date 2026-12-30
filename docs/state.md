# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-30
- **フェーズ**: v2 Step 1 — 現実的スペックでのノンストップ円弧・連続曲線走行制御と案 B フルルート走破検証（Issue #43）

## 現行資産
- **連続曲線走行制御モジュール (`sim/navigation/curve_tracker.py`)**:
  - 実機 16 kg 級 4 輪オムニのハード制約（`v_max <= 2.5 m/s`・`a_max <= 3.5 m/s²`・`omega_max <= 4.0 rad/s`・連続ジャーク制限）を強制検証する `DriveLimits`
  - 公式 38×89 mm 木枠に対する有向フットプリント最小クリアランス検査（`FieldObstacleMap`）
  - 大半径円弧フィレット連続曲線生成（`build_fillet_curve_path`）・曲率ベース速度計画＋並進同時最小ジャーク旋回（`plan_time_optimal_profile`）・Pure Pursuit＋ホロノミック追従＋ジャーク制限器（`CurveTracker`、真値完全遮断 AST 検証済み）
- **v2 Step 1 フルルート評価・GUI ランナー (`sim/controllers/v2_curve_drive.py`)**:
  - 上物 3 機構（サイコロ・除草剤・桜ハンド）を `stowed` 姿勢で `fixed` 固定し、PR #40 の単一 2D LiDAR＋計測輪 2 輪＋IMU の IEKF 推定値のみで案 B フルルート（スタート→サイコロ→除草剤回収→投擲点→スラローム北上→桜ゾーン→スラローム南下［桜 6 本運搬想定］→共通ゾーン 1〜6→北端ゴール）をノンストップ走破
  - `/clock` 完全同期・WSL2 Gazebo GUI（`--gui`）リアルタイム再生・完了時ゼロ速度停止・桜運搬区間の横 G / 合成加速度 / 角加速度 / ジャーク / 最小木枠クリアランス定量レポート出力（CI Job Summary 連携）
- **センサベース自己位置推定 (`sim/localization/`)**: 単一前面 2D LiDAR（z=70 mm・200° FOV）＋直交 2 輪計測輪＋IMU の IEKF（真値遮断）
- **審判・自動採点 (`sim/referee/`) & 既存単体機構 (`sim/controllers/`)**: `full_match.py`, `herbicide_thrower.py`, `sakura_hand.py`, `dice_rotator.py`
- **Python CAD (`cad/`) & フィールド・ROS 2・CI**: `build123d` 2 段レイアウト（下段 464×452 mm・全 16 姿勢 3D 干渉ゼロ）、`sim/worlds/`, `src/harurobo_control/`, `sim-ci.yml`, `cad-ci.yml`

## 次のタスク
1. v2 Step 1（Issue #43）の Gazebo CI（`sim-eval` / `cad-verify`）グリーン確認および WSL2 `--gui` 目視確認
2. v2 Step 2：桜運搬区間の実測横 G・ジャーク基準値に基づく上物機構ハード設計の見直し・統合
3. 競技オブジェクト暫定パラメータ（`objects_spec.py` 内 `[PROVISIONAL]`）の実測値反映と実機 I/F 設計

## ブロッカー（なければ「なし」）
- なし
