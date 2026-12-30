# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-30
- **フェーズ**: フル試合シーケンス試合レベル高速化・厳格順序・上向き投擲・GUI低RTF同期改修（PR #42）

## 現行資産
- **フル試合自動運転・機構物理コントローラ (`sim/controllers/`)**:
  - `full_match.py`: 厳格タスク順序（1. サイコロ「6」変更 → 2. 除草剤回収＆動線上 X=2.400 m からの上向き放物線投擲 → 3. 桜 6 本回収＆共通ゾーン 1〜5・12 直立配置 → 4. 満開宣言）を 60 秒以内ハードアサート・並進＋旋回＋プリポジション並列実行で遂行。Gazebo `/clock` 完全同期＋IEKF 推定姿勢による位置収束ゲートで低 RTF GUI 時の配置ミスを根絶し、`--gui` 時のリアルタイム進捗＆枠付き最終サマリーを標準出力へ表示
  - `herbicide_thrower.py` / `sakura_hand.py` / `dice_rotator.py`: 全 3 機構の単体物理検証済み
- **センサベース自己位置推定 (`sim/localization/`)**:
  - `field_segments.py` / `sensor_sim.py` / `ekf_localizer.py`: 真値完全遮断の直交 2 輪計測輪＋IMU＋前面 1 台 2D LiDAR（z=70 mm・200° FOV）IEKF
- **審判・自動採点モジュール (`sim/referee/`)**:
  - `models.py` / `scorer.py` / `report.py`: 純 Python ルール評価・満開宣言トピック契約（`/referee/mankai_declaration`）・厳格タスク順序タイムスタンプ自動検証（`dice_done < herbicide_hit < sakura_done < mankai_declared`）
- **Python CAD (`cad/`) & ロボット URDF**: `build123d` 2 段レイアウト（下段 464×452 mm ≤ 480 mm・全 16 姿勢 3D 干渉ゼロ・`harurobo_cad.urdf.xacro` 連携）
- **フィールド・ROS 2・CI・ドキュメント**: `sim/worlds/`, `src/harurobo_control/`, `sim-ci.yml`, `cad-ci.yml`, `docs/wsl2_gazebo_gui.md`, `docs/rules.md`, `docs/decisions.md`, `docs/memory.md`

## 運用メモ
- 重い Gazebo 評価は GitHub Actions の Docker（または WSL2 直接 / Docker GUI）のみ。Antigravity では実行しない
- 寸法・センサ配置変更時は `cad/spec.py` 等を編集し `python3 -m cad.export --output-dir cad/build` を再実行

## 次のタスク
1. PR #42 の CI（`cad-verify` / `sim-eval`）結果確認および WSL2 Gazebo GUI 実機相当確認
2. 競技オブジェクト暫定パラメータ（`objects_spec.py` 内 `[PROVISIONAL]`）の実測値反映と実機 I/F 設計

## ブロッカー（なければ「なし」）
- なし
