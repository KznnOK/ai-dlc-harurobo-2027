# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-30
- **フェーズ**: Phase B フル試合シーケンス改修（連続通過スラローム・ジャーク制限・斜め投擲・厳格ハードアサート、PR #42）

## 現行資産
- **センサベース自己位置推定 (`sim/localization/`)**:
  - `field_segments.py` / `sensor_sim.py` / `ekf_localizer.py`: 直交 2 輪計測輪＋IMU＋前面 1 台 2D LiDAR（z=70 mm・200° FOV）の真値完全遮断 IEKF（位置 RMSE 1.13 mm / 姿勢 RMSE 0.058°）
- **統合自動運転・機構物理コントローラ (`sim/controllers/`)**:
  - `full_match.py`: コーナーブレンディング連続通過パス（`BlendedPolylinePath`）＋7区間 S 字ジャーク制限＋`(2.435, 6.412, yaw=-16.58°)` 斜め投擲（自陣雑草 `red_weed_03` と水平 190 mm 回避）＋`/clock`（`sim_time`）完全同期＋`--gui` 進捗/最終サマリー出力
  - 厳格ハードアサート: 試合時間 `<= 60.0 s`、厳格順序（`dice < herbicide < sakura < mankai`）、自陣雑草 3/3 無傷（傾斜/変位）、桜 6 本の独立スロット配置（重複・脱落禁止）、正の射出仰角
  - `herbicide_thrower.py` / `sakura_hand.py` / `dice_rotator.py`: 各単体物理テスト CI 全件 PASS
- **審判・自動採点 (`sim/referee/`)**: `models.py` / `scorer.py` / `report.py`（満開宣言 `/referee/mankai_declaration` 連携）
- **Python CAD (`cad/`) & ロボット URDF**: 2 段レイアウト（下段 464×452 mm・全 16 姿勢 3D 干渉ゼロ・本 PR では無変更）

## 運用メモ
- 重い Gazebo 評価は GitHub Actions Docker（または WSL2 GUI）のみ。Antigravity では `pytest tests/ -q --tb=short` のみ実行（現在 83 passed, 97 skipped）
- `cad/` 変更時は `python3 -m cad.export --output-dir cad/build` を再実行

## 次のタスク
1. PR #42 の定量データに基づく CAD 改修 PR の検討：
   - 桜ハンド U 字フォーク開口部への脱落防止リップ/リテーナ追加とリフト/スライド速度上限引き上げ（`<= 60 s` と 6/6 保持の両立）
   - 除草剤クレードル U 字溝の射出角上向きオフセット（+20〜25°）とクランプ保持トルク強化による上向き放物線投擲の再現性確保
2. CAD 改修後の Phase B フル試合 CI（480 pts・`<= 60.0 s`・違反 0）完全通過確認

## ブロッカー（なければ「なし」）
- `cad/` 無変更・`<= 60.0 s` 制約下では、現行パッシブ首掛け桜フォークの横加速度耐性（`<= 0.85 m/s²`）および除草剤クレードル `38°` 加速ストロークの上向き射出安定性に物理限界あり（詳細定量データ・CAD 修正案を PR #42 報告に記載）
