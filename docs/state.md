# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-29
- **フェーズ**: フルフィールド統合自動運転シーケンス（Phase A）＆ Gazebo GUI 再生対応実装（Issue #37）

## 現行資産
- **審判・自動採点モジュール (`sim/referee/`)**: 純 Python ルール評価基盤（`models.py`, `scorer.py`, `report.py`）
  - エリア 2 進入・サイコロ出目変更・桜ボトル順次配置・五分咲き・満開・雑草ペナルティ・相手雑草撃破を自動採点
  - 違反 7 種検知＋満開宣言 ROS 2 トピック契約（`/referee/mankai_declaration`, `std_msgs/msg/Bool`）＋ JSON / Markdown 出力
- **統合自動運転・機構物理コントローラ (`sim/controllers/`)**:
  - `full_match.py`: フルフィールド Phase A 自動運転（真値ポーズ `LocalizationSource` 抽象化＋4 輪オムニ閉ループ制御でサイコロ「6」変更 → 左右 3 連ハンドで桜 6 本回収 → 共通ゾーン 1〜5・12 順次配置 → `/referee/mankai_declaration` 発行・Referee 480 点/違反ゼロ検証）＋ `--gui` リアルタイム再生 CLI
  - `herbicide_thrower.py`: 除草剤スイングアーム Phase 1〜3 検証済み＋側面リプレイ HTML 生成
  - `sakura_hand.py`: 左側桜 3 連ハンド Phase 1〜3（3 本回収→運搬→個別ソフトランディング配置）検証済み
  - `dice_rotator.py`: 背面 3 軸リストロール型サイコロ回転機構 Phase 1〜3（カメラ事前判定＋チルトリリース＆水平退避＋Referee 20 点）検証済み
- **Python CAD (`cad/`)**: `build123d` パラメトリック 3D 設計正本（2 段空間レイアウト、全姿勢 3D 干渉ゼロ自動検証）
- **ロボット URDF/SDF**: 簡易走行モデル `sim/robot/harurobo.urdf.xacro`（維持）＋ CAD 連携モデル `sim/robot/harurobo_cad.urdf.xacro`
- **フィールド・競技オブジェクト**: `sim/worlds/field_map.py` / `objects_spec.py` → `generate_field_sdf.py` で公式図面準拠 SDF と 48 個のオブジェクトを一元生成
- **ROS 2**: `src/harurobo_control/`（4 輪オムニ運動学、ウェイポイント制御、`area2_navigator`）
- **CI**: `sim-ci.yml`（ヘッドレス Gazebo 評価＋フル試合/除草剤/桜/サイコロレポートを Job Summary 出力）、`cad-ci.yml`（CAD 生成・検証）
- **テスト・ドキュメント**: `tests/`（単体＋CAD＋Referee＋各機構＋フル試合 Gazebo 統合）、`features/`、`docs/wsl2_gazebo_gui.md`、`docs/rules.md`、`docs/decisions.md`、`docs/memory.md`

## 運用メモ
- 重い Gazebo 評価は GitHub Actions の Docker（または WSL2 Docker GUI）のみ。Antigravity では実行しない
- 寸法・オブジェクト変更は `field_map.py` / `objects_spec.py` / `cad/spec.py` を編集し生成スクリプトを再実行
- 外部原本（公式 PDF）はリポジトリに置かない

## 次のタスク
1. フルフィールド Phase A 自動運転（Issue #37）の CI 結果確認・WSL2 GUI 再生確認
2. 除草剤投擲を含む Phase B フル試合統合（桜＋除草剤＋サイコロ）
3. `LocalizationSource` の LiDAR / オドメトリ融合ベース自己位置推定への差し替え
4. 競技オブジェクトの暫定寸法・物理パラメータ（`objects_spec.py` 内 `[PROVISIONAL]`）の実測値反映と実機 I/F 設計

## ブロッカー（なければ「なし」）
- なし
