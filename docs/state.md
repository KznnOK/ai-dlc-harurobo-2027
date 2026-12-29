# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-29
- **フェーズ**: 除草剤投擲物理検証完了 → 桜ボトル 3 連ハンド Gazebo 物理検証実装（Issue #33）

## 現行資産
- **審判・自動採点モジュール (`sim/referee/`)**: 純 Python ルール評価基盤（`models.py`, `scorer.py`, `report.py`）
  - エリア 2 進入・サイコロ出目変更・桜ボトル順次配置・五分咲き・満開・雑草ペナルティ・相手雑草撃破を自動採点
  - 同時把持上限超過・順不同配置・自コート雑草転倒中配置・相手コート進入・外周木枠接触・展開 1000 mm 超過・誤コート桜配置を検知し JSON / Markdown 出力
- **機構物理検証コントローラ (`sim/controllers/`)**:
  - `herbicide_thrower.py`: 除草剤スイングアーム Phase 1〜3（回収→+195°バックスイング事前全開→+148°リリース→相手雑草ボトル転倒、4〜5/5 命中）検証済み＋側面リプレイ HTML 生成
  - `sakura_hand.py`: 左側桜 3 連ハンド Phase 1〜3（3 本同時首引っ掛け回収→並進運搬保持→共通ゾーン 3 スロット個別スライド引き抜き＆底面完全接地）検証・定量 JSON/Markdown レポート出力
- **Python CAD (`cad/`)**: `build123d` パラメトリック 3D 設計正本（`cad/spec.py`, `cad/assembly.py`, `cad/export.py`）
  - 2 段空間レイアウト（下段 z<110 mm: 452×452 mm・4 輪オムニ＋電装ベイ 3.0 kg、上段 z=110〜650 mm: 除草剤スイングアーム＋下側支持リブ付き L 字クレードル・左右 3 連首引っ掛け桜ハンド×2・背面 3 軸リストロール型サイコロ機構＋カメラマウント）
  - 初期格納 ≤700 mm / 下段 453×453 mm / 展開 ≤1000 mm / 総質量 ~11.9 kg / 全姿勢 3D Boolean 干渉ゼロ・ボトル＆サイコロ貫通ゼロを自動検証
- **ロボット URDF/SDF**: 簡易走行モデル `sim/robot/harurobo.urdf.xacro`・`model.sdf`（維持）＋ CAD 連携モデル `sim/robot/harurobo_cad.urdf.xacro`（除草剤 3 軸＋桜 10 軸＋サイコロ 4 軸＋`dice_camera_link`）
- **フィールド・競技オブジェクト**: `sim/worlds/field_map.py` / `objects_spec.py` → `generate_field_sdf.py` で公式図面準拠 SDF と 4 種計 48 個のオブジェクトを一元生成
- **ROS 2**: `src/harurobo_control/`（4 輪オムニ運動学、ウェイポイント制御、`area2_navigator`）
- **CI**: `sim-ci.yml`（ヘッドレス Gazebo 評価＋SVG/除草剤/桜ハンドレポート）、`cad-ci.yml`（`build123d` CAD 生成・幾何検証・STEP/SVG Artifacts 保存）
- **テスト**: `tests/`（軽量＋CAD＋Referee＋除草剤＋桜ハンド pytest＋Gazebo 統合）／`features/`（Gazebo BDD、CI のみ）
- **ドキュメント**: `docs/rules.md`, `docs/decisions.md`, `docs/memory.md`, `.agent/skills/`

## 運用メモ
- 重い Gazebo 評価は GitHub Actions の Docker のみ。Antigravity では実行しない
- 寸法・オブジェクト変更は `field_map.py` / `objects_spec.py` / `cad/spec.py` を編集し生成スクリプトを再実行
- 外部原本（公式 PDF）はリポジトリに置かない

## 次のタスク
1. 桜ボトル 3 連ハンド物理検証（Issue #33）の CI 結果確認・必要に応じた CAD/制御調整
2. サイコロ 3 軸リストロール機構の Gazebo 物理検証
3. 競技全体タスク制御と Referee 連携シミュレーション評価
4. 競技オブジェクトの暫定寸法・物理パラメータ（`objects_spec.py` 内 `[PROVISIONAL]`）の実測値反映
5. 実機 I/F 設計（マイコン通信、エンコーダ/IMU、非常停止インタロック）

## ブロッカー（なければ「なし」）
- なし
