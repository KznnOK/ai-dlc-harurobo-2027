# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-23
- **フェーズ**: Python CAD 2段空間レイアウト・自動検証基盤構築完了 → 機構詳細設計・得点タスク評価へ

## 現行資産
- **Python CAD (`cad/`)**: `build123d` パラメトリック 3D 設計正本（`cad/spec.py`, `cad/assembly.py`, `cad/export.py`）
  - 2段空間レイアウト（下段 z<110 mm: 453×453 mm・4輪オムニ＋電装ベイ、上段 z=110〜650 mm: 除草剤カタパルト・左右3連桜ハンド×2・背面サイコロ回転機構）
  - 初期格納 473×622×629 mm / 展開 ≤1000 mm / 総質量 19.1 kg / 全姿勢 3D Boolean 干渉ゼロ / 重心安定・慣性テンソル正定値を自動検証
  - STL・STEP・慣性パラメータ（YAML/Xacro）・3面投影図 SVG を `cad/build/` へ出力（`.gitignore` 管理）
- **ロボット URDF/SDF**: 簡易走行モデル `sim/robot/harurobo.urdf.xacro`・`model.sdf`（維持）＋ CAD 連携モデル `sim/robot/harurobo_cad.urdf.xacro`
- **フィールド・競技オブジェクト**: `sim/worlds/field_map.py` / `objects_spec.py` → `generate_field_sdf.py` で公式図面準拠 SDF と 4 種計 48 個のオブジェクトを一元生成
- **ROS 2**: `src/harurobo_control/`（4輪オムニ運動学、ウェイポイント制御、`area2_navigator`）
- **CI**: `sim-ci.yml`（ヘッドレス Gazebo 評価＋SVG レポート）、`cad-ci.yml`（`build123d` CAD 生成・幾何検証・STEP/SVG Artifacts 保存）
- **テスト**: `tests/`（軽量＋CAD pytest 57件＋Gazebo 統合 2件）／`features/`（Gazebo BDD、CIのみ）
- **ドキュメント**: `docs/rules.md`, `docs/decisions.md`, `docs/memory.md`, `.agent/skills/`

## 運用メモ
- 重い Gazebo 評価は GitHub Actions の Docker のみ。Antigravity では実行しない
- 寸法・オブジェクト変更は `field_map.py` / `objects_spec.py` / `cad/spec.py` を編集し生成スクリプトを再実行
- 外部原本（公式 PDF）はリポジトリに置かない
- 最新の完了作業: Issue #14（`build123d` 2段空間レイアウト・3D干渉検証・STL/STEP/Xacro パイプライン）

## 次のタスク
1. サイコロ操作・桜ボトル回収・共通ゾーン配置の得点タスク制御とシミュレーション評価
2. 競技オブジェクトの暫定寸法・物理パラメータ（`objects_spec.py` 内 `[PROVISIONAL]`）の実測値反映
3. 実機 I/F 設計（マイコン通信、エンコーダ/IMU、非常停止インタロック）

## ブロッカー（なければ「なし」）
- なし
