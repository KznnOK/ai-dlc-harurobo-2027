# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-24
- **フェーズ**: Python CAD 2段空間レイアウト・桜3連ハンド独立解放構造＆材質モデル適正化完了 → 機構詳細設計・得点タスク評価へ

## 現行資産
- **Python CAD (`cad/`)**: `build123d` パラメトリック 3D 設計正本（`cad/spec.py`, `cad/assembly.py`, `cad/export.py`）
  - 2段空間レイアウト（下段 z<110 mm: 453×453 mm・4輪オムニ＋電装ベイ 3.0 kg、上段 z=110〜650 mm: 除草剤カタパルト・左右3連桜ハンド×2・背面サイコロ回転機構）
  - 桜3連ハンド（左右各面）：固定3連V字背当て＋独立押さえアーム×3本（各1回転軸・単体解放対応）＋Z昇降キャリッジ＆2段テレスコピック横スライドレール接続
  - 材質・質量モデル：中空アルミフレーム（800 kg/m³）＋3Dプリント樹脂パーツ（500 kg/m³）＋電装集中質量（3.0 kg）で総質量 **10.63 kg**（目標 10〜16 kg・上限 20 kg に対し十分なマージン）
  - 初期格納 473×622×629 mm / 展開 ≤1000 mm / 全10姿勢 3D Boolean 干渉ゼロ / 重心安定・慣性テンソル正定値を自動検証
  - STL・STEP・慣性パラメータ（YAML/Xacro）・3面投影図 SVG を `cad/build/` へ出力（`.gitignore` 管理）
- **ロボット URDF/SDF**: 簡易走行モデル `sim/robot/harurobo.urdf.xacro`・`model.sdf`（維持）＋ CAD 連携モデル `sim/robot/harurobo_cad.urdf.xacro`（左右桜ハンド接続リンク＋独立6アームジョイント反映）
- **フィールド・競技オブジェクト**: `sim/worlds/field_map.py` / `objects_spec.py` → `generate_field_sdf.py` で公式図面準拠 SDF と 4 種計 48 個のオブジェクトを一元生成
- **ROS 2**: `src/harurobo_control/`（4輪オムニ運動学、ウェイポイント制御、`area2_navigator`）
- **CI**: `sim-ci.yml`（ヘッドレス Gazebo 評価＋SVG レポート）、`cad-ci.yml`（`build123d` CAD 生成・幾何検証・STEP/SVG Artifacts 保存）
- **テスト**: `tests/`（軽量＋CAD pytest 70件＋Gazebo 統合 2件）／`features/`（Gazebo BDD、CIのみ）
- **ドキュメント**: `docs/rules.md`, `docs/decisions.md`, `docs/memory.md`, `.agent/skills/`

## 運用メモ
- 重い Gazebo 評価は GitHub Actions の Docker のみ。Antigravity では実行しない
- 寸法・オブジェクト変更は `field_map.py` / `objects_spec.py` / `cad/spec.py` を編集し生成スクリプトを再実行
- 外部原本（公式 PDF）はリポジトリに置かない
- 最新の完了作業: Issue #16（桜3連ハンドのV字背当て＋独立3アーム＋接続レール刷新、アルミ中空/3Dプリント材質モデル適正化）

## 次のタスク
1. サイコロ操作・桜ボトル回収・共通ゾーン配置の得点タスク制御とシミュレーション評価
2. 競技オブジェクトの暫定寸法・物理パラメータ（`objects_spec.py` 内 `[PROVISIONAL]`）の実測値反映
3. 実機 I/F 設計（マイコン通信、エンコーダ/IMU、非常停止インタロック）

## ブロッカー（なければ「なし」）
- なし
