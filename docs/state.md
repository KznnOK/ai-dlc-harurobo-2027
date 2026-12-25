# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-25
- **フェーズ**: 桜3連ハンド首引っ掛け・個別引き抜き式刷新＆質量適正化完了 → 得点タスク制御・シミュレーション評価へ

## 現行資産
- **Python CAD (`cad/`)**: `build123d` パラメトリック 3D 設計正本（`cad/spec.py`, `cad/assembly.py`, `cad/export.py`）
  - 2段空間レイアウト（下段 z<110 mm: 453×453 mm・4輪オムニ＋電装ベイ 3.0 kg、上段 z=110〜650 mm: 除草剤カタパルト・左右3連首引っ掛け桜ハンド×2・背面サイコロ回転機構）
  - 桜ハンドは Z 昇降タワー→Z キャリッジ→横スライドレール→フォークハウジング＋開放揺れ止めガイド→独立直動 U 字フォーク×3/面（計 6 軸・押さえアームなし）で本体フレームと物理接続
  - 材質モデル：中空アルミ 800 kg/m³・3Dプリント樹脂 500 kg/m³・電装ベイ集中質量 3.0 kg
  - 初期格納 484.5×642.0×628.9 mm / 展開 ≤1000 mm / 総質量 10.53 kg（目標 10〜16 kg）/ 全姿勢 3D Boolean 干渉ゼロ / 3段桜ボトル（胴体 φ67・首 φ28・キャップ φ34・全高 215 mm）貫通ゼロ・首引っ掛け成立＆個別解放を自動検証
  - STL・STEP・慣性パラメータ（YAML/Xacro）・3面投影図 SVG を `cad/build/` へ出力（`.gitignore` 管理）
- **ロボット URDF/SDF**: 簡易走行モデル `sim/robot/harurobo.urdf.xacro`・`model.sdf`（維持）＋ CAD 連携モデル `sim/robot/harurobo_cad.urdf.xacro`（桜昇降・横スライド＋独立フォーク 6 直動ジョイント反映）
- **フィールド・競技オブジェクト**: `sim/worlds/field_map.py` / `objects_spec.py`（3段桜ボトル寸法整合済）→ `generate_field_sdf.py` で公式図面準拠 SDF と 4 種計 48 個のオブジェクトを一元生成
- **ROS 2**: `src/harurobo_control/`（4輪オムニ運動学、ウェイポイント制御、`area2_navigator`）
- **CI**: `sim-ci.yml`（ヘッドレス Gazebo 評価＋SVG レポート）、`cad-ci.yml`（`build123d` CAD 生成・幾何検証・STEP/SVG Artifacts 保存）
- **テスト**: `tests/`（軽量＋CAD pytest 82件＋Gazebo 統合 2件）／`features/`（Gazebo BDD、CIのみ）
- **ドキュメント**: `docs/rules.md`, `docs/decisions.md`, `docs/memory.md`, `.agent/skills/`

## 運用メモ
- 重い Gazebo 評価は GitHub Actions の Docker のみ。Antigravity では実行しない
- 寸法・オブジェクト変更は `field_map.py` / `objects_spec.py` / `cad/spec.py` を編集し生成スクリプトを再実行
- 外部原本（公式 PDF）はリポジトリに置かない
- 最新の完了作業: Issue #18（桜3連ハンド首引っ掛け・個別引き抜き式刷新、3段ボトル検証、アルミ/3Dプリント材質モデル適正化）

## 次のタスク
1. サイコロ操作・桜ボトル回収・共通ゾーン配置の得点タスク制御とシミュレーション評価
2. 競技オブジェクトの暫定寸法・物理パラメータ（`objects_spec.py` 内 `[PROVISIONAL]`）の実測値反映
3. 実機 I/F 設計（マイコン通信、エンコーダ/IMU、非常停止インタロック）

## ブロッカー（なければ「なし」）
- なし
