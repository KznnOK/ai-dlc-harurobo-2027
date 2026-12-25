# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-25
- **フェーズ**: 前面 除草剤スイングアーム＋L字クレードル機構 CAD/URDF 実装完了 → 得点タスク制御・シミュレーション評価へ

## 現行資産
- **Python CAD (`cad/`)**: `build123d` パラメトリック 3D 設計正本（`cad/spec.py`, `cad/assembly.py`, `cad/export.py`）
  - 2段空間レイアウト（下段 z<110 mm: 452×452 mm・4輪オムニ＋電装ベイ 3.0 kg、上段 z=110〜650 mm: 除草剤スイングアーム＋L字クレードル・左右3連首引っ掛け桜ハンド×2・背面サイコロ回転機構）
  - 除草剤機構（`+X`）は 2 軸最小構成（スイング軸 `axis="0 1 0"`＋左右対称開閉クランプ爪）、ツインアルミアーム＋「背面押し板＋首部 30 mm U 字溝（$z=186\sim 194\text{ mm}$ で $\phi 34$ キャップを遠心力係止・接線前方開放）」クレードルで、回収（$-58^\circ$・クランプ閉）→バックスイング（$+185^\circ$・事前全開・L字隅重力支持）→リリース（$+120^\circ$・急制動慣性離脱）を物理ストッパなしで実現
  - 桜ハンド（`±Y`）は Z 昇降タワー→Z キャリッジ→横スライドレール→フォークハウジング＋開放揺れ止めガイド→独立直動 U 字フォーク×3/面（計 6 軸）で本体フレームと物理接続
  - 材質モデル：中空アルミ 800 kg/m³・3Dプリント樹脂 500 kg/m³・電装ベイ集中質量 3.0 kg・駆動モーター/サーボ集中質量反映
  - 初期格納 484.5×642.0×641.5 mm / 展開 ≤1000 mm / 総質量 11.28 kg（目標 10〜16 kg）/ 全姿勢 3D Boolean 干渉ゼロ / 桜・除草剤 3 段ボトル（φ67・首 φ28・キャップ φ34・全高 215 mm）貫通ゼロ・遠心力係止・接線前方離脱無干渉を自動検証
  - STL（回転リンクはジョイント原点ローカル座標系）・STEP・慣性パラメータ（YAML/Xacro）・3面投影図 SVG・除草剤ボトル配置済側面 SVG（`herbicide_{pickup,windup}_with_bottle.svg`）を `cad/build/` へ出力（`.gitignore` 管理）
- **ロボット URDF/SDF**: 簡易走行モデル `sim/robot/harurobo.urdf.xacro`・`model.sdf`（維持）＋ CAD 連携モデル `sim/robot/harurobo_cad.urdf.xacro`（除草剤スイング・クランプ `revolute` 3 ジョイント＋桜 `prismatic` 10 ジョイント反映）
- **フィールド・競技オブジェクト**: `sim/worlds/field_map.py` / `objects_spec.py` → `generate_field_sdf.py` で公式図面準拠 SDF と 4 種計 48 個のオブジェクトを一元生成
- **ROS 2**: `src/harurobo_control/`（4輪オムニ運動学、ウェイポイント制御、`area2_navigator`）
- **CI**: `sim-ci.yml`（ヘッドレス Gazebo 評価＋SVG レポート）、`cad-ci.yml`（`build123d` CAD 生成・幾何検証・STEP/SVG Artifacts 保存）
- **テスト**: `tests/`（軽量＋CAD pytest 98件＋Gazebo 統合 2件）／`features/`（Gazebo BDD、CIのみ）
- **ドキュメント**: `docs/rules.md`, `docs/decisions.md`, `docs/memory.md`, `.agent/skills/`

## 運用メモ
- 重い Gazebo 評価は GitHub Actions の Docker のみ。Antigravity では実行しない
- 寸法・オブジェクト変更は `field_map.py` / `objects_spec.py` / `cad/spec.py` を編集し生成スクリプトを再実行
- 外部原本（公式 PDF）はリポジトリに置かない
- 最新の完了作業: 除草剤クレードルの首部 30 mm U 字溝（$\phi 34$ キャップ遠心力係止・接線前方開放）刷新＆ボトル配置済側面 SVG 出力追加

## 次のタスク
1. Gazebo 上での除草剤投擲制御ノード実装および放物線・命中率（雑草ボトル転倒）シミュレーション検証
2. サイコロ操作・桜ボトル回収・共通ゾーン配置の得点タスク制御とシミュレーション評価
3. 競技オブジェクトの暫定寸法・物理パラメータ（`objects_spec.py` 内 `[PROVISIONAL]`）の実測値反映
4. 実機 I/F 設計（マイコン通信、エンコーダ/IMU、非常停止インタロック）

## ブロッカー（なければ「なし」）
- なし
