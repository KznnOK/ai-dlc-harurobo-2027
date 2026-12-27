# プロジェクト状態（最新スナップショット）

- **最終更新日**: 2026-12-27
- **フェーズ**: 全 3 機構（桜・除草剤・サイコロ）CAD/URDF ＆ 自動採点・違反検知モジュール（Referee）実装完了 → 得点タスク制御・シミュレーション評価へ

## 現行資産
- **審判・自動採点モジュール (`sim/referee/`)**: 純 Python ルール評価基盤（`models.py`, `scorer.py`, `report.py`）
  - エリア 2 進入・サイコロ出目変更・桜ボトル順次配置・五分咲き・満開・雑草ペナルティ・相手雑草撃破を自動採点
  - 同時把持上限超過・順不同配置・自コート雑草転倒中配置・相手コート進入・外周木枠接触・展開 1000 mm 超過・誤コート桜配置を検知し JSON / Markdown 出力
- **Python CAD (`cad/`)**: `build123d` パラメトリック 3D 設計正本（`cad/spec.py`, `cad/assembly.py`, `cad/export.py`）
  - 2段空間レイアウト（下段 z<110 mm: 452×452 mm・4輪オムニ＋電装ベイ 3.0 kg、上段 z=110〜650 mm: 除草剤スイングアーム＋L字クレードル・左右3連首引っ掛け桜ハンド×2・背面3軸リストロール型サイコロ機構＋カメラマウント）
  - 除草剤機構（`+X`）は 2 軸最小構成（スイング軸 `axis="0 1 0"`＋カーブド左右対称開閉クランプ爪・押し込みリミット・`mu1=mu2=1.0`）、ツインアルミアーム＋「背面押し板＋首部 U 字溝（$z=186\sim 194\text{ mm}$ で $\phi 34$ キャップを遠心力係止・接線前方開放）」クレードルで、回収（$-58^\circ$・クランプ閉）→バックスイング（$+185^\circ$・事前全開・L字隅重力支持）→リリース（$+120^\circ$・急制動慣性離脱）を実現
  - 桜ハンド（`±Y`）は Z 昇降タワー→Z キャリッジ→横スライドレール→フォークハウジング＋開放揺れ止めガイド→独立直動 U 字フォーク×3/面（計 10 軸）で本体フレームと物理接続
  - サイコロ機構（`-X`）は 3 軸リストロール型（Z 昇降 `axis="0 0 1"`＋手首 X 軸ロール `axis="1 0 0"` ±185°＋先端外開きテーパー付き平行クランプ `axis="0 ±1 0"`・名目閉 151 mm / 押し込みリミット 138 mm / 全開 201 mm・`mu1=mu2=1.0`）＋背面カメラマウント（`dice_camera_link`, $-X$ 30° 下向き）
  - 材質モデル：中空アルミ 800 kg/m³・3Dプリント樹脂 500 kg/m³・電装ベイ集中質量 3.0 kg・各機構駆動モーター/サーボ集中質量反映
  - 初期格納 577.0×642.0×649.4 mm / 下段 453.3×453.3 mm / 展開 ≤1000 mm / 総質量 11.85 kg（目標 10〜16 kg）/ 全姿勢 3D Boolean 干渉ゼロ / 桜・除草剤 3 段ボトル＆150 mm サイコロ貫通ゼロ・45° 回転時床クリアランス ≥ 20 mm を自動検証
  - STL（回転・カメラリンクはジョイント原点ローカル座標系）・STEP・慣性パラメータ（YAML/Xacro）・3面投影図 SVG・除草剤側面 SVG（`herbicide_{pickup,windup}_with_bottle.svg`）・サイコロ側面/背面 SVG（`dice_{grasp,rotate_45deg}_with_cube.svg`）を `cad/build/` へ出力（`.gitignore` 管理）
- **ロボット URDF/SDF**: 簡易走行モデル `sim/robot/harurobo.urdf.xacro`・`model.sdf`（維持）＋ CAD 連携モデル `sim/robot/harurobo_cad.urdf.xacro`（除草剤 `revolute` 3 軸＋桜 `prismatic` 10 軸＋サイコロ `prismatic`/`revolute` 4 軸＋`dice_camera_link` 反映）
- **フィールド・競技オブジェクト**: `sim/worlds/field_map.py` / `objects_spec.py` → `generate_field_sdf.py` で公式図面準拠 SDF と 4 種計 48 個のオブジェクトを一元生成
- **ROS 2**: `src/harurobo_control/`（4輪オムニ運動学、ウェイポイント制御、`area2_navigator`）
- **CI**: `sim-ci.yml`（ヘッドレス Gazebo 評価＋SVG レポート）、`cad-ci.yml`（`build123d` CAD 生成・幾何検証・STEP/SVG Artifacts 保存）
- **テスト**: `tests/`（軽量＋CAD＋Referee pytest＋Gazebo 統合 2件）／`features/`（Gazebo BDD、CIのみ）
- **ドキュメント**: `docs/rules.md`, `docs/decisions.md`, `docs/memory.md`, `.agent/skills/`

## 運用メモ
- 重い Gazebo 評価は GitHub Actions の Docker のみ。Antigravity では実行しない
- 寸法・オブジェクト変更は `field_map.py` / `objects_spec.py` / `cad/spec.py` を編集し生成スクリプトを再実行
- 外部原本（公式 PDF）はリポジトリに置かない
- 最新の完了作業: 全 3 機構 CAD/URDF（PR #20 桜・PR #23/#24/#28 除草剤・PR #30 サイコロ 3 軸リストロール＋カメラマウント）および Issue #19（ルール準拠の自動採点・違反検知モジュール `sim/referee/`）

## 次のタスク
1. Gazebo 上での除草剤投擲制御ノード実装および放物線・命中率（雑草ボトル転倒）シミュレーション検証
2. サイコロ操作・桜ボトル回収・共通ゾーン配置の得点タスク制御と Referee 連携シミュレーション評価
3. 競技オブジェクトの暫定寸法・物理パラメータ（`objects_spec.py` 内 `[PROVISIONAL]`）の実測値反映
4. 実機 I/F 設計（マイコン通信、エンコーダ/IMU、非常停止インタロック）

## ブロッカー（なければ「なし」）
- なし
