# 意思決定記録（Decisions）

プロジェクトの設計・開発体制・運用に関する重要な判断を時系列で記録します。

---

## ADR-001: Public リポジトリ運用と情報管理ポリシー
- **日付**: 2026-12-22
- **ステータス**: 承認済み
- **決定内容**:
  本リポジトリは Public で運用する。そのため、APIキー・認証情報・個人情報・大会公式ルールブック PDF などの外部配布物原本（および無断転載テキスト）は一切コミットしない。
- **理由**:
  公開リポジトリとしての透明性・CI利用のしやすさを確保しつつ、セキュリティ事故および著作権・配布規約違反を防止するため。

## ADR-002: 公式ルールブックの外部管理と独自要約による参照
- **日付**: 2026-12-22
- **ステータス**: 承認済み
- **決定内容**:
  公式ルールブックの PDF 原本は外部（Google Drive）で管理し、本リポジトリにはルール要点を自分の言葉で整理した `docs/rules.md` のみを置く。誤コミット防止のため `.gitignore` に `*.pdf` を含める。
- **理由**:
  配布物原本を Public リポジトリに含めずに、AIエージェントおよび開発者が競技制約を参照できるようにするため。

## ADR-003: 設計・記憶の Markdown と GitHub Issues への一元化
- **日付**: 2026-12-22
- **ステータス**: 承認済み
- **決定内容**:
  設計・進捗・記憶の管理に外部ツール（Obsidian 等）は使わず、本リポジトリ内の Markdown（`docs/`）と GitHub Issues のみで管理する。
- **理由**:
  AIエージェントがリポジトリ単体で常に最新の文脈を参照・更新できるようにし、ツール間の同期コストや情報の分断を防ぐため。

## ADR-004: 開発・検証の責務分担（リモートエージェントと GitHub Actions）
- **日付**: 2026-12-22
- **ステータス**: 承認済み
- **決定内容**:
  コーディングおよび軽量な単体テストは Antigravity リモートエージェント上で実行し、重いヘッドレス Gazebo シミュレーション評価は GitHub Actions 上の Docker 環境に委ねる。
- **理由**:
  日常の開発・テストサイクルを軽量かつ高速に保ちながら、再現性の高いシミュレーション評価を CI 上で自動実行できるようにするため。

## ADR-005: 軽量 3D モデル・フィールドデータのリポジトリ内管理
- **日付**: 2026-12-22
- **ステータス**: 承認済み
- **決定内容**:
  機体の簡易 3D モデル（URDF/Xacro/SDF）および自作の軽量フィールドデータ（STL：約50.8KB とそれを読み込む SDF）は、本リポジトリ内の `sim/` 配下で直接管理する。
- **理由**:
  ファイルサイズが軽量であり、シミュレーション評価に必要なアセットをバージョン管理下に置くことで CI での再現性を高めるため。

## ADR-006: シミュレーション基盤に ROS 2 Humble + Gazebo Fortress を採用
- **日付**: 2026-12-22
- **ステータス**: 承認済み
- **決定内容**:
  CI・シミュレーション環境のベースとして Ubuntu 22.04 上の ROS 2 Humble + Gazebo Fortress（Ignition Gazebo 6）を採用する。Docker イメージは `ros:humble-ros-base` をベースに `ros-humble-ros-gz-sim`・`ros-humble-ros-gz-bridge` と `pytest` / `pytest-bdd` のみを `--no-install-recommends` で導入する軽量ヘッドレス構成とする。
- **理由**:
  ローカル開発環境（WSL / Ubuntu 22.04 / ROS 2 Humble / Gazebo Fortress 6.18.0）とバージョンを統一し、環境差異によるトラブルを防ぐため。また `ros-base` ベース＋最小パッケージ構成とすることで GitHub Actions ランナーのディスク容量圧迫を防ぐため。

## ADR-007: GHCR + GitHub Actions 2ワークフロー構成によるヘッドレス Gazebo CI
- **日付**: 2026-12-22
- **ステータス**: 承認済み
- **決定内容**:
  Docker イメージのビルドはローカル PC ではなく GitHub Actions（`.github/workflows/build-sim-image.yml`）で行い、`packages: write` 権限で GHCR（`ghcr.io/<owner>/<repo>/sim:latest`）へ保存する。評価ワークフロー（`.github/workflows/sim-ci.yml`）は PR・`main` プッシュ・手動実行で起動し、`GITHUB_TOKEN` で認証して GHCR イメージ上で `pytest -v` を実行する（`timeout-minutes: 15` を設定）。
- **理由**:
  毎回の PR ごとに重い Gazebo 環境をビルドするコストを避けつつ、Public リポジトリの上限内で高速かつ再現性の高い自動評価を回すため。

## ADR-008: 簡易全方向移動 SDF ロボット・床面 Z=0 正規化・座標定義の一元化
- **日付**: 2026-12-22
- **ステータス**: 承認済み
- **決定内容**:
  1. 初期評価用の簡易ロボットは `sim/robot/harurobo/model.sdf`（`500 × 500 × 300 mm` / `10 kg`、初期制限 700 mm・20 kg 以内）とし、Gazebo Fortress の `ignition-gazebo-velocity-control-system`（全方向 `vx, vy, wz` 速度制御）と `ignition-gazebo-odometry-publisher-system`（3D ワールド姿勢配信）を採用する。
  2. `sim/worlds/field.sdf` および `field_with_robot.sdf` では `field.stl` に `z = -0.080 m` のオフセットを与え、床面上面を `Z = 0.000 m` に正規化する。
  3. フィールド各ゾーン（赤／青コート、スタートゾーン、エリア 1・2、共通ゾーン 1〜12 等）の座標定数と進入判定ロジックは `sim/worlds/field_map.py` に一元化する。
- **理由**:
  メカナム・オムニローラーの複雑な接触計算による不安定化を避けつつ全方向移動をヘッドレス CI で高速・決定的に検証でき、今後フィールド CAD/STL を修正する際も `field_map.py` 1 箇所の調整で追従しやすくするため。

## ADR-009: 公式図面準拠パラメトリック SDF フィールド・Ø125mm 4輪オムニ URDF/Xacro・ROS 2 制御連携
- **日付**: 2026-12-22
- **ステータス**: 承認済み
- **決定内容**:
  1. 暫定の `sim/worlds/meshes/field.stl` を廃止し、`sim/worlds/field_map.py`（公式図面 図 4 準拠：7000×7000 mm・スタートゾーン 700×700 mm・木枠 38×89 mm・白線 50 mm）から `sim/worlds/generate_field_sdf.py` で `<box>` プリミティブ SDF（`field.sdf` / `field_with_robot.sdf`）を自動生成する単一ソース方式へ移行する。
  2. 足回りは **車輪径 125 mm（半径 62.5 mm）・4 輪 45° X 配置オムニ** とし、`sim/robot/harurobo.urdf.xacro`（および対応する `sim/robot/harurobo/model.sdf`）で定義する。
  3. ROS 2 パッケージ `src/harurobo_control/`（`ament_python`）を作成し、4 輪オムニ逆/順運動学と自律エリア 2 進入ノード（`area2_navigator`）を実装する。`sim-ci.yml` では `colcon build` 後に `ros_gz_bridge` 経由の結合 BDD テストを実行する。
- **理由**:
  公式寸法との誤差（スタートゾーン 76 mm 狭小・木枠高さ 51 mm 不足等）を根本解消し、DART 衝突安定性と保守性を高めると同時に、実機と同じ ROS 2 `/odom`・`/cmd_vel`・4 輪目標角速度（`/wheel_vel_cmd`）構成をヘッドレス CI で継続検証できるようにするため。

## ADR-010: Python CAD（`build123d`）による 2 段空間レイアウト正本化と軽量 CAD CI 分離
- **日付**: 2026-12-23
- **ステータス**: 承認済み
- **決定内容**:
  1. 機体の 2 段空間レイアウト（下段 z<110 mm: 足回り・電装ベイ、上段 z=110〜650 mm: 除草剤カタパルト・左右3連桜ハンド×2・背面サイコロ回転機構）を `cad/`（`spec.py`, `assembly.py`, `export.py`）に `build123d` コードとして一元定義し、STL・STEP・慣性パラメータ（YAML/Xacro）・3 面投影図 SVG を自動生成する。
  2. 既存の `sim/robot/harurobo.urdf.xacro` は維持し、CAD 出力を取り込む `sim/robot/harurobo_cad.urdf.xacro` を分離追加する。生成バイナリ（`cad/build/`）は `.gitignore` 対象とする。
  3. `docker/Dockerfile` は変更せず、軽量 Python ジョブ `.github/workflows/cad-ci.yml` で 3D Boolean 干渉・サイズ・重量・重心・慣性正定値 `pytest` と STEP/SVG Artifacts 出力を自動実行する。
- **理由**:
  重い Gazebo Docker イメージを肥大化させずに 3D 幾何・物理妥当性を全 PR で自動検証でき、リポジトリ肥大化を防ぎつつ人間が Artifacts の STEP・3 面図で設計レビューできるため。

## ADR-011: 桜3連ハンドの首引っ掛け・個別引き抜き式採用と材質モデル適正化
- **日付**: 2026-12-25
- **ステータス**: 承認済み
- **決定内容**:
  1. 桜ハンドを固定櫛形から「Z 昇降タワー→Z キャリッジ→横スライドレール→3スロット独立直動 U 字フォーク（左右計 6 軸）」の首引っ掛け式へ刷新し、押さえアームを廃止して開放揺れ止めガイドのみとする。
  2. 桜ボトルを実物準拠の 3 段同軸形状（胴体 φ67×170 mm、首 φ28×25 mm、キャップ φ34×20 mm、全高 215 mm）として `sim/worlds/objects_spec.py` と `cad/spec.py` で一元共有し、保持・中間・解放の全位置でボトル貫通ゼロ（< 1 mm³）および首引っ掛け成立・個別解放を自動検証する。
  3. 材質モデルを中空アルミ実効密度 800 kg/m³・3Dプリント樹脂 500 kg/m³・電装ベイ集中質量 3.0 kg へ適正化し、総質量を 10.0〜16.0 kg（実績 10.53 kg）に収める。
- **理由**:
  押さえアームなしで重力保持と 1 本ずつの真下落下配置を両立でき、中実ソリッド計算による過大な質量見積もり（19.13 kg）を実機構成へ近づけて 20 kg 上限に対する余裕を確保するため。


