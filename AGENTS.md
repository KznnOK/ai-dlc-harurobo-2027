# AGENTS.md

AIエージェント向け運用ルール（簡潔版）。詳細手順はスキル（`.agent/skills/`）を参照。

## 1. 起動時確認
- 必ず `docs/state.md` と `docs/memory.md` を読む。
- `docs/rules.md`（競技ルール要約）/ `docs/decisions.md`（設計判断）は必要時のみ読む。

## 2. 実行環境の責務分担
- **Antigravity 環境**：編集と軽量単体テスト（`pytest tests/ -q --tb=short`）のみ。
  **ROS 2 / Gazebo のインストールは禁止**。
- **GitHub Actions（Docker）**：重いヘッドレス Gazebo 評価を担当。

## 3. 自律ルール（確認ゲート）
- 目的と受け入れ条件が明確な Issue・指示は、**確認待ちなしで PR 作成まで自律完了**する。
- 確認のため停止するのは次の3つのみ：
  1. ルール解釈の分岐
  2. 機構・座標・I/F の大きな設計変更
  3. 破壊的変更や矛盾の検出
- 自動修正の試行上限などの運用詳細は `pr-ci-loop` に従う。
- `main` へ直接 push 禁止。`feat/` `fix/` `docs/` `chore/` ブランチ + PR で統合する。

## 4. テスト方針
- push 前に `pytest tests/ -q --tb=short` を必ず全件パスさせる。
- 新規テストは原則通常の `pytest`。
- 既存 `features/`（Gherkin）は維持するが、新規 Gherkin の作成は必須ではない。

## 5. スキル（詳細はここへ委譲）
- `pr-ci-loop`：push 前テスト、PR 作成、CI 確認、自動修正上限、最終報告。
- `sync-docs`：`docs/state.md` / `memory.md` / `decisions.md` の更新ルール。
- `sim-ros2-dev`：Gazebo Fortress / SDF / Xacro / ros_gz_bridge 作業時の知見。

## 6. Public リポジトリの禁止事項
- 機密情報（APIキー・トークン・パスワード等）と個人情報をコミットしない。
- 公式ルールブック PDF 原本・原文の転載禁止。要点は自分の言葉で `docs/rules.md` に記載する。
- 作業完了時は `sync-docs` に従い `docs/state.md` を上書き更新する。
