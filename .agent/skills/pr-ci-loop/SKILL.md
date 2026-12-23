---
name: pr-ci-loop
description: PR 作成から CI 確認・自動修正・最終報告までの手順。コード変更を push / PR 化するときに使う。
---

# pr-ci-loop

1. **push 前**：`pytest tests/ -q --tb=short` を実行し全件パスさせる（ROS 2 / Gazebo は入れない）。
2. ブランチ（`feat/` `fix/` `docs/` `chore/`）で commit → push → `gh pr create --base main`。
3. **PR 作成後 90〜120 秒待機**してから CI を1回確認（`gh pr checks <番号>`）。
   短間隔ポーリング禁止。未完了なら再度 90〜120 秒待つ。
4. 失敗時は `gh run view <id> --log-failed | tail -n 50` のみ読む（全ログを読まない）。
5. 自動修正は **最大2回**。解決しなければ中止し、現象・推測原因・試行内容・ログ要点を報告する。
6. **最終報告**（簡潔に）：PR URL / 変更点（3行以内）/ ローカルテスト結果 / CI 結果 / 要確認事項。
