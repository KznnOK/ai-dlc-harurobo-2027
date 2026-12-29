# WSL2 (Windows 11 + WSLg) での Gazebo GUI リアルタイム再生ガイド

Windows 11 + WSL2（Ubuntu 22.04 + WSLg）環境で、ヘッドレス CI と同一のフルフィールド自動運転シーケンス（Phase A：サイコロ「6」変更 → 桜ボトル 6 本回収・配置 → 満開宣言）を **Gazebo Fortress GUI 上でリアルタイム再生** する手順です。

## 前提環境
- Windows 11（WSLg 有効）+ WSL2 Ubuntu 22.04
- Docker（Docker Desktop の WSL2 Integration 有効、または WSL2 内 Docker Engine）
- 本リポジトリをクローン済み（例: `~/ai-dlc-harurobo-2027`）

## 1. CAD メッシュ生成（初回または `cad/` 変更時のみ）
`harurobo_cad.urdf.xacro` が参照する `cad/build/` を生成します（Python 3.10〜3.12 の venv 推奨）。

```bash
python3 -m venv .venv-cad && source .venv-cad/bin/activate
pip install --quiet build123d pyyaml
python3 -m cad.export --output-dir cad/build
deactivate
```

## 2. Docker + WSLg で Gazebo GUI 再生（コピペ実行）
リポジトリルートで以下をそのまま実行すると、Gazebo Fortress の 3D ウィンドウが開き、赤スタートゾーン脱出 → サイコロ「6」回転 → 桜ボトル 6 本回収 → 共通ゾーン 1〜5・12 配置 → 満開宣言（`/referee/mankai_declaration`）がリアルタイム再生されます。

```bash
docker pull ghcr.io/kznnok/ai-dlc-harurobo-2027/sim:latest

docker run --rm -it \
  -e DISPLAY="$DISPLAY" \
  -e WAYLAND_DISPLAY="$WAYLAND_DISPLAY" \
  -e XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" \
  -e PULSE_SERVER="$PULSE_SERVER" \
  -e QT_X11_NO_MITSHM=1 \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /mnt/wslg:/mnt/wslg \
  -v "$(pwd):/workspace" \
  -w /workspace \
  ghcr.io/kznnok/ai-dlc-harurobo-2027/sim:latest \
  bash -c "source /opt/ros/humble/setup.bash && python3 -m sim.controllers.full_match --gui --output-dir /workspace/artifacts"
```

### オプション・補足
- **GPU パススルーを使う場合（WSL2 DirectX / D3D12）**: 上記の `-e LIBGL_ALWAYS_SOFTWARE=1` を外し、代わりに `--device=/dev/dxg -v /usr/lib/wsl:/usr/lib/wsl -e LD_LIBRARY_PATH=/usr/lib/wsl/lib` を追加してください。描画が真っ黒になる・クラッシュする場合はソフトウェアレンダリング（`LIBGL_ALWAYS_SOFTWARE=1`）に戻してください。
- **サイコロ初期向きの変更**: `--dice-scenario top1_bottom6_180` / `face6_minus_y_plus90`（デフォルト）/ `face6_plus_y_minus90` などを指定できます。
- **再生終了後のウィンドウ保持**: `--gui` 時は試合完了後も Gazebo ウィンドウを開いたまま待機します（ウィンドウを閉じるか `Ctrl+C` で終了し、スコア・タイムライン表が出力されます）。自動終了させたい場合は `--no-hold-gui` を付けてください。
- **ヘッドレス実行（CI と同一）**: `--gui` を外して `python3 -m sim.controllers.full_match --output-dir /workspace/artifacts` を実行します。
