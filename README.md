# ai-dlc-harurobo-2027

関西春ロボコン 2027「SAKURA AVENUE」向け Python CAD（`build123d`）＋ ROS 2 Humble ＋ Gazebo Fortress 自動シミュレーション開発リポジトリ。

## クイックスタート：WSL2 でフル試合を Gazebo GUI リアルタイム再生

Windows 11 + WSL2（Ubuntu 22.04 / WSLg）+ Docker で、Phase A 自動運転シーケンス（サイコロ「6」変更 → 桜ボトル 6 本回収・共通ゾーン 1〜5・12 配置 → 満開宣言）を Gazebo GUI で直接確認できます。

1. 初回のみ CAD アセット生成：
   ```bash
   python3 -m venv .venv-cad && source .venv-cad/bin/activate
   pip install --quiet build123d pyyaml
   python3 -m cad.export --output-dir cad/build
   deactivate
   ```
2. Docker + WSLg で GUI 再生（リポジトリルートで実行）：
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

詳細は [`docs/wsl2_gazebo_gui.md`](docs/wsl2_gazebo_gui.md) を参照してください。
