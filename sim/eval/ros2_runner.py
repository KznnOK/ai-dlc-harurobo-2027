"""Headless Gazebo Fortress + ros_gz_bridge + ROS 2 control node evaluation runner."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import re
import subprocess
import tempfile
import threading
import time
from typing import Mapping
import uuid

from sim.eval.robot_runner import DEFAULT_ODOM_TOPIC, RobotPose, _OdometryStream
from sim.eval.world_runner import build_gazebo_env, find_fatal_log_errors

_WHEEL_NUM_RE = re.compile(r"[-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?")


@dataclass(frozen=True)
class XacroValidationResult:
    """Result from expanding a .urdf.xacro -> URDF -> Ignition SDF -> schema check."""

    xacro_rc: int
    convert_rc: int
    sdf_check_rc: int
    output: str

    @property
    def ok(self) -> bool:
        return self.xacro_rc == 0 and self.convert_rc == 0 and self.sdf_check_rc == 0


@dataclass(frozen=True)
class Ros2NavigationResult:
    """Result from running Gazebo + ros_gz_bridge + ROS 2 Area 2 navigator."""

    poses: tuple[RobotPose, ...]
    wheel_commands: tuple[tuple[float, float, float, float], ...]
    gazebo_output: str
    bridge_output: str
    node_output: str
    fatal_errors: tuple[str, ...]
    timed_out: bool = False

    @property
    def final_pose(self) -> RobotPose:
        if not self.poses:
            raise ValueError("No poses collected during ROS 2 navigation test")
        return self.poses[-1]


def build_bridge_command() -> list[str]:
    """Build `ros_gz_bridge` command bridging /cmd_vel and /odom with Gazebo Fortress."""
    return [
        "ros2",
        "run",
        "ros_gz_bridge",
        "parameter_bridge",
        "/model/harurobo/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
        "/model/harurobo/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
        "--ros-args",
        "-r",
        "/model/harurobo/cmd_vel:=/cmd_vel",
        "-r",
        "/model/harurobo/odometry:=/odom",
    ]


def build_navigator_command(
    target_x: float = 2.20,
    target_y: float = 1.40,
    max_speed: float = 0.60,
    wheel_diameter: float = 0.125,
) -> list[str]:
    """Build `ros2 run harurobo_control area2_navigator` command."""
    return [
        "ros2",
        "run",
        "harurobo_control",
        "area2_navigator",
        "--ros-args",
        "-p",
        f"target_x:={target_x:.4f}",
        "-p",
        f"target_y:={target_y:.4f}",
        "-p",
        f"max_speed:={max_speed:.4f}",
        "-p",
        f"wheel_diameter:={wheel_diameter:.4f}",
    ]


def parse_wheel_vel_echo_output(text: str) -> list[tuple[float, float, float, float]]:
    """Parse 4-element wheel speed vectors from `ros2 topic echo /wheel_vel_cmd` output."""
    vectors: list[tuple[float, float, float, float]] = []
    in_data = False
    current: list[float] = []

    for raw_line in text.splitlines():
        stripped = raw_line.strip()
        if stripped == "---":
            if len(current) == 4:
                vectors.append((current[0], current[1], current[2], current[3]))
            current = []
            in_data = False
            continue
        if stripped.startswith("data:"):
            rest = stripped[len("data:") :].strip()
            if rest.startswith("["):
                nums = [float(m.group(0)) for m in _WHEEL_NUM_RE.finditer(rest)]
                if len(nums) == 4:
                    vectors.append((nums[0], nums[1], nums[2], nums[3]))
                in_data = False
            else:
                in_data = True
                current = []
            continue
        if in_data and stripped.startswith("- "):
            match = _WHEEL_NUM_RE.search(stripped[2:])
            if match:
                current.append(float(match.group(0)))

    if len(current) == 4:
        vectors.append((current[0], current[1], current[2], current[3]))
    return vectors


def validate_xacro_to_sdf(
    xacro_path: str | Path,
    timeout_sec: float = 30.0,
) -> XacroValidationResult:
    """Expand .urdf.xacro via `xacro`, convert to SDF via `ign sdf -p`, and validate via `ign sdf -k`."""
    resolved = Path(xacro_path).resolve()
    if not resolved.is_file():
        raise FileNotFoundError(f"Xacro file not found: {resolved}")

    logs: list[str] = []
    xacro_proc = subprocess.run(
        ["xacro", str(resolved)],
        capture_output=True,
        text=True,
        timeout=timeout_sec,
        check=False,
    )
    logs.append(f"[xacro rc={xacro_proc.returncode}]\n{xacro_proc.stderr}")
    if xacro_proc.returncode != 0 or not xacro_proc.stdout.strip():
        return XacroValidationResult(
            xacro_rc=xacro_proc.returncode,
            convert_rc=-1,
            sdf_check_rc=-1,
            output="\n".join(logs),
        )

    with tempfile.TemporaryDirectory() as tmpdir:
        urdf_file = Path(tmpdir) / "harurobo.urdf"
        sdf_file = Path(tmpdir) / "harurobo.sdf"
        urdf_file.write_text(xacro_proc.stdout, encoding="utf-8")

        conv_proc = subprocess.run(
            ["ign", "sdf", "-p", str(urdf_file)],
            capture_output=True,
            text=True,
            timeout=timeout_sec,
            check=False,
        )
        logs.append(f"[ign sdf -p rc={conv_proc.returncode}]\n{conv_proc.stderr}")
        if conv_proc.returncode != 0 or "<sdf" not in conv_proc.stdout:
            return XacroValidationResult(
                xacro_rc=xacro_proc.returncode,
                convert_rc=conv_proc.returncode,
                sdf_check_rc=-1,
                output="\n".join(logs),
            )

        sdf_file.write_text(conv_proc.stdout, encoding="utf-8")
        check_proc = subprocess.run(
            ["ign", "sdf", "-k", str(sdf_file)],
            capture_output=True,
            text=True,
            timeout=timeout_sec,
            check=False,
        )
        logs.append(
            f"[ign sdf -k rc={check_proc.returncode}]\n{check_proc.stdout}\n{check_proc.stderr}"
        )
        return XacroValidationResult(
            xacro_rc=xacro_proc.returncode,
            convert_rc=conv_proc.returncode,
            sdf_check_rc=check_proc.returncode,
            output="\n".join(logs),
        )


def _terminate_proc(proc: subprocess.Popen[str]) -> None:
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5.0)


def run_ros2_area2_navigation_test(
    world_path: str | Path,
    target_x: float = 2.20,
    target_y: float = 1.40,
    arrival_margin: float = 0.12,
    wall_timeout_sec: float = 45.0,
) -> Ros2NavigationResult:
    """Run Gazebo + ros_gz_bridge + ROS 2 Area2NavigatorNode until robot reaches Area 2."""
    resolved = Path(world_path).resolve()
    if not resolved.is_file():
        raise FileNotFoundError(f"World file not found: {resolved}")

    env = build_gazebo_env(resolved)
    env["IGN_PARTITION"] = f"harurobo_ros2_{uuid.uuid4().hex[:8]}"
    env["ROS_DOMAIN_ID"] = str(40 + (uuid.uuid4().int % 40))

    deadline = time.monotonic() + wall_timeout_sec
    timed_out = False
    wheel_echo_chunks: list[str] = []

    with (
        tempfile.TemporaryFile(mode="w+t", encoding="utf-8", errors="replace") as gz_log,
        tempfile.TemporaryFile(mode="w+t", encoding="utf-8", errors="replace") as br_log,
        tempfile.TemporaryFile(mode="w+t", encoding="utf-8", errors="replace") as node_log,
    ):
        gz_proc = subprocess.Popen(
            ["ign", "gazebo", "-s", "-r", "-v", "3", str(resolved)],
            stdout=gz_log,
            stderr=subprocess.STDOUT,
            env=env,
        )
        bridge_proc = subprocess.Popen(
            build_bridge_command(),
            stdout=br_log,
            stderr=subprocess.STDOUT,
            env=env,
        )
        nav_proc = subprocess.Popen(
            build_navigator_command(target_x=target_x, target_y=target_y),
            stdout=node_log,
            stderr=subprocess.STDOUT,
            env=env,
        )
        wheel_proc = subprocess.Popen(
            ["stdbuf", "-oL", "ros2", "topic", "echo", "/wheel_vel_cmd"],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
            env=env,
        )

        def _collect_wheel_echo() -> None:
            assert wheel_proc.stdout is not None
            for line in wheel_proc.stdout:
                wheel_echo_chunks.append(line)

        wheel_thread = threading.Thread(target=_collect_wheel_echo, daemon=True)
        wheel_thread.start()

        stream = _OdometryStream(DEFAULT_ODOM_TOPIC, env=env)
        try:
            first = stream.wait_next(after_count=0, deadline=deadline)
            if first is None:
                timed_out = True
            else:
                timed_out = True
                while time.monotonic() < deadline:
                    if gz_proc.poll() is not None or nav_proc.poll() is not None:
                        break
                    pose = stream.wait_next(after_count=stream.count(), deadline=deadline)
                    if pose is None:
                        continue
                    if (
                        abs(pose.x - target_x) <= arrival_margin
                        and abs(pose.y - target_y) <= arrival_margin
                    ):
                        timed_out = False
                        break
        finally:
            poses = stream.snapshot()
            stream.close()
            for proc in (wheel_proc, nav_proc, bridge_proc, gz_proc):
                _terminate_proc(proc)
            wheel_thread.join(timeout=2.0)

            for f in (gz_log, br_log, node_log):
                f.flush()
                f.seek(0)
            gazebo_output = gz_log.read()
            bridge_output = br_log.read()
            node_output = node_log.read()

    wheel_commands = tuple(parse_wheel_vel_echo_output("".join(wheel_echo_chunks)))
    fatal_errors = tuple(find_fatal_log_errors(gazebo_output))
    result = Ros2NavigationResult(
        poses=poses,
        wheel_commands=wheel_commands,
        gazebo_output=gazebo_output,
        bridge_output=bridge_output,
        node_output=node_output,
        fatal_errors=fatal_errors,
        timed_out=timed_out,
    )
    from sim.eval.eval_metrics import compute_trajectory_metrics, record_scenario_if_enabled

    record_scenario_if_enabled(
        "ros2_area2_drive",
        compute_trajectory_metrics(
            result.poses,
            timed_out=result.timed_out,
            fatal_errors=result.fatal_errors,
            require_area2_entry=True,
        ),
    )
    return result
