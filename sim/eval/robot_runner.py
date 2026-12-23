"""Headless Gazebo Fortress closed-loop drive & pose evaluation runner."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import re
import subprocess
import tempfile
import threading
import time
from typing import Mapping
import uuid

from sim.eval.world_runner import build_gazebo_env, find_fatal_log_errors

DEFAULT_CMD_VEL_TOPIC = "/model/harurobo/cmd_vel"
DEFAULT_ODOM_TOPIC = "/model/harurobo/odometry"

_FIELD_RE = re.compile(r"^\s*([a-zA-Z_][a-zA-Z0-9_]*)\s*:\s*([-+0-9.eE]+)\s*$")


@dataclass(frozen=True)
class RobotPose:
    """World-frame robot pose sampled from Gazebo Fortress odometry."""

    sim_time: float
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float


@dataclass(frozen=True)
class DriveEvaluationResult:
    """Aggregated trajectory and diagnostic logs from a headless Gazebo run."""

    poses: tuple[RobotPose, ...]
    gazebo_output: str
    fatal_errors: tuple[str, ...]
    timed_out: bool = False

    @property
    def initial_pose(self) -> RobotPose:
        if not self.poses:
            raise ValueError("No poses recorded during simulation run")
        return self.poses[0]

    @property
    def final_pose(self) -> RobotPose:
        if not self.poses:
            raise ValueError("No poses recorded during simulation run")
        return self.poses[-1]


def quaternion_to_rpy(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    """Convert quaternion (x, y, z, w) to intrinsic ZYX Euler angles (roll, pitch, yaw)."""
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)


def parse_odometry_text(text: str) -> RobotPose:
    """Parse protobuf text output from `ign topic -e -t <odometry_topic>`."""
    stack: list[str] = []
    sec = 0
    nsec = 0
    pos = {"x": 0.0, "y": 0.0, "z": 0.0}
    ori: dict[str, float] = {}
    saw_pose_block = False

    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        if line.endswith("{"):
            block_name = line[:-1].strip()
            stack.append(block_name)
            if stack == ["pose"]:
                saw_pose_block = True
            continue
        if line == "}":
            if stack:
                stack.pop()
            continue

        match = _FIELD_RE.match(line)
        if not match:
            continue
        key, raw_val = match.group(1), match.group(2)
        if stack == ["header", "stamp"]:
            if key == "sec":
                sec = int(float(raw_val))
            elif key == "nsec":
                nsec = int(float(raw_val))
        elif stack == ["pose", "position"] and key in pos:
            pos[key] = float(raw_val)
        elif stack == ["pose", "orientation"] and key in ("x", "y", "z", "w"):
            ori[key] = float(raw_val)

    if not saw_pose_block:
        raise ValueError(f"Could not find pose block in odometry output:\n{text}")

    if ori:
        qx = ori.get("x", 0.0)
        qy = ori.get("y", 0.0)
        qz = ori.get("z", 0.0)
        qw = ori.get("w", 0.0)
    else:
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0

    roll, pitch, yaw = quaternion_to_rpy(qx, qy, qz, qw)
    return RobotPose(
        sim_time=sec + nsec * 1e-9,
        x=pos["x"],
        y=pos["y"],
        z=pos["z"],
        roll=roll,
        pitch=pitch,
        yaw=yaw,
    )


class OdometryStreamParser:
    """Incremental line-by-line parser for continuous `ign topic -e` output."""

    def __init__(self) -> None:
        self._lines: list[str] = []
        self._depth: int = 0
        self._has_pose: bool = False

    def feed_line(self, raw_line: str) -> RobotPose | None:
        stripped = raw_line.strip()

        # Blank line at top level separates consecutive protobuf DebugString messages
        if not stripped:
            if self._depth == 0 and self._has_pose:
                return self._flush()
            return None

        # Also handle back-to-back messages if blank line is absent
        if stripped == "header {" and self._depth == 0 and self._has_pose:
            pose = self._flush()
            self._lines.append(raw_line)
            self._depth = 1
            return pose

        self._lines.append(raw_line)
        if stripped.endswith("{"):
            if self._depth == 0 and stripped.startswith("pose"):
                self._has_pose = True
            self._depth += 1
        elif stripped == "}":
            self._depth = max(0, self._depth - 1)
        return None

    def _flush(self) -> RobotPose | None:
        text = "\n".join(self._lines)
        self._lines.clear()
        self._depth = 0
        self._has_pose = False
        try:
            return parse_odometry_text(text)
        except ValueError:
            return None


def format_twist_msg(vx: float = 0.0, vy: float = 0.0, wz: float = 0.0) -> str:
    """Format an `ignition.msgs.Twist` protobuf text payload."""
    return (
        f"linear: {{x: {vx:.4f}, y: {vy:.4f}, z: 0.0}}, "
        f"angular: {{x: 0.0, y: 0.0, z: {wz:.4f}}}"
    )


def build_publish_twist_command(
    topic: str,
    vx: float = 0.0,
    vy: float = 0.0,
    wz: float = 0.0,
) -> list[str]:
    """Build `ign topic` publish command for a Twist velocity setpoint."""
    return [
        "ign",
        "topic",
        "-t",
        topic,
        "-m",
        "ignition.msgs.Twist",
        "-p",
        format_twist_msg(vx=vx, vy=vy, wz=wz),
    ]


def build_read_odometry_command(topic: str) -> list[str]:
    """Build `ign topic` echo command to read a single Odometry sample."""
    return ["ign", "topic", "-e", "-n", "1", "-t", topic]


def build_stream_odometry_command(topic: str) -> list[str]:
    """Build line-buffered streaming `ign topic -e` command (50 Hz without per-call startup)."""
    return ["stdbuf", "-oL", "ign", "topic", "-e", "-t", topic]


def is_upright_on_floor(
    pose: RobotPose,
    max_tilt_rad: float = 0.15,
    z_min: float = -0.02,
    z_max: float = 0.08,
) -> bool:
    """Check that the robot has not tipped over, penetrated the floor, or launched."""
    return (
        abs(pose.roll) <= max_tilt_rad
        and abs(pose.pitch) <= max_tilt_rad
        and z_min <= pose.z <= z_max
    )


def _publish_twist(
    topic: str,
    vx: float,
    vy: float,
    wz: float,
    env: Mapping[str, str],
    timeout_sec: float = 3.0,
) -> None:
    subprocess.run(
        build_publish_twist_command(topic, vx=vx, vy=vy, wz=wz),
        capture_output=True,
        text=True,
        env=dict(env),
        timeout=timeout_sec,
        check=False,
    )


class _OdometryStream:
    """Background reader streaming RobotPose messages at full Gazebo publish rate."""

    def __init__(self, topic: str, env: Mapping[str, str]) -> None:
        self._proc = subprocess.Popen(
            build_stream_odometry_command(topic),
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
            env=dict(env),
        )
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._poses: list[RobotPose] = []
        self._closed = False
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()

    def _reader_loop(self) -> None:
        parser = OdometryStreamParser()
        assert self._proc.stdout is not None
        try:
            for line in self._proc.stdout:
                pose = parser.feed_line(line)
                if pose is not None:
                    with self._cond:
                        self._poses.append(pose)
                        self._cond.notify_all()
        finally:
            with self._cond:
                self._closed = True
                self._cond.notify_all()

    def wait_next(self, after_count: int, deadline: float) -> RobotPose | None:
        with self._cond:
            while len(self._poses) <= after_count and not self._closed:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._cond.wait(timeout=min(0.2, remaining))
            if len(self._poses) > after_count:
                return self._poses[-1]
            return None

    def snapshot(self) -> tuple[RobotPose, ...]:
        with self._lock:
            return tuple(self._poses)

    def count(self) -> int:
        with self._lock:
            return len(self._poses)

    def close(self) -> None:
        if self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait(timeout=3.0)
        self._thread.join(timeout=2.0)


def _run_with_gazebo_server(
    world_path: str | Path,
    odom_topic: str,
    body_fn,
    wall_timeout_sec: float,
) -> DriveEvaluationResult:
    resolved = Path(world_path).resolve()
    if not resolved.is_file():
        raise FileNotFoundError(f"World file not found: {resolved}")

    env = build_gazebo_env(resolved)
    # Isolate transport partition per test run so concurrent/sequential runs never cross-talk
    env["IGN_PARTITION"] = f"harurobo_ci_{uuid.uuid4().hex[:8]}"

    timed_out = False
    deadline = time.monotonic() + wall_timeout_sec

    with tempfile.TemporaryFile(mode="w+t", encoding="utf-8", errors="replace") as log_file:
        proc = subprocess.Popen(
            ["ign", "gazebo", "-s", "-r", "-v", "3", str(resolved)],
            stdout=log_file,
            stderr=subprocess.STDOUT,
            env=env,
        )
        stream = _OdometryStream(odom_topic, env=env)
        try:
            timed_out = body_fn(proc, stream, env, deadline)
        finally:
            poses = stream.snapshot()
            stream.close()
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=5.0)
            log_file.flush()
            log_file.seek(0)
            gazebo_output = log_file.read()

    fatal_errors = tuple(find_fatal_log_errors(gazebo_output))
    return DriveEvaluationResult(
        poses=poses,
        gazebo_output=gazebo_output,
        fatal_errors=fatal_errors,
        timed_out=timed_out,
    )


def run_idle_stability_test(
    world_path: str | Path,
    duration_sim_sec: float = 1.0,
    odom_topic: str = DEFAULT_ODOM_TOPIC,
    wall_timeout_sec: float = 30.0,
) -> DriveEvaluationResult:
    """Run headless Gazebo with zero velocity command and sample poses for `duration_sim_sec`."""

    def _body(proc, stream: _OdometryStream, env, deadline: float) -> bool:
        first = stream.wait_next(after_count=0, deadline=deadline)
        if first is None:
            return True
        target_sim_time = first.sim_time + duration_sim_sec
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                return False
            pose = stream.wait_next(after_count=stream.count(), deadline=deadline)
            if pose is not None and pose.sim_time >= target_sim_time:
                return False
        return True

    result = _run_with_gazebo_server(
        world_path,
        odom_topic=odom_topic,
        body_fn=_body,
        wall_timeout_sec=wall_timeout_sec,
    )
    from sim.eval.eval_metrics import compute_trajectory_metrics, record_scenario_if_enabled

    record_scenario_if_enabled(
        "idle_stability",
        compute_trajectory_metrics(
            result.poses,
            timed_out=result.timed_out,
            fatal_errors=result.fatal_errors,
            require_area2_entry=False,
        ),
    )
    return result


def run_area2_entry_drive_test(
    world_path: str | Path,
    target_x: float = 2.05,
    target_y: float = 1.25,
    speed_mps: float = 0.5,
    cmd_vel_topic: str = DEFAULT_CMD_VEL_TOPIC,
    odom_topic: str = DEFAULT_ODOM_TOPIC,
    wall_timeout_sec: float = 45.0,
) -> DriveEvaluationResult:
    """Drive from Red Start Zone (+X past fence, then +Y into Area 2) via `cmd_vel`."""

    def _drive_leg(
        proc,
        stream: _OdometryStream,
        env,
        deadline: float,
        vx: float,
        vy: float,
        done_fn,
    ) -> bool:
        _publish_twist(cmd_vel_topic, vx=vx, vy=vy, wz=0.0, env=env)
        last_pub = time.monotonic()
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                return True
            pose = stream.wait_next(after_count=stream.count(), deadline=deadline)
            if pose is None:
                continue
            if done_fn(pose):
                return False
            # Re-publish periodically only if still moving toward target (handles discovery lag)
            if time.monotonic() - last_pub >= 1.5:
                _publish_twist(cmd_vel_topic, vx=vx, vy=vy, wz=0.0, env=env)
                last_pub = time.monotonic()
        return True

    def _body(proc, stream: _OdometryStream, env, deadline: float) -> bool:
        first = stream.wait_next(after_count=0, deadline=deadline)
        if first is None:
            return True

        # Leg 1: move +X along Area 1 past the Area 1/2 fence (ends at X=1.638m; corridor center ~2.25m)
        if _drive_leg(
            proc,
            stream,
            env,
            deadline,
            vx=speed_mps,
            vy=0.0,
            done_fn=lambda p: p.x >= target_x,
        ):
            return True

        # Leg 2: move +Y through the open passage into Area 2 (Y > 0.70m)
        if _drive_leg(
            proc,
            stream,
            env,
            deadline,
            vx=0.0,
            vy=speed_mps,
            done_fn=lambda p: p.y >= target_y,
        ):
            return True

        # Stop cleanly and collect one post-stop confirmation sample
        _publish_twist(cmd_vel_topic, vx=0.0, vy=0.0, wz=0.0, env=env)
        stream.wait_next(after_count=stream.count(), deadline=min(deadline, time.monotonic() + 2.0))
        return False

    result = _run_with_gazebo_server(
        world_path,
        odom_topic=odom_topic,
        body_fn=_body,
        wall_timeout_sec=wall_timeout_sec,
    )
    from sim.eval.eval_metrics import compute_trajectory_metrics, record_scenario_if_enabled

    record_scenario_if_enabled(
        "basic_area2_drive",
        compute_trajectory_metrics(
            result.poses,
            timed_out=result.timed_out,
            fatal_errors=result.fatal_errors,
            require_area2_entry=True,
        ),
    )
    return result
