"""Headless Gazebo Fortress physical stability runner for competition objects."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import re
import subprocess
import tempfile
import threading
import time
from typing import Collection, Mapping
import uuid

from sim.eval.robot_runner import quaternion_to_rpy
from sim.eval.world_runner import build_gazebo_env, find_fatal_log_errors

DEFAULT_DYNAMIC_POSE_TOPIC = "/world/harurobo_field/dynamic_pose/info"

_NUM_FIELD_RE = re.compile(r"^\s*([a-zA-Z_][a-zA-Z0-9_]*)\s*:\s*([-+0-9.eE]+)\s*$")
_STR_FIELD_RE = re.compile(r'^\s*([a-zA-Z_][a-zA-Z0-9_]*)\s*:\s*"([^"]*)"\s*$')


@dataclass(frozen=True)
class ObjectPose:
    """World-frame pose of a named model sampled from Ignition Pose_V."""

    sim_time: float
    name: str
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float


@dataclass(frozen=True)
class PoseVFrame:
    """Single Pose_V snapshot containing simulation time and model poses."""

    sim_time: float
    poses: dict[str, ObjectPose]


@dataclass(frozen=True)
class ObjectsStabilityResult:
    """Aggregated final poses and diagnostics from a headless stability run."""

    final_poses: dict[str, ObjectPose]
    sim_time_reached: float
    gazebo_output: str
    fatal_errors: tuple[str, ...]
    timed_out: bool = False


def parse_pose_v_text(text: str) -> PoseVFrame:
    """Parse protobuf DebugString output of `ignition.msgs.Pose_V`."""
    stack: list[str] = []
    sec = 0
    nsec = 0
    poses: dict[str, ObjectPose] = {}

    cur_name: str | None = None
    cur_pos: dict[str, float] = {"x": 0.0, "y": 0.0, "z": 0.0}
    cur_ori: dict[str, float] = {}
    saw_pose = False

    def _finalize_pose() -> None:
        nonlocal cur_name, cur_pos, cur_ori
        if not cur_name:
            return
        if cur_ori:
            qx = cur_ori.get("x", 0.0)
            qy = cur_ori.get("y", 0.0)
            qz = cur_ori.get("z", 0.0)
            qw = cur_ori.get("w", 0.0)
            if qx == 0.0 and qy == 0.0 and qz == 0.0 and qw == 0.0:
                qw = 1.0
        else:
            qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
        roll, pitch, yaw = quaternion_to_rpy(qx, qy, qz, qw)
        poses[cur_name] = ObjectPose(
            sim_time=sec + nsec * 1e-9,
            name=cur_name,
            x=cur_pos["x"],
            y=cur_pos["y"],
            z=cur_pos["z"],
            roll=roll,
            pitch=pitch,
            yaw=yaw,
        )
        cur_name = None
        cur_pos = {"x": 0.0, "y": 0.0, "z": 0.0}
        cur_ori = {}

    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        if line.endswith("{"):
            block_name = line[:-1].strip()
            stack.append(block_name)
            if stack == ["pose"]:
                saw_pose = True
                cur_name = None
                cur_pos = {"x": 0.0, "y": 0.0, "z": 0.0}
                cur_ori = {}
            continue
        if line == "}":
            if stack == ["pose"]:
                _finalize_pose()
            if stack:
                stack.pop()
            continue

        str_match = _STR_FIELD_RE.match(line)
        if str_match:
            key, str_val = str_match.group(1), str_match.group(2)
            if stack == ["pose"] and key == "name":
                cur_name = str_val
            continue

        num_match = _NUM_FIELD_RE.match(line)
        if not num_match:
            continue
        key, raw_val = num_match.group(1), num_match.group(2)
        if stack == ["header", "stamp"]:
            if key == "sec":
                sec = int(float(raw_val))
            elif key == "nsec":
                nsec = int(float(raw_val))
        elif stack == ["pose", "position"] and key in cur_pos:
            cur_pos[key] = float(raw_val)
        elif stack == ["pose", "orientation"] and key in ("x", "y", "z", "w"):
            cur_ori[key] = float(raw_val)

    sim_time = sec + nsec * 1e-9
    if saw_pose and sim_time > 0.0:
        # Ensure all poses carry the frame's timestamp even if header appeared after pose
        poses = {
            k: ObjectPose(
                sim_time=sim_time,
                name=v.name,
                x=v.x,
                y=v.y,
                z=v.z,
                roll=v.roll,
                pitch=v.pitch,
                yaw=v.yaw,
            )
            for k, v in poses.items()
        }
    return PoseVFrame(sim_time=sim_time, poses=poses)


class PoseVStreamParser:
    """Incremental line-by-line parser for continuous `ign topic -e` Pose_V output."""

    def __init__(self) -> None:
        self._lines: list[str] = []
        self._depth: int = 0
        self._has_pose: bool = False

    def feed_line(self, raw_line: str) -> PoseVFrame | None:
        stripped = raw_line.strip()

        if not stripped:
            if self._depth == 0 and self._has_pose:
                return self._flush()
            return None

        if stripped == "header {" and self._depth == 0 and self._has_pose:
            frame = self._flush()
            self._lines.append(raw_line)
            self._depth = 1
            return frame

        self._lines.append(raw_line)
        if stripped.endswith("{"):
            if self._depth == 0 and stripped.startswith("pose"):
                self._has_pose = True
            self._depth += 1
        elif stripped == "}":
            self._depth = max(0, self._depth - 1)
        return None

    def flush(self) -> PoseVFrame | None:
        """Flush any buffered complete frame at EOF."""
        if self._depth == 0 and self._has_pose:
            return self._flush()
        return None

    def _flush(self) -> PoseVFrame | None:
        text = "\n".join(self._lines)
        self._lines.clear()
        self._has_pose = False
        if not text.strip():
            return None
        return parse_pose_v_text(text)


def _terminate_process(proc: subprocess.Popen[str]) -> None:
    if proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=5.0)


def evaluate_objects_stability(
    world_path: str | Path,
    expected_names: Collection[str],
    *,
    duration_sec: float = 2.0,
    timeout_sec: float = 45.0,
    pose_topic: str = DEFAULT_DYNAMIC_POSE_TOPIC,
    base_env: Mapping[str, str] | None = None,
) -> ObjectsStabilityResult:
    """Run headless Gazebo for `duration_sec` sim-time and record final object poses."""
    resolved = Path(world_path).resolve()
    if not resolved.is_file():
        raise FileNotFoundError(f"World file not found: {resolved}")

    target_set = set(expected_names)
    env = build_gazebo_env(resolved, base_env=base_env)
    env["IGN_PARTITION"] = f"harurobo_obj_{uuid.uuid4().hex[:10]}"

    latest_poses: dict[str, ObjectPose] = {}
    sim_time_reached = 0.0
    lock = threading.Lock()
    done_event = threading.Event()

    with tempfile.TemporaryFile(mode="w+", encoding="utf-8") as gz_log:
        gz_proc = subprocess.Popen(
            ["ign", "gazebo", "-s", "-r", "-v", "2", str(resolved)],
            stdout=gz_log,
            stderr=subprocess.STDOUT,
            text=True,
            env=env,
        )
        topic_proc = subprocess.Popen(
            ["stdbuf", "-oL", "ign", "topic", "-e", "-t", pose_topic],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            env=env,
        )

        def _reader() -> None:
            nonlocal sim_time_reached
            parser = PoseVStreamParser()
            assert topic_proc.stdout is not None
            for raw_line in topic_proc.stdout:
                frame = parser.feed_line(raw_line)
                if frame is None:
                    continue
                with lock:
                    if frame.sim_time > sim_time_reached:
                        sim_time_reached = frame.sim_time
                    for name, pose in frame.poses.items():
                        if name in target_set:
                            latest_poses[name] = pose
                    if sim_time_reached >= duration_sec and target_set.issubset(latest_poses.keys()):
                        done_event.set()
                        break

        reader_thread = threading.Thread(target=_reader, daemon=True)
        reader_thread.start()

        timed_out = False
        deadline = time.monotonic() + timeout_sec
        try:
            while not done_event.is_set():
                if gz_proc.poll() is not None:
                    break
                if time.monotonic() >= deadline:
                    timed_out = True
                    break
                time.sleep(0.05)
        finally:
            _terminate_process(topic_proc)
            _terminate_process(gz_proc)
            reader_thread.join(timeout=3.0)
            gz_log.seek(0)
            gazebo_output = gz_log.read()

    fatal_errors = tuple(find_fatal_log_errors(gazebo_output))
    with lock:
        captured = dict(latest_poses)
        reached = sim_time_reached

    result = ObjectsStabilityResult(
        final_poses=captured,
        sim_time_reached=reached,
        gazebo_output=gazebo_output,
        fatal_errors=fatal_errors,
        timed_out=timed_out,
    )
    from sim.eval.eval_metrics import compute_objects_stability_metrics, record_scenario_if_enabled

    record_scenario_if_enabled(
        "objects_stability",
        compute_objects_stability_metrics(
            result.final_poses,
            sim_time_reached=result.sim_time_reached,
            timed_out=result.timed_out,
            fatal_errors=result.fatal_errors,
        ),
    )
    return result
