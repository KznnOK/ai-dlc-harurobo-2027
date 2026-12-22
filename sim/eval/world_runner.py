"""Headless Gazebo Fortress (Ignition Gazebo 6) world verification runner."""

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import subprocess
from typing import Callable, Mapping, Sequence

DEFAULT_ERROR_PATTERNS: tuple[str, ...] = (
    "[Err]",
    "unable to find file",
    "failed to load",
    "segmentation fault",
    "aborted",
)


@dataclass(frozen=True)
class CommandResult:
    """Captured result from invoking an external Ignition CLI command."""

    command: tuple[str, ...]
    returncode: int
    stdout: str
    stderr: str
    timed_out: bool = False

    @property
    def combined_output(self) -> str:
        parts = [p for p in (self.stdout, self.stderr) if p]
        return "\n".join(parts)


def build_sdf_check_command(world_path: Path) -> list[str]:
    """Build the Ignition Fortress SDF validation command."""
    return ["ign", "sdf", "-k", str(world_path)]


def build_headless_sim_command(
    world_path: Path,
    iterations: int = 50,
    verbosity: int = 3,
) -> list[str]:
    """Build the headless Ignition Gazebo Fortress server command."""
    if iterations < 1:
        raise ValueError(f"iterations must be >= 1, got {iterations}")
    return [
        "ign",
        "gazebo",
        "-s",
        "-r",
        "--iterations",
        str(iterations),
        "-v",
        str(verbosity),
        str(world_path),
    ]


def _prepend_env_path(existing: str | None, directory: str) -> str:
    if not existing:
        return directory
    entries = [p for p in existing.split(os.pathsep) if p]
    if directory in entries:
        return existing
    return os.pathsep.join([directory, *entries])


def build_gazebo_env(
    world_path: Path,
    base_env: Mapping[str, str] | None = None,
) -> dict[str, str]:
    """Prepare environment variables so relative mesh URIs and local models resolve."""
    env = dict(os.environ if base_env is None else base_env)
    world_dir = world_path.resolve().parent
    search_dirs = [str(world_dir)]
    robot_dir = world_dir.parent / "robot"
    if robot_dir.is_dir():
        search_dirs.append(str(robot_dir))

    for var_name in ("IGN_GAZEBO_RESOURCE_PATH", "SDF_PATH", "GAZEBO_MODEL_PATH"):
        current = env.get(var_name)
        for directory in reversed(search_dirs):
            current = _prepend_env_path(current, directory)
        env[var_name] = current
    return env


def _run_command(
    command: Sequence[str],
    env: Mapping[str, str],
    timeout_sec: float,
    runner: Callable[..., subprocess.CompletedProcess[str]] = subprocess.run,
) -> CommandResult:
    try:
        completed = runner(
            list(command),
            capture_output=True,
            text=True,
            env=dict(env),
            timeout=timeout_sec,
            check=False,
        )
        return CommandResult(
            command=tuple(command),
            returncode=completed.returncode,
            stdout=completed.stdout or "",
            stderr=completed.stderr or "",
            timed_out=False,
        )
    except subprocess.TimeoutExpired as exc:
        stdout = (
            exc.stdout.decode("utf-8", errors="replace")
            if isinstance(exc.stdout, bytes)
            else (exc.stdout or "")
        )
        stderr = (
            exc.stderr.decode("utf-8", errors="replace")
            if isinstance(exc.stderr, bytes)
            else (exc.stderr or "")
        )
        return CommandResult(
            command=tuple(command),
            returncode=-1,
            stdout=stdout,
            stderr=stderr,
            timed_out=True,
        )


def validate_sdf(
    world_path: str | Path,
    timeout_sec: float = 30.0,
    runner: Callable[..., subprocess.CompletedProcess[str]] = subprocess.run,
) -> CommandResult:
    """Validate an SDF world file using `ign sdf -k`."""
    resolved = Path(world_path).resolve()
    if not resolved.is_file():
        raise FileNotFoundError(f"World file not found: {resolved}")
    command = build_sdf_check_command(resolved)
    env = build_gazebo_env(resolved)
    return _run_command(command, env=env, timeout_sec=timeout_sec, runner=runner)


def run_headless_sim(
    world_path: str | Path,
    iterations: int = 50,
    timeout_sec: float = 60.0,
    verbosity: int = 3,
    runner: Callable[..., subprocess.CompletedProcess[str]] = subprocess.run,
) -> CommandResult:
    """Run headless Ignition Gazebo Fortress for a fixed number of physics steps."""
    resolved = Path(world_path).resolve()
    if not resolved.is_file():
        raise FileNotFoundError(f"World file not found: {resolved}")
    command = build_headless_sim_command(
        resolved,
        iterations=iterations,
        verbosity=verbosity,
    )
    env = build_gazebo_env(resolved)
    return _run_command(command, env=env, timeout_sec=timeout_sec, runner=runner)


def find_fatal_log_errors(
    output: str,
    patterns: Sequence[str] = DEFAULT_ERROR_PATTERNS,
) -> list[str]:
    """Return log lines matching known Ignition Gazebo fatal or mesh-load errors."""
    matches: list[str] = []
    for line in output.splitlines():
        lowered = line.lower()
        for pattern in patterns:
            if pattern == "[Err]":
                if "[Err]" in line:
                    matches.append(line)
                    break
            elif pattern.lower() in lowered:
                matches.append(line)
                break
    return matches
