#!/usr/bin/env python3
"""Zerith H1 Pro camera-only Dora node with subprocess SIGSEGV auto-recovery."""

from __future__ import annotations

import multiprocessing as mp
import sys
import time
from collections.abc import Collection, Sequence
from pathlib import Path
from typing import Any

import typer
from forge_common import get_logger

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    __package__ = "zerith_h1_pro"

from .config import load_config
from .workers import camera_worker_main

logger = get_logger(__name__)

_INITIAL_RESTART_DELAY_S = 1.0
_MAX_RESTART_DELAY_S = 5.0
_WORKER_SHUTDOWN_TIMEOUT_S = 3.0

app = typer.Typer(
    name="robot_zerith_h1_pro_camera",
    help="Zerith H1 Pro camera-only Dora node.",
    no_args_is_help=False,
)


def required_camera_outputs(cameras: Sequence[Any]) -> tuple[str, ...]:
    """Return every enabled color/depth output_id expected from the camera worker."""
    outputs: list[str] = []
    for camera in cameras:
        if getattr(camera, "enable_color", False):
            output_id = getattr(camera, "output_id", None)
            if output_id:
                outputs.append(str(output_id))
        if getattr(camera, "enable_depth", False):
            depth_output_id = getattr(camera, "depth_output_id", None)
            if depth_output_id:
                outputs.append(str(depth_output_id))
    return tuple(dict.fromkeys(outputs))


class CameraWorkerSupervisor:
    """Supervise ``camera_worker_main`` in a spawned subprocess with auto-restart.

    Uses a unidirectional ``Pipe(duplex=False)`` whose write end is closed in the
    parent immediately after ``process.start()``. That guarantees a native ``SIGSEGV``
    mid-frame in vendor ``camera_client`` / ``libdatachannel`` immediately delivers
    ``EOFError`` to the parent instead of deadlocking on an open ``mp.Queue`` writer
    FD, allowing stale frames to be discarded and the worker respawned in ~1-2 s.
    """

    def __init__(
        self,
        *,
        config_path: str | None,
        stream_count: int,
        required_outputs: Collection[str] | None = None,
        ctx: Any | None = None,
        initial_restart_delay_s: float = _INITIAL_RESTART_DELAY_S,
        max_restart_delay_s: float = _MAX_RESTART_DELAY_S,
        stale_stream_timeout_s: float = 6.0,
        clock: Any = time.monotonic,
    ) -> None:
        self._config_path = config_path
        self._ctx = ctx if ctx is not None else mp.get_context("spawn")
        self._required_outputs: tuple[str, ...] = tuple(
            dict.fromkeys(str(output_id) for output_id in (required_outputs or ()) if output_id)
        )
        self._stream_count = max(1, int(stream_count), len(self._required_outputs))
        self._max_drain_per_tick = max(8, self._stream_count * 4)
        self._initial_restart_delay_s = max(float(initial_restart_delay_s), 0.05)
        self._max_restart_delay_s = max(
            float(max_restart_delay_s), self._initial_restart_delay_s
        )
        self._stale_stream_timeout_s = max(float(stale_stream_timeout_s), 1.0)
        self._clock = clock

        self._recv_conn: Any = None
        self._stop_event: Any = None
        self._process: Any = None
        self._latest_images: dict[str, Any] = {}
        self._restart_delay_s = self._initial_restart_delay_s
        self._next_restart_at: float | None = None
        self._last_frame_at: float | None = None
        self._last_frame_at_by_output: dict[str, float] = {}
        self._seen_outputs_since_spawn: set[str] = set()
        self._restart_count = 0
        self._closed = False

    @property
    def restart_count(self) -> int:
        return self._restart_count

    def start(self) -> None:
        """Spawn the initial camera worker process."""
        if self._closed:
            return
        self._spawn_worker()

    def _spawn_worker(self) -> None:
        self._stop_event = self._ctx.Event()
        recv_conn, send_conn = self._ctx.Pipe(duplex=False)
        self._recv_conn = recv_conn
        self._process = self._ctx.Process(
            target=camera_worker_main,
            args=(self._config_path, send_conn, self._stop_event),
            name="ZerithH1ProCameraWorker",
        )
        self._process.start()
        # Close write end in parent so only the child holds it; child SIGSEGV
        # immediately yields EOF instead of hanging anon_pipe_read.
        try:
            send_conn.close()
        except Exception:
            pass
        self._next_restart_at = None
        spawn_time = float(self._clock())
        self._last_frame_at = spawn_time
        self._last_frame_at_by_output = {
            output_id: spawn_time for output_id in self._required_outputs
        }
        self._seen_outputs_since_spawn.clear()

    def _cleanup_worker(self) -> None:
        if self._stop_event is not None:
            try:
                self._stop_event.set()
            except Exception:
                pass
        if self._recv_conn is not None:
            try:
                self._recv_conn.close()
            except Exception:
                pass
            self._recv_conn = None
        proc = self._process
        if proc is not None:
            try:
                if proc.is_alive():
                    proc.join(timeout=_WORKER_SHUTDOWN_TIMEOUT_S)
                if proc.is_alive():
                    proc.terminate()
                    proc.join(timeout=1.0)
                if proc.is_alive():
                    proc.kill()
                    proc.join(timeout=0.5)
                else:
                    proc.join(timeout=0.1)
            except Exception:
                logger.exception("清理 Zerith camera worker 失败。")
        self._process = None
        self._stop_event = None

    def _handle_worker_crash(self, reason: str) -> None:
        discarded = len(self._latest_images)
        self._latest_images.clear()
        self._cleanup_worker()
        if self._closed:
            return
        delay = self._restart_delay_s
        self._next_restart_at = float(self._clock()) + delay
        self._restart_delay_s = min(delay * 2.0, self._max_restart_delay_s)
        self._restart_count += 1
        logger.warning(
            "camera worker 异常退出 (%s)；已丢弃 %d 帧缓存，将在 %.1f 秒后自动重启 (第 %d 次)。",
            reason,
            discarded,
            delay,
            self._restart_count,
        )

    def poll_fresh_images(self) -> dict[str, Any]:
        """Drain fresh frames and respawn the camera worker if it died."""
        if self._closed:
            return {}

        now = float(self._clock())
        if self._process is None:
            if self._next_restart_at is not None and now >= self._next_restart_at:
                logger.info("正在重启 Zerith camera worker (第 %d 次)...", self._restart_count)
                self._spawn_worker()
            return {}

        # Always check liveness (reaps defunct child via waitpid) BEFORE reading pipe.
        if not self._process.is_alive():
            self._handle_worker_crash(f"exitcode={getattr(self._process, 'exitcode', None)}")
            return {}

        saw_error = False
        saw_eof = False
        error_text = ""
        drained = 0
        while (
            self._recv_conn is not None
            and drained < self._max_drain_per_tick
        ):
            try:
                if not self._recv_conn.poll(0.0):
                    break
                message = self._recv_conn.recv()
            except (EOFError, BrokenPipeError, OSError):
                saw_eof = True
                break
            drained += 1
            kind = message[0]
            if kind == "images":
                _, batch = message
                if isinstance(batch, dict) and batch:
                    self._latest_images.update(batch)
                    self._last_frame_at = now
                    for output_id in batch:
                        self._last_frame_at_by_output[output_id] = now
                        self._seen_outputs_since_spawn.add(output_id)
                    if (
                        not self._required_outputs
                        or set(self._required_outputs)
                        <= self._seen_outputs_since_spawn
                    ):
                        self._restart_delay_s = self._initial_restart_delay_s
            elif kind == "image":
                _, output_id, payload = message
                self._latest_images[output_id] = payload
                self._last_frame_at = now
                self._last_frame_at_by_output[output_id] = now
                self._seen_outputs_since_spawn.add(output_id)
                if (
                    not self._required_outputs
                    or set(self._required_outputs)
                    <= self._seen_outputs_since_spawn
                ):
                    self._restart_delay_s = self._initial_restart_delay_s
            elif kind == "error":
                _, _, error_text = message
                saw_error = True

        if saw_eof or saw_error or not self._process.is_alive():
            exitcode = getattr(self._process, "exitcode", None)
            if exitcode is not None:
                reason = f"exitcode={exitcode}"
            elif saw_eof:
                reason = "pipe EOF"
            else:
                tail = error_text.strip().splitlines()[-1] if error_text.strip() else "unknown"
                reason = f"worker error: {tail}"
            self._handle_worker_crash(reason)
            return {}

        if self._required_outputs:
            stale_outputs = [
                (output_id, now - self._last_frame_at_by_output[output_id])
                for output_id in self._required_outputs
                if (now - self._last_frame_at_by_output[output_id])
                > self._stale_stream_timeout_s
            ]
            if stale_outputs:
                stale_detail = ", ".join(
                    f"{output_id}={age:.1f}s" for output_id, age in stale_outputs
                )
                self._handle_worker_crash(
                    f"stale stream timeout ({stale_detail})"
                )
                return {}
        elif (
            self._last_frame_at is not None
            and (now - self._last_frame_at) > self._stale_stream_timeout_s
        ):
            self._handle_worker_crash(
                f"stale stream timeout ({now - self._last_frame_at:.1f}s without frames)"
            )
            return {}

        if not self._latest_images:
            return {}
        emitted = dict(self._latest_images)
        self._latest_images.clear()
        return emitted

    def shutdown(self) -> None:
        self._closed = True
        self._latest_images.clear()
        self._cleanup_worker()


def _run_camera_event_loop(
    node: object,
    supervisor: CameraWorkerSupervisor,
) -> int:
    """Serve fresh camera outputs on ``tick`` and supervise child recovery."""
    for event in node:  # type: ignore[attr-defined]
        match event.get("type"):
            case "INPUT":
                input_id = event.get("id")
                if input_id == "done":
                    logger.info("收到 done，退出 Zerith camera 节点。")
                    break
                if input_id != "tick":
                    continue
                for output_id, payload in supervisor.poll_fresh_images().items():
                    node.send_output(output_id, payload)  # type: ignore[attr-defined]
            case "STOP":
                break
            case "ERROR":
                logger.error("camera node received ERROR: %s", event.get("error"))
                return 1
            case _:
                pass
    return 0


def _run_node(config_path: str | None) -> int:
    from dora import Node

    config = load_config(config_path=config_path)
    cameras = list(config.cameras or [])
    if not cameras:
        raise ValueError("cameras 不能为空")

    supervisor = CameraWorkerSupervisor(
        config_path=config_path,
        stream_count=len(cameras),
        required_outputs=required_camera_outputs(cameras),
    )
    # Register with Dora before spawning the camera worker so gRPC/WebRTC
    # handshake can never stall the dataflow startup barrier.
    node = Node()
    supervisor.start()

    try:
        return _run_camera_event_loop(node, supervisor)
    finally:
        supervisor.shutdown()


@app.callback(invoke_without_command=True)
def _main(
    ctx: typer.Context,
    config: str | None = typer.Option(None, "--config", help="YAML 配置文件路径"),
) -> None:
    if ctx.invoked_subcommand is not None:
        return
    sys.exit(_run_node(config_path=config))


@app.command()
def run(
    config: str | None = typer.Option(None, "--config", help="YAML 配置文件路径"),
) -> None:
    sys.exit(_run_node(config_path=config))


def main() -> None:
    app()


if __name__ == "__main__":
    main()
