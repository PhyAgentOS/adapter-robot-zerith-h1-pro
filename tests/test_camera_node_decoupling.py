"""Tests for camera/control decoupling in Zerith H1 Pro adapter."""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from zerith_h1_pro import camera_driver as camera_driver_mod
from zerith_h1_pro import camera_main
from zerith_h1_pro import subprocess_node
from zerith_h1_pro.config import ZerithCameraStreamConfig, ZerithH1ProNodeConfig


class _FakeCameraClient:
    def __init__(self) -> None:
        self.color_frames: dict[str, tuple[np.ndarray, float | None] | None] = {}
        self.depth_frames: dict[str, tuple[np.ndarray, float | None] | None] = {}
        self.stopped = False

    def get_latest_frame(self, name: str):
        return self.color_frames.get(name)

    def get_latest_depth(self, name: str):
        return self.depth_frames.get(name)

    def stop(self) -> None:
        self.stopped = True


class _FakeDoraNode:
    def __init__(self, events: list[dict]) -> None:
        self._events = list(events)
        self.sent: list[tuple[str, object]] = []

    def __iter__(self):
        return iter(self._events)

    def send_output(self, output_id: str, payload: object) -> None:
        self.sent.append((output_id, payload))


def _sample_stream() -> ZerithCameraStreamConfig:
    return ZerithCameraStreamConfig(
        name="rs/cam_high",
        output_id="image/high",
        enable_color=True,
        enable_depth=True,
        depth_output_id="depth/high",
        image_format="raw",
        color_order="bgr",
        depth_format="raw_u16",
    )


def test_camera_driver_deduplicates_timestamps_and_consumes_once() -> None:
    stream = _sample_stream()
    driver = camera_driver_mod.ZerithH1ProCameraDriver(
        sdk_root="/tmp/sdk",
        camera_grpc_target="192.0.2.10:50051",
        cameras=[stream],
        image_fps=10,
        auto_connect=False,
    )
    client = _FakeCameraClient()
    frame1 = np.zeros((4, 6, 3), dtype=np.uint8)
    depth1 = np.ones((4, 6), dtype=np.uint16) * 500
    client.color_frames[stream.name] = (frame1, 100.0)
    client.depth_frames[stream.name] = (depth1, 200.0)
    driver._camera_client = client

    encode_calls: list[str] = []

    def _fake_color(frame, ts, cfg, cv2):
        encode_calls.append(f"color:{ts}")
        return f"color_payload_{ts}"

    def _fake_depth(depth, ts, cfg, cv2):
        encode_calls.append(f"depth:{ts}")
        return f"depth_payload_{ts}"

    with (
        patch.object(camera_driver_mod.camera_io, "build_color_payload", side_effect=_fake_color),
        patch.object(camera_driver_mod.camera_io, "build_depth_payload", side_effect=_fake_depth),
    ):
        driver._poll_once(cv2=None)
        assert encode_calls == ["color:100.0", "depth:200.0"]
        # Same timestamps should not re-encode.
        driver._poll_once(cv2=None)
        assert encode_calls == ["color:100.0", "depth:200.0"]

        # Peek preserves cached value; take consumes once.
        assert driver.get_latest_encoded_image("image/high") == "color_payload_100.0"
        assert driver.take_latest_encoded_image("image/high") == "color_payload_100.0"
        assert driver.take_latest_encoded_image("image/high") is None
        assert driver.take_latest_encoded_image("depth/high") == "depth_payload_200.0"
        assert driver.take_latest_encoded_image("depth/high") is None

        # New timestamp triggers fresh encode.
        client.color_frames[stream.name] = (frame1, 101.0)
        driver._poll_once(cv2=None)
        assert encode_calls == ["color:100.0", "depth:200.0", "color:101.0"]
        assert driver.take_latest_encoded_image("image/high") == "color_payload_101.0"


def test_camera_driver_start_async_connects_in_background_and_handles_failure() -> None:
    stream = _sample_stream()
    driver = camera_driver_mod.ZerithH1ProCameraDriver(
        sdk_root="/tmp/sdk",
        camera_grpc_target="192.0.2.10:50051",
        cameras=[stream],
        image_fps=10,
        auto_connect=False,
    )
    attempted = threading.Event()

    def _failing_connect(sdk_root: str, target: str):
        attempted.set()
        raise RuntimeError("camera offline")

    with patch.object(camera_driver_mod.camera_io, "connect_client", side_effect=_failing_connect):
        driver.start_async()
        assert attempted.wait(timeout=2.0)
        driver.disconnect()
        assert driver.take_latest_encoded_image("image/high") is None


def test_camera_main_registers_node_before_start_and_emits_fresh_only() -> None:
    stream = _sample_stream()
    order: list[str] = []

    class _RecordingSupervisor:
        def __init__(self, **kwargs) -> None:
            assert kwargs["stream_count"] == 1
            assert kwargs["required_outputs"] == ("image/high", "depth/high")
            self._batches = [
                {"image/high": "rgb_1", "depth/high": "depth_1"},
                {},
            ]

        def start(self) -> None:
            order.append("start")

        def poll_fresh_images(self):
            return self._batches.pop(0) if self._batches else {}

        def shutdown(self) -> None:
            order.append("shutdown")

    fake_node = _FakeDoraNode(
        [
            {"type": "INPUT", "id": "tick"},
            {"type": "INPUT", "id": "tick"},
            {"type": "INPUT", "id": "done"},
        ]
    )

    def _fake_node_ctor():
        order.append("Node()")
        return fake_node

    cfg = ZerithH1ProNodeConfig(robot_ip="192.0.2.10", cameras=[stream], image_fps=10)
    with (
        patch.object(camera_main, "load_config", return_value=cfg),
        patch.object(camera_main, "CameraWorkerSupervisor", _RecordingSupervisor),
        patch.dict("sys.modules", {"dora": SimpleNamespace(Node=_fake_node_ctor)}),
    ):
        rc = camera_main._run_node("zerith_h1_pro_camera.yaml")

    assert rc == 0
    assert order == ["Node()", "start", "shutdown"]
    assert fake_node.sent == [("image/high", "rgb_1"), ("depth/high", "depth_1")]


def test_camera_worker_supervisor_recovers_after_sigsegv_and_discards_stale() -> None:
    now = [100.0]
    spawned: list[SimpleNamespace] = []

    class _FakeConn:
        def __init__(self) -> None:
            self.items: list = []
            self.closed = False
            self.eof = False

        def poll(self, timeout: float = 0.0) -> bool:
            return bool(self.items) or self.eof

        def recv(self):
            if self.items:
                return self.items.pop(0)
            if self.eof:
                raise EOFError
            raise AssertionError("recv called when empty")

        def send(self, item) -> None:
            self.items.append(item)

        def close(self) -> None:
            self.closed = True

    class _FakeProcess:
        def __init__(self, *, target, args, name) -> None:
            self.target = target
            self.args = args
            self.name = name
            self.exitcode = None
            self._alive = False
            spawned.append(self)

        def start(self) -> None:
            self._alive = True

        def join(self, timeout=None) -> None:
            self._alive = False

        def is_alive(self) -> bool:
            return self._alive

        def terminate(self) -> None:
            self._alive = False

    class _FakeCtx:
        def __init__(self) -> None:
            self.recv_conns: list[_FakeConn] = []
            self.send_conns: list[_FakeConn] = []

        def Event(self):
            return threading.Event()

        def Pipe(self, duplex: bool = False):
            assert duplex is False
            recv_conn = _FakeConn()
            send_conn = _FakeConn()
            self.recv_conns.append(recv_conn)
            self.send_conns.append(send_conn)
            return recv_conn, send_conn

        def Process(self, *, target, args, name):
            return _FakeProcess(target=target, args=args, name=name)

    ctx = _FakeCtx()
    sup = camera_main.CameraWorkerSupervisor(
        config_path="zerith_h1_pro_camera.yaml",
        stream_count=3,
        ctx=ctx,
        initial_restart_delay_s=1.0,
        max_restart_delay_s=4.0,
        clock=lambda: now[0],
    )
    sup.start()
    assert len(spawned) == 1
    # Parent must immediately close write end so child SIGSEGV delivers EOF.
    assert ctx.send_conns[0].closed is True

    # Deliver one normal frame batch.
    ctx.recv_conns[0].items.append(("image", "image/high", "frame_1"))
    assert sup.poll_fresh_images() == {"image/high": "frame_1"}
    assert sup.poll_fresh_images() == {}

    # Simulate native WebRTC SIGSEGV (exitcode = -11) with a stale queued frame.
    ctx.recv_conns[0].items.append(("image", "image/high", "stale_before_crash"))
    spawned[0].exitcode = -11
    spawned[0]._alive = False
    assert sup.poll_fresh_images() == {}
    assert sup.restart_count == 1
    assert ctx.recv_conns[0].closed is True
    assert len(spawned) == 1

    # Before backoff elapses, do not respawn yet.
    now[0] += 0.5
    assert sup.poll_fresh_images() == {}
    assert len(spawned) == 1

    # After 1.0 s backoff, supervisor automatically respawns the worker.
    now[0] += 0.6
    assert sup.poll_fresh_images() == {}
    assert len(spawned) == 2
    assert ctx.send_conns[1].closed is True

    # Recovered worker delivers fresh frames and resets backoff.
    ctx.recv_conns[1].items.append(("image", "image/high", "frame_recovered"))
    assert sup.poll_fresh_images() == {"image/high": "frame_recovered"}

    # Pipe EOF mid-frame also triggers immediate crash recovery without blocking.
    ctx.recv_conns[1].eof = True
    assert sup.poll_fresh_images() == {}
    assert sup.restart_count == 2

    # Clean shutdown tears down worker.
    sup.shutdown()
    assert sup.poll_fresh_images() == {}


def test_camera_worker_supervisor_restarts_on_stale_webrtc_stream() -> None:
    now = [100.0]
    spawned: list[Any] = []

    class _FakeConn:
        def __init__(self) -> None:
            self.items: list = []
            self.closed = False

        def poll(self, timeout: float = 0.0) -> bool:
            return bool(self.items)

        def recv(self):
            return self.items.pop(0)

        def close(self) -> None:
            self.closed = True

    class _HungProcess:
        def __init__(self, *, target, args, name) -> None:
            self.exitcode = None
            self._alive = False
            self.terminated = False
            self.killed = False
            spawned.append(self)

        def start(self) -> None:
            self._alive = True

        def join(self, timeout=None) -> None:
            if self.killed:
                self._alive = False
                self.exitcode = -9

        def is_alive(self) -> bool:
            return self._alive

        def terminate(self) -> None:
            self.terminated = True

        def kill(self) -> None:
            self.killed = True
            self._alive = False
            self.exitcode = -9

    class _FakeCtx:
        def __init__(self) -> None:
            self.recv_conns: list[_FakeConn] = []

        def Event(self):
            return threading.Event()

        def Pipe(self, duplex: bool = False):
            r, s = _FakeConn(), _FakeConn()
            self.recv_conns.append(r)
            return r, s

        def Process(self, *, target, args, name):
            return _HungProcess(target=target, args=args, name=name)

    ctx = _FakeCtx()
    sup = camera_main.CameraWorkerSupervisor(
        config_path="zerith_h1_pro_camera.yaml",
        stream_count=3,
        ctx=ctx,
        initial_restart_delay_s=1.0,
        max_restart_delay_s=4.0,
        stale_stream_timeout_s=6.0,
        clock=lambda: now[0],
    )
    sup.start()
    ctx.recv_conns[0].items.append(("image", "image/high", "frame_0"))
    assert sup.poll_fresh_images() == {"image/high": "frame_0"}

    # Advance 5.0 s without frames: below stale timeout, still alive.
    now[0] += 5.0
    assert sup.poll_fresh_images() == {}
    assert sup.restart_count == 0

    # Advance past 6.0 s stale timeout (simulating silent WebRTC ICE close): watchdog terminates & kills hung worker.
    now[0] += 2.0
    assert sup.poll_fresh_images() == {}
    assert sup.restart_count == 1
    assert spawned[0].terminated is True
    assert spawned[0].killed is True

    # After 1.0 s backoff, fresh worker respawns and delivers frames.
    now[0] += 1.1
    assert sup.poll_fresh_images() == {}
    assert len(spawned) == 2
    ctx.recv_conns[1].items.append(("image", "image/high", "frame_recovered"))
    assert sup.poll_fresh_images() == {"image/high": "frame_recovered"}
    sup.shutdown()


def test_camera_worker_supervisor_restarts_when_one_required_output_stalls(caplog) -> None:
    now = [100.0]
    spawned: list[Any] = []

    class _FakeConn:
        def __init__(self) -> None:
            self.items: list = []
            self.closed = False

        def poll(self, timeout: float = 0.0) -> bool:
            return bool(self.items)

        def recv(self):
            return self.items.pop(0)

        def close(self) -> None:
            self.closed = True

    class _HungProcess:
        def __init__(self, *, target, args, name) -> None:
            self.exitcode = None
            self._alive = False
            self.terminated = False
            self.killed = False
            spawned.append(self)

        def start(self) -> None:
            self._alive = True

        def join(self, timeout=None) -> None:
            if self.killed:
                self._alive = False
                self.exitcode = -9

        def is_alive(self) -> bool:
            return self._alive

        def terminate(self) -> None:
            self.terminated = True

        def kill(self) -> None:
            self.killed = True
            self._alive = False
            self.exitcode = -9

    class _FakeCtx:
        def __init__(self) -> None:
            self.recv_conns: list[_FakeConn] = []

        def Event(self):
            return threading.Event()

        def Pipe(self, duplex: bool = False):
            r, s = _FakeConn(), _FakeConn()
            self.recv_conns.append(r)
            return r, s

        def Process(self, *, target, args, name):
            return _HungProcess(target=target, args=args, name=name)

    ctx = _FakeCtx()
    sup = camera_main.CameraWorkerSupervisor(
        config_path="zerith_h1_pro_camera.yaml",
        stream_count=1,
        required_outputs=("image/high", "depth/high"),
        ctx=ctx,
        initial_restart_delay_s=1.0,
        max_restart_delay_s=4.0,
        stale_stream_timeout_s=6.0,
        clock=lambda: now[0],
    )
    sup.start()
    ctx.recv_conns[0].items.append(
        ("images", {"image/high": "rgb_0", "depth/high": "depth_0"})
    )
    assert sup.poll_fresh_images() == {"image/high": "rgb_0", "depth/high": "depth_0"}

    # Depth stalls while RGB keeps arriving every second. Up to 6.0 s no restart yet.
    for step in range(1, 7):
        now[0] += 1.0
        ctx.recv_conns[0].items.append(("images", {"image/high": f"rgb_{step}"}))
        assert sup.poll_fresh_images() == {"image/high": f"rgb_{step}"}
        assert sup.restart_count == 0

    # At 7.0 s without depth (> 6.0 s timeout), supervisor reports depth/high and restarts.
    with caplog.at_level("WARNING"):
        now[0] += 1.0
        ctx.recv_conns[0].items.append(("images", {"image/high": "rgb_7"}))
        assert sup.poll_fresh_images() == {}
    assert sup.restart_count == 1
    assert spawned[0].terminated is True
    assert spawned[0].killed is True
    assert "depth/high" in caplog.text

    # Respawn after initial 1.0 s backoff.
    now[0] += 1.1
    assert sup.poll_fresh_images() == {}
    assert len(spawned) == 2

    # If the restarted worker only produces RGB and never produces depth, backoff
    # must not falsely reset before depth recovers.
    for step in range(1, 7):
        now[0] += 1.0
        ctx.recv_conns[1].items.append(("images", {"image/high": f"rgb_r2_{step}"}))
        assert sup.poll_fresh_images() == {"image/high": f"rgb_r2_{step}"}
    now[0] += 1.0
    ctx.recv_conns[1].items.append(("images", {"image/high": "rgb_r2_7"}))
    assert sup.poll_fresh_images() == {}
    assert sup.restart_count == 2

    # Second restart waits doubled backoff (2.0 s), not 1.0 s.
    now[0] += 1.1
    assert sup.poll_fresh_images() == {}
    assert len(spawned) == 2
    now[0] += 1.0
    assert sup.poll_fresh_images() == {}
    assert len(spawned) == 3

    # Once both required streams arrive again, frames emit and backoff resets.
    ctx.recv_conns[2].items.append(
        ("images", {"image/high": "rgb_ok", "depth/high": "depth_ok"})
    )
    assert sup.poll_fresh_images() == {
        "image/high": "rgb_ok",
        "depth/high": "depth_ok",
    }
    assert sup._restart_delay_s == pytest.approx(1.0)
    sup.shutdown()


def test_subprocess_node_control_only_skips_camera_worker_and_tick_only_drains_camera() -> None:
    spawned_names: list[str] = []

    class _FakeQueue:
        def __init__(self, maxsize: int = 0) -> None:
            self.maxsize = maxsize
            self.items: list = []
            self.get_calls = 0

        def get_nowait(self):
            self.get_calls += 1
            if not self.items:
                raise subprocess_node.queue.Empty
            return self.items.pop(0)

        def put_nowait(self, item) -> None:
            self.items.append(item)

        def put(self, item, timeout=None) -> None:
            self.items.append(item)

    class _FakeProcess:
        def __init__(self, *, target, args, name) -> None:
            self.target = target
            self.args = args
            self.name = name
            self.exitcode = None
            self._alive = False
            spawned_names.append(name)

        def start(self) -> None:
            self._alive = True

        def join(self, timeout=None) -> None:
            self._alive = False
            self.exitcode = 0

        def is_alive(self) -> bool:
            return self._alive

        def terminate(self) -> None:
            self._alive = False

    class _FakeCtx:
        def __init__(self) -> None:
            self.queues: list[_FakeQueue] = []

        def Event(self):
            return threading.Event()

        def Lock(self):
            return threading.Lock()

        def Queue(self, maxsize: int = 0):
            q = _FakeQueue(maxsize=maxsize)
            self.queues.append(q)
            return q

        def Process(self, *, target, args, name):
            return _FakeProcess(target=target, args=args, name=name)

    # 1. Control-only config (cameras=[]): no camera worker spawned, no camera queue created.
    ctx_ctrl = _FakeCtx()
    cfg_ctrl = ZerithH1ProNodeConfig(robot_ip="192.0.2.10", cameras=[], joint_fps=50)
    node_ctrl = _FakeDoraNode([{"type": "INPUT", "id": "done"}])
    with (
        patch.object(subprocess_node, "load_config", return_value=cfg_ctrl),
        patch.object(subprocess_node.mp, "get_context", return_value=ctx_ctrl),
        patch.dict("sys.modules", {"dora": SimpleNamespace(Node=lambda: node_ctrl)}),
    ):
        rc = subprocess_node.run_subprocess_dora_node("zerith_h1_pro.yaml")
    assert rc == 0
    assert spawned_names == ["ZerithH1ProRobotWorker"]
    # Only command_queue, locomotion_queue, robot_output_queue (3 queues; no camera_output_queue).
    assert len(ctx_ctrl.queues) == 3

    # 2. Combined config (legacy): camera_output_queue is NOT drained on command events, only on tick.
    spawned_names.clear()
    ctx_both = _FakeCtx()
    cfg_both = ZerithH1ProNodeConfig(
        robot_ip="192.0.2.10",
        cameras=[_sample_stream()],
        joint_fps=50,
    )
    cmd_arrow = SimpleNamespace(to_pylist=lambda: [{"name": ["right_arm_1"], "position": [0.1]}])
    node_both = _FakeDoraNode(
        [
            {"type": "INPUT", "id": "command", "value": cmd_arrow},
            {"type": "INPUT", "id": "command", "value": cmd_arrow},
            {"type": "INPUT", "id": "tick"},
            {"type": "INPUT", "id": "done"},
        ]
    )
    with (
        patch.object(subprocess_node, "load_config", return_value=cfg_both),
        patch.object(subprocess_node.mp, "get_context", return_value=ctx_both),
        patch.object(
            subprocess_node,
            "joint_command_arrow_to_payload",
            return_value={"name": ["right_arm_1"], "position": [0.1]},
        ),
        patch.dict("sys.modules", {"dora": SimpleNamespace(Node=lambda: node_both)}),
    ):
        rc = subprocess_node.run_subprocess_dora_node("zerith_h1_pro.yaml")
    assert rc == 0
    assert spawned_names == ["ZerithH1ProRobotWorker", "ZerithH1ProCameraWorker"]
    camera_queue = ctx_both.queues[3]
    # Drained exactly once (on the single tick event), never on the two command events.
    assert camera_queue.get_calls == 1
