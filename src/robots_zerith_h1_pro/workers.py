"""Spawn-safe Zerith robot and camera worker entry points."""

from __future__ import annotations

import logging
import math
import queue
import time
import traceback
from collections.abc import Callable, Iterable
from contextlib import nullcontext
from typing import Any

from .actuators import WHEEL_ACTUATORS, validate_joint_command
from .config import load_config
from .ipc import (
    CommandMessageValidationError,
    command_payload_to_joint_command,
    command_payload_without_wheels,
    joint_state_payload,
    locomotion_payload_to_command,
    put_latest,
)

logger = logging.getLogger(__name__)

# Optional JointCommand fields and their SDK defaults when the driver omits them.
_JOINT_COMMAND_FIELDS = ("position", "velocity", "effort", "kp", "kd")
_FIELD_DEFAULTS: dict[str, float] = {
    "velocity": 0.0,
    "effort": 0.0,
    "kp": -1.0,
    "kd": -1.0,
}


def _extract_finite_fields(
    payload: dict[str, Any],
) -> tuple[list[str], dict[str, list[float]]]:
    """Validate field alignment and finiteness for a JointCommand payload."""
    names = list(payload.get("name", []) or [])
    if not names:
        return [], {}

    field_values: dict[str, list[float]] = {}
    for field in _JOINT_COMMAND_FIELDS:
        raw_values = list(payload.get(field, []) or [])
        if not raw_values:
            continue
        if len(raw_values) != len(names):
            raise CommandMessageValidationError(
                f"JointCommand field {field!r} length {len(raw_values)} "
                f"does not match name length {len(names)}"
            )
        converted: list[float] = []
        for raw_value in raw_values:
            try:
                value = float(raw_value)
            except (TypeError, ValueError) as exc:
                raise CommandMessageValidationError(
                    f"JointCommand field {field!r} contains non-numeric value: {exc}"
                ) from exc
            if not math.isfinite(value):
                raise CommandMessageValidationError(
                    f"JointCommand field {field!r} must contain only finite values"
                )
            converted.append(value)
        field_values[field] = converted

    return names, field_values


class ActuatorCommandBuffer:
    """Coalesce sparse non-wheel position commands with deadband and keepalive.

    Multiple independent controllers (arms, head, torso, grippers) publish sparse
    ``JointCommand`` payloads at high rate. Merging them by actuator name prevents
    starvation while filtering redundant writes with a deadband and keepalive.
    Wheel commands bypass this buffer and go directly to ``driver.set_command``.
    """

    def __init__(
        self,
        *,
        position_deadband: float = 1e-5,
        keepalive_seconds: float = 0.20,
    ) -> None:
        if not math.isfinite(position_deadband) or position_deadband < 0.0:
            raise ValueError("position_deadband must be finite and non-negative")
        if not math.isfinite(keepalive_seconds) or keepalive_seconds < 0.0:
            raise ValueError("keepalive_seconds must be finite and non-negative")
        self.position_deadband = float(position_deadband)
        self.keepalive_seconds = float(keepalive_seconds)
        self.shadow: dict[str, dict[str, float]] = {}
        self._last_sent: dict[str, dict[str, float]] = {}
        self._last_sent_at: dict[str, float] = {}

    def merge_payload(self, payload: dict[str, Any]) -> set[str]:
        """Merge one non-wheel command payload into the shadow table."""
        names, field_values = _extract_finite_fields(payload)
        if not names:
            return set()

        touched: set[str] = set()
        for index, name in enumerate(names):
            if name in WHEEL_ACTUATORS:
                raise ValueError(
                    f"wheel actuator {name!r} must bypass ActuatorCommandBuffer"
                )
            entry = {field: values[index] for field, values in field_values.items()}
            if "position" not in entry:
                continue
            self.shadow[name] = entry
            touched.add(name)
        return touched

    def record_direct_write(self, payload: dict[str, Any], now: float) -> None:
        """Sync non-wheel entries written directly by a combined wheel command."""
        names, field_values = _extract_finite_fields(payload)
        for index, name in enumerate(names):
            if name in WHEEL_ACTUATORS:
                continue
            entry = {field: values[index] for field, values in field_values.items()}
            if "position" not in entry:
                continue
            self.shadow[name] = dict(entry)
            self._last_sent[name] = entry
            self._last_sent_at[name] = now

    def discard_rejected(self, names: Iterable[str]) -> None:
        """Revert rejected actuators to their last accepted state or drop them."""
        for name in names:
            previous = self._last_sent.get(name)
            if previous is not None:
                self.shadow[name] = dict(previous)
            else:
                self.shadow.pop(name, None)

    def select_due(self, now: float) -> list[str]:
        """Return the buffered non-wheel actuators that must be written now."""
        due: list[str] = []
        for name, entry in self.shadow.items():
            previous_at = self._last_sent_at.get(name)
            if previous_at is None:
                due.append(name)
                continue

            previous_entry = self._last_sent.get(name, {})
            position = entry.get("position")
            previous_position = previous_entry.get("position")
            position_changed = (
                position is not None
                and previous_position is not None
                and abs(position - previous_position) > self.position_deadband
            )
            override_changed = any(
                entry.get(field, _FIELD_DEFAULTS[field])
                != previous_entry.get(field, _FIELD_DEFAULTS[field])
                for field in ("velocity", "effort", "kp", "kd")
            )
            keepalive_due = now - previous_at >= self.keepalive_seconds - 1e-12
            if position_changed or override_changed or keepalive_due:
                due.append(name)
        return due

    def build_command_payload(self, due_names: list[str]) -> dict[str, Any] | None:
        """Build one merged payload containing only the due actuators."""
        if not due_names:
            return None

        names: list[str] = []
        positions: list[float] = []
        for name in due_names:
            position = self.shadow.get(name, {}).get("position")
            if position is None:
                continue
            names.append(name)
            positions.append(float(position))

        if not names:
            return None

        payload: dict[str, Any] = {"name": names, "position": positions}
        for field in ("velocity", "effort", "kp", "kd"):
            if not any(field in self.shadow.get(name, {}) for name in names):
                payload[field] = []
                continue
            payload[field] = [
                float(self.shadow.get(name, {}).get(field, _FIELD_DEFAULTS[field]))
                for name in names
            ]
        return payload

    def mark_sent(self, names: list[str], now: float) -> None:
        """Record the effective command that the SDK accepted for this cycle."""
        for name in names:
            self._last_sent[name] = dict(self.shadow.get(name, {}))
            self._last_sent_at[name] = now


def arbitrate_joint_payload(
    payload: dict[str, Any],
    *,
    now: float,
    locomotion_owner_until: float,
    command_timeout: float,
) -> dict[str, Any]:
    try:
        names = set(payload.get("name", []) or [])
        if not names & WHEEL_ACTUATORS:
            return payload
        received_at = float(payload.get("received_at", now))
        direct_wheel_stale = (
            not math.isfinite(received_at)
            or received_at > now
            or now - received_at > command_timeout
        )
        if now <= locomotion_owner_until or direct_wheel_stale:
            return command_payload_without_wheels(payload)
        return payload
    except Exception as exc:
        raise CommandMessageValidationError(
            f"invalid joint command arbitration payload: {exc}"
        ) from exc


def dispatch_joint_payload(
    driver: Any,
    payload: dict[str, Any],
    *,
    validation_error_type: type[Exception],
) -> bool:
    """Reject malformed joint input without swallowing SDK/control failures."""
    try:
        command = command_payload_to_joint_command(payload)
    except CommandMessageValidationError as exc:
        driver.stop_locomotion()
        logger.warning("拒绝格式错误的 joint command: %s", exc)
        return False

    try:
        driver.set_command(command)
    except validation_error_type as exc:
        logger.warning("拒绝不安全的 joint command: %s", exc)
        return False
    return True


def dispatch_locomotion_payload(
    driver: Any,
    payload: dict[str, Any],
    *,
    validation_error_type: type[Exception],
) -> float | None:
    """Apply one locomotion message; malformed input is stopped and rejected."""
    try:
        try:
            received_at = float(payload.get("received_at", time.monotonic()))
        except Exception as exc:
            raise CommandMessageValidationError(
                f"invalid locomotion received_at: {exc}"
            ) from exc
        command = locomotion_payload_to_command(payload)
    except CommandMessageValidationError as exc:
        driver.stop_locomotion()
        logger.warning("拒绝格式错误的 locomotion command: %s", exc)
        return None

    try:
        driver.set_locomotion_command(command, received_at=received_at)
    except validation_error_type as exc:
        logger.warning("拒绝不安全的 locomotion command: %s", exc)
        return None
    return received_at


def process_command_queue(
    driver: Any,
    command_queue: Any,
    command_buffer: ActuatorCommandBuffer,
    *,
    locomotion_owner_until: float,
    command_timeout: float,
    validation_error_type: type[Exception],
    apply_commands: bool = True,
    clock: Callable[[], float] = time.monotonic,
    drain_seconds: float = math.inf,
    stop_event: Any | None = None,
    locomotion_gate: Any | None = None,
) -> bool:
    """Drain ``command_queue`` once and dispatch wheel + buffered position commands.

    Any command naming a wheel actuator bypasses ``command_buffer`` and goes
    straight to ``driver.set_command`` in arrival order using a fresh monotonic
    timestamp per dequeued item so wheel stop semantics, timeout checks, and
    combined-command validation match direct driver calls. Pure non-wheel
    commands are validated per incoming message before coalescing in
    ``command_buffer`` so one invalid controller frame never discards valid
    updates from another controller in the same cycle. Every command dispatch is
    serialized with ``locomotion_gate`` and rechecks ``stop_event`` inside the
    lock so parent shutdown never races with queued motion writes.
    """
    gate = locomotion_gate if locomotion_gate is not None else nullcontext()
    stop_requested = False
    # A busy joint producer must yield to state publication and the locomotion queue.
    deadline = clock() + drain_seconds
    while clock() < deadline:
        if stop_event is not None and stop_event.is_set():
            return False

        try:
            item = command_queue.get_nowait()
        except queue.Empty:
            break

        try:
            kind, payload = item
        except (TypeError, ValueError):
            logger.warning("丢弃格式错误的 command_queue 消息: %r", item)
            continue

        if kind == "stop":
            stop_requested = True
            break
        if kind != "command" or not apply_commands:
            continue

        item_now = float(clock())
        try:
            payload = arbitrate_joint_payload(
                payload,
                now=item_now,
                locomotion_owner_until=locomotion_owner_until,
                command_timeout=command_timeout,
            )
        except CommandMessageValidationError as exc:
            driver.stop_locomotion()
            logger.warning("拒绝格式错误的 joint arbitration payload: %s", exc)
            continue

        names = list(payload.get("name", []) or [])
        if not names:
            continue

        if WHEEL_ACTUATORS & set(names):
            with gate:
                if stop_event is not None and stop_event.is_set():
                    return False
                applied = dispatch_joint_payload(
                    driver,
                    payload,
                    validation_error_type=validation_error_type,
                )
            if stop_event is not None and stop_event.is_set():
                return False
            if applied:
                command_buffer.record_direct_write(payload, float(clock()))
            continue

        try:
            command = command_payload_to_joint_command(payload)
        except CommandMessageValidationError as exc:
            driver.stop_locomotion()
            logger.warning("拒绝格式错误的 joint command payload: %s", exc)
            continue

        try:
            validate_joint_command(command)
        except ValueError as exc:
            logger.warning("拒绝不安全的 joint command: %s", exc)
            continue

        command_buffer.merge_payload(payload)

    if (
        stop_requested
        or not apply_commands
        or (stop_event is not None and stop_event.is_set())
    ):
        return stop_requested

    flush_now = float(clock())
    due_names = command_buffer.select_due(flush_now)
    merged_payload = command_buffer.build_command_payload(due_names)
    if merged_payload is not None:
        dispatched_names = list(merged_payload["name"])
        with gate:
            if stop_event is not None and stop_event.is_set():
                return False
            applied = dispatch_joint_payload(
                driver,
                merged_payload,
                validation_error_type=validation_error_type,
            )
        if stop_event is not None and stop_event.is_set():
            return False
        if applied:
            command_buffer.mark_sent(dispatched_names, flush_now)
        else:
            command_buffer.discard_rejected(dispatched_names)

    return False


def publish_fresh_joint_state(
    driver: Any,
    output_queue: Any,
    last_emitted_seq: int | None,
) -> int | None:
    """Publish ``joint_state`` only after the driver produces a fresh valid sample."""
    state, state_seq = driver.get_state_with_seq()
    if state_seq > 0 and state_seq != last_emitted_seq:
        put_latest(
            output_queue,
            ("joint_state", joint_state_payload(state)),
        )
        return state_seq
    return last_emitted_seq


def robot_worker_main(
    config_path: str | None,
    command_queue: Any,
    locomotion_queue: Any,
    output_queue: Any,
    stop_event: Any,
    locomotion_gate: Any,
    position_deadband: float = 1e-5,
    keepalive_seconds: float = 0.20,
) -> None:
    """Robot SDK worker. This process must not load the camera SDK."""
    driver = None
    try:
        from .driver import (
            JointCommandValidationError,
            LocomotionCommandValidationError,
            ZerithH1ProDriver,
        )

        config = load_config(config_path=config_path)
        driver = ZerithH1ProDriver(
            sdk_root=config.sdk_root,
            robot_ip=config.robot_ip,
            is_follower=config.is_follower,
            init_on_connect=config.init_on_connect,
            control_mode=config.control_mode,
            switch_mode_on_connect=config.switch_mode_on_connect,
            actuator_order=config.actuator_order,
            positions={
                "initial": config.resolved_position("initial"),
                "reset": config.resolved_position("reset"),
            },
            lifecycle_position_move_seconds=config.lifecycle_position_move_seconds,
            wheel_radius_m=config.wheel_radius_m,
            wheel_track_width_m=config.wheel_track_width_m,
            locomotion_max_vx_mps=config.locomotion_max_vx_mps,
            locomotion_max_wz_radps=config.locomotion_max_wz_radps,
            locomotion_max_wheel_speed_radps=config.locomotion_max_wheel_speed_radps,
            locomotion_command_timeout_seconds=(
                config.locomotion_command_timeout_seconds
            ),
            auto_connect=False,
            camera_grpc_target=None,
            cameras=None,
            image_fps=config.image_fps,
            joint_fps=config.joint_fps,
            stop_event=stop_event,
        )
        driver.connect()

        period = 1.0 / max(int(config.joint_fps), 1)
        next_deadline = time.monotonic() + period
        locomotion_owner_until = -math.inf
        command_buffer = ActuatorCommandBuffer(
            position_deadband=position_deadband,
            keepalive_seconds=keepalive_seconds,
        )
        last_emitted_seq: int | None = None

        while True:
            if stop_event.is_set():
                break

            if config.is_follower:
                try:
                    kind, payload = locomotion_queue.get_nowait()
                except queue.Empty:
                    pass
                else:
                    if kind == "locomotion_command":
                        with locomotion_gate:
                            if stop_event.is_set():
                                break
                            received_at = dispatch_locomotion_payload(
                                driver,
                                payload,
                                validation_error_type=LocomotionCommandValidationError,
                            )
                            if received_at is not None:
                                locomotion_owner_until = max(
                                    locomotion_owner_until,
                                    received_at
                                    + config.locomotion_command_timeout_seconds,
                                )

            stop_requested = process_command_queue(
                driver,
                command_queue,
                command_buffer,
                locomotion_owner_until=locomotion_owner_until,
                command_timeout=config.locomotion_command_timeout_seconds,
                validation_error_type=JointCommandValidationError,
                apply_commands=config.is_follower,
                drain_seconds=period,
                stop_event=stop_event,
                locomotion_gate=locomotion_gate,
            )
            if stop_requested:
                stop_event.set()
                driver.stop_locomotion()
                break

            if stop_event.is_set():
                break

            last_emitted_seq = publish_fresh_joint_state(
                driver,
                output_queue,
                last_emitted_seq,
            )

            next_deadline += period
            now_after_work = time.monotonic()
            if next_deadline <= now_after_work:
                # Never burst to catch up: held work must not exceed joint_fps writes.
                next_deadline = now_after_work + period
            wait_seconds = max(0.0, next_deadline - time.monotonic())
            if wait_seconds > 0.0:
                stop_event.wait(wait_seconds)
    except BaseException:
        put_latest(output_queue, ("error", "robot", traceback.format_exc()))
        raise
    finally:
        if driver is not None:
            driver.disconnect()


def camera_worker_main(
    config_path: str | None,
    output_queue: Any,
    stop_event: Any,
) -> None:
    """Camera SDK worker. This process must not load the robot SDK."""
    client = None
    try:
        from . import camera_io

        config = load_config(config_path=config_path)
        cameras = list(config.cameras or [])
        if not cameras:
            logger.info("未配置 cameras，相机 worker 直接退出。")
            return

        # Connect the native camera SDK BEFORE importing cv2 so OpenCV's system libglib
        # does not collide with the camera SDK's bundled libgobject-2.0.so.0.
        client = camera_io.connect_client(
            config.sdk_root,
            config.camera_grpc_target or "",
        )
        cv2 = camera_io.load_cv2()
        period = 1.0 / max(int(config.image_fps), 1)
        last_timestamps: dict[str, Any] = {}
        next_deadline = time.monotonic()
        while not stop_event.is_set():
            batch: dict[str, Any] = {}
            for camera in cameras:
                if camera.enable_color:
                    data = client.get_latest_frame(camera.name)
                    if data:
                        frame, timestamp = data
                        if (
                            timestamp is None
                            or last_timestamps.get(camera.output_id) != timestamp
                        ):
                            batch[camera.output_id] = camera_io.build_color_payload(
                                frame,
                                timestamp,
                                camera,
                                cv2,
                            )
                            if timestamp is not None:
                                last_timestamps[camera.output_id] = timestamp

                if camera.enable_depth and camera.depth_output_id:
                    data = client.get_latest_depth(camera.name)
                    if data:
                        depth, timestamp = data
                        if (
                            timestamp is None
                            or last_timestamps.get(camera.depth_output_id) != timestamp
                        ):
                            batch[camera.depth_output_id] = camera_io.build_depth_payload(
                                depth,
                                timestamp,
                                camera,
                                cv2,
                            )
                            if timestamp is not None:
                                last_timestamps[camera.depth_output_id] = timestamp
            if batch:
                put_latest(output_queue, ("images", batch))
            next_deadline += period
            remaining = next_deadline - time.monotonic()
            if remaining > 0.0:
                stop_event.wait(timeout=remaining)
            else:
                next_deadline = time.monotonic()
    except BaseException:
        put_latest(output_queue, ("error", "camera", traceback.format_exc()))
        raise
    finally:
        if client is not None:
            stop = getattr(client, "stop", None)
            if callable(stop):
                try:
                    stop()
                except Exception:
                    logger.exception("停止 Zerith camera client 失败。")
        client = None
