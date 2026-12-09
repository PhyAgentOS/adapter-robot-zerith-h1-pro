"""Spawn-safe Zerith robot and camera worker entry points."""

from __future__ import annotations

import logging
import math
import queue
import time
import traceback
from collections.abc import Collection, Iterable
from typing import Any

from .actuators import GRIPPER_ACTUATORS, WHEEL_ACTUATORS
from .config import ZERITH_H1_PRO_ACTUATOR_SPECS, load_config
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
_DEFAULT_VALID_ACTUATORS: frozenset[str] = frozenset(
    spec.name for spec in ZERITH_H1_PRO_ACTUATOR_SPECS
)
_FIELD_DEFAULTS: dict[str, float] = {
    "velocity": 0.0,
    "effort": 0.0,
    "kp": -1.0,
    "kd": -1.0,
}


class ActuatorCommandBuffer:
    """Stateful per-actuator shadow table for sparse, multi-controller input.

    Sparse ``JointCommand`` payloads from independent controllers are coalesced by
    actuator name so one cycle writes every changed actuator in a single SDK call.
    Non-wheel position actuators are additionally filtered with a deadband and a
    keepalive period; wheels are always forwarded because they are velocity-held.
    """

    def __init__(
        self,
        *,
        position_deadband: float = 1e-5,
        keepalive_seconds: float = 0.20,
        valid_actuators: Collection[str] | None = _DEFAULT_VALID_ACTUATORS,
    ) -> None:
        if not math.isfinite(position_deadband) or position_deadband < 0.0:
            raise ValueError("position_deadband must be finite and non-negative")
        if not math.isfinite(keepalive_seconds) or keepalive_seconds < 0.0:
            raise ValueError("keepalive_seconds must be finite and non-negative")
        self.position_deadband = float(position_deadband)
        self.keepalive_seconds = float(keepalive_seconds)
        self._valid_actuators: frozenset[str] | None = (
            None if valid_actuators is None else frozenset(valid_actuators)
        )
        self.shadow: dict[str, dict[str, float]] = {}
        self._updated: set[str] = set()
        self._last_sent: dict[str, dict[str, float]] = {}
        self._last_sent_at: dict[str, float] = {}

    def _validate_and_extract_fields(
        self,
        payload: dict[str, Any],
    ) -> tuple[list[str], dict[str, list[float]]]:
        names = list(payload.get("name", []) or [])
        if not names:
            return [], {}

        if self._valid_actuators is not None:
            unknown = [name for name in names if name not in self._valid_actuators]
            if unknown:
                raise ValueError(
                    "unknown JointCommand actuators: " + ", ".join(unknown)
                )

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

        named_wheels = WHEEL_ACTUATORS & set(names)
        if (
            named_wheels
            and "velocity" in field_values
            and named_wheels != WHEEL_ACTUATORS
        ):
            raise ValueError(
                "wheel JointCommand must include wheel_left and wheel_right together"
            )

        kp_values = field_values.get("kp")
        effort_values = field_values.get("effort")
        if kp_values is not None:
            zero_stiffness_arm_joints = [
                name
                for index, name in enumerate(names)
                if name not in WHEEL_ACTUATORS
                and name not in GRIPPER_ACTUATORS
                and kp_values[index] == 0.0
                and (effort_values[index] if effort_values is not None else 0.0) == 0.0
            ]
            if zero_stiffness_arm_joints:
                raise ValueError(
                    "refusing kp=0.0 with effort=0.0 on load-bearing actuators "
                    "(use -1.0 or omit kp for firmware defaults): "
                    + ", ".join(zero_stiffness_arm_joints)
                )

        return names, field_values

    def merge_payload(self, payload: dict[str, Any]) -> set[str]:
        """Validate and merge one command payload into the shadow table.

        Replacing each touched actuator's entry ensures omitted optional fields
        (such as wheel ``velocity`` on a position-only stop command) do not
        inherit stale values from earlier cycles.
        """
        names, field_values = self._validate_and_extract_fields(payload)
        if not names:
            return set()

        named_wheels = WHEEL_ACTUATORS & set(names)
        if named_wheels and "velocity" not in field_values:
            for wheel in WHEEL_ACTUATORS:
                if wheel in self.shadow:
                    self.shadow[wheel].pop("velocity", None)

        touched: set[str] = set()
        for index, name in enumerate(names):
            entry: dict[str, float] = {}
            for field, values in field_values.items():
                entry[field] = values[index]
            self.shadow[name] = entry
            touched.add(name)
        self._updated.update(touched)
        return touched

    def has_pending_wheel_stop(self) -> bool:
        """Return whether a fresh zero/position-only wheel stop is queued."""
        updated_wheels = [
            name
            for name in self._updated
            if name in WHEEL_ACTUATORS and name in self.shadow
        ]
        if not updated_wheels:
            return False
        return all(
            self.shadow[name].get("velocity", 0.0) == 0.0
            for name in updated_wheels
        )

    def invalidate_wheels(self) -> None:
        """Clear buffered wheel state so prior speeds cannot replay after a stop."""
        for name in WHEEL_ACTUATORS:
            self.shadow.pop(name, None)
            self._updated.discard(name)
            self._last_sent.pop(name, None)
            self._last_sent_at.pop(name, None)

    def invalidate_nonzero_wheels(self) -> None:
        """Drop buffered wheel state unless a valid stop is already queued."""
        if self.has_pending_wheel_stop():
            return
        self.invalidate_wheels()

    def discard_rejected(self, names: Iterable[str]) -> None:
        """Revert rejected actuators to their last accepted state or drop them."""
        for name in names:
            if name in WHEEL_ACTUATORS:
                self.shadow.pop(name, None)
                self._updated.discard(name)
                self._last_sent.pop(name, None)
                self._last_sent_at.pop(name, None)
                continue
            self._updated.discard(name)
            previous = self._last_sent.get(name)
            if previous is not None:
                self.shadow[name] = dict(previous)
            else:
                self.shadow.pop(name, None)

    def drain(
        self,
        command_queue: Any,
        *,
        now: float,
        locomotion_owner_until: float,
        command_timeout: float,
        on_arbitration_error: Any | None = None,
    ) -> bool:
        """Drain the whole command queue once; return whether a stop was seen."""
        self._updated.clear()
        stop_requested = False
        while True:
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
            if kind != "command":
                continue

            try:
                payload = arbitrate_joint_payload(
                    payload,
                    now=now,
                    locomotion_owner_until=locomotion_owner_until,
                    command_timeout=command_timeout,
                )
            except CommandMessageValidationError as exc:
                self.invalidate_nonzero_wheels()
                if on_arbitration_error is not None:
                    on_arbitration_error(exc)
                    self.invalidate_wheels()
                else:
                    logger.warning(
                        "拒绝格式错误的 joint arbitration payload: %s",
                        exc,
                    )
                continue

            if payload.get("name"):
                try:
                    self.merge_payload(payload)
                except CommandMessageValidationError as exc:
                    self.invalidate_nonzero_wheels()
                    if on_arbitration_error is not None:
                        on_arbitration_error(exc)
                        self.invalidate_wheels()
                    else:
                        logger.warning(
                            "拒绝格式错误的 joint command payload: %s",
                            exc,
                        )
                except ValueError as exc:
                    names = set(payload.get("name", []) or [])
                    has_wheel = bool(names & WHEEL_ACTUATORS)
                    has_wheel_velocity = bool(
                        has_wheel and payload.get("velocity")
                    )
                    if has_wheel_velocity:
                        self.invalidate_nonzero_wheels()
                        if on_arbitration_error is not None:
                            on_arbitration_error(exc)
                            self.invalidate_wheels()
                        else:
                            logger.warning("拒绝不安全的 joint command: %s", exc)
                    else:
                        if has_wheel:
                            # Never erase an already-queued valid wheel stop
                            # without first committing a hardware stop.
                            self.invalidate_nonzero_wheels()
                        logger.warning("拒绝不安全的 joint command: %s", exc)
        return stop_requested

    def _effective_value(self, name: str, field: str) -> float | None:
        entry = self.shadow.get(name, {})
        if field in entry:
            return entry[field]
        return None

    def _effective_entry(self, name: str) -> dict[str, float]:
        return dict(self.shadow.get(name, {}))

    def select_due(self, now: float) -> list[str]:
        """Return the actuators that must be written in this cycle."""
        due: list[str] = []
        for name in self.shadow:
            if name in WHEEL_ACTUATORS:
                # Only replay wheels while a fresh command keeps arriving so the
                # driver's stale-locomotion watchdog can still stop them.
                if name in self._updated or name not in self._last_sent:
                    due.append(name)
                continue

            previous_at = self._last_sent_at.get(name)
            if previous_at is None:
                due.append(name)
                continue

            position = self._effective_value(name, "position")
            previous_position = self._last_sent.get(name, {}).get("position")
            position_changed = (
                position is not None
                and previous_position is not None
                and abs(position - previous_position) > self.position_deadband
            )

            previous_entry = self._last_sent.get(name, {})
            override_changed = False
            for field in ("velocity", "effort", "kp", "kd"):
                value = self._effective_value(name, field)
                effective = _FIELD_DEFAULTS[field] if value is None else value
                if effective != previous_entry.get(field, _FIELD_DEFAULTS[field]):
                    override_changed = True
                    break
            keepalive_due = (
                now - previous_at
                >= self.keepalive_seconds - 1e-12
            )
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
            position = self._effective_value(name, "position")
            if position is None and name in WHEEL_ACTUATORS:
                # A pure wheel-velocity command carries no meaningful position.
                position = 0.0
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

            values: list[float] = []
            for name in names:
                current = self._effective_value(name, field)
                if current is None:
                    current = _FIELD_DEFAULTS[field]
                values.append(float(current))
            payload[field] = values
        return payload

    def mark_sent(self, names: list[str], now: float) -> None:
        """Record the effective command that the SDK accepted for this cycle."""
        for name in names:
            self._last_sent[name] = self._effective_entry(name)
            self._last_sent_at[name] = now


def drain_and_merge_joint_commands(
    command_queue: Any,
    *,
    now: float | None = None,
    locomotion_owner_until: float = -math.inf,
    command_timeout: float = 0.25,
    buffer: ActuatorCommandBuffer | None = None,
    on_arbitration_error: Any | None = None,
) -> tuple[dict[str, dict[str, float]], bool]:
    """Drain every queued joint command and merge it into one shadow table.

    Returns ``(shadow, stop_requested)``. The supplied ``buffer`` (or a temporary
    one) retains the shadow across calls; the result is that same live dictionary.
    """
    active_buffer = buffer if buffer is not None else ActuatorCommandBuffer()
    stop_requested = active_buffer.drain(
        command_queue,
        now=time.monotonic() if now is None else float(now),
        locomotion_owner_until=locomotion_owner_until,
        command_timeout=command_timeout,
        on_arbitration_error=on_arbitration_error,
    )
    return active_buffer.shadow, stop_requested


def arbitrate_joint_payload(
    payload: dict[str, Any],
    *,
    now: float,
    locomotion_owner_until: float,
    command_timeout: float,
) -> dict[str, Any]:
    try:
        names = set(payload.get("name", []) or [])
        if not names & {"wheel_left", "wheel_right"}:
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


def publish_fresh_joint_state(
    driver: Any,
    output_queue: Any,
    last_emitted_seq: int | None,
) -> int | None:
    """Publish ``joint_state`` only after the driver produces a fresh valid sample."""
    state_with_seq = getattr(driver, "get_state_with_seq", None)
    if callable(state_with_seq):
        state, state_seq = state_with_seq()
        if state_seq > 0 and state_seq != last_emitted_seq:
            put_latest(
                output_queue,
                ("joint_state", joint_state_payload(state)),
            )
            return state_seq
        return last_emitted_seq

    if last_emitted_seq is None:
        # Compatibility for lightweight test doubles without a sequence.
        state = driver.get_state()
        put_latest(output_queue, ("joint_state", joint_state_payload(state)))
        return 0
    return last_emitted_seq


def _is_wheel_stop_payload(payload: dict[str, Any]) -> bool:
    """Return whether a wheel-only command payload requests stopping the chassis."""
    velocities = payload.get("velocity") or []
    if not velocities:
        return True
    return all(float(value) == 0.0 for value in velocities)


def dispatch_buffered_commands(
    driver: Any,
    command_buffer: ActuatorCommandBuffer,
    *,
    now: float,
    validation_error_type: type[Exception],
) -> bool:
    """Dispatch due actuators from ``command_buffer`` and revert rejected entries.

    Two rules are kept separate:
    1. A valid wheel stop (zero velocity or position-only wheel command) is
       dispatched independently ahead of non-wheel actuators so an invalid arm
       command in the same cycle can never drop a chassis stop.
    2. Nonzero wheel motion is dispatched together with due non-wheel actuators
       in one atomic command so the whole batch passes driver validation before
       any nonzero wheel speed reaches the SDK.
    """
    due_names = command_buffer.select_due(now)
    if not due_names:
        return False

    wheel_due = [name for name in due_names if name in WHEEL_ACTUATORS]
    non_wheel_due = [name for name in due_names if name not in WHEEL_ACTUATORS]

    wheel_payload = (
        command_buffer.build_command_payload(wheel_due) if wheel_due else None
    )

    if wheel_payload is not None and (
        _is_wheel_stop_payload(wheel_payload) or not non_wheel_due
    ):
        any_applied = False
        wheel_names = list(wheel_payload["name"])
        wheel_applied = dispatch_joint_payload(
            driver,
            wheel_payload,
            validation_error_type=validation_error_type,
        )
        if wheel_applied:
            command_buffer.mark_sent(wheel_names, now)
            any_applied = True
        else:
            command_buffer.invalidate_wheels()

        if non_wheel_due:
            arm_payload = command_buffer.build_command_payload(non_wheel_due)
            if arm_payload is not None:
                arm_names = list(arm_payload["name"])
                arm_applied = dispatch_joint_payload(
                    driver,
                    arm_payload,
                    validation_error_type=validation_error_type,
                )
                if arm_applied:
                    command_buffer.mark_sent(arm_names, now)
                    any_applied = True
                else:
                    command_buffer.discard_rejected(arm_names)
        return any_applied

    merged_payload = command_buffer.build_command_payload(due_names)
    if merged_payload is None:
        return False
    dispatched_names = list(merged_payload["name"])
    applied = dispatch_joint_payload(
        driver,
        merged_payload,
        validation_error_type=validation_error_type,
    )
    if applied:
        command_buffer.mark_sent(dispatched_names, now)
        return True

    if wheel_due:
        command_buffer.invalidate_wheels()
    if non_wheel_due:
        command_buffer.discard_rejected(
            [name for name in dispatched_names if name not in WHEEL_ACTUATORS]
        )
    return False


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

        def _on_arbitration_error(exc: Exception) -> None:
            driver.stop_locomotion()
            logger.warning(
                "拒绝格式错误的 joint arbitration payload: %s",
                exc,
            )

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
                            else:
                                command_buffer.invalidate_wheels()

            cycle_now = time.monotonic()
            stop_requested = command_buffer.drain(
                command_queue,
                now=cycle_now,
                locomotion_owner_until=locomotion_owner_until,
                command_timeout=config.locomotion_command_timeout_seconds,
                on_arbitration_error=_on_arbitration_error,
            )
            if stop_requested:
                stop_event.set()
                driver.stop_locomotion()
                break

            if config.is_follower:
                dispatch_buffered_commands(
                    driver,
                    command_buffer,
                    now=cycle_now,
                    validation_error_type=JointCommandValidationError,
                )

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
