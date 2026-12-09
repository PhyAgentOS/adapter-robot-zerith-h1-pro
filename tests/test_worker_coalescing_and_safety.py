from __future__ import annotations

import math
import queue
import threading
from types import SimpleNamespace

import pytest

from forge_msgs import JointCommand

from zerith_h1_pro.driver import (
    ActuatorWriteError,
    ControlModeLostError,
    JointCommandValidationError,
    RobotDisconnectedError,
    ZerithH1ProDriver,
)
from zerith_h1_pro.subprocess_node import (
    _drain_output_queue,
    _send_tick_outputs,
)
from zerith_h1_pro.workers import (
    ActuatorCommandBuffer,
    dispatch_buffered_commands,
    dispatch_joint_payload,
    publish_fresh_joint_state,
)


class _MotorControl:
    def __init__(self) -> None:
        self.Position = 0.0
        self.Speed = 0.0
        self.KP = -1.0
        self.KD = -1.0
        self.Torque = 0.0


def _command_payload(
    names: list[str],
    position: list[float],
    *,
    received_at: float,
    **fields: list[float],
) -> dict[str, list[float] | list[str] | float]:
    payload: dict[str, list[float] | list[str] | float] = {
        "name": list(names),
        "position": list(position),
        "velocity": list(fields.get("velocity", [])),
        "effort": list(fields.get("effort", [])),
        "kp": list(fields.get("kp", [])),
        "kd": list(fields.get("kd", [])),
        "received_at": received_at,
    }
    return payload


class _RecordingDriver:
    def __init__(self) -> None:
        self.commands: list[JointCommand] = []
        self.stop_calls = 0

    def set_command(self, command: JointCommand) -> None:
        self.commands.append(command)

    def stop_locomotion(self) -> None:
        self.stop_calls += 1


def test_five_controller_stress_coalesces_without_starvation() -> None:
    right_arm = [f"right_arm_{index}" for index in range(1, 8)]
    left_arm = [f"left_arm_{index}" for index in range(1, 8)]
    controllers = {
        "jtc_right_arm": right_arm,
        "jtc_left_arm": left_arm,
        "jtc_head": ["head_up"],
        "gac_right": ["right_gripper"],
        "gac_left": ["left_gripper"],
    }
    all_actuators = {
        name for names in controllers.values() for name in names
    }
    joint_fps = 50
    period = 1.0 / joint_fps
    cycles = 100  # two virtual seconds, 250 sparse commands/second
    command_queue: queue.Queue = queue.Queue(maxsize=32)
    buffer = ActuatorCommandBuffer(
        position_deadband=1e-9,
        keepalive_seconds=10.0,
    )
    driver = _RecordingDriver()
    expected_by_actuator: dict[str, set[float]] = {
        name: set() for name in all_actuators
    }

    for cycle in range(cycles):
        now = cycle * period
        # Five independent 50 Hz controllers push one sparse command each cycle.
        for controller_index, (controller, names) in enumerate(controllers.items()):
            value = 0.0005 * (cycle + controller_index)
            position = [value for _ in names]
            for name in names:
                expected_by_actuator[name].add(value)
            command_queue.put_nowait(
                (
                    "command",
                    _command_payload(
                        names,
                        position,
                        received_at=now,
                    ),
                )
            )

        assert not buffer.drain(
            command_queue,
            now=now,
            locomotion_owner_until=-math.inf,
            command_timeout=0.25,
        )
        # Every queued sparse command, including grippers and arms, is merged.
        assert set(buffer.shadow) == all_actuators
        due_names = buffer.select_due(now)
        merged_payload = buffer.build_command_payload(due_names)
        assert merged_payload is not None
        applied = dispatch_joint_payload(
            driver,
            merged_payload,
            validation_error_type=JointCommandValidationError,
        )
        assert applied
        buffer.mark_sent(list(merged_payload["name"]), now)

    # One merged JointCommand per cycle, never more than the configured rate.
    assert len(driver.commands) == cycles
    assert len(driver.commands) / (cycles * period) <= joint_fps
    assert driver.stop_calls == 0

    written_by_actuator: dict[str, set[float]] = {
        name: set() for name in all_actuators
    }
    for command in driver.commands:
        assert len(set(command.name)) == len(command.name)
        assert set(command.name) <= all_actuators
        for name, position in zip(command.name, command.position, strict=True):
            written_by_actuator[name].add(position)

    # Zero arm commands were starved/evicted by gripper traffic.
    for name in all_actuators:
        assert written_by_actuator[name] == expected_by_actuator[name], name

    final_command = driver.commands[-1]
    assert set(final_command.name) == all_actuators


def test_deadband_and_keepalive_filter_redundant_writes() -> None:
    command_queue: queue.Queue = queue.Queue()
    buffer = ActuatorCommandBuffer(
        position_deadband=1e-5,
        keepalive_seconds=0.20,
    )

    def run_cycle(
        now: float,
        position: float,
        **fields: list[float],
    ) -> list[str]:
        command_queue.put_nowait(
            (
                "command",
                _command_payload(
                    ["right_arm_1"],
                    [position],
                    received_at=now,
                    **fields,
                ),
            )
        )
        assert not buffer.drain(
            command_queue,
            now=now,
            locomotion_owner_until=-math.inf,
            command_timeout=0.25,
        )
        due_names = buffer.select_due(now)
        if due_names:
            payload = buffer.build_command_payload(due_names)
            assert payload is not None
            buffer.mark_sent(list(payload["name"]), now)
        return due_names

    # First command is always sent.
    assert run_cycle(0.0, 0.5) == ["right_arm_1"]
    # Unchanged hold command inside the deadband and keepalive window is skipped.
    assert run_cycle(0.01, 0.5) == []
    # A sub-deadband jitter does not force a redundant SDK write.
    assert run_cycle(0.05, 0.500005) == []
    # A changed position is dispatched immediately.
    assert run_cycle(0.10, 0.50002) == ["right_arm_1"]
    # The new hold target then settles again.
    assert run_cycle(0.11, 0.50002) == []
    # Keepalive refreshes the last target once its window expires.
    assert run_cycle(0.30, 0.50002) == ["right_arm_1"]
    # A new kp override is dispatched even though the position is unchanged.
    assert run_cycle(0.31, 0.50002, kp=[12.0]) == ["right_arm_1"]
    # The same override on the next cycle is filtered as redundant.
    assert run_cycle(0.32, 0.50002, kp=[12.0]) == []

    # Wheels are always forwarded because they are velocity-held.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=0.33,
                velocity=[0.2, 0.2],
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=0.33,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    wheel_due = buffer.select_due(0.33)
    assert {"wheel_left", "wheel_right"} <= set(wheel_due)
    wheel_payload = buffer.build_command_payload(wheel_due)
    assert wheel_payload is not None
    buffer.mark_sent(list(wheel_payload["name"]), 0.33)

    # Without a fresh wheel command the old velocity is not replayed, so the
    # driver-side stale-locomotion watchdog remains effective.
    assert not buffer.drain(
        command_queue,
        now=0.34,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert "wheel_left" not in buffer.select_due(0.34)
    assert "wheel_right" not in buffer.select_due(0.34)


class _SafetyRobot:
    def __init__(
        self,
        *,
        connected: bool = True,
        error_flags: dict[int, int] | None = None,
    ) -> None:
        self.connected = connected
        self.error_flags = dict(error_flags or {})
        self.motor_calls: list[int] = []

    def isRobotConnected(self) -> bool:
        return self.connected

    def getCurrentMode(self) -> int:
        return 1

    def getInitState(self) -> int:
        return 2

    def getMotorState(self, motor_id: int):
        return True, SimpleNamespace(
            Position_Actual=0.0,
            Speed_Actual=0.0,
            Error_flag=self.error_flags.get(motor_id, 0),
        )

    def setMotorControl_low(self, motor_id: int, control: _MotorControl) -> bool:
        self.motor_calls.append(motor_id)
        return True


def _safety_driver(
    robot: _SafetyRobot,
    *,
    is_follower: bool = True,
    mode: str = "low_level",
) -> ZerithH1ProDriver:
    driver = object.__new__(ZerithH1ProDriver)
    driver._robot = robot
    driver._sdk = SimpleNamespace(Motor_Control=_MotorControl)
    driver._enum_map = {"right_arm_1": 2, "right_arm_2": 3}
    driver._actuator_order = ["right_arm_1", "right_arm_2"]
    driver._control_mode_lock = threading.RLock()
    driver._locomotion_lock = threading.Lock()
    driver._sdk_lock = threading.RLock()
    driver._disconnecting = False
    driver._lifecycle_command_active = False
    driver._non_action_mode_warned = False
    driver._last_error_flags = {}
    driver.is_follower = is_follower
    driver.get_current_control_mode = lambda: mode  # type: ignore[method-assign]
    driver.get_init_state = lambda: "Init_Complete"  # type: ignore[method-assign]
    return driver


def test_follower_control_mode_loss_raises_with_diagnostics() -> None:
    robot = _SafetyRobot(error_flags={2: 3})
    driver = _safety_driver(robot, mode="uninitialized")

    with pytest.raises(ControlModeLostError) as excinfo:
        driver.set_command(
            JointCommand(name=["right_arm_1"], position=[0.1])
        )

    error = excinfo.value
    assert error.current_mode == "uninitialized"
    assert error.init_state == "Init_Complete"
    assert error.error_flags == {"right_arm_1": 3}
    assert "uninitialized" in str(error)
    assert "right_arm_1=3" in str(error)
    assert robot.motor_calls == []


def test_follower_disconnected_robot_raises_before_any_write() -> None:
    robot = _SafetyRobot(connected=False)
    driver = _safety_driver(robot)

    with pytest.raises(RobotDisconnectedError):
        driver.set_command(
            JointCommand(name=["right_arm_1"], position=[0.1])
        )

    assert robot.motor_calls == []


def test_missing_is_robot_connected_method_is_treated_as_connected() -> None:
    class _NoConnectRobot:
        def __init__(self) -> None:
            self.motor_calls: list[int] = []

        def getMotorState(self, motor_id: int):
            return True, SimpleNamespace(
                Position_Actual=0.0,
                Speed_Actual=0.0,
                Error_flag=0,
            )

        def setMotorControl_low(
            self, motor_id: int, control: _MotorControl
        ) -> bool:
            self.motor_calls.append(motor_id)
            return True

    robot = _NoConnectRobot()
    driver = _safety_driver(robot)  # type: ignore[arg-type]

    driver.set_command(JointCommand(name=["right_arm_1"], position=[0.1]))

    assert robot.motor_calls == [2]


def test_non_follower_mode_loss_keeps_legacy_warn_and_skip() -> None:
    robot = _SafetyRobot()
    driver = _safety_driver(robot, is_follower=False, mode="uninitialized")

    driver.set_command(JointCommand(name=["right_arm_1"], position=[0.1]))

    assert robot.motor_calls == []


class _JointLoopRobot:
    def __init__(self) -> None:
        self.fail_reads = False

    def getMotorState(self, motor_id: int):
        if self.fail_reads:
            return False, None
        return True, SimpleNamespace(
            Position_Actual=0.1 * (motor_id + 1),
            Speed_Actual=0.01,
            Error_flag=3 if motor_id == 0 else 0,
        )


def _joint_loop_driver(robot: _JointLoopRobot) -> ZerithH1ProDriver:
    driver = object.__new__(ZerithH1ProDriver)
    driver._robot = robot
    driver._sdk = SimpleNamespace()
    driver._enum_map = {"right_arm_1": 0, "right_arm_2": 1}
    driver._actuator_order = ["right_arm_1", "right_arm_2"]
    driver._state_cache = None
    driver._latest_joint_snapshot = None
    driver._state_seq = 0
    driver._consecutive_read_failures = 0
    driver._last_error_flags = {}
    driver._joint_lock = threading.Lock()
    driver._sdk_lock = threading.RLock()
    driver.joint_fps = 100
    return driver


def test_joint_loop_tracks_error_flags_and_freezes_sequence_on_all_failures() -> None:
    robot = _JointLoopRobot()
    driver = _joint_loop_driver(robot)

    assert driver._read_joint_state_once() is True
    assert driver._state_seq == 1
    assert driver._consecutive_read_failures == 0
    assert driver._last_error_flags == {"right_arm_1": 3, "right_arm_2": 0}
    fresh_state, fresh_seq = driver.get_state_with_seq()
    assert fresh_seq == 1
    assert list(fresh_state.name) == ["right_arm_1", "right_arm_2"]
    assert fresh_state.position == pytest.approx([0.1, 0.2])

    robot.fail_reads = True
    assert driver._read_joint_state_once() is False
    assert driver._state_seq == 1
    assert driver._consecutive_read_failures == 1
    stale_state, stale_seq = driver.get_state_with_seq()
    assert stale_seq == 1
    assert stale_state is fresh_state

    assert driver._read_joint_state_once() is False
    assert driver._state_seq == 1
    assert driver._consecutive_read_failures == 2

    robot.fail_reads = False
    assert driver._read_joint_state_once() is True
    assert driver._state_seq == 2
    assert driver._consecutive_read_failures == 0
    _, recovered_seq = driver.get_state_with_seq()
    assert recovered_seq == 2


def test_subprocess_emits_joint_state_only_for_fresh_payload() -> None:
    output_queue: queue.Queue = queue.Queue()
    state_payload = {
        "name": ["right_arm_1"],
        "position": [0.1],
        "velocity": [0.0],
        "effort": [],
    }
    output_queue.put(("joint_state", state_payload))

    latest_state_payload, saw_error = _drain_output_queue(
        output_queue,
        latest_images={},
    )
    assert saw_error is False
    assert latest_state_payload == state_payload

    class _Node:
        def __init__(self) -> None:
            self.sent: list[tuple[str, object]] = []

        def send_output(self, output_id: str, payload: object) -> None:
            self.sent.append((output_id, payload))

    node = _Node()
    has_fresh_joint_state = latest_state_payload is not None
    has_fresh_joint_state = _send_tick_outputs(
        node,
        latest_joint_state_arrow="fresh-arrow",
        has_fresh_joint_state=has_fresh_joint_state,
        latest_images={},
    )
    assert node.sent == [("joint_state", "fresh-arrow")]

    # Subsequent ticks with no new worker payload must not resend the stale Arrow.
    has_fresh_joint_state = _send_tick_outputs(
        node,
        latest_joint_state_arrow="fresh-arrow",
        has_fresh_joint_state=has_fresh_joint_state,
        latest_images={},
    )
    assert has_fresh_joint_state is False
    assert node.sent == [("joint_state", "fresh-arrow")]
    assert len(node.sent) == 1


def test_subprocess_images_are_sent_once_and_cleared() -> None:
    class _Node:
        def __init__(self) -> None:
            self.sent: list[tuple[str, object]] = []

        def send_output(self, output_id: str, payload: object) -> None:
            self.sent.append((output_id, payload))

    node = _Node()
    images = {"camera/color": "frame"}
    fresh = _send_tick_outputs(
        node,
        latest_joint_state_arrow=None,
        has_fresh_joint_state=False,
        latest_images=images,
    )

    assert fresh is False
    assert images == {}
    assert node.sent == [("camera/color", "frame")]

    _send_tick_outputs(
        node,
        latest_joint_state_arrow=None,
        has_fresh_joint_state=False,
        latest_images=images,
    )
    assert node.sent == [("camera/color", "frame")]


def test_actuator_buffer_rejects_non_finite_configuration() -> None:
    with pytest.raises(ValueError):
        ActuatorCommandBuffer(position_deadband=-1.0)
    with pytest.raises(ValueError):
        ActuatorCommandBuffer(keepalive_seconds=math.inf)


def test_actuator_write_error_remains_importable_alongside_new_exceptions() -> None:
    assert issubclass(ActuatorWriteError, RuntimeError)
    assert issubclass(ControlModeLostError, RuntimeError)
    assert issubclass(RobotDisconnectedError, RuntimeError)


def test_motor_error_flag_bitmask_decoding_and_formatting() -> None:
    from zerith_h1_pro.driver import decode_motor_error_flag, format_motor_error_flag

    assert decode_motor_error_flag(0) == []
    assert format_motor_error_flag(0) == "0"
    assert decode_motor_error_flag(8) == ["MOTOR_ERROR_OVERHEAT"]
    assert format_motor_error_flag(8) == "8 [0x0008: MOTOR_ERROR_OVERHEAT]"
    assert decode_motor_error_flag(3) == [
        "MOTOR_ERROR_DISCONNECTED",
        "MOTOR_ERROR_OVERVOLTAGE",
    ]
    assert (
        format_motor_error_flag(3)
        == "3 [0x0003: MOTOR_ERROR_DISCONNECTED|MOTOR_ERROR_OVERVOLTAGE]"
    )
    assert decode_motor_error_flag(0x10008) == [
        "MOTOR_ERROR_OVERHEAT",
        "UNKNOWN_BITS(0x10000)",
    ]


def test_actuator_write_error_includes_init_state_and_decoded_error_flags() -> None:
    class _FailingWriteRobot(_SafetyRobot):
        def setMotorControl_low(self, motor_id: int, control: _MotorControl) -> bool:
            return False

    robot = _FailingWriteRobot(error_flags={2: 8})
    driver = _safety_driver(robot, mode="low_level")
    driver.get_init_state = lambda: "Error_State"  # type: ignore[method-assign]

    with pytest.raises(ActuatorWriteError) as excinfo:
        driver.set_command(JointCommand(name=["right_arm_1"], position=[0.1]))

    msg = str(excinfo.value)
    assert "setMotorControl_low failed for actuators: right_arm_1" in msg
    assert "init_state=Error_State" in msg
    assert "right_arm_1=8 [0x0008: MOTOR_ERROR_OVERHEAT]" in msg


def test_follower_gravity_compensation_connect_and_disconnect_reset() -> None:
    from enum import IntEnum

    class _Mode(IntEnum):
        UNINITIALIZED = 0
        LOW_LEVEL = 1
        HIGH_LEVEL = 2
        GRAVITY_COMPENSATION_LEVEL = 3

    class _InitState(IntEnum):
        Uninit = 0
        Initializing = 1
        Init_Complete = 2
        Deinitializing = 3
        Deinit_Complete = 4
        Error_State = 5

    class _GcRobot:
        def __init__(self) -> None:
            self.mode = _Mode.GRAVITY_COMPENSATION_LEVEL
            self.chassis_calls: list[int] = []

        def robot_connect(self) -> bool:
            return True

        def isRobotConnected(self) -> bool:
            return True

        def getCurrentMode(self):
            return self.mode

        def getInitState(self):
            return _InitState.Init_Complete

        def setChassis_low(self, motor_id: int, _control: object) -> bool:
            self.chassis_calls.append(motor_id)
            return True

    robot = _GcRobot()
    driver = object.__new__(ZerithH1ProDriver)
    driver._robot = None
    driver._sdk = SimpleNamespace(
        H1Robot=lambda *_args: robot,
        MotorControlMode=_Mode,
        InitState=_InitState,
    )
    driver.robot_ip = None
    driver.switch_mode_on_connect = False
    driver.control_mode = "gravity_compensation_level"
    driver.init_on_connect = False
    driver.is_follower = True
    driver.cameras = None
    driver._lifecycle_lock = threading.Lock()
    driver._control_mode_lock = threading.RLock()
    driver._locomotion_lock = threading.Lock()
    driver._sdk_lock = threading.RLock()
    driver._disconnecting = False
    driver._lifecycle_command_active = False
    driver._locomotion_active = False
    driver._locomotion_timeout_latched = False
    driver._last_locomotion_command_at = None
    driver._chassis_stop_unconfirmed = False
    driver._joint_loop = lambda: None  # type: ignore[method-assign]
    driver._locomotion_watchdog_loop = lambda: None  # type: ignore[method-assign]
    lifecycle_calls: list[str] = []
    driver.move_to_home_position = lambda: lifecycle_calls.append("initial")  # type: ignore[method-assign]
    driver.move_to_reset_position = lambda: lifecycle_calls.append("reset")  # type: ignore[method-assign]

    driver.connect()
    for thread in driver._bg_threads:
        thread.join(timeout=1.0)
    assert lifecycle_calls == ["initial"]

    driver.disconnect()
    assert lifecycle_calls == ["initial", "reset"]
    assert robot.chassis_calls == []
    assert driver._robot is None

    # Uninitialized mode is still rejected for follower control.
    driver.control_mode = "uninitialized"
    with pytest.raises(ValueError, match="follower control_mode"):
        driver.connect()


def test_disconnect_in_error_state_without_active_locomotion_skips_estop_escalation() -> None:
    robot = _SafetyRobot(error_flags={2: 8})
    driver = _safety_driver(robot, mode="low_level")
    driver._lifecycle_lock = threading.Lock()
    driver._stop_bg_threads = False
    driver._bg_threads = []
    driver.init_on_connect = False
    driver._camera_client = None
    driver._locomotion_active = False
    driver._chassis_stop_unconfirmed = False
    driver._locomotion_timeout_latched = False
    driver._last_locomotion_command_at = None
    driver.get_init_state = lambda: "Error_State"  # type: ignore[method-assign]
    chassis_calls: list[int] = []
    robot.setChassis_low = lambda motor_id, _ctrl: (chassis_calls.append(motor_id), False)[1]  # type: ignore[attr-defined]
    reset_calls: list[str] = []
    driver.move_to_reset_position = lambda: reset_calls.append("reset")  # type: ignore[method-assign]

    driver.disconnect()

    assert chassis_calls == []
    assert reset_calls == []
    assert driver._robot is None
    assert driver.chassis_stop_unconfirmed is False


def test_disconnect_in_error_state_with_active_locomotion_still_requires_estop() -> None:
    robot = _SafetyRobot(error_flags={2: 8})
    driver = _safety_driver(robot, mode="low_level")
    driver._lifecycle_lock = threading.Lock()
    driver._stop_bg_threads = False
    driver._bg_threads = []
    driver.init_on_connect = False
    driver._camera_client = None
    driver._locomotion_active = True
    driver._chassis_stop_unconfirmed = False
    driver._locomotion_timeout_latched = False
    driver._last_locomotion_command_at = None
    driver.get_init_state = lambda: "Error_State"  # type: ignore[method-assign]

    with pytest.raises(RuntimeError, match="physical E-stop required"):
        driver.disconnect()

    assert driver._robot is None
    assert driver.chassis_stop_unconfirmed is True


def test_set_command_refuses_zero_stiffness_without_torque_on_arm_actuators() -> None:
    robot = _SafetyRobot()
    driver = _safety_driver(robot, mode="low_level")
    driver._enum_map["right_gripper"] = 9

    # Accidental kp=0.0 with effort=0.0 on a load-bearing arm joint must be rejected.
    with pytest.raises(JointCommandValidationError, match="refusing kp=0.0"):
        driver.set_command(
            JointCommand(name=["right_arm_1"], position=[0.1], kp=[0.0])
        )
    assert robot.motor_calls == []

    # Firmware default sentinel kp=-1.0 is allowed.
    driver.set_command(
        JointCommand(name=["right_arm_1"], position=[0.1], kp=[-1.0])
    )
    assert len(robot.motor_calls) == 1

    # Gripper actuators and explicit torque-feedforward commands are still allowed.
    driver.set_command(
        JointCommand(name=["right_gripper"], position=[0.04], kp=[0.0])
    )
    assert len(robot.motor_calls) == 2

    driver.set_command(
        JointCommand(name=["right_arm_1"], position=[0.1], kp=[0.0], effort=[2.0])
    )
    assert len(robot.motor_calls) == 3


class _WheelAndArmRobot(_SafetyRobot):
    def __init__(self) -> None:
        super().__init__(connected=True)
        self.chassis_calls: list[tuple[int, float]] = []
        self.motor_writes: list[tuple[int, float]] = []

    def setChassis_low(self, motor_id: int, control: _MotorControl) -> bool:
        self.chassis_calls.append((motor_id, float(control.Speed)))
        return True

    def setMotorControl_low(self, motor_id: int, control: _MotorControl) -> bool:
        self.motor_calls.append(motor_id)
        self.motor_writes.append((motor_id, float(control.Position)))
        return True


def _wheel_and_arm_driver(robot: _WheelAndArmRobot) -> ZerithH1ProDriver:
    driver = _safety_driver(robot, mode="low_level")
    driver._enum_map = {
        "wheel_left": 10,
        "wheel_right": 11,
        "right_arm_1": 2,
        "right_arm_2": 3,
    }
    driver._wheel_enum_map = {"wheel_left": 10, "wheel_right": 11}
    driver._actuator_order = [
        "wheel_left",
        "wheel_right",
        "right_arm_1",
        "right_arm_2",
    ]
    driver.locomotion_max_wheel_speed_radps = 5.0
    driver.locomotion_command_timeout_seconds = 0.25
    driver._locomotion_active = False
    driver._locomotion_timeout_latched = False
    driver._last_locomotion_command_at = None
    driver._chassis_stop_unconfirmed = False
    return driver


def test_position_only_wheel_command_stops_wheels_through_buffer_and_driver() -> None:
    robot = _WheelAndArmRobot()
    driver = _wheel_and_arm_driver(robot)
    command_queue: queue.Queue = queue.Queue()
    buffer = ActuatorCommandBuffer()

    # Cycle 1: drive both wheels with nonzero velocities through the buffer.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=1.0,
                velocity=[0.5, -0.25],
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.0,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert dispatch_buffered_commands(
        driver,
        buffer,
        now=1.0,
        validation_error_type=JointCommandValidationError,
    )
    assert robot.chassis_calls == [(10, 0.5), (11, -0.25)]
    assert driver._locomotion_active is True

    # Cycle 2: a position-only command naming both wheels (plus an arm joint)
    # must drop the prior wheel velocity and stop locomotion via the driver.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right", "right_arm_1"],
                [0.0, 0.0, 0.25],
                received_at=1.02,
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.02,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    due_names = buffer.select_due(1.02)
    payload = buffer.build_command_payload(due_names)
    assert payload is not None
    assert payload["velocity"] == []
    assert dispatch_buffered_commands(
        driver,
        buffer,
        now=1.02,
        validation_error_type=JointCommandValidationError,
    )
    assert robot.chassis_calls == [(10, 0.5), (11, -0.25), (10, 0.0), (11, 0.0)]
    assert robot.motor_writes == [(2, pytest.approx(0.25))]
    assert driver._locomotion_active is False
    assert driver._last_locomotion_command_at is None

    # Cycle 3: reactivate wheels, then stop via a position-only wheel command
    # coalesced in the same cycle with an arm command that carries a velocity.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=1.04,
                velocity=[0.4, 0.4],
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.04,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert dispatch_buffered_commands(
        driver,
        buffer,
        now=1.04,
        validation_error_type=JointCommandValidationError,
    )
    assert driver._locomotion_active is True

    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=1.06,
            ),
        )
    )
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["right_arm_2"],
                [-0.15],
                received_at=1.06,
                velocity=[0.1],
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.06,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert dispatch_buffered_commands(
        driver,
        buffer,
        now=1.06,
        validation_error_type=JointCommandValidationError,
    )
    assert robot.chassis_calls[-2:] == [(10, 0.0), (11, 0.0)]
    assert robot.motor_writes[-1] == (3, pytest.approx(-0.15))
    assert driver._locomotion_active is False


def test_rejected_command_does_not_block_subsequent_valid_command() -> None:
    robot = _WheelAndArmRobot()
    driver = _wheel_and_arm_driver(robot)
    command_queue: queue.Queue = queue.Queue()
    buffer = ActuatorCommandBuffer()

    # Cycle 1: unknown actuator is rejected before entering the buffer.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(["unknown_actuator"], [0.1], received_at=1.0),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.0,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert "unknown_actuator" not in buffer.shadow
    assert not dispatch_buffered_commands(
        driver,
        buffer,
        now=1.0,
        validation_error_type=JointCommandValidationError,
    )
    assert robot.motor_writes == []

    # Cycle 2: a valid arm command immediately reaches the SDK.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(["right_arm_1"], [0.2], received_at=1.02),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.02,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert dispatch_buffered_commands(
        driver,
        buffer,
        now=1.02,
        validation_error_type=JointCommandValidationError,
    )
    assert robot.motor_writes == [(2, pytest.approx(0.2))]

    # Cycle 3: a driver-level rejection (kp=0.0 with effort=0.0 on right_arm_1)
    # is discarded while preserving right_arm_1's previously valid state.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["right_arm_1"],
                [0.25],
                received_at=1.04,
                kp=[0.0],
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.04,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert not dispatch_buffered_commands(
        driver,
        buffer,
        now=1.04,
        validation_error_type=JointCommandValidationError,
    )
    assert buffer.shadow["right_arm_1"] == {"position": 0.2}

    # Cycle 4: the next valid command reaches the SDK immediately.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(["right_arm_2"], [-0.3], received_at=1.06),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.06,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert dispatch_buffered_commands(
        driver,
        buffer,
        now=1.06,
        validation_error_type=JointCommandValidationError,
    )
    assert robot.motor_writes == [
        (2, pytest.approx(0.2)),
        (3, pytest.approx(-0.3)),
    ]

    # Also verify dispatch-time rollback when pre-commit allowlist is disabled.
    unfiltered_buffer = ActuatorCommandBuffer(valid_actuators=None)
    command_queue.put_nowait(
        (
            "command",
            _command_payload(["unknown_actuator"], [0.1], received_at=2.0),
        )
    )
    assert not unfiltered_buffer.drain(
        command_queue,
        now=2.0,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert not dispatch_buffered_commands(
        driver,
        unfiltered_buffer,
        now=2.0,
        validation_error_type=JointCommandValidationError,
    )
    assert "unknown_actuator" not in unfiltered_buffer.shadow

    command_queue.put_nowait(
        (
            "command",
            _command_payload(["right_arm_1"], [0.35], received_at=2.02),
        )
    )
    assert not unfiltered_buffer.drain(
        command_queue,
        now=2.02,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert dispatch_buffered_commands(
        driver,
        unfiltered_buffer,
        now=2.02,
        validation_error_type=JointCommandValidationError,
    )
    assert robot.motor_writes[-1] == (2, pytest.approx(0.35))


def test_worker_suppresses_startup_zeros_and_withholds_incomplete_snapshots() -> None:
    class _PartialReadRobot:
        def __init__(self) -> None:
            self.fail_ids: set[int] = set()
            self.positions = {0: 0.1, 1: 0.2}
            self.velocities = {0: 0.05, 1: -0.04}
            self.error_flags = {0: 0, 1: 0}

        def getMotorState(self, motor_id: int):
            if motor_id in self.fail_ids:
                return False, None
            return True, SimpleNamespace(
                Position_Actual=self.positions[motor_id],
                Speed_Actual=self.velocities[motor_id],
                Error_flag=self.error_flags[motor_id],
            )

    robot = _PartialReadRobot()
    driver = _joint_loop_driver(robot)  # type: ignore[arg-type]
    output_queue: queue.Queue = queue.Queue(maxsize=4)
    last_emitted_seq: int | None = None

    # 1. At startup before any valid read, seq is 0 and worker must not emit all-zero fallback.
    last_emitted_seq = publish_fresh_joint_state(driver, output_queue, last_emitted_seq)
    assert last_emitted_seq is None
    assert output_queue.empty()

    # 2. A partial startup read (one motor fails) must remain withheld.
    robot.fail_ids = {1}
    assert driver._read_joint_state_once() is False
    assert driver._state_seq == 0
    assert driver._consecutive_read_failures == 1
    last_emitted_seq = publish_fresh_joint_state(driver, output_queue, last_emitted_seq)
    assert last_emitted_seq is None
    assert output_queue.empty()

    # 3. First complete valid read advances seq to 1 and publishes real feedback.
    robot.fail_ids.clear()
    assert driver._read_joint_state_once() is True
    assert driver._state_seq == 1
    assert driver._consecutive_read_failures == 0
    last_emitted_seq = publish_fresh_joint_state(driver, output_queue, last_emitted_seq)
    assert last_emitted_seq == 1
    kind, first_payload = output_queue.get_nowait()
    assert kind == "joint_state"
    assert first_payload["name"] == ["right_arm_1", "right_arm_2"]
    assert first_payload["position"] == pytest.approx([0.1, 0.2])
    assert first_payload["velocity"] == pytest.approx([0.05, -0.04])

    # 4. Partial read failure after valid sample must not fabricate cached pos + 0.0 vel.
    robot.positions[0] = 0.15
    robot.error_flags[0] = 8
    robot.fail_ids = {1}
    assert driver._read_joint_state_once() is False
    assert driver._state_seq == 1
    assert driver._consecutive_read_failures == 1
    assert driver._last_error_flags == {"right_arm_1": 8, "right_arm_2": 0}
    last_emitted_seq = publish_fresh_joint_state(driver, output_queue, last_emitted_seq)
    assert last_emitted_seq == 1
    assert output_queue.empty()

    # 5. Once all motors read cleanly again, seq advances and worker publishes fresh state.
    robot.fail_ids.clear()
    robot.positions[1] = 0.25
    robot.velocities[1] = -0.02
    assert driver._read_joint_state_once() is True
    assert driver._state_seq == 2
    assert driver._consecutive_read_failures == 0
    last_emitted_seq = publish_fresh_joint_state(driver, output_queue, last_emitted_seq)
    assert last_emitted_seq == 2
    kind, recovered_payload = output_queue.get_nowait()
    assert kind == "joint_state"
    assert recovered_payload["position"] == pytest.approx([0.15, 0.25])
    assert recovered_payload["velocity"] == pytest.approx([0.05, -0.02])


def test_error_triggered_wheel_stop_invalidates_prior_buffered_wheel_speeds() -> None:
    robot = _WheelAndArmRobot()
    driver = _wheel_and_arm_driver(robot)
    command_queue: queue.Queue = queue.Queue()
    buffer = ActuatorCommandBuffer()

    def _on_error(_exc: Exception) -> None:
        driver.stop_locomotion()

    # Case 1: earlier valid wheel speeds followed by malformed wheel payload in the same cycle.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=1.0,
                velocity=[0.5, -0.25],
            ),
        )
    )
    command_queue.put_nowait(
        (
            "command",
            {
                "name": ["wheel_left", "wheel_right"],
                "position": [0.0, 0.0],
                "velocity": [0.5],  # length mismatch -> error stop
                "effort": [],
                "kp": [],
                "kd": [],
                "received_at": 1.0,
            },
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.0,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
        on_arbitration_error=_on_error,
    )
    assert not dispatch_buffered_commands(
        driver,
        buffer,
        now=1.0,
        validation_error_type=JointCommandValidationError,
    )
    # Only the stop zeros were written; the earlier nonzero wheel speeds must never replay.
    assert robot.chassis_calls == [(10, 0.0), (11, 0.0)]
    assert driver._locomotion_active is False

    # Case 2: earlier valid wheel speeds followed by a single-wheel velocity command in the same cycle.
    robot.chassis_calls.clear()
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=1.02,
                velocity=[0.6, 0.6],
            ),
        )
    )
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left"],
                [0.0],
                received_at=1.02,
                velocity=[0.2],
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.02,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
        on_arbitration_error=_on_error,
    )
    assert not dispatch_buffered_commands(
        driver,
        buffer,
        now=1.02,
        validation_error_type=JointCommandValidationError,
    )
    assert robot.chassis_calls == [(10, 0.0), (11, 0.0)]
    assert driver._locomotion_active is False

    # Subsequent idle cycle still emits no nonzero wheel writes.
    assert not buffer.drain(
        command_queue,
        now=1.04,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
        on_arbitration_error=_on_error,
    )
    assert not dispatch_buffered_commands(
        driver,
        buffer,
        now=1.04,
        validation_error_type=JointCommandValidationError,
    )
    assert robot.chassis_calls == [(10, 0.0), (11, 0.0)]

    # Case 3: a newer valid wheel command arriving AFTER the error stop is accepted.
    robot.chassis_calls.clear()
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=1.06,
                velocity=[0.5, -0.25],
            ),
        )
    )
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left"],
                [0.0],
                received_at=1.06,
                velocity=[0.1],
            ),
        )
    )
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=1.06,
                velocity=[0.2, 0.2],
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.06,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
        on_arbitration_error=_on_error,
    )
    assert dispatch_buffered_commands(
        driver,
        buffer,
        now=1.06,
        validation_error_type=JointCommandValidationError,
    )
    assert robot.chassis_calls == [(10, 0.0), (11, 0.0), (10, 0.2), (11, 0.2)]
    assert driver._locomotion_active is True


def test_valid_wheel_stop_is_not_dropped_by_invalid_arm_command_in_same_cycle() -> None:
    from zerith_h1_pro.driver import WheelCommandValidationError

    robot = _WheelAndArmRobot()
    driver = _wheel_and_arm_driver(robot)
    command_queue: queue.Queue = queue.Queue()
    buffer = ActuatorCommandBuffer()

    # Start active locomotion.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=1.0,
                velocity=[0.5, -0.25],
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.0,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert dispatch_buffered_commands(
        driver,
        buffer,
        now=1.0,
        validation_error_type=JointCommandValidationError,
    )
    assert driver._locomotion_active is True
    robot.chassis_calls.clear()

    # Case 1: valid zero-velocity wheel stop + safety-rejected arm command (kp=0.0) in same cycle.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=1.02,
                velocity=[0.0, 0.0],
            ),
        )
    )
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["right_arm_1"],
                [0.1],
                received_at=1.02,
                kp=[0.0],
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.02,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert dispatch_buffered_commands(
        driver,
        buffer,
        now=1.02,
        validation_error_type=JointCommandValidationError,
    )
    # Valid wheel stop succeeded and cleared active locomotion; invalid arm command was rejected.
    assert robot.chassis_calls == [(10, 0.0), (11, 0.0)]
    assert driver._locomotion_active is False
    assert robot.motor_writes == []
    assert "right_arm_1" not in buffer.shadow

    # Case 2: reactivate locomotion, then send position-only wheel stop + invalid arm command.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=1.04,
                velocity=[0.4, 0.4],
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.04,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert dispatch_buffered_commands(
        driver,
        buffer,
        now=1.04,
        validation_error_type=JointCommandValidationError,
    )
    assert driver._locomotion_active is True
    robot.chassis_calls.clear()

    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=1.06,
            ),
        )
    )
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["right_arm_1"],
                [0.15],
                received_at=1.06,
                kp=[0.0],
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.06,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
    )
    assert dispatch_buffered_commands(
        driver,
        buffer,
        now=1.06,
        validation_error_type=JointCommandValidationError,
    )
    assert robot.chassis_calls == [(10, 0.0), (11, 0.0)]
    assert driver._locomotion_active is False
    assert robot.motor_writes == []

    # Case 3: direct driver.set_command with wheels + kp=0.0 arm joint still stops wheels before raising.
    driver._locomotion_active = True
    robot.chassis_calls.clear()
    with pytest.raises(WheelCommandValidationError, match="refusing kp=0.0"):
        driver.set_command(
            JointCommand(
                name=["wheel_left", "wheel_right", "right_arm_1"],
                position=[0.0, 0.0, 0.1],
                velocity=[0.0, 0.0, 0.0],
                kp=[-1.0, -1.0, 0.0],
            )
        )
    assert robot.chassis_calls == [(10, 0.0), (11, 0.0)]
    assert driver._locomotion_active is False
    assert robot.motor_writes == []


def test_combined_nonzero_wheel_and_unsafe_arm_matches_direct_driver_stop() -> None:
    from zerith_h1_pro.driver import WheelCommandValidationError

    # 1. Direct driver call on combined nonzero wheel + unsafe arm (kp=0.0):
    # rejects the command, writes zero stop only, and leaves locomotion inactive.
    direct_robot = _WheelAndArmRobot()
    direct_driver = _wheel_and_arm_driver(direct_robot)
    direct_driver._locomotion_active = True
    with pytest.raises(WheelCommandValidationError, match="refusing kp=0.0"):
        direct_driver.set_command(
            JointCommand(
                name=["wheel_left", "wheel_right", "right_arm_1"],
                position=[0.0, 0.0, 0.1],
                velocity=[0.5, -0.25, 0.0],
                kp=[-1.0, -1.0, 0.0],
            )
        )
    assert direct_robot.chassis_calls == [(10, 0.0), (11, 0.0)]
    assert direct_robot.motor_writes == []
    assert direct_driver._locomotion_active is False

    # 2. Worker path on the exact same combined command must match direct driver:
    # zero nonzero wheel writes, wheels stopped, locomotion inactive.
    worker_robot = _WheelAndArmRobot()
    worker_driver = _wheel_and_arm_driver(worker_robot)
    worker_driver._locomotion_active = True
    command_queue: queue.Queue = queue.Queue()
    buffer = ActuatorCommandBuffer()
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right", "right_arm_1"],
                [0.0, 0.0, 0.1],
                received_at=1.0,
                velocity=[0.5, -0.25, 0.0],
                kp=[-1.0, -1.0, 0.0],
            ),
        )
    )
    assert not buffer.drain(
        command_queue,
        now=1.0,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
        on_arbitration_error=lambda _exc: worker_driver.stop_locomotion(),
    )
    assert not dispatch_buffered_commands(
        worker_driver,
        buffer,
        now=1.0,
        validation_error_type=JointCommandValidationError,
    )
    assert worker_robot.chassis_calls == direct_robot.chassis_calls
    assert worker_robot.motor_writes == []
    assert worker_driver._locomotion_active is False

    # 3. Even when pre-commit allowlist is disabled (driver-side rejection only),
    # nonzero wheels are dispatched atomically with arms so no nonzero speed leaks.
    dispatch_robot = _WheelAndArmRobot()
    dispatch_driver = _wheel_and_arm_driver(dispatch_robot)
    dispatch_driver._locomotion_active = True
    unfiltered_buffer = ActuatorCommandBuffer(valid_actuators=None)
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right", "unknown_actuator"],
                [0.0, 0.0, 0.1],
                received_at=2.0,
                velocity=[0.5, -0.25, 0.0],
            ),
        )
    )
    assert not unfiltered_buffer.drain(
        command_queue,
        now=2.0,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
        on_arbitration_error=lambda _exc: dispatch_driver.stop_locomotion(),
    )
    assert not dispatch_buffered_commands(
        dispatch_driver,
        unfiltered_buffer,
        now=2.0,
        validation_error_type=JointCommandValidationError,
    )
    assert dispatch_robot.chassis_calls == [(10, 0.0), (11, 0.0)]
    assert dispatch_robot.motor_writes == []
    assert dispatch_driver._locomotion_active is False
    assert "unknown_actuator" not in unfiltered_buffer.shadow


def test_invalid_position_only_wheel_message_does_not_drop_prior_valid_stop() -> None:
    # Case 1: valid zero-velocity wheel stop followed in the same cycle by an invalid
    # position-only message naming wheels + unknown actuator (no velocity field).
    for with_error_callback in (True, False):
        robot = _WheelAndArmRobot()
        driver = _wheel_and_arm_driver(robot)
        driver._locomotion_active = True
        command_queue: queue.Queue = queue.Queue()
        buffer = ActuatorCommandBuffer()

        command_queue.put_nowait(
            (
                "command",
                _command_payload(
                    ["wheel_left", "wheel_right"],
                    [0.0, 0.0],
                    received_at=1.0,
                    velocity=[0.0, 0.0],
                ),
            )
        )
        command_queue.put_nowait(
            (
                "command",
                _command_payload(
                    ["wheel_left", "wheel_right", "unknown_joint"],
                    [0.0, 0.0, 0.1],
                    received_at=1.0,
                ),
            )
        )
        assert not buffer.drain(
            command_queue,
            now=1.0,
            locomotion_owner_until=-math.inf,
            command_timeout=0.25,
            on_arbitration_error=(
                (lambda _exc: driver.stop_locomotion())
                if with_error_callback
                else None
            ),
        )
        assert dispatch_buffered_commands(
            driver,
            buffer,
            now=1.0,
            validation_error_type=JointCommandValidationError,
        )
        assert robot.chassis_calls == [(10, 0.0), (11, 0.0)]
        assert driver._locomotion_active is False

    # Case 2: valid position-only wheel stop followed by invalid position-only wheel+unknown.
    robot2 = _WheelAndArmRobot()
    driver2 = _wheel_and_arm_driver(robot2)
    driver2._locomotion_active = True
    command_queue2: queue.Queue = queue.Queue()
    buffer2 = ActuatorCommandBuffer()
    command_queue2.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=2.0,
            ),
        )
    )
    command_queue2.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right", "unknown_joint"],
                [0.0, 0.0, 0.1],
                received_at=2.0,
            ),
        )
    )
    assert not buffer2.drain(
        command_queue2,
        now=2.0,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
        on_arbitration_error=lambda _exc: driver2.stop_locomotion(),
    )
    assert dispatch_buffered_commands(
        driver2,
        buffer2,
        now=2.0,
        validation_error_type=JointCommandValidationError,
    )
    assert robot2.chassis_calls == [(10, 0.0), (11, 0.0)]
    assert driver2._locomotion_active is False

    # Case 3: valid wheel zero-stop followed by malformed payload:
    # with callback, error handler commits stop first; without callback, queued stop survives.
    for with_error_callback in (True, False):
        robot3 = _WheelAndArmRobot()
        driver3 = _wheel_and_arm_driver(robot3)
        driver3._locomotion_active = True
        command_queue3: queue.Queue = queue.Queue()
        buffer3 = ActuatorCommandBuffer()
        command_queue3.put_nowait(
            (
                "command",
                _command_payload(
                    ["wheel_left", "wheel_right"],
                    [0.0, 0.0],
                    received_at=3.0,
                    velocity=[0.0, 0.0],
                ),
            )
        )
        command_queue3.put_nowait(
            (
                "command",
                {
                    "name": ["wheel_left", "wheel_right"],
                    "position": [0.0, 0.0],
                    "velocity": [0.5],  # malformed length mismatch
                    "effort": [],
                    "kp": [],
                    "kd": [],
                    "received_at": 3.0,
                },
            )
        )
        assert not buffer3.drain(
            command_queue3,
            now=3.0,
            locomotion_owner_until=-math.inf,
            command_timeout=0.25,
            on_arbitration_error=(
                (lambda _exc: driver3.stop_locomotion())
                if with_error_callback
                else None
            ),
        )
        dispatch_buffered_commands(
            driver3,
            buffer3,
            now=3.0,
            validation_error_type=JointCommandValidationError,
        )
        assert robot3.chassis_calls == [(10, 0.0), (11, 0.0)]
        assert driver3._locomotion_active is False
