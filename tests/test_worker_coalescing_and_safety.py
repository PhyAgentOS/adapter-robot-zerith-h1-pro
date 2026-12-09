from __future__ import annotations

import math
import queue
import threading
from enum import IntEnum
from types import SimpleNamespace

import pytest

from forge_msgs import JointCommand, LocomotionCommand
from forge_robot import LocomotionSpec

from zerith_h1_pro.driver import (
    ActuatorWriteError,
    ChassisStopUnconfirmedError,
    ControlModeLostError,
    JointCommandValidationError,
    RobotDisconnectedError,
    WheelCommandValidationError,
    ZerithH1ProDriver,
    decode_motor_error_flag,
    format_motor_error_flag,
)
from zerith_h1_pro.subprocess_node import (
    _drain_output_queue,
    _send_tick_outputs,
    coordinate_parent_shutdown,
)
from zerith_h1_pro.workers import (
    ActuatorCommandBuffer,
    process_command_queue,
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
    return {
        "name": list(names),
        "position": list(position),
        "velocity": list(fields.get("velocity", [])),
        "effort": list(fields.get("effort", [])),
        "kp": list(fields.get("kp", [])),
        "kd": list(fields.get("kd", [])),
        "received_at": received_at,
    }


class _RecordingDriver:
    def __init__(self) -> None:
        self.commands: list[JointCommand] = []
        self.stop_calls = 0

    def set_command(self, command: JointCommand) -> None:
        self.commands.append(command)

    def stop_locomotion(self) -> None:
        self.stop_calls += 1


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
        self.motor_writes: list[tuple[int, float]] = []
        self.chassis_calls: list[tuple[int, float]] = []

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

    def setChassis_low(self, motor_id: int, control: _MotorControl) -> bool:
        self.chassis_calls.append((motor_id, float(control.Speed)))
        return True

    def setMotorControl_low(self, motor_id: int, control: _MotorControl) -> bool:
        self.motor_calls.append(motor_id)
        self.motor_writes.append((motor_id, float(control.Position)))
        return True


def _safety_driver(
    robot: _SafetyRobot,
    *,
    is_follower: bool = True,
    mode: str = "low_level",
    stop_event: threading.Event | None = None,
) -> ZerithH1ProDriver:
    driver = object.__new__(ZerithH1ProDriver)
    driver._robot = robot
    driver._sdk = SimpleNamespace(Motor_Control=_MotorControl)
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
    driver._control_mode_lock = threading.RLock()
    driver._locomotion_lock = threading.Lock()
    driver._sdk_lock = threading.RLock()
    driver._disconnecting = False
    driver._lifecycle_command_active = False
    driver._stop_event = stop_event
    driver._non_action_mode_warned = False
    driver._last_error_flags = {}
    driver.is_follower = is_follower
    driver.wheel_radius_m = 0.08
    driver.wheel_track_width_m = 0.40
    driver.locomotion_max_wheel_speed_radps = 5.0
    driver.locomotion_command_timeout_seconds = 0.25
    driver._locomotion_spec = LocomotionSpec(
        max_vx=0.4,
        max_wz=1.0,
        allow_lateral=False,
    )
    driver._locomotion_active = False
    driver._locomotion_timeout_latched = False
    driver._last_locomotion_command_at = None
    driver._chassis_stop_unconfirmed = False
    driver.get_current_control_mode = lambda: mode  # type: ignore[method-assign]
    driver.get_init_state = lambda: "Init_Complete"  # type: ignore[method-assign]
    return driver


def _run_cycle(
    driver: ZerithH1ProDriver | _RecordingDriver,
    command_queue: queue.Queue,
    buffer: ActuatorCommandBuffer,
    now: float,
) -> bool:
    return process_command_queue(
        driver,
        command_queue,
        buffer,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
        validation_error_type=JointCommandValidationError,
        clock=lambda: now,
    )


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
    all_actuators = {name for names in controllers.values() for name in names}
    joint_fps = 50
    period = 1.0 / joint_fps
    cycles = 100
    command_queue: queue.Queue = queue.Queue(maxsize=32)
    buffer = ActuatorCommandBuffer(position_deadband=1e-9, keepalive_seconds=10.0)
    driver = _RecordingDriver()
    expected_by_actuator: dict[str, set[float]] = {name: set() for name in all_actuators}

    for cycle in range(cycles):
        now = cycle * period
        for controller_index, names in enumerate(controllers.values()):
            value = 0.0005 * (cycle + controller_index)
            for name in names:
                expected_by_actuator[name].add(value)
            command_queue.put_nowait(
                ("command", _command_payload(names, [value for _ in names], received_at=now))
            )
        assert not _run_cycle(driver, command_queue, buffer, now)
        assert set(buffer.shadow) == all_actuators

    assert len(driver.commands) == cycles
    assert len(driver.commands) / (cycles * period) <= joint_fps
    assert driver.stop_calls == 0

    written_by_actuator: dict[str, set[float]] = {name: set() for name in all_actuators}
    for command in driver.commands:
        assert len(set(command.name)) == len(command.name)
        assert set(command.name) <= all_actuators
        for name, position in zip(command.name, command.position, strict=True):
            written_by_actuator[name].add(position)
    for name in all_actuators:
        assert written_by_actuator[name] == expected_by_actuator[name], name


def test_deadband_keepalive_and_wheel_non_replay() -> None:
    robot = _SafetyRobot()
    driver = _safety_driver(robot)
    command_queue: queue.Queue = queue.Queue()
    buffer = ActuatorCommandBuffer(position_deadband=1e-5, keepalive_seconds=0.20)

    def send_arm(now: float, position: float, **fields: list[float]) -> int:
        before = len(robot.motor_writes)
        command_queue.put_nowait(
            ("command", _command_payload(["right_arm_1"], [position], received_at=now, **fields))
        )
        assert not _run_cycle(driver, command_queue, buffer, now)
        return len(robot.motor_writes) - before

    assert send_arm(0.0, 0.5) == 1
    assert send_arm(0.01, 0.5) == 0
    assert send_arm(0.05, 0.500005) == 0
    assert send_arm(0.10, 0.50002) == 1
    assert send_arm(0.11, 0.50002) == 0
    assert send_arm(0.30, 0.50002) == 1  # keepalive refresh
    assert send_arm(0.31, 0.50002, kp=[12.0]) == 1
    assert send_arm(0.32, 0.50002, kp=[12.0]) == 0
    assert send_arm(0.33, 0.50002) == 1  # omitting kp resets back to default

    # Wheel commands bypass the shadow table and never replay on idle cycles.
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=0.34,
                velocity=[0.2, 0.2],
            ),
        )
    )
    assert not _run_cycle(driver, command_queue, buffer, 0.34)
    assert robot.chassis_calls == [(10, 0.2), (11, 0.2)]
    assert "wheel_left" not in buffer.shadow
    assert "wheel_right" not in buffer.shadow

    assert not _run_cycle(driver, command_queue, buffer, 0.36)
    assert robot.chassis_calls == [(10, 0.2), (11, 0.2)]


def test_follower_control_mode_loss_raises_with_diagnostics() -> None:
    robot = _SafetyRobot(error_flags={2: 3})
    driver = _safety_driver(robot, mode="uninitialized")

    with pytest.raises(ControlModeLostError) as excinfo:
        driver.set_command(JointCommand(name=["right_arm_1"], position=[0.1]))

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
        driver.set_command(JointCommand(name=["right_arm_1"], position=[0.1]))

    assert robot.motor_calls == []


def test_missing_is_robot_connected_method_is_treated_as_connected() -> None:
    class _NoConnectRobot:
        def __init__(self) -> None:
            self.motor_calls: list[int] = []

        def getMotorState(self, motor_id: int):
            return True, SimpleNamespace(Position_Actual=0.0, Speed_Actual=0.0, Error_flag=0)

        def setMotorControl_low(self, motor_id: int, control: _MotorControl) -> bool:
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
        self.fail_ids: set[int] = set()
        self.positions = {0: 0.1, 1: 0.2}
        self.velocities = {0: 0.05, 1: -0.04}
        self.error_flags = {0: 3, 1: 0}

    def getMotorState(self, motor_id: int):
        if motor_id in self.fail_ids:
            return False, None
        return True, SimpleNamespace(
            Position_Actual=self.positions[motor_id],
            Speed_Actual=self.velocities[motor_id],
            Error_flag=self.error_flags[motor_id],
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


def test_joint_loop_and_worker_suppress_startup_zeros_and_incomplete_snapshots() -> None:
    robot = _JointLoopRobot()
    driver = _joint_loop_driver(robot)
    output_queue: queue.Queue = queue.Queue(maxsize=4)
    last_seq: int | None = None

    # 1. Startup before first valid read: seq=0 must not publish all-zero fallback.
    last_seq = publish_fresh_joint_state(driver, output_queue, last_seq)
    assert last_seq is None
    assert output_queue.empty()

    # 2. Partial startup failure (one motor fails) stays withheld.
    robot.fail_ids = {1}
    assert driver._read_joint_state_once() is False
    assert driver._state_seq == 0
    assert driver._consecutive_read_failures == 1
    last_seq = publish_fresh_joint_state(driver, output_queue, last_seq)
    assert last_seq is None
    assert output_queue.empty()

    # 3. First complete read advances seq to 1 and publishes measured state.
    robot.fail_ids.clear()
    assert driver._read_joint_state_once() is True
    assert driver._state_seq == 1
    assert driver._consecutive_read_failures == 0
    assert driver._last_error_flags == {"right_arm_1": 3, "right_arm_2": 0}
    last_seq = publish_fresh_joint_state(driver, output_queue, last_seq)
    assert last_seq == 1
    kind, first = output_queue.get_nowait()
    assert kind == "joint_state"
    assert first["position"] == pytest.approx([0.1, 0.2])
    assert first["velocity"] == pytest.approx([0.05, -0.04])

    # 4. Partial read failure after valid sample withholds snapshot (no cached pos + 0 vel)
    # while still tracking error flag updates on readable motors.
    robot.positions[0] = 0.15
    robot.error_flags[0] = 8
    robot.fail_ids = {1}
    assert driver._read_joint_state_once() is False
    assert driver._state_seq == 1
    assert driver._consecutive_read_failures == 1
    assert driver._last_error_flags == {"right_arm_1": 8, "right_arm_2": 0}
    last_seq = publish_fresh_joint_state(driver, output_queue, last_seq)
    assert last_seq == 1
    assert output_queue.empty()

    # 5. All-motor failure also freezes seq.
    robot.fail_ids = {0, 1}
    assert driver._read_joint_state_once() is False
    assert driver._state_seq == 1
    assert driver._consecutive_read_failures == 2

    # 6. Recovery publishes fresh measured state under seq=2.
    robot.fail_ids.clear()
    robot.positions[1] = 0.25
    robot.velocities[1] = -0.02
    assert driver._read_joint_state_once() is True
    assert driver._state_seq == 2
    assert driver._consecutive_read_failures == 0
    last_seq = publish_fresh_joint_state(driver, output_queue, last_seq)
    assert last_seq == 2
    kind, recovered = output_queue.get_nowait()
    assert kind == "joint_state"
    assert recovered["position"] == pytest.approx([0.15, 0.25])
    assert recovered["velocity"] == pytest.approx([0.05, -0.02])


def test_subprocess_emits_joint_state_and_images_once() -> None:
    output_queue: queue.Queue = queue.Queue()
    state_payload = {"name": ["right_arm_1"], "position": [0.1], "velocity": [0.0], "effort": []}
    output_queue.put(("joint_state", state_payload))

    latest_state_payload, saw_error = _drain_output_queue(output_queue, latest_images={})
    assert saw_error is False
    assert latest_state_payload == state_payload

    class _Node:
        def __init__(self) -> None:
            self.sent: list[tuple[str, object]] = []

        def send_output(self, output_id: str, payload: object) -> None:
            self.sent.append((output_id, payload))

    node = _Node()
    images = {"camera/color": "frame"}
    fresh = _send_tick_outputs(
        node,
        latest_joint_state_arrow="fresh-arrow",
        has_fresh_joint_state=True,
        latest_images=images,
    )
    assert fresh is False
    assert images == {}
    assert node.sent == [("joint_state", "fresh-arrow"), ("camera/color", "frame")]

    fresh = _send_tick_outputs(
        node,
        latest_joint_state_arrow="fresh-arrow",
        has_fresh_joint_state=fresh,
        latest_images=images,
    )
    assert fresh is False
    assert len(node.sent) == 2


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

    driver.control_mode = "uninitialized"
    with pytest.raises(ValueError, match="follower control_mode"):
        driver.connect()


def test_disconnect_in_error_state_escalates_only_when_locomotion_active() -> None:
    for active in (False, True):
        robot = _SafetyRobot(error_flags={2: 8})
        driver = _safety_driver(robot, mode="low_level")
        driver._lifecycle_lock = threading.Lock()
        driver._stop_bg_threads = False
        driver._bg_threads = []
        driver.init_on_connect = False
        driver._camera_client = None
        driver._locomotion_active = active
        driver.get_init_state = lambda: "Error_State"  # type: ignore[method-assign]
        reset_calls: list[str] = []
        driver.move_to_reset_position = lambda: reset_calls.append("reset")  # type: ignore[method-assign]

        if active:
            with pytest.raises(RuntimeError, match="physical E-stop required"):
                driver.disconnect()
            assert driver.chassis_stop_unconfirmed is True
        else:
            driver.disconnect()
            assert driver.chassis_stop_unconfirmed is False
        assert robot.chassis_calls == []
        assert reset_calls == []
        assert driver._robot is None


def test_set_command_refuses_zero_stiffness_without_torque_on_arm_actuators() -> None:
    robot = _SafetyRobot()
    driver = _safety_driver(robot, mode="low_level")
    driver._enum_map["right_gripper"] = 9

    with pytest.raises(JointCommandValidationError, match="refusing kp=0.0"):
        driver.set_command(JointCommand(name=["right_arm_1"], position=[0.1], kp=[0.0]))
    assert robot.motor_calls == []

    driver.set_command(JointCommand(name=["right_arm_1"], position=[0.1], kp=[-1.0]))
    driver.set_command(JointCommand(name=["right_gripper"], position=[0.04], kp=[0.0]))
    driver.set_command(JointCommand(name=["right_arm_1"], position=[0.1], kp=[0.0], effort=[2.0]))
    assert len(robot.motor_calls) == 3


def test_position_only_wheel_command_stops_wheels_through_worker_and_driver() -> None:
    robot = _SafetyRobot()
    driver = _safety_driver(robot)
    command_queue: queue.Queue = queue.Queue()
    buffer = ActuatorCommandBuffer()

    # Cycle 1: drive wheels with nonzero velocity.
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
    assert not _run_cycle(driver, command_queue, buffer, 1.0)
    assert robot.chassis_calls == [(10, 0.5), (11, -0.25)]
    assert driver._locomotion_active is True

    # Cycle 2: position-only command naming both wheels + arm stops locomotion and writes arm.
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
    assert not _run_cycle(driver, command_queue, buffer, 1.02)
    assert robot.chassis_calls == [(10, 0.5), (11, -0.25), (10, 0.0), (11, 0.0)]
    assert robot.motor_writes == [(2, pytest.approx(0.25))]
    assert driver._locomotion_active is False

    # Cycle 3: pure-wheel position-only stop (no arm joints) also stops cleanly without ValidationError.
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
    assert not _run_cycle(driver, command_queue, buffer, 1.04)
    assert driver._locomotion_active is True

    command_queue.put_nowait(
        ("command", _command_payload(["wheel_left", "wheel_right"], [0.0, 0.0], received_at=1.06))
    )
    assert not _run_cycle(driver, command_queue, buffer, 1.06)
    assert robot.chassis_calls[-2:] == [(10, 0.0), (11, 0.0)]
    assert driver._locomotion_active is False


def test_rejected_command_does_not_block_subsequent_valid_command() -> None:
    robot = _SafetyRobot()
    driver = _safety_driver(robot)
    command_queue: queue.Queue = queue.Queue()
    buffer = ActuatorCommandBuffer()

    # Cycle 1: unknown actuator is rejected by driver and removed from buffer.
    command_queue.put_nowait(
        ("command", _command_payload(["unknown_actuator"], [0.1], received_at=1.0))
    )
    assert not _run_cycle(driver, command_queue, buffer, 1.0)
    assert robot.motor_writes == []
    assert "unknown_actuator" not in buffer.shadow

    # Cycle 2: valid arm command immediately reaches the SDK.
    command_queue.put_nowait(
        ("command", _command_payload(["right_arm_1"], [0.2], received_at=1.02))
    )
    assert not _run_cycle(driver, command_queue, buffer, 1.02)
    assert robot.motor_writes == [(2, pytest.approx(0.2))]

    # Cycle 3: rejected kp=0.0 update reverts right_arm_1 to its last accepted state.
    command_queue.put_nowait(
        ("command", _command_payload(["right_arm_1"], [0.25], received_at=1.04, kp=[0.0]))
    )
    assert not _run_cycle(driver, command_queue, buffer, 1.04)
    assert buffer.shadow["right_arm_1"] == {"position": 0.2}

    # Cycle 4: next valid command reaches the SDK immediately.
    command_queue.put_nowait(
        ("command", _command_payload(["right_arm_2"], [-0.3], received_at=1.06))
    )
    assert not _run_cycle(driver, command_queue, buffer, 1.06)
    assert robot.motor_writes == [(2, pytest.approx(0.2)), (3, pytest.approx(-0.3))]


def test_error_triggered_wheel_stop_does_not_replay_prior_wheel_speeds() -> None:
    robot = _SafetyRobot()
    driver = _safety_driver(robot)
    command_queue: queue.Queue = queue.Queue()
    buffer = ActuatorCommandBuffer()

    # Valid wheel speed followed in the same cycle by an invalid wheel command triggers stop;
    # no stale nonzero wheel speed may be written after that stop.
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
        ("command", _command_payload(["wheel_left"], [0.0], received_at=1.0, velocity=[0.2]))
    )
    assert not _run_cycle(driver, command_queue, buffer, 1.0)
    assert robot.chassis_calls == [(10, 0.5), (11, -0.25), (10, 0.0), (11, 0.0)]
    assert driver._locomotion_active is False

    # Idle next cycle writes nothing.
    assert not _run_cycle(driver, command_queue, buffer, 1.02)
    assert robot.chassis_calls == [(10, 0.5), (11, -0.25), (10, 0.0), (11, 0.0)]

    # Newer valid wheel command after an error stop is still accepted.
    robot.chassis_calls.clear()
    command_queue.put_nowait(
        (
            "command",
            {
                "name": ["wheel_left", "wheel_right"],
                "position": [0.0, 0.0],
                "velocity": [0.5],  # malformed length mismatch -> stop
                "effort": [],
                "kp": [],
                "kd": [],
                "received_at": 1.04,
            },
        )
    )
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=1.04,
                velocity=[0.2, 0.2],
            ),
        )
    )
    assert not _run_cycle(driver, command_queue, buffer, 1.04)
    assert robot.chassis_calls == [(10, 0.0), (11, 0.0), (10, 0.2), (11, 0.2)]
    assert driver._locomotion_active is True


def test_valid_wheel_stop_survives_same_cycle_invalid_arm_or_invalid_pos_only_wheel() -> None:
    # 1. Valid wheel zero-stop + safety-rejected arm (kp=0.0) in the same cycle.
    robot1 = _SafetyRobot()
    driver1 = _safety_driver(robot1)
    driver1._locomotion_active = True
    q1: queue.Queue = queue.Queue()
    buf1 = ActuatorCommandBuffer()
    q1.put_nowait(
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
    q1.put_nowait(
        ("command", _command_payload(["right_arm_1"], [0.1], received_at=1.0, kp=[0.0]))
    )
    assert not _run_cycle(driver1, q1, buf1, 1.0)
    assert robot1.chassis_calls == [(10, 0.0), (11, 0.0)]
    assert driver1._locomotion_active is False
    assert robot1.motor_writes == []

    # 2. Valid wheel zero-stop followed by invalid position-only wheel+unknown message.
    robot2 = _SafetyRobot()
    driver2 = _safety_driver(robot2)
    driver2._locomotion_active = True
    q2: queue.Queue = queue.Queue()
    buf2 = ActuatorCommandBuffer()
    q2.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=2.0,
                velocity=[0.0, 0.0],
            ),
        )
    )
    q2.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right", "unknown_joint"],
                [0.0, 0.0, 0.1],
                received_at=2.0,
            ),
        )
    )
    assert not _run_cycle(driver2, q2, buf2, 2.0)
    assert robot2.chassis_calls == [(10, 0.0), (11, 0.0)]
    assert driver2._locomotion_active is False


def test_combined_nonzero_wheel_and_unsafe_arm_matches_direct_driver_stop() -> None:
    # Direct driver call: refuses command, writes zero stop only, clears locomotion.
    direct_robot = _SafetyRobot()
    direct_driver = _safety_driver(direct_robot)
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

    # Worker path on the exact same combined command matches direct driver identically.
    worker_robot = _SafetyRobot()
    worker_driver = _safety_driver(worker_robot)
    worker_driver._locomotion_active = True
    q: queue.Queue = queue.Queue()
    buf = ActuatorCommandBuffer()
    q.put_nowait(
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
    assert not _run_cycle(worker_driver, q, buf, 1.0)
    assert worker_robot.chassis_calls == direct_robot.chassis_calls
    assert worker_robot.motor_writes == []
    assert worker_driver._locomotion_active is False


def test_process_command_queue_reads_fresh_clock_per_wheel_command() -> None:
    # 1. Forward case: a stop arriving DURING the first wheel write has received_at
    # later than the cycle start; a fresh per-item clock must accept and execute it.
    clock_now = [10.000]
    q1: queue.Queue = queue.Queue()
    enqueued_stop = [False]

    class _CallbackRobot(_SafetyRobot):
        def setChassis_low(self, motor_id: int, control: _MotorControl) -> bool:
            ok = super().setChassis_low(motor_id, control)
            if not enqueued_stop[0] and motor_id == 11 and float(control.Speed) == 0.5:
                enqueued_stop[0] = True
                clock_now[0] = 10.005
                q1.put_nowait(
                    (
                        "command",
                        _command_payload(
                            ["wheel_left", "wheel_right"],
                            [0.0, 0.0],
                            received_at=10.005,
                            velocity=[0.0, 0.0],
                        ),
                    )
                )
            return ok

    robot1 = _CallbackRobot()
    driver1 = _safety_driver(robot1)
    buf1 = ActuatorCommandBuffer()
    q1.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=9.999,
                velocity=[0.5, 0.5],
            ),
        )
    )
    assert not process_command_queue(
        driver1,
        q1,
        buf1,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
        validation_error_type=JointCommandValidationError,
        clock=lambda: clock_now[0],
    )
    assert q1.empty()
    assert robot1.chassis_calls == [(10, 0.5), (11, 0.5), (10, 0.0), (11, 0.0)]
    assert driver1._locomotion_active is False

    # 2. Reverse case: if the first write stalls 300 ms (> 250 ms command_timeout),
    # a second queued nonzero wheel command becomes stale and must NOT execute;
    # genuinely future timestamps are also still rejected.
    clock_now2 = [10.000]
    stalled_once = [False]

    class _SlowWriteRobot(_SafetyRobot):
        def setChassis_low(self, motor_id: int, control: _MotorControl) -> bool:
            ok = super().setChassis_low(motor_id, control)
            if not stalled_once[0] and motor_id == 11:
                stalled_once[0] = True
                clock_now2[0] += 0.300
            return ok

    robot2 = _SlowWriteRobot()
    driver2 = _safety_driver(robot2)
    q2: queue.Queue = queue.Queue()
    buf2 = ActuatorCommandBuffer()
    q2.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=9.990,
                velocity=[0.5, 0.5],
            ),
        )
    )
    q2.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=9.990,  # 310 ms old once clock hits 10.300 -> stale
                velocity=[0.6, 0.6],
            ),
        )
    )
    q2.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=10.500,  # future relative to 10.300 -> rejected
                velocity=[0.7, 0.7],
            ),
        )
    )
    assert not process_command_queue(
        driver2,
        q2,
        buf2,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
        validation_error_type=JointCommandValidationError,
        clock=lambda: clock_now2[0],
    )
    assert robot2.chassis_calls == [(10, 0.5), (11, 0.5)]


def test_invalid_arm_message_does_not_discard_other_controllers_in_same_cycle() -> None:
    robot = _SafetyRobot()
    driver = _safety_driver(robot)
    q: queue.Queue = queue.Queue()
    buf = ActuatorCommandBuffer()

    # Controller A sends a valid update for right_arm_1; Controller B sends an
    # invalid zero-stiffness command for right_arm_2 and an unknown actuator in the same cycle.
    q.put_nowait(
        ("command", _command_payload(["right_arm_1"], [0.2], received_at=1.0))
    )
    q.put_nowait(
        ("command", _command_payload(["right_arm_2"], [0.3], received_at=1.0, kp=[0.0]))
    )
    q.put_nowait(
        ("command", _command_payload(["unknown_actuator"], [0.1], received_at=1.0))
    )
    assert not _run_cycle(driver, q, buf, 1.0)
    assert robot.motor_writes == [(2, pytest.approx(0.2))]
    assert list(buf.shadow) == ["right_arm_1"]
    assert buf.shadow["right_arm_1"] == {"position": 0.2}


def test_parent_shutdown_prevents_subsequent_queued_nonzero_wheel_and_arm_writes() -> None:
    # 1. Deterministic handoff: parent calls coordinate_parent_shutdown right after
    # the first wheel zero-stop completes; queued 0.4 rad/s wheel and arm commands
    # must NOT execute after stop_event is set.
    events: list[tuple[object, ...]] = []
    stop_event = threading.Event()
    raw_gate = threading.Lock()
    locomotion_queue: queue.Queue = queue.Queue(maxsize=1)
    command_queue: queue.Queue = queue.Queue(maxsize=32)
    shutdown_triggered = [False]

    class _RecordingGate:
        def __enter__(self) -> None:
            raw_gate.acquire()

        def __exit__(self, exc_type, exc, tb) -> None:
            raw_gate.release()
            if not shutdown_triggered[0]:
                shutdown_triggered[0] = True
                ok = coordinate_parent_shutdown(
                    is_follower=True,
                    locomotion_queue=locomotion_queue,
                    locomotion_gate=raw_gate,
                    stop_event=stop_event,
                )
                assert ok is True
                events.append(("stop_event_set", stop_event.is_set()))

    class _TracingRobot(_SafetyRobot):
        def setChassis_low(self, motor_id: int, control: _MotorControl) -> bool:
            events.append(("chassis", motor_id, float(control.Speed)))
            return super().setChassis_low(motor_id, control)

        def setMotorControl_low(self, motor_id: int, control: _MotorControl) -> bool:
            events.append(("motor", motor_id, float(control.Position)))
            return super().setMotorControl_low(motor_id, control)

    robot = _TracingRobot()
    driver = _safety_driver(robot)
    buf = ActuatorCommandBuffer()
    now = 10.0
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=now,
                velocity=[0.0, 0.0],
            ),
        )
    )
    command_queue.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=now,
                velocity=[0.4, 0.4],
            ),
        )
    )
    command_queue.put_nowait(
        ("command", _command_payload(["right_arm_1"], [0.25], received_at=now))
    )

    assert not process_command_queue(
        driver,
        command_queue,
        buf,
        locomotion_owner_until=-math.inf,
        command_timeout=0.25,
        validation_error_type=JointCommandValidationError,
        clock=lambda: now,
        stop_event=stop_event,
        locomotion_gate=_RecordingGate(),
    )

    stop_idx = events.index(("stop_event_set", True))
    assert events[:stop_idx] == [("chassis", 10, 0.0), ("chassis", 11, 0.0)]
    assert events[stop_idx + 1 :] == []
    assert driver._locomotion_active is False

    # 2. Concurrent two-thread mutex check: parent shutdown waits for an in-flight
    # wheel write holding locomotion_gate, sets stop_event, and blocks queued 0.4 rad/s.
    stop_event2 = threading.Event()
    gate2 = threading.Lock()
    loco_q2: queue.Queue = queue.Queue(maxsize=1)
    cmd_q2: queue.Queue = queue.Queue(maxsize=32)
    in_flight = threading.Event()
    release_first_write = threading.Event()
    parent_finished = threading.Event()
    events2: list[tuple[object, ...]] = []
    first_write_seen = [False]

    class _InFlightRobot(_SafetyRobot):
        def setChassis_low(self, motor_id: int, control: _MotorControl) -> bool:
            events2.append(("chassis", motor_id, float(control.Speed)))
            if not first_write_seen[0] and motor_id == 10:
                first_write_seen[0] = True
                in_flight.set()
                assert release_first_write.wait(timeout=2.0)
            return super().setChassis_low(motor_id, control)

    robot2 = _InFlightRobot()
    driver2 = _safety_driver(robot2)
    buf2 = ActuatorCommandBuffer()
    cmd_q2.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=now,
                velocity=[0.0, 0.0],
            ),
        )
    )
    cmd_q2.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=now,
                velocity=[0.4, 0.4],
            ),
        )
    )

    def _run_parent_shutdown() -> None:
        assert in_flight.wait(timeout=2.0)
        ok = coordinate_parent_shutdown(
            is_follower=True,
            locomotion_queue=loco_q2,
            locomotion_gate=gate2,
            stop_event=stop_event2,
            gate_timeout=2.0,
        )
        assert ok is True
        events2.append(("stop_event_set", stop_event2.is_set()))
        parent_finished.set()

    parent_thread = threading.Thread(target=_run_parent_shutdown)
    worker_thread = threading.Thread(
        target=process_command_queue,
        args=(driver2, cmd_q2, buf2),
        kwargs={
            "locomotion_owner_until": -math.inf,
            "command_timeout": 0.25,
            "validation_error_type": JointCommandValidationError,
            "clock": lambda: now,
            "stop_event": stop_event2,
            "locomotion_gate": gate2,
        },
    )
    parent_thread.start()
    worker_thread.start()
    assert in_flight.wait(timeout=2.0)
    # Parent is blocked on locomotion_gate while the first write is in flight.
    assert not stop_event2.is_set()
    release_first_write.set()
    parent_thread.join(timeout=2.0)
    worker_thread.join(timeout=2.0)
    assert parent_finished.is_set()
    assert stop_event2.is_set()
    # After stop_event2 is set, zero writes of any kind occurred.
    stop_idx2 = events2.index(("stop_event_set", True))
    assert events2[stop_idx2 + 1 :] == []


def test_shutdown_timeout_during_sdk_connect_check_aborts_motion_writes_but_keeps_stops() -> None:
    # 1. Exact timeout sequence: worker acquires locomotion_gate, passes the
    # pre-dispatch stop_event check, and stalls inside isRobotConnected() past
    # coordinate_parent_shutdown(gate_timeout=0.05). Parent times out and sets
    # stop_event; once isRobotConnected() returns, neither wheel nor arm writes
    # may execute for the in-flight command or any queued follow-up command.
    stop_event = threading.Event()
    gate = threading.Lock()
    loco_q: queue.Queue = queue.Queue(maxsize=1)
    cmd_q: queue.Queue = queue.Queue(maxsize=32)
    in_connect_check = threading.Event()
    release_connect_check = threading.Event()
    parent_timed_out: list[bool] = []

    class _BlockingConnectRobot(_SafetyRobot):
        def isRobotConnected(self) -> bool:
            in_connect_check.set()
            assert release_connect_check.wait(timeout=2.0)
            return True

    robot = _BlockingConnectRobot()
    driver = _safety_driver(robot, stop_event=stop_event)
    buf = ActuatorCommandBuffer()
    now = 20.0
    cmd_q.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right", "right_arm_1"],
                [0.0, 0.0, 0.25],
                received_at=now,
                velocity=[0.4, 0.4, 0.0],
            ),
        )
    )
    cmd_q.put_nowait(
        (
            "command",
            _command_payload(
                ["wheel_left", "wheel_right"],
                [0.0, 0.0],
                received_at=now,
                velocity=[0.5, 0.5],
            ),
        )
    )

    def _run_parent_timeout_shutdown() -> None:
        assert in_connect_check.wait(timeout=2.0)
        acquired = coordinate_parent_shutdown(
            is_follower=True,
            locomotion_queue=loco_q,
            locomotion_gate=gate,
            stop_event=stop_event,
            gate_timeout=0.05,
        )
        parent_timed_out.append(not acquired)
        release_connect_check.set()

    parent_thread = threading.Thread(target=_run_parent_timeout_shutdown)
    worker_thread = threading.Thread(
        target=process_command_queue,
        args=(driver, cmd_q, buf),
        kwargs={
            "locomotion_owner_until": -math.inf,
            "command_timeout": 0.25,
            "validation_error_type": JointCommandValidationError,
            "clock": lambda: now,
            "stop_event": stop_event,
            "locomotion_gate": gate,
        },
    )
    parent_thread.start()
    worker_thread.start()
    parent_thread.join(timeout=2.0)
    worker_thread.join(timeout=2.0)

    assert parent_timed_out == [True]
    assert stop_event.is_set() is True
    assert robot.chassis_calls == []
    assert robot.motor_writes == []
    assert driver._locomotion_active is False

    # 2. With stop_event already set: explicit zero-speed wheel stop still
    # executes while arm motion in the same command is dropped; lifecycle
    # cleanup moves (_lifecycle_command_active=True) are still allowed.
    driver._locomotion_active = True
    driver.set_command(
        JointCommand(
            name=["wheel_left", "wheel_right", "right_arm_1"],
            position=[0.0, 0.0, 0.25],
            velocity=[0.0, 0.0, 0.0],
        )
    )
    assert robot.chassis_calls == [(10, 0.0), (11, 0.0)]
    assert robot.motor_writes == []
    assert driver._locomotion_active is False

    driver._lifecycle_command_active = True
    try:
        driver.set_command(JointCommand(name=["right_arm_1"], position=[0.1]))
    finally:
        driver._lifecycle_command_active = False
    assert robot.motor_writes == [(2, pytest.approx(0.1))]

    # 3. Locomotion path parity: if stop_event fires during a blocking
    # get_current_control_mode() check, nonzero set_locomotion_command is
    # dropped while explicit zero-speed stop still writes both wheels.
    stop_event3 = threading.Event()
    robot3 = _SafetyRobot()
    driver3 = _safety_driver(robot3, stop_event=stop_event3)
    mode_calls = [0]

    def _mode_triggering_shutdown() -> str:
        mode_calls[0] += 1
        if mode_calls[0] == 2:
            # Fires inside _set_chassis_low_confirmed_locked before wheel_left write.
            stop_event3.set()
        return "low_level"

    driver3.get_current_control_mode = _mode_triggering_shutdown  # type: ignore[method-assign]
    driver3.set_locomotion_command(LocomotionCommand(vx=0.2, vy=0.0, wz=0.0))
    assert stop_event3.is_set() is True
    assert robot3.chassis_calls == []
    assert driver3._locomotion_active is False

    driver3.set_locomotion_command(LocomotionCommand(vx=0.0, vy=0.0, wz=0.0))
    assert robot3.chassis_calls == [(10, 0.0), (11, 0.0)]
    assert driver3._locomotion_active is False


@pytest.mark.parametrize("input_kind", ["joint", "locomotion"])
@pytest.mark.parametrize("fault", ["false", "exception"])
@pytest.mark.parametrize("confirm_stop", [True, False])
def test_wheel_write_failure_during_shutdown_is_compensated_and_reported(
    input_kind: str, fault: str, confirm_stop: bool,
) -> None:
    stop_event = threading.Event()

    class Robot(_SafetyRobot):
        def setChassis_low(self, motor_id: int, control: _MotorControl) -> bool:
            super().setChassis_low(motor_id, control)
            if len(self.chassis_calls) == 1:
                stop_event.set()  # The SDK call was already in flight.
                if fault == "exception":
                    raise OSError("missing acknowledgement")
                return False
            return confirm_stop or motor_id != 10

    robot = Robot()
    driver = _safety_driver(robot, stop_event=stop_event)
    buf = ActuatorCommandBuffer()
    error = RuntimeError if confirm_stop else ChassisStopUnconfirmedError
    message = "missing acknowledgement" if fault == "exception" else "SDK returned false"
    with pytest.raises(error, match=message if confirm_stop else "Physical E-stop"):
        if input_kind == "joint":
            commands = queue.Queue()
            payload = _command_payload(
                ["wheel_left", "wheel_right", "right_arm_1"],
                [0, 0, 0.2], velocity=[0.4, 0.4, 0], received_at=1.0,
            )
            commands.put(("command", payload))
            _run_cycle(driver, commands, buf, 1.0)
        else:
            driver.set_locomotion_command(LocomotionCommand(vx=0.04, vy=0, wz=0))
    assert [i for i, _ in robot.chassis_calls] == [10, 10, 11]
    assert robot.chassis_calls[0][1] > 0
    assert robot.chassis_calls[1:] == [(10, 0.0), (11, 0.0)]
    assert not robot.motor_writes and not buf.shadow
    assert driver.chassis_stop_unconfirmed == (not confirm_stop)
    assert driver._locomotion_active == (not confirm_stop)


def test_joint_backlog_yields_and_flushes_valid_arms_before_next_cycle() -> None:
    now = [1.0]
    wheel = _command_payload(
        ["wheel_left", "wheel_right"], [0, 0], velocity=[0.4, 0.4], received_at=1.0,
    )
    q = queue.Queue(maxsize=32)
    q.put(("command", _command_payload(["right_arm_1"], [0.2], received_at=1.0)))
    q.put(("command", wheel))

    class Driver(_RecordingDriver):
        def set_command(self, command: JointCommand) -> None:
            super().set_command(command)
            if "wheel_left" in command.name:
                now[0] += 0.021
                if len(self.commands) < 8:  # Finite even if the drain regresses.
                    q.put_nowait(("command", wheel))

    driver = Driver()
    buf = ActuatorCommandBuffer()
    opts = dict(
        command_timeout=0.25, validation_error_type=JointCommandValidationError,
        clock=lambda: now[0], drain_seconds=0.02,
    )
    process_command_queue(driver, q, buf, locomotion_owner_until=-math.inf, **opts)
    assert [cmd.name for cmd in driver.commands] == [wheel["name"], ["right_arm_1"]]
    assert not q.empty()
    # Next cycle, locomotion owns the wheels after a priority stop.
    process_command_queue(driver, q, buf, locomotion_owner_until=now[0] + 0.25, **opts)
    assert q.empty()
    assert len(driver.commands) == 2


@pytest.mark.parametrize("interrupted_motor", [10, 11])
def test_acknowledged_wheel_motion_is_stopped_when_shutdown_arrives_mid_command(
    interrupted_motor: int,
) -> None:
    stop_event = threading.Event()

    class Robot(_SafetyRobot):
        def setChassis_low(self, motor_id: int, control: _MotorControl) -> bool:
            super().setChassis_low(motor_id, control)
            if motor_id == interrupted_motor:
                stop_event.set()
            return True

    robot = Robot()
    driver = _safety_driver(robot, stop_event=stop_event)
    driver.set_command(JointCommand(
        name=["wheel_left", "wheel_right", "right_arm_1"], position=[0, 0, 0.2],
        velocity=[0.4, 0.4, 0],
    ))
    expected = [(10, 0.4)] if interrupted_motor == 10 else [(10, 0.4), (11, 0.4)]
    assert robot.chassis_calls == [*expected, (10, 0.0), (11, 0.0)]
    assert not robot.motor_writes
    assert not driver._locomotion_active and not driver.chassis_stop_unconfirmed


def test_combined_write_and_buffered_updates_preserve_order_and_never_replay_wheels() -> None:
    robot = _SafetyRobot()
    driver = _safety_driver(robot)
    buf = ActuatorCommandBuffer()
    q = queue.Queue()
    for payload in (
        _command_payload(["right_arm_1", "right_arm_2"], [0.1, 0.15], received_at=1),
        _command_payload(["wheel_left", "wheel_right", "right_arm_1"], [0, 0, 0.2],
                         velocity=[0.4, 0.4, 0], received_at=1),
        _command_payload(["right_arm_1"], [0.3], received_at=1),
    ):
        q.put(("command", payload))
    _run_cycle(driver, q, buf, 1.0)
    assert robot.motor_writes == [(2, 0.2), (2, 0.3), (3, 0.15)]
    _run_cycle(driver, q, buf, 1.21)  # Only the latest arm setpoints get a keepalive.
    assert robot.motor_writes[3:] == [(2, 0.3), (3, 0.15)]
    assert robot.chassis_calls == [(10, 0.4), (11, 0.4)]
