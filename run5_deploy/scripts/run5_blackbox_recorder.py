#!/usr/bin/env python3

from __future__ import annotations

from collections import deque
import json
import os
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from booster_interface.msg import LowCmd, LowState


TRIGGER_PATH = Path(os.environ.get("RUN5_BLACKBOX_TRIGGER", "/tmp/run5_blackbox_trigger.json"))
OUTPUT_DIR = Path(
    os.environ.get(
        "RUN5_BLACKBOX_DIR",
        "/opt/booster/Gait/custom/run5_deploy/logs/blackbox",
    )
)


def _motor_values(motors, field: str) -> list[float]:
    return [float(getattr(motor, field)) for motor in motors]


def _row(wall_ns, mono_ns, message, cmd, rel) -> dict:
    message = deserialize_message(message, LowState)
    cmd = None if cmd is None else deserialize_message(cmd, LowCmd)
    motors = message.motor_state_serial
    row = {
        "wall_time_ns": wall_ns,
        "monotonic_ns": mono_ns,
        "rpy": [float(value) for value in message.imu_state.rpy],
        "gyro": [float(value) for value in message.imu_state.gyro],
        "q": _motor_values(motors, "q"),
        "dq": _motor_values(motors, "dq"),
        "tau_est": _motor_values(motors, "tau_est"),
    }
    if cmd is not None:
        c = cmd.motor_cmd
        row.update(q_des=_motor_values(c, "q"), kp=_motor_values(c, "kp"), kd=_motor_values(c, "kd"), tau_ff=_motor_values(c, "tau"))
    if rel is not None:
        row["trigger_relative_s"] = rel
    return row


class Run5BlackboxRecorder(Node):
    def __init__(self) -> None:
        super().__init__("run5_blackbox_recorder")
        self.samples: deque[dict] = deque(maxlen=1400)
        self.latest_target = None
        self.trigger: dict | None = None
        self.post_deadline_ns: int | None = None
        self.dumped = False

        state_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        command_qos = QoSProfile(depth=20)
        self.create_subscription(LowState, "/low_state", self._on_state, state_qos, raw=True)
        self.create_subscription(LowCmd, "/joint_ctrl", self._on_command, command_qos, raw=True)
        self.create_timer(0.02, self._poll_trigger)
        OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
        self.get_logger().info("run5 blackbox armed")

    def _on_command(self, message: LowCmd) -> None:
        self.latest_target = message

    def _on_state(self, message: LowState) -> None:
        now_ns = time.monotonic_ns()
        rel = None
        if self.trigger is not None:
            rel = (now_ns - int(self.trigger["monotonic_ns"])) / 1e9
        self.samples.append((time.time_ns(), now_ns, message, self.latest_target, rel))

        if (
            self.post_deadline_ns is not None
            and now_ns >= self.post_deadline_ns
            and not self.dumped
        ):
            self._dump()

    def _poll_trigger(self) -> None:
        if self.trigger is not None or not TRIGGER_PATH.exists():
            return
        try:
            self.trigger = json.loads(TRIGGER_PATH.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError, KeyError) as exc:
            self.get_logger().error(f"invalid blackbox trigger: {exc}")
            return
        self.post_deadline_ns = time.monotonic_ns() + 300_000_000
        self.get_logger().warning(
            f"blackbox triggered: {self.trigger.get('reason', 'unknown')}"
        )

    def _dump(self) -> None:
        self.dumped = True
        stamp = time.strftime("%Y%m%d_%H%M%S")
        reason = str(self.trigger.get("reason", "unknown"))
        stem = OUTPUT_DIR / f"run5_blackbox_{stamp}_{reason}"
        rows = [_row(*x) for x in list(self.samples)]
        with stem.with_suffix(".jsonl").open("w", encoding="utf-8") as stream:
            for row in rows:
                stream.write(json.dumps(row, separators=(",", ":")) + "\n")
        summary = {
            "schema": 1,
            "trigger": self.trigger,
            "sample_count": len(rows),
            "first_monotonic_ns": rows[0]["monotonic_ns"] if rows else None,
            "last_monotonic_ns": rows[-1]["monotonic_ns"] if rows else None,
            "data_file": str(stem.with_suffix(".jsonl")),
        }
        stem.with_suffix(".summary.json").write_text(
            json.dumps(summary, indent=2), encoding="utf-8"
        )
        self.get_logger().warning(
            f"blackbox saved {len(rows)} samples to {stem.with_suffix('.jsonl')}"
        )
        try:
            TRIGGER_PATH.unlink()
        except OSError:
            pass
        self.trigger, self.post_deadline_ns, self.dumped = None, None, False


def main() -> None:
    rclpy.init()
    node = Run5BlackboxRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        if node.trigger is not None and not node.dumped:
            node._dump()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
