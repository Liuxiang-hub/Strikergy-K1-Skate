
from __future__ import annotations

from dataclasses import MISSING
import json
import math
import os
import time

import torch

from booster_deploy.controllers.base_controller import BaseController, Policy
from booster_deploy.controllers.controller_cfg import (
    ControllerCfg,
    PolicyCfg,
    VelocityCommandCfg,
)
from booster_deploy.robots.k1 import K1_CFG
from booster_deploy.utils.isaaclab import math as lab_math
from booster_deploy.utils.isaaclab.configclass import configclass
from booster_deploy.utils.policy_runner import create_policy_runner


POLICY_JOINT_NAMES = list(K1_CFG.joint_names)
DEFAULT_JOINT_POS = [
    0.0, 0.0,
    0.0, -1.4, 0.0, -0.4,
    0.0, 1.4, 0.0, 0.4,
    -0.18, 0.0, 0.0, 0.38, -0.12, 0.0,
    -0.18, 0.0, 0.0, 0.38, -0.12, 0.0,
]
X_STANDING_JOINT_POS = [
    0.0, 0.0,
    0.0, -1.4, 0.0, -0.4,
    0.0, 1.4, 0.0, 0.4,
    -0.17, 0.0, 0.0, 0.41, -0.17, 0.0,
    -0.17, 0.0, 0.0, 0.41, -0.17, 0.0,
]
ACTION_SCALE = [
    0.375, 0.375,
    0.35, 0.35, 0.35, 0.35,
    0.35, 0.35, 0.35, 0.35,
    0.2125, 0.2375, 0.1196875, 0.35, 0.1915, 0.1915,
    0.2125, 0.2375, 0.1196875, 0.35, 0.1915, 0.1915,
]
DEPLOY_STIFFNESS = [
    4.0, 4.0,
    10.0, 10.0, 10.0, 10.0,
    10.0, 10.0, 10.0, 10.0,
    80.0, 80.0, 80.0, 80.0, 50.0, 50.0,
    80.0, 80.0, 80.0, 80.0, 50.0, 50.0,
]
DEPLOY_DAMPING = [
    0.25, 0.25,
    1.0, 1.0, 1.0, 1.0,
    1.0, 1.0, 1.0, 1.0,
    4.0, 4.0, 4.0, 4.0, 2.0, 2.0,
    4.0, 4.0, 4.0, 4.0, 2.0, 2.0,
]


class Run5HardwarePolicy(Policy):

    def __init__(self, cfg: "Run5HardwarePolicyCfg", controller: BaseController):
        super().__init__(cfg, controller)
        self.cfg = cfg
        self.robot = controller.robot
        self.device = torch.device(cfg.device)
        checkpoint = cfg.checkpoint_path
        if not os.path.isabs(checkpoint):
            checkpoint = os.path.join(self.task_path, checkpoint)
        self.model = create_policy_runner(checkpoint, self.device)
        self.robot.data.to(self.device)
        self.default_joint_pos = torch.tensor(
            DEFAULT_JOINT_POS, dtype=torch.float32, device=self.device
        )
        self.action_scale = torch.tensor(
            ACTION_SCALE, dtype=torch.float32, device=self.device
        )
        self.last_action = torch.zeros(22, dtype=torch.float32, device=self.device)
        self.head_yaw = next(i for i, n in enumerate(cfg.policy_joint_names) if "head" in n.lower() and "yaw" in n.lower())
        self.yaw_ref, self._ank = None, None
        self._ank_ids = [i for i, n in enumerate(cfg.policy_joint_names) if "ankle_roll" in n.lower()]
        assert len(self._ank_ids) == 2, cfg.policy_joint_names
        self.head = 0.0
        self.telemetry_steps = 0
        self._tilt_exceeded_since: float | None = None
        self._safety_stop_logged = False
        self._ankle_roll_over_steps = 0
        self._ankle_roll_ids = [i for i, name in enumerate(cfg.policy_joint_names) if "ankle_roll" in name]
        assert len(self._ankle_roll_ids) == 2, cfg.policy_joint_names
        self.policy_to_real = torch.tensor(
            [self.robot.cfg.joint_names.index(name) for name in cfg.policy_joint_names],
            dtype=torch.long,
            device=self.device,
        )

    def reset(self) -> None:
        self.last_action.zero_()
        self.head = 0.0
        self.yaw_ref, self._ank = None, None
        self._tilt_exceeded_since = None
        self._safety_stop_logged = False
        self._ankle_roll_over_steps = 0

    def _log_safety_stop(
        self,
        reason: str,
        tilt_deg: float,
        max_joint_speed: float,
        joint_name: str,
        tilt_duration_s: float,
    ) -> None:
        command = self.controller.vel_command
        message = (
            f"[run5-safety] reason={reason} tilt={tilt_deg:.2f}deg "
            f"tilt_duration={tilt_duration_s:.3f}s "
            f"max_joint_speed={max_joint_speed:.3f}rad/s joint={joint_name} "
            f"command=({command.lin_vel_x:+.3f},{command.lin_vel_y:+.3f},"
            f"{command.ang_vel_yaw:+.3f})"
        )
        print(message)
        trigger_path = "/tmp/run5_blackbox_trigger.json"
        trigger_tmp = f"{trigger_path}.{os.getpid()}.tmp"
        try:
            with open(trigger_tmp, "w", encoding="utf-8") as stream:
                json.dump(
                    {
                        "schema": 1,
                        "reason": reason,
                        "wall_time": time.time(),
                        "monotonic_ns": time.monotonic_ns(),
                        "tilt_deg": tilt_deg,
                        "tilt_duration_s": tilt_duration_s,
                        "max_joint_speed_rad_s": max_joint_speed,
                        "max_joint_speed_joint": joint_name,
                        "command": [
                            command.lin_vel_x,
                            command.lin_vel_y,
                            command.ang_vel_yaw,
                        ],
                        "message": message,
                    },
                    stream,
                )
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(trigger_tmp, trigger_path)
        except OSError as exc:
            print(f"[run5-blackbox] could not write trigger: {exc}")
            try:
                os.unlink(trigger_tmp)
            except OSError:
                pass
        try:
            with open("/tmp/run5_safety.log", "a", encoding="utf-8") as stream:
                timestamp = time.strftime("%Y-%m-%dT%H:%M:%S%z")
                stream.write(f"{timestamp} {message}\n")
        except OSError:
            pass
        try:
            with open("/tmp/run5_restart_after_b", "w", encoding="utf-8") as marker:
                marker.write(f"{reason}\n")
        except OSError as exc:
            print(f"[run5-safety] could not re-arm controller: {exc}")

    def _heading_hold(self, command) -> float:
        wz = float(command.ang_vel_yaw)
        if self.cfg.heading_hold_gain <= 0.0:
            return wz
        w, x, y, z = (float(v) for v in self.robot.data.root_quat_w.reshape(-1)[:4])
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        moving = abs(float(command.lin_vel_x)) + abs(float(command.lin_vel_y)) > 0.1
        if abs(wz) > 0.05 or not moving or self.yaw_ref is None:
            self.yaw_ref = yaw
            return wz
        err = math.atan2(math.sin(self.yaw_ref - yaw), math.cos(self.yaw_ref - yaw))
        top = self.cfg.heading_hold_max
        return max(-top, min(top, self.cfg.heading_hold_gain * err))

    def _smooth_ankle_roll(self, targets: torch.Tensor) -> None:
        a = self.cfg.ankle_roll_alpha
        if a >= 1.0:
            return
        ids = self._ank_ids
        self._ank = targets[ids].clone() if self._ank is None else a * targets[ids] + (1.0 - a) * self._ank
        targets[ids] = self._ank

    def compute_observation(self) -> torch.Tensor:
        base_quat = self.robot.data.root_quat_w
        gravity_w = torch.tensor(
            [0.0, 0.0, -1.0], dtype=torch.float32, device=self.device
        )
        projected_gravity = lab_math.quat_apply_inverse(base_quat, gravity_w)
        joint_vel = self.robot.data.joint_vel[self.policy_to_real]
        gravity_z = float(projected_gravity[2])
        tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, -gravity_z))))
        max_joint_speed_tensor, max_joint_index = joint_vel.abs().max(dim=0)
        max_joint_speed = float(max_joint_speed_tensor)
        max_joint_name = self.cfg.policy_joint_names[int(max_joint_index)]
        tilt_limit_z = -math.cos(math.radians(self.cfg.max_body_tilt_deg))
        now = time.monotonic()
        if gravity_z > tilt_limit_z:
            if self._tilt_exceeded_since is None:
                self._tilt_exceeded_since = now
            elif (
                not self._safety_stop_logged
                and now - self._tilt_exceeded_since >= self.cfg.tilt_grace_period_s
            ):
                self._log_safety_stop(
                    "body_tilt",
                    tilt_deg,
                    max_joint_speed,
                    max_joint_name,
                    now - self._tilt_exceeded_since,
                )
                self._safety_stop_logged = True
                self.controller.stop()
        else:
            self._tilt_exceeded_since = None
        other_speeds = joint_vel.abs().clone()
        other_speeds[self._ankle_roll_ids] = 0.0
        roll_speed = float(joint_vel[self._ankle_roll_ids].abs().max())
        self._ankle_roll_over_steps = self._ankle_roll_over_steps + 1 if roll_speed > self.cfg.max_joint_speed else 0
        joint_speed_tripped = (
            float(other_speeds.max()) > self.cfg.max_joint_speed
            or roll_speed > self.cfg.ankle_roll_hard_speed
            or self._ankle_roll_over_steps >= self.cfg.ankle_roll_over_speed_steps
        )
        if joint_speed_tripped and not self._safety_stop_logged:
            self._log_safety_stop(
                "joint_speed",
                tilt_deg,
                max_joint_speed,
                max_joint_name,
                0.0 if self._tilt_exceeded_since is None else now - self._tilt_exceeded_since,
            )
            self._safety_stop_logged = True
            self.controller.stop()

        command = self.controller.vel_command
        yaw_cmd = self._heading_hold(command)
        command_obs = torch.tensor(
            [command.lin_vel_x, command.lin_vel_y, yaw_cmd],
            dtype=torch.float32,
            device=self.device,
        )
        joint_pos = self.robot.data.joint_pos[self.policy_to_real]
        obs = torch.cat(
            [
                self.robot.data.root_ang_vel_b,
                projected_gravity,
                joint_pos - self.default_joint_pos,
                joint_vel,
                self.last_action,
                command_obs,
            ]
        )
        if obs.numel() != 75:
            raise RuntimeError(f"run5 observation has {obs.numel()} values, expected 75")
        if not torch.isfinite(obs).all():
            raise RuntimeError("run5 observation contains NaN or Inf")
        return obs.clamp(-self.cfg.clip_observation, self.cfg.clip_observation)

    def inference(self) -> torch.Tensor:
        observation = self.compute_observation()
        with torch.inference_mode():
            action = self.model(observation).reshape(-1)
        if action.numel() != 22:
            raise RuntimeError(f"run5 policy returned {action.numel()} actions")
        if not torch.isfinite(action).all():
            raise RuntimeError("run5 action contains NaN or Inf")
        action = action.clamp(-self.cfg.clip_action, self.cfg.clip_action)
        self.last_action.copy_(action)
        policy_targets = self.default_joint_pos + action * self.action_scale
        if self.cfg.head_follow:
            gain, top, tau, rate, dt = self.cfg.head_gain, self.cfg.head_max, self.cfg.head_tau, self.cfg.head_rate, 0.02
            goal = max(-top, min(top, gain * float(self.controller.vel_command.ang_vel_yaw)))
            self.head += max(-rate * dt, min(rate * dt, (goal - self.head) * min(1.0, dt / tau)))
            policy_targets[self.head_yaw] = self.default_joint_pos[self.head_yaw] + self.head
        self._smooth_ankle_roll(policy_targets)

        self.telemetry_steps += 1
        if self.telemetry_steps % 50 == 0:
            command = self.controller.vel_command
            print(
                "run5 command "
                f"vx={command.lin_vel_x:+.3f} "
                f"vy={command.lin_vel_y:+.3f} "
                f"yaw={command.ang_vel_yaw:+.3f}"
            )

        real_targets = self.robot.default_joint_pos.to(self.device).clone()
        real_targets[self.policy_to_real] = policy_targets
        return real_targets


@configclass
class Run5HardwarePolicyCfg(PolicyCfg):
    constructor = Run5HardwarePolicy
    checkpoint_path: str = MISSING
    policy_joint_names: list[str] = MISSING
    clip_observation: float = 100.0
    clip_action: float = 100.0
    max_joint_speed: float = 30.0
    ankle_roll_over_speed_steps: int = 3
    ankle_roll_hard_speed: float = 45.0
    max_body_tilt_deg: float = 60.0
    tilt_grace_period_s: float = 0.15
    head_follow: bool = False
    head_gain: float = 0.6
    head_max: float = 0.9
    head_tau: float = 0.15
    head_rate: float = 1.6
    heading_hold_gain: float = 0.0
    heading_hold_max: float = 0.6
    ankle_roll_alpha: float = 1.0


@configclass
class Run5HardwareControllerCfg(ControllerCfg):
    policy_dt: float = 0.02
    robot = K1_CFG.replace(
        joint_stiffness=DEPLOY_STIFFNESS,
        joint_damping=DEPLOY_DAMPING,
        prepare_mode="standing",
        prepare_duration_s=4.0,
        default_joint_pos=DEFAULT_JOINT_POS,
        prepare_state=K1_CFG.prepare_state.replace(
            stiffness=DEPLOY_STIFFNESS,
            damping=DEPLOY_DAMPING,
            joint_pos=X_STANDING_JOINT_POS,
        ),
    )
    vel_command = VelocityCommandCfg(
        vx_forward_max=2.5,
        vx_backward_max=0.5,
        vy_max=1.0,
        vyaw_max=2.0,
    )
    policy = Run5HardwarePolicyCfg(
        checkpoint_path="models/run5_final.onnx",
        policy_joint_names=POLICY_JOINT_NAMES,
        enable_safety_fallback=True,
    )

    def __post_init__(self):
        super().__post_init__()
        self.booster.exit_mode = "damping"
