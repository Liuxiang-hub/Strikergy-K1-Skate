from __future__ import annotations

from booster_deploy.utils import k1pack
import json
import os

import torch

from booster_deploy.controllers.base_controller import BaseController, Policy
from booster_deploy.controllers.controller_cfg import ControllerCfg, PolicyCfg, VelocityCommandCfg
from booster_deploy.robots.k1 import K1_CFG
from booster_deploy.utils.isaaclab import math as lab_math
from booster_deploy.utils.isaaclab.configclass import configclass
from booster_deploy.utils.policy_runner import create_policy_runner
from booster_deploy.utils.registry import register_task

LAYOUT = [["base_ang_vel", [3]], ["projected_gravity", [3]], ["joint_pos", [22]], ["joint_vel", [22]],
          ["actions", [22]], ["command", [3]], ["crawl_mode", [2]]]
STIFFNESS = [4.0, 4.0] + [10.0] * 8 + [80.0, 80.0, 80.0, 80.0, 50.0, 50.0] * 2
DAMPING = [0.25, 0.25] + [1.0] * 8 + [4.0, 4.0, 4.0, 4.0, 2.0, 2.0] * 2
EFFORT = [6.0, 6.0] + [14.0] * 8 + [68.0, 76.0, 38.3, 112.0, 38.3, 38.3] * 2
STAND = [0.0, 0.0, 0.0, -1.4, 0.0, -0.4, 0.0, 1.4, 0.0, 0.4,
         -0.23, 0.0, 0.0, 0.45, -0.22, 0.0, -0.23, 0.0, 0.0, 0.45, -0.22, 0.0]


class K1CrawlPolicy(Policy):
    def __init__(self, cfg: "K1CrawlPolicyCfg", controller: BaseController):
        super().__init__(cfg, controller)
        self.cfg = cfg
        self.robot = controller.robot
        self.device = torch.device(cfg.device)
        here = lambda p: p if os.path.isabs(p) else os.path.join(self.task_path, p)
        meta = k1pack.load_json((here(cfg.meta_path)))
        if meta["actor_obs_layout"] != LAYOUT or meta["actor_obs_dim"] != 77:
            raise RuntimeError(f"policy observation layout {meta['actor_obs_layout']} != {LAYOUT}")
        if [round(v, 4) for v in meta["stand_pose"]] != [round(v, 4) for v in STAND]:
            raise RuntimeError("exported stand pose differs from run5's stance")
        t = lambda k: torch.tensor(meta[k], dtype=torch.float32, device=self.device)
        self.obs_default, self.stand, self.crawl, self.scale = t("obs_default_joint_pos"), t("stand_pose"), t("crawl_pose"), t("action_scale")
        self.T = float(meta["transition_s"])
        self.dt = float(meta["policy_dt"])
        self.model = create_policy_runner(here(cfg.checkpoint_path), self.device)
        self.robot.data.to(self.device)
        self.last_action = torch.zeros(22, dtype=torch.float32, device=self.device)
        self.mode, self.p0, self.t0, self.t = 0.0, 0.0, 0.0, 0.0
        self.command_fn = None

    def progress(self) -> float:
        return min(1.0, max(0.0, self.p0 + (2 * self.mode - 1) * (self.t - self.t0) / self.T))

    def set_mode(self, mode: int) -> None:
        self.p0, self.t0, self.mode = self.progress(), self.t, float(mode)

    def reset(self) -> None:
        self.last_action.zero_()
        self.mode, self.p0, self.t0, self.t = 0.0, 0.0, 0.0, 0.0
        self._ank = None

    def compute_observation(self) -> torch.Tensor:
        q = self.robot.data.root_quat_w.reshape(1, 4)
        gravity = lab_math.quat_apply_inverse(q, torch.tensor([[0.0, 0.0, -1.0]], device=self.device))[0]
        p = self.progress()
        if self.command_fn is not None:
            vx, vy, wz = self.command_fn()
        else:
            cmd = self.controller.vel_command
            vx, vy, wz = cmd.lin_vel_x, cmd.lin_vel_y, cmd.ang_vel_yaw
        ready = 1.0 if (self.mode > 0.5 and p >= 1.0) else 0.0
        command = torch.tensor([vx, vy, wz], dtype=torch.float32, device=self.device) * ready
        obs = torch.cat([self.robot.data.root_ang_vel_b, gravity, self.robot.data.joint_pos - self.obs_default,
                         self.robot.data.joint_vel, self.last_action, command,
                         torch.tensor([self.mode, p], dtype=torch.float32, device=self.device)])
        if obs.numel() != 77 or not torch.isfinite(obs).all():
            raise RuntimeError("bad crawl observation")
        return obs.reshape(1, -1)

    def tipped(self) -> bool:
        import math
        th = self.progress() * math.pi / 2
        q = self.robot.data.root_quat_w.reshape(1, 4)
        g = lab_math.quat_apply_inverse(q, torch.tensor([[0.0, 0.0, -1.0]], device=self.device))[0]
        return float(g[0] * math.sin(th) - g[2] * math.cos(th)) < 0.3

    def inference(self) -> torch.Tensor:
        with torch.inference_mode():
            action = self.model(self.compute_observation()).reshape(-1)
        if action.numel() != 22 or not torch.isfinite(action).all():
            raise RuntimeError("bad crawl action")
        if self.cfg.enable_safety_fallback and self.tipped():
            print("k1_crawl safety fallback: trunk far from the mode's target orientation")
            self.controller.stop()
        self.last_action.copy_(action)
        p = self.progress()
        self.t += self.dt
        out = self.stand + (self.crawl - self.stand) * p + action * self.scale
        a = self.cfg.ankle_roll_alpha
        if a < 1.0:
            ids = [i for i, n in enumerate(self.robot.cfg.joint_names) if "ankle_roll" in n.lower()]
            prev = getattr(self, "_ank", None)
            self._ank = out[ids].clone() if prev is None else a * out[ids] + (1.0 - a) * prev
            out[ids] = self._ank
        return out


@configclass
class K1CrawlPolicyCfg(PolicyCfg):
    constructor = K1CrawlPolicy
    checkpoint_path: str = "models/k1_crawl.onnx"
    meta_path: str = "models/k1_crawl_meta.json"
    enable_safety_fallback: bool = True
    ankle_roll_alpha: float = 1.0


@configclass
class K1CrawlControllerCfg(ControllerCfg):
    policy_dt: float = 0.02
    robot = K1_CFG.replace(
        prepare_mode="standing",
        default_joint_pos=STAND,
        joint_stiffness=STIFFNESS,
        joint_damping=DAMPING,
        effort_limit=EFFORT,
    )
    vel_command: VelocityCommandCfg = VelocityCommandCfg(vx_max=1.0, vy_max=0.6, vyaw_max=1.5)
    policy: K1CrawlPolicyCfg = K1CrawlPolicyCfg()

    def __post_init__(self):
        super().__post_init__()
        self.booster.exit_mode = "damping"
        self.mujoco.init_pos = [0.0, 0.0, 0.545]


register_task("k1_crawl", K1CrawlControllerCfg())
