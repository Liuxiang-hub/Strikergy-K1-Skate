from __future__ import annotations

from booster_deploy.utils import k1pack
import json
import math
import os
import threading

import numpy as np
import torch

from booster_deploy.utils.isaaclab import math as lab_math
from booster_deploy.utils.policy_runner import create_policy_runner

from .skate_mode import BLEND_STEPS, _blackbox
from .skate_track_mode import LIMITS

FOLDER = os.environ.get("K1_KIP_FOLDER", "models/skate_kip")
UP_F = int(os.environ.get("K1_KIP_UP_F", "280"))
HOLD_S = float(os.environ.get("K1_KIP_HOLD_S", "0.5"))
ROLL_MAX = float(os.environ.get("K1_KIP_ANKLE_ROLL_MAX", "0.315"))
MAX_QD = float(os.environ.get("K1_KIP_MAX_QD", "35"))
TIMEOUT_S = float(os.environ.get("K1_KIP_TIMEOUT_S", "3.0"))
HANDOVER = os.environ.get("K1_KIP_HANDOVER", "1") == "1"
HANDOVER_F = int(os.environ.get("K1_KIP_HANDOVER_F", "190"))
MARGIN = 0.03
ANK_ALPHA = float(os.environ.get("K1_KIP_ANKLE_ALPHA", "1.0"))
ANK_UNTIL = int(os.environ.get("K1_KIP_ANKLE_ALPHA_UNTIL", "140"))


class SkateKipMode:
    def __init__(self, controller, device: str):
        self.controller = controller; self.robot = controller.robot; self.device = torch.device(device)
        here = FOLDER if os.path.isabs(FOLDER) else os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "k1_backflip", FOLDER)
        meta = k1pack.load_json((os.path.join(here, "k1_skate_kip_meta.json")))
        assert meta["actor_obs_dim"] == 138 and [l[0] for l in meta["actor_obs_layout"]] == ["command", "motion_anchor_ori_b", "base_ang_vel", "joint_pos", "joint_vel", "actions", "projected_gravity"], meta["actor_obs_layout"]
        self.model = create_policy_runner(os.path.join(here, "k1_skate_kip.onnx"), self.device)
        names = meta["policy_joint_names"]; self.names = names
        real = [n.replace("aa", "", 1) if n.startswith("aa") else n for n in self.robot.cfg.joint_names]
        self.to_real = torch.tensor([real.index(n.lower() + "_joint") for n in names], dtype=torch.long, device=self.device)
        f = lambda k: torch.tensor(meta[k], dtype=torch.float32, device=self.device)
        self.default, self.scale = f("default_joint_pos"), f("action_scale")
        m = k1pack.load_npz(os.path.join(here, meta["motion_file"]))
        self.RJ, self.RV, self.RQ = (torch.tensor(m[k], dtype=torch.float32, device=self.device) for k in ("joint_pos", "joint_vel", "trunk_quat"))
        self.T = self.RJ.shape[0]
        self.ank_ids = [i for i, n in enumerate(names) if "Ankle_Roll" in n]; self._ank = None
        lim = dict(LIMITS)
        for n_ in ("Left_Ankle_Roll", "Right_Ankle_Roll"):
            lim[n_] = (max(lim[n_][0], -ROLL_MAX - MARGIN), min(lim[n_][1], ROLL_MAX + MARGIN))
        self.lo = torch.tensor([lim[n][0] + MARGIN for n in names], dtype=torch.float32, device=self.device)
        self.hi = torch.tensor([lim[n][1] - MARGIN for n in names], dtype=torch.float32, device=self.device)
        kp, kd = f("kp"), f("kd"); ka = float(os.environ.get("K1_KIP_ANKLE_KD", "1.0"))
        for i, n in enumerate(names):
            if "Ankle" in n:
                kd[i] *= ka
        self.run_gains = [self.robot.joint_stiffness.clone(), self.robot.joint_damping.clone()]
        self.gains = [self.run_gains[0].clone(), self.run_gains[1].clone()]
        self.gains[0][self.to_real] = kp.to(self.gains[0].dtype); self.gains[1][self.to_real] = kd.to(self.gains[1].dtype)
        self.last = torch.zeros(22, dtype=torch.float32, device=self.device)
        self.dt = controller.cfg.policy_dt
        self.frame, self.phase, self.result, self.clipped, self._tilt_t, self.end_n = 0, "off", None, 0, None, 0
        print(f"[run5_crawl] kip-up mode ready: 穿好起身 (K1_SKATEUP_KIP=1) from sitting ({self.T} frames, up check from frame {UP_F})", flush=True)

    def _rec(self, tilt, g, target):
        d = self.robot.data
        tau = getattr(d, "feedback_torque", None)
        self.R.append(np.concatenate([[self.frame, tilt], d.root_ang_vel_b.reshape(-1).cpu().numpy(), g.reshape(-1).cpu().numpy(),
                                      d.joint_pos.reshape(-1).cpu().numpy(), d.joint_vel.reshape(-1).cpu().numpy(), target.reshape(-1).cpu().numpy(),
                                      (tau.reshape(-1).cpu().numpy() if tau is not None else np.zeros(d.joint_pos.numel())), self.last.cpu().numpy()]).astype(np.float32))

    def save(self) -> None:
        if not getattr(self, "R", None):
            return
        try:
            import time
            os.makedirs("logs", exist_ok=True)
            fn = time.strftime(os.environ.get("K1_KIP_LOG_PREFIX", "logs/kip_") + "%Y%m%d_%H%M%S") + f"_{int(time.time() * 1000) % 1000:03d}.npz"
            os.makedirs(os.path.dirname(fn) or ".", exist_ok=True)
            np.savez(fn, data=np.array(self.R), result=str(self.result), clipped=self.clipped, joint_names=np.array(self.robot.cfg.joint_names),
                     columns="frame, tilt, gyro(3), gravity(3), joint_pos(n), joint_vel(n), target(n), effort(n), action(22)", dt=self.dt)
            print(f"[run5_crawl] kip-up data saved {fn} ({len(self.R)} steps)", flush=True)
        except Exception as exc:
            print(f"[run5_crawl] kip-up data not saved: {exc}", flush=True)
        self.R = []

    def start(self) -> None:
        self.R = []; self._fast_t = 0.0; self._calm_n = 0
        q0 = self.robot.data.root_quat_w.reshape(1, 4)
        self.align = lab_math.quat_mul(lab_math.yaw_quat(self.RQ[0:1]), lab_math.quat_inv(lab_math.yaw_quat(q0))).reshape(4)
        self.frame, self.phase, self.result, self.clipped, self._tilt_t, self.end_n = 0, "kip", None, 0, None, 0
        self.last.zero_(); self._ank = None
        self.from_gains = [self.robot.joint_stiffness.clone(), self.robot.joint_damping.clone()]
        self.blend_from = self.robot.data.joint_pos.clone(); self.last_target = self.blend_from.clone()
        print("[run5_crawl] kip-up started", flush=True)
        if os.environ.get("K1_SKATE_BLACKBOX", "1") == "1":
            threading.Thread(target=_blackbox, daemon=True).start()

    def stop(self) -> None:
        self.save()
        self.robot.joint_stiffness.copy_(self.run_gains[0]); self.robot.joint_damping.copy_(self.run_gains[1]); self.phase = "off"

    def _tilt(self):
        g = lab_math.quat_apply_inverse(self.robot.data.root_quat_w.reshape(1, 4), torch.tensor([[0.0, 0.0, -1.0]], device=self.device))[0]
        return math.degrees(math.acos(max(-1.0, min(1.0, -float(g[2]))))), g

    def inference(self) -> torch.Tensor:
        tilt, g = self._tilt()
        if self.frame >= UP_F and tilt > 50:
            self._tilt_t = (self._tilt_t or 0.0) + self.dt
            if self._tilt_t > 0.5 and self.result is None:
                self.result = "fell"; print(f"[run5_crawl] kip-up: not up at frame {self.frame} (tilt {tilt:.0f} deg)", flush=True)
        else:
            self._tilt_t = None
        qd = float(self.robot.data.joint_vel.abs().max())
        self._fast_t = self._fast_t + self.dt if qd > MAX_QD else 0.0
        if self.result is None and self._fast_t > 0.1:
            self.result = "fell"; print(f"[run5_crawl] kip-up: joint speed {qd:.0f} rad/s at frame {self.frame}, stopping", flush=True)
        if self.result is None and self.frame > self.T + int(TIMEOUT_S / self.dt):
            self.result = "fell"; print(f"[run5_crawl] kip-up: not done {TIMEOUT_S} s after the clip, stopping", flush=True)
        t = min(self.frame, self.T - 1)
        q = self.robot.data.root_quat_w.reshape(1, 4)
        rel = lab_math.quat_mul(lab_math.quat_inv(lab_math.quat_mul(self.align.reshape(1, 4), q)), self.RQ[t:t + 1])
        ori = lab_math.matrix_from_quat(rel)[0, :, :2].reshape(-1)
        jp = self.robot.data.joint_pos; jv = self.robot.data.joint_vel
        obs = torch.cat([self.RJ[t], self.RV[t], ori, self.robot.data.root_ang_vel_b, jp[self.to_real] - self.default, jv[self.to_real], self.last, g])
        if obs.numel() != 138 or not torch.isfinite(obs).all():
            raise RuntimeError("bad kip-up observation")
        with torch.inference_mode():
            a = self.model(obs.reshape(1, -1)).reshape(-1)
        if a.numel() != 22 or not torch.isfinite(a).all():
            raise RuntimeError("bad kip-up action")
        self.last.copy_(a)
        raw = self.default + self.scale * a
        tgt = torch.minimum(torch.maximum(raw, self.lo), self.hi)
        if bool((tgt != raw).any()):
            self.clipped += 1
        if ANK_ALPHA < 1.0 and self.frame < ANK_UNTIL:
            self._ank = tgt[self.ank_ids].clone() if self._ank is None else self._ank + ANK_ALPHA * (tgt[self.ank_ids] - self._ank)
            tgt = tgt.clone(); tgt[self.ank_ids] = self._ank
        target = self.last_target.clone(); target[self.to_real] = tgt
        if self.frame < BLEND_STEPS:
            al = (self.frame + 1) / BLEND_STEPS
            target = self.blend_from * (1 - al) + target * al
            self.robot.joint_stiffness.copy_(self.from_gains[0] * (1 - al) + self.gains[0] * al)
            self.robot.joint_damping.copy_(self.from_gains[1] * (1 - al) + self.gains[1] * al)
        elif self.frame == BLEND_STEPS:
            self.robot.joint_stiffness.copy_(self.gains[0]); self.robot.joint_damping.copy_(self.gains[1])
        self._rec(tilt, g, target)
        self.frame += 1; self.last_target = target.clone()
        if self.frame % 50 == 0:
            print(f"[run5_crawl] kip-up frame {self.frame}/{self.T} | tilt {tilt:.0f} | steps clipped {self.clipped}", flush=True)
        if HANDOVER and self.result is None and self.frame >= HANDOVER_F:
            calm = tilt < 15.0 and float(self.robot.data.root_ang_vel_b.abs().max()) < 1.5
            self._calm_n = self._calm_n + 1 if calm else 0
            if self._calm_n >= 5:
                self.result = "done"; print(f"[run5_crawl] kip-up up at frame {self.frame} (tilt {tilt:.0f} deg, steps clipped {self.clipped}): hands-behind takes over", flush=True)
        self.end_n = self.end_n + 1 if self.frame >= self.T else 0
        if self.end_n >= int(HOLD_S / self.dt) and self.result is None:
            self.result = "done"; print(f"[run5_crawl] kip-up done (tilt {tilt:.0f} deg, steps clipped {self.clipped}): hands-behind standing", flush=True)
        return target
