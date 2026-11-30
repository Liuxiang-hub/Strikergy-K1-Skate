from __future__ import annotations

from booster_deploy.utils import k1pack
import json
import math
import os
import threading
import time

import torch

from booster_deploy.utils.isaaclab import math as lab_math
from booster_deploy.utils.policy_runner import create_policy_runner

FOLDER = os.environ.get("K1_SKATE_FOLDER", "models/skate")


def _blackbox(n: int = 12) -> None:
    run = time.strftime("%H%M%S")
    for k in range(1, n + 1):
        try:
            with open("/tmp/run5_blackbox_trigger.json", "w") as f:
                f.write('{"reason":"skate_%s_%02d","monotonic_ns":%d}' % (run, k, time.monotonic_ns()))
        except OSError:
            pass
        time.sleep(2.4)
BLEND_STEPS = 20
LIMITS = {"Head_Yaw": (-1.0, 1.0), "Head_Pitch": (-0.349, 0.855), "Left_Shoulder_Pitch": (-3.316, 1.22), "Left_Shoulder_Roll": (-1.74, 1.57),
          "Left_Elbow_Pitch": (-2.27, 2.27), "Left_Elbow_Yaw": (-2.44, 0.0), "Right_Shoulder_Pitch": (-3.316, 1.22), "Right_Shoulder_Roll": (-1.57, 1.74),
          "Right_Elbow_Pitch": (-2.27, 2.27), "Right_Elbow_Yaw": (0.0, 2.44), "Left_Hip_Pitch": (-3.0, 2.21), "Left_Hip_Roll": (-0.4, 1.57),
          "Left_Hip_Yaw": (-1.0, 1.0), "Left_Knee_Pitch": (0.0, 2.23), "Left_Ankle_Pitch": (-0.87, 0.345), "Left_Ankle_Roll": (-0.345, 0.345),
          "Right_Hip_Pitch": (-3.0, 2.21), "Right_Hip_Roll": (-1.57, 0.4), "Right_Hip_Yaw": (-1.0, 1.0), "Right_Knee_Pitch": (0.0, 2.23),
          "Right_Ankle_Pitch": (-0.87, 0.345), "Right_Ankle_Roll": (-0.345, 0.345)}
LIMIT_MARGIN = float(os.environ.get("K1_SKATE_LIMIT_MARGIN", "0.03"))
ANKLE_ROLL_MAX = float(os.environ.get("K1_SKATE_ANKLE_ROLL_MAX", "0.08"))
for _n in ("Left_Ankle_Roll", "Right_Ankle_Roll"):
    LIMITS[_n] = (max(LIMITS[_n][0], -ANKLE_ROLL_MAX - LIMIT_MARGIN), min(LIMITS[_n][1], ANKLE_ROLL_MAX + LIMIT_MARGIN))


def _rearm(why: str) -> None:
    try:
        with open("/tmp/run5_restart_after_b", "w") as f:
            f.write(why + "\n")
    except OSError as exc:
        print(f"[run5_crawl] could not re-arm controller: {exc}", flush=True)

class SkateMode:
    def __init__(self, controller, device: str):
        self.controller = controller; self.robot = controller.robot; self.device = torch.device(device)
        here = FOLDER if os.path.isabs(FOLDER) else os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "k1_backflip", FOLDER)
        meta = k1pack.load_json((os.path.join(here, "k1_skate_meta.json")))
        assert meta["obs_dim"] == 75, meta["obs_dim"]
        self.model = create_policy_runner(os.path.join(here, "k1_skate.onnx"), self.device)
        bf = os.environ.get("K1_SKATE_BACK_FOLDER", "models/skate_back")
        bf = bf if os.path.isabs(bf) else os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "k1_backflip", bf)
        self.model_back = None
        if os.path.isfile(os.path.join(bf, "k1_skate.onnx")):
            mb = k1pack.load_json((os.path.join(bf, "k1_skate_meta.json")))
            assert mb["obs_dim"] == 75 and mb["policy_joint_names"] == meta["policy_joint_names"] and mb["default_joint_pos"] == meta["default_joint_pos"], "back model differs"
            self.model_back = create_policy_runner(os.path.join(bf, "k1_skate.onnx"), self.device)
        self.back_on = False
        names = meta["policy_joint_names"]
        real = [n.replace("aa", "", 1) if n.startswith("aa") else n for n in self.robot.cfg.joint_names]
        self.to_real = torch.tensor([real.index(n.lower() + "_joint") for n in names], dtype=torch.long, device=self.device)
        f = lambda k: torch.tensor(meta[k], dtype=torch.float32, device=self.device)
        self.default, self.scale, self.offset = f("default_joint_pos"), f("action_scale"), f("action_offset")
        self.lo = torch.tensor([LIMITS[n][0] + LIMIT_MARGIN for n in names], dtype=torch.float32, device=self.device)
        self.hi = torch.tensor([LIMITS[n][1] - LIMIT_MARGIN for n in names], dtype=torch.float32, device=self.device)
        self.clipped = 0; self.over = torch.zeros(len(names), dtype=torch.float32, device=self.device)
        kp, kd = f("kp"), f("kd")
        k = float(os.environ.get("K1_SKATE_ANKLE_KD", "1.5"))
        for i, n in enumerate(names):
            if "Ankle" in n:
                kd[i] *= k
        self.run_gains = [self.robot.joint_stiffness.clone(), self.robot.joint_damping.clone()]
        self.gains = [self.run_gains[0].clone(), self.run_gains[1].clone()]
        self.gains[0][self.to_real] = kp.to(self.gains[0].dtype); self.gains[1][self.to_real] = kd.to(self.gains[1].dtype)
        self.vx_max = float(os.environ.get("K1_SKATE_VX_MAX", "2.0")); self.vx_back = float(os.environ.get("K1_SKATE_VX_BACK", "1.3"))
        self.wz_max = float(os.environ.get("K1_SKATE_WZ_MAX", "1.2")); self.accel = float(os.environ.get("K1_SKATE_ACCEL", "1.0"))
        self.decel = float(os.environ.get("K1_SKATE_DECEL", "1.0"))
        self.last = torch.zeros(len(names), dtype=torch.float32, device=self.device)
        self.cmd = [0.0, 0.0]; self.phase = "off"; self.blend_from = None; self.blend_step = 0; self.last_target = None
        self._tilt_t = None; self.dt = controller.cfg.policy_dt; self.n = 0
        print(f"[run5_crawl] skate mode ready: App 轮滑 (vx {-self.vx_back}..{self.vx_max}, wz +-{self.wz_max}, ankle kd x{k}, backward model {'on' if self.model_back is not None else 'off'})", flush=True)

    def _set(self, g) -> None:
        self.robot.joint_stiffness.copy_(g[0]); self.robot.joint_damping.copy_(g[1])

    def start(self) -> None:
        self.phase = "skating"; self.last.zero_(); self.cmd = [0.0, 0.0]; self._tilt_t = None; self.n = 0
        self.blend_from = self.robot.data.joint_pos.clone(); self.blend_step = 0; self.last_target = self.blend_from.clone()
        self._set(self.gains)
        print("[run5_crawl] skate skill started: skating (sticks: speed / turn, B: damping; targets kept inside the joint ranges)", flush=True)
        if os.environ.get("K1_SKATE_BLACKBOX", "1") == "1":
            threading.Thread(target=_blackbox, daemon=True).start()

    def stop(self) -> None:
        self._set(self.run_gains); self.phase = "off"

    def _command(self):
        c = self.controller.vel_command
        fwd, back, yaw = float(getattr(c, "vx_forward_max", 0) or 1.0), float(getattr(c, "vx_backward_max", 0) or 1.0), float(getattr(c, "vyaw_max", 0) or 1.0)
        sx = float(c.lin_vel_x) / (fwd if c.lin_vel_x >= 0 else abs(back)); sw = float(c.ang_vel_yaw) / abs(yaw)
        if getattr(self, "turn_from_side", False):
            sw = float(getattr(c, "lin_vel_y", 0.0)) / abs(float(getattr(c, "vy_max", 0) or 1.0))
        vx = max(-1.0, min(1.0, sx)) * (self.vx_max if sx >= 0 else self.vx_back); wz = max(-1.0, min(1.0, sw)) * self.wz_max
        vx = min(vx, float(os.environ.get("K1_SKATE_FWD_CAP", "1.5")))
        slowing = abs(vx) < abs(self.cmd[0]) or vx * self.cmd[0] < 0
        d = (self.decel if slowing else self.accel) * self.dt
        self.cmd[0] += max(-d, min(d, vx - self.cmd[0])); self.cmd[1] += max(-2 * d, min(2 * d, wz - self.cmd[1]))
        return self.cmd

    def inference(self) -> torch.Tensor:
        q = self.robot.data.root_quat_w
        g = lab_math.quat_apply_inverse(q, torch.tensor([0.0, 0.0, -1.0], dtype=torch.float32, device=self.device))
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -float(g[2])))))
        now = time.monotonic()
        if tilt > 55.0:
            self._tilt_t = self._tilt_t or now
            if now - self._tilt_t > 0.3:
                print(f"[run5_crawl] skate: fallen (tilt {tilt:.0f} deg), stopping", flush=True)
                _rearm("skate_fallen")
                self.controller.stop()
        else:
            self._tilt_t = None
        vx, wz = self._command()
        obs = torch.cat([self.robot.data.root_ang_vel_b, g, self.robot.data.joint_pos[self.to_real] - self.default,
                         self.robot.data.joint_vel[self.to_real], self.last, torch.tensor([vx, 0.0, wz], dtype=torch.float32, device=self.device)])
        if obs.numel() != 75 or not torch.isfinite(obs).all():
            raise RuntimeError("bad skate observation")
        if self.model_back is not None:
            self.back_on = vx < -0.05 or (self.back_on and vx < 0.0)
        net = self.model_back if (self.model_back is not None and self.back_on) else self.model
        with torch.inference_mode():
            a = net(obs.reshape(1, -1)).reshape(-1)
        if a.numel() != 22 or not torch.isfinite(a).all():
            raise RuntimeError("bad skate action")
        self.last.copy_(a)
        target = self.robot.default_joint_pos.to(self.device).clone() if self.last_target is None else self.last_target.clone()
        raw = self.offset + self.scale * a
        tgt = torch.minimum(torch.maximum(raw, self.lo), self.hi)
        if bool((tgt != raw).any()):
            self.clipped += 1; self.over = torch.maximum(self.over, (raw - tgt).abs())
        target[self.to_real] = tgt
        if self.blend_step < BLEND_STEPS:
            al = (self.blend_step + 1) / BLEND_STEPS
            target = self.blend_from * (1.0 - al) + target * al
            self.blend_step += 1
        self.last_target = target.clone(); self.n += 1
        if self.n % 50 == 0:
            print(f"[run5_crawl] skate command vx {vx:+.2f} wz {wz:+.2f} | tilt {tilt:.0f} | steps clipped {self.clipped}", flush=True)
        return target
