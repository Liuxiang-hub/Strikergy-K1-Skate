from __future__ import annotations

from booster_deploy.utils import k1pack
import json
import math
import os
import threading
import time

import numpy as np
import torch

from booster_deploy.utils.isaaclab import math as lab_math
from booster_deploy.utils.policy_runner import create_policy_runner

from .skate_mode import BLEND_STEPS, _blackbox

FOLDER = os.environ.get("K1_TRACK_FOLDER", "models/skate_track")
LIMITS = {"Head_Yaw": (-1.0, 1.0), "Head_Pitch": (-0.349, 0.855), "Left_Shoulder_Pitch": (-3.316, 1.22), "Left_Shoulder_Roll": (-1.74, 1.57),
          "Left_Elbow_Pitch": (-2.27, 2.27), "Left_Elbow_Yaw": (-2.44, 0.0), "Right_Shoulder_Pitch": (-3.316, 1.22), "Right_Shoulder_Roll": (-1.57, 1.74),
          "Right_Elbow_Pitch": (-2.27, 2.27), "Right_Elbow_Yaw": (0.0, 2.44), "Left_Hip_Pitch": (-3.0, 2.21), "Left_Hip_Roll": (-0.4, 1.57),
          "Left_Hip_Yaw": (-1.0, 1.0), "Left_Knee_Pitch": (0.0, 2.23), "Left_Ankle_Pitch": (-0.87, 0.345), "Left_Ankle_Roll": (-0.345, 0.345),
          "Right_Hip_Pitch": (-3.0, 2.21), "Right_Hip_Roll": (-1.57, 0.4), "Right_Hip_Yaw": (-1.0, 1.0), "Right_Knee_Pitch": (0.0, 2.23),
          "Right_Ankle_Pitch": (-0.87, 0.345), "Right_Ankle_Roll": (-0.345, 0.345)}
LIMIT_MARGIN = float(os.environ.get("K1_TRACK_LIMIT_MARGIN", "0.03"))
ANKLE_ROLL_MAX = float(os.environ.get("K1_TRACK_ANKLE_ROLL_MAX", "0.15"))
for _n in ("Left_Ankle_Roll", "Right_Ankle_Roll"):
    LIMITS[_n] = (max(LIMITS[_n][0], -ANKLE_ROLL_MAX - LIMIT_MARGIN), min(LIMITS[_n][1], ANKLE_ROLL_MAX + LIMIT_MARGIN))


SPLIT_STICKS = __import__("os").environ.get("K1_TRACK_SPLIT_STICKS", "1") == "1"


def _turn_stick(c) -> float:
    if not SPLIT_STICKS:
        return float(c.ang_vel_yaw)
    return float(getattr(c, "lin_vel_y", 0.0)) / abs(float(getattr(c, "vy_max", 0) or 1.0)) * abs(float(getattr(c, "vyaw_max", 0) or 1.0))


def _rearm(why: str) -> None:
    try:
        with open("/tmp/run5_restart_after_b", "w") as f:
            f.write(why + "\n")
    except OSError as exc:
        print(f"[run5_crawl] could not re-arm controller: {exc}", flush=True)

class SkateTrackMode:
    def __init__(self, controller, device: str):
        self.controller = controller; self.robot = controller.robot; self.device = torch.device(device)
        here = FOLDER if os.path.isabs(FOLDER) else os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "k1_backflip", FOLDER)
        meta = k1pack.load_json((os.path.join(here, "k1_skate_track_meta.json")))
        assert meta["obs_layout"] == ["base_ang_vel", "projected_gravity", "joint_pos", "joint_vel", "actions", "command", "ref_phase", "ref_target"], meta["obs_layout"]
        self.obs_dim = int(meta["obs_dim"])
        self.model = create_policy_runner(os.path.join(here, "k1_skate_track.onnx"), self.device)
        names = meta["policy_joint_names"]
        real = [n.replace("aa", "", 1) if n.startswith("aa") else n for n in self.robot.cfg.joint_names]
        idx = lambda ns: torch.tensor([real.index(n.lower() + "_joint") for n in ns], dtype=torch.long, device=self.device)
        self.to_real, self.ref_real = idx(names), idx(meta["ref_joint_names"])
        f = lambda k: torch.tensor(meta[k], dtype=torch.float32, device=self.device)
        self.default, self.scale, self.offset = f("default_joint_pos"), f("action_scale"), f("action_offset")
        self.lo = torch.tensor([LIMITS[n][0] + LIMIT_MARGIN for n in names], dtype=torch.float32, device=self.device)
        self.hi = torch.tensor([LIMITS[n][1] - LIMIT_MARGIN for n in names], dtype=torch.float32, device=self.device)
        self.clipped = 0
        kp, kd = f("kp"), f("kd")
        k = float(os.environ.get("K1_SKATE_ANKLE_KD", "1.5"))
        for i, n in enumerate(names):
            if "Ankle" in n:
                kd[i] *= k
        c = k1pack.load_npz(os.path.join(here, "k1_skate_track_clips.npz"))
        self.Q = torch.tensor(c["Q"], dtype=torch.float32, device=self.device); self.L = [float(x) for x in c["length"]]
        self.clip_names = [str(x) for x in c["names"]]; self.speeds = [float(x) for x in c["speeds"]]
        self.brake_on, self.brake_off, self.stand_on, self.stand_off = [float(x) for x in c["thresholds"]]
        self.brake_est = float(os.environ.get("K1_TRACK_BRAKE_EST", meta.get("brake_est", 0.0))); self.vhat = 0.0
        self.v_meas = None
        self.look = int(meta["look"]); self.fps = float(meta["clock_frames_per_s"])
        assert self.Q.shape[2] == len(meta["ref_joint_names"]) and self.obs_dim == 3 + 3 + 3 * len(names) + 3 + 2 + self.Q.shape[2], (self.Q.shape, self.obs_dim)
        self.run_gains = [self.robot.joint_stiffness.clone(), self.robot.joint_damping.clone()]
        self.gains = [self.run_gains[0].clone(), self.run_gains[1].clone()]
        self.gains[0][self.to_real] = kp.to(self.gains[0].dtype); self.gains[1][self.to_real] = kd.to(self.gains[1].dtype)
        self.vx_max = float(os.environ.get("K1_TRACK_VX_MAX", "1.5")); self.vx_back = float(os.environ.get("K1_TRACK_VX_BACK", "0.5"))
        self.wz_max = float(os.environ.get("K1_TRACK_WZ_MAX", "0.8")); self.accel = float(os.environ.get("K1_TRACK_ACCEL", "0.8"))
        self.decel = float(os.environ.get("K1_TRACK_DECEL", "1.5" if self.brake_est > 0 else "0.3"))
        self.last = torch.zeros(len(names), dtype=torch.float32, device=self.device)
        self.cmd = [0.0, 0.0]; self.phase = "off"; self.blend_from = None; self.blend_step = 0; self.last_target = None
        self._tilt_t = None; self.dt = controller.cfg.policy_dt; self.n = 0
        self.cur, self.ph, self.stand, self.brake = 0, 0.0, True, False
        self.helper = None; self.on_helper = False
        if os.environ.get("K1_TRACK_HELPER", "1") == "1":
            try:
                from .skate_mode import SkateMode
                self.helper = SkateMode(controller, device)
                self.helper.turn_from_side = SPLIT_STICKS
            except Exception as exc:
                print(f"[run5_crawl] speed skate: no helper for backward / turns ({exc})", flush=True)
        print(f"[run5_crawl] speed skate mode ready: App 速滑 (clips {self.clip_names}, vx {-self.vx_back}..{self.vx_max}, wz +-{self.wz_max}, ankle kd x{k})", flush=True)

    def _set(self, g) -> None:
        self.robot.joint_stiffness.copy_(g[0]); self.robot.joint_damping.copy_(g[1])

    def start(self) -> None:
        self.phase = "skating"; self.last.zero_(); self.cmd = [0.0, 0.0]; self._tilt_t = None; self.n = 0
        self.on_helper = False; self._vest = 0.0
        self.cur, self.ph, self.stand, self.brake = 0, 0.0, True, False; self.vhat = 0.0
        self.blend_from = self.robot.data.joint_pos.clone(); self.blend_step = 0; self.last_target = self.blend_from.clone()
        self._set(self.gains)
        print("[run5_crawl] speed skate started: skating (sticks: speed / turn, B: damping)", flush=True)
        if os.environ.get("K1_SKATE_BLACKBOX", "1") == "1":
            threading.Thread(target=_blackbox, daemon=True).start()

    def stop(self) -> None:
        self._set(self.run_gains); self.phase = "off"

    def still(self) -> bool:
        return abs(self.cmd[0]) < 0.05 and abs(self.cmd[1]) < 0.05

    def _command(self):
        c = self.controller.vel_command
        vx = max(-self.vx_back, min(self.vx_max, float(c.lin_vel_x))); wz = max(-self.wz_max, min(self.wz_max, _turn_stick(c)))
        slowing = abs(vx) < abs(self.cmd[0]) or vx * self.cmd[0] < 0
        d = (self.decel if slowing else self.accel) * self.dt
        self.cmd[0] += max(-d, min(d, vx - self.cmd[0])); self.cmd[1] += max(-2 * d, min(2 * d, wz - self.cmd[1]))
        return self.cmd

    def _select(self, vx_c: float, wz_c: float) -> int:
        if self.brake_est > 0:
            self.vhat += (vx_c - self.vhat) * min(1.0, self.dt / self.brake_est)
        vx = float(self.v_meas) if self.v_meas is not None else self.vhat if self.brake_est > 0 else vx_c
        self.brake = ((vx - vx_c > self.brake_off) and vx > 0.15) if self.brake else ((vx - vx_c > self.brake_on) and vx > 0.3)
        self.stand = vx_c < (self.stand_off if self.stand else self.stand_on)
        i = 1 + int(np.argmin([abs(vx_c - s) for s in self.speeds]))
        if self.stand:
            i = 0
        if self.brake:
            i = self.clip_names.index("brake")
        if abs(wz_c) > 0.3:
            i = self.clip_names.index("turn_left" if wz_c > 0 else "turn_right")
        if vx_c < -0.2:
            i = self.clip_names.index("backward_1p0")
        return i

    def _advance(self, vx_c: float, wz_c: float) -> None:
        i = self._select(vx_c, wz_c)
        ph = self.ph / self.L[self.cur] * self.L[i] if i != self.cur else self.ph
        self.ph = float(np.remainder(ph + self.dt * self.fps, self.L[i])); self.cur = i

    def _to_helper(self) -> None:
        self._sw_t = time.monotonic()
        h = self.helper; h.phase = "skating"; h.last.zero_(); h.cmd = list(self.cmd); h._tilt_t = None; h.n = 0
        h.blend_from = self.robot.data.joint_pos.clone(); h.blend_step = 0; h.last_target = h.blend_from.clone(); h.back_on = self.cmd[0] < -0.05
        h._set(h.gains); self.on_helper = True
        print(f"[run5_crawl] speed skate: hands-behind model takes over (vx {self.cmd[0]:+.2f} wz {self.cmd[1]:+.2f})", flush=True)

    def _from_helper(self) -> None:
        self._sw_t = time.monotonic()
        self.cmd = list(self.helper.cmd); self.last.zero_(); self.cur, self.ph, self.stand, self.brake = 0, 0.0, False, False
        self.blend_from = self.robot.data.joint_pos.clone(); self.blend_step = 0; self.last_target = self.blend_from.clone()
        self._set(self.gains); self.on_helper = False
        print(f"[run5_crawl] speed skate: back to the speed-skate model (vx {self.cmd[0]:+.2f})", flush=True)

    def inference(self) -> torch.Tensor:
        self._flag_n = getattr(self, "_flag_n", 0) + 1
        if SPLIT_STICKS and self._flag_n % 10 == 1:
            try:
                with open("/dev/shm/k1_speedskate_sticks", "a"):
                    pass
                os.utime("/dev/shm/k1_speedskate_sticks")
            except OSError:
                pass
        q = self.robot.data.root_quat_w
        g = lab_math.quat_apply_inverse(q, torch.tensor([0.0, 0.0, -1.0], dtype=torch.float32, device=self.device))
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -float(g[2])))))
        now = time.monotonic()
        if tilt > 55.0:
            self._tilt_t = self._tilt_t or now
            if now - self._tilt_t > 0.3:
                print(f"[run5_crawl] speed skate: fallen (tilt {tilt:.0f} deg), stopping", flush=True)
                _rearm("speedskate_fallen")
                self.controller.stop()
        else:
            self._tilt_t = None
        if self.helper is not None:
            c = self.controller.vel_command; sx, sw = float(c.lin_vel_x), _turn_stick(c)
            self._vest = getattr(self, "_vest", 0.0)
            self._vest += (max(self.cmd[0], 0.0) - self._vest) * min(1.0, self.dt / float(os.environ.get("K1_TRACK_HANDOVER_TAU", "1.2")))
            hold_ok = time.monotonic() - getattr(self, "_sw_t", -1e9) > float(os.environ.get("K1_TRACK_SWITCH_HOLD", "1.0"))
            if hold_ok and not self.on_helper and self.cmd[0] < 0.05 and self._vest < 0.15 and (sx < -0.15 or self.cmd[0] < -0.10 or abs(sw) > 0.3):
                self._to_helper()
            elif hold_ok and self.on_helper and abs(sw) < 0.1 and abs(self.helper.cmd[1]) < 0.15 and ((sx > 0.05 and self.helper.cmd[0] >= 0.3) or (abs(sx) <= 0.05 and abs(self.helper.cmd[0]) < 0.05)):
                self._from_helper()
            if self.on_helper:
                t = self.helper.inference(); self.last_target = t.clone(); self.n += 1
                return t
        vx, wz = self._command()
        L = self.L[self.cur]; a_ph = 2 * math.pi * self.ph / L
        tgt = self.Q[self.cur, int(np.remainder(self.ph + self.look, L))]
        jp = self.robot.data.joint_pos
        obs = torch.cat([self.robot.data.root_ang_vel_b, g, jp[self.to_real] - self.default, self.robot.data.joint_vel[self.to_real], self.last,
                         torch.tensor([vx, 0.0, wz, math.sin(a_ph), math.cos(a_ph)], dtype=torch.float32, device=self.device), tgt - jp[self.ref_real]])
        if obs.numel() != self.obs_dim or not torch.isfinite(obs).all():
            raise RuntimeError("bad speed skate observation")
        with torch.inference_mode():
            a = self.model(obs.reshape(1, -1)).reshape(-1)
        if a.numel() != 22 or not torch.isfinite(a).all():
            raise RuntimeError("bad speed skate action")
        self.last.copy_(a)
        self._advance(vx, wz)
        target = self.robot.default_joint_pos.to(self.device).clone() if self.last_target is None else self.last_target.clone()
        raw = self.offset + self.scale * a
        tgt = torch.minimum(torch.maximum(raw, self.lo), self.hi)
        if bool((tgt != raw).any()):
            self.clipped += 1
        target[self.to_real] = tgt
        if self.blend_step < BLEND_STEPS:
            al = (self.blend_step + 1) / BLEND_STEPS
            target = self.blend_from * (1.0 - al) + target * al
            self.blend_step += 1
        self.last_target = target.clone(); self.n += 1
        if self.n % 50 == 0:
            print(f"[run5_crawl] speed skate command vx {vx:+.2f} wz {wz:+.2f} | clip {self.clip_names[self.cur]} | tilt {tilt:.0f} | steps clipped {self.clipped}", flush=True)
        return target
