from __future__ import annotations

from booster_deploy.utils import k1pack
import json
import os
import threading
import time

import torch

from booster_deploy.utils.isaaclab import math as lab_math
from tasks.k1_backflip.k1_backflip import DAMPING, EFFORT, STIFFNESS, K1BackflipPolicyCfg

FOLDER = "models/sitdown"
_RLX = os.environ.get("K1_SITDOWN_ELBOW_RELAX_KP", "8.0")
RELAX_KP = None if _RLX.lower() == "off" else float(_RLX)
RELAX_MODE = os.environ.get("K1_SITDOWN_ELBOW_RELAX_MODE", "hold")
_EYM = os.environ.get("K1_SITDOWN_ELBOW_YAW_MAX", "")
ELBOW_YAW_MAX = float(_EYM) if _EYM else None
BLEND_STEPS = 20


def _blackbox(tag: str, n: int) -> None:
    run = time.strftime("%H%M%S")
    for k in range(1, n + 1):
        try:
            with open("/tmp/run5_blackbox_trigger.json", "w") as f:
                f.write('{"reason":"sitdown_%s_%s_%02d","monotonic_ns":%d}' % (tag, run, k, time.monotonic_ns()))
        except OSError:
            pass
        time.sleep(2.4)


def _record(tag: str, n: int) -> None:
    if os.environ.get("K1_SITDOWN_BLACKBOX", "1") == "1":
        threading.Thread(target=_blackbox, args=(tag, n), daemon=True).start()


class SitdownMode:
    def __init__(self, controller, device: str):
        self.robot = controller.robot
        cfg = K1BackflipPolicyCfg(
            checkpoint_path=f"{FOLDER}/k1_backflip.onnx", meta_path=f"{FOLDER}/k1_backflip_meta.json",
            start_frame=0, wait_frame=-1, go_after_s=-1.0, stop_at_motion_end=False, hold_at_motion_end=True,
            ramp_frames=0, crouch_s=0.0, settle_s=0.0, land_filter_alpha=1.0, device=device)
        self.policy = cfg.constructor(cfg, controller)
        seg = k1pack.load_json((os.path.join(self.policy.task_path, FOLDER, "segments.json")))
        self.prop = int(seg["prop_frame"])
        self.lift = {k: (int(v["start"]), int(v["hold"]), int(v["end"])) for k, v in seg["lift"].items()}
        assert self.lift["right"][2] <= self.policy.num_frames - 1, (self.lift, self.policy.num_frames)
        self.run_gains = [self.robot.joint_stiffness.clone(), self.robot.joint_damping.clone()]
        self.gains = [torch.tensor(STIFFNESS, dtype=self.run_gains[0].dtype), torch.tensor(DAMPING, dtype=self.run_gains[1].dtype)]
        k = float(os.environ.get("K1_SITDOWN_ANKLE_KD", "1.5"))
        self.ank_ids = [i for i, n in enumerate(self.robot.cfg.joint_names) if "ankle" in n.lower()]
        self.ank_alpha = float(os.environ.get("K1_SITDOWN_ANKLE_ALPHA", "0.5"))
        self._ank = None
        for i, n in enumerate(self.robot.cfg.joint_names):
            if "ankle" in n.lower():
                self.gains[1][i] *= k
        self.effort = None
        if getattr(self.robot, "effort_limit", None) is not None:
            self.effort = (self.robot.effort_limit.clone(), torch.tensor(EFFORT, dtype=self.robot.effort_limit.dtype))
        self._ey = None; self._ey_hold = None
        self.phase, self.frame, self.blend_from, self.blend_step, self.last_target = "off", 0, None, 0, None
        print("[run5_crawl] sitdown mode ready: App 坐下 / 抬左脚 / 抬右脚 buttons", flush=True)

    def _set(self, gains, effort_i: int) -> None:
        self.robot.joint_stiffness.copy_(gains[0])
        self.robot.joint_damping.copy_(gains[1])
        if self.effort is not None:
            self.robot.effort_limit.copy_(self.effort[effort_i])

    def start(self) -> None:
        self.phase, self.frame = "sitting", 0
        self.blend_from = self.robot.data.joint_pos.clone()
        self.blend_step = 0
        self.last_target = self.blend_from.clone()
        self._ank = None
        self._set(self.gains, 1)
        self._ey_hold = None
        self.policy.reset()
        print("[run5_crawl] sitdown skill started: sitting down", flush=True)
        _record("sit", 6)

    def stop(self) -> None:
        if self.phase != "off":
            _record("end", 3)
        self._set(self.run_gains, 0)
        self.phase = "off"

    def press(self, side: str) -> None:
        if self.phase == "prop":
            self.phase, self.frame = "up_" + side, self.lift[side][0]
            print(f"[run5_crawl] sitdown: lifting the {side} foot", flush=True)
            _record("lift_" + side, 3)
        elif self.phase == "held_" + side:
            self.phase = "down_" + side
            print(f"[run5_crawl] sitdown: putting the {side} foot down", flush=True)
            _record("down_" + side, 2)
        else:
            print(f"[run5_crawl] sitdown: {side} foot button ignored while {self.phase}", flush=True)

    def _advance(self) -> None:
        p = self.phase
        if p == "sitting":
            self.frame += 1
            if self.frame >= self.prop:
                self.frame, self.phase = self.prop, "prop"
                print("[run5_crawl] sitdown: sitting, leaning on the hands (抬左脚 / 抬右脚, L2 gets up)", flush=True)
        elif p.startswith("up_"):
            side = p[3:]; self.frame += 1
            if self.frame >= self.lift[side][1]:
                self.frame, self.phase = self.lift[side][1], "held_" + side
                print(f"[run5_crawl] sitdown: {side} foot up", flush=True)
        elif p.startswith("down_"):
            side = p[5:]; self.frame += 1
            if self.frame >= self.lift[side][2]:
                self.frame, self.phase = self.prop, "prop"
                print("[run5_crawl] sitdown: sitting, leaning on the hands (抬左脚 / 抬右脚, L2 gets up)", flush=True)

    def inference(self) -> torch.Tensor:
        self._advance()
        pol = self.policy
        pol.frame = min(self.frame, pol.num_frames - 2)
        if self.phase != "sitting":
            pol.align = lab_math.quat_mul(lab_math.yaw_quat(pol.ref_trunk_quat[pol.frame].reshape(1, 4)),
                                          lab_math.quat_inv(lab_math.yaw_quat(self.robot.data.root_quat_w.reshape(1, 4)))).reshape(4)
        target = pol.inference()
        if self.blend_step < BLEND_STEPS:
            alpha = (self.blend_step + 1) / BLEND_STEPS
            target = self.blend_from * (1.0 - alpha) + target * alpha
            self.blend_step += 1
        if self.ank_alpha < 1.0:
            target = target.clone()
            self._ank = target[self.ank_ids].clone() if self._ank is None else self.ank_alpha * target[self.ank_ids] + (1.0 - self.ank_alpha) * self._ank
            target[self.ank_ids] = self._ank
        if RELAX_KP is not None and self.phase != "sitting":
            target = target.clone()
            if self._ey is None:
                n = [x.lower() for x in self.robot.cfg.joint_names]
                self._ey = (n.index("right_elbow_yaw_joint"), n.index("left_elbow_yaw_joint"))
            if self._ey_hold is None:
                self._ey_hold = [float(self.robot.data.joint_pos[i]) for i in self._ey]
            for k, i in enumerate(self._ey):
                target[i] = self.robot.data.joint_pos[i] if RELAX_MODE == "follow" else self._ey_hold[k]
                self.robot.joint_stiffness[i] = RELAX_KP
        if ELBOW_YAW_MAX is not None:
            target = target.clone()
            if self._ey is None:
                n = [x.lower() for x in self.robot.cfg.joint_names]
                self._ey = (n.index("right_elbow_yaw_joint"), n.index("left_elbow_yaw_joint"))
            target[self._ey[0]] = torch.clamp(target[self._ey[0]], max=ELBOW_YAW_MAX)
            target[self._ey[1]] = torch.clamp(target[self._ey[1]], min=-ELBOW_YAW_MAX)
        self.last_target = target.clone()
        return target
