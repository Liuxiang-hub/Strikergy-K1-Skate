from __future__ import annotations

import math
import os
import time

import numpy as np

import torch

from booster_deploy.controllers.base_controller import BaseController, Policy
from booster_deploy.controllers.controller_cfg import PolicyCfg
from booster_deploy.utils.isaaclab.configclass import configclass
from booster_deploy.utils.registry import register_task

from tasks.k1_crawl.k1_crawl import K1CrawlPolicyCfg, STAND, STIFFNESS as CRAWL_KP, DAMPING as CRAWL_KD
from tasks.run5.run5 import DEFAULT_JOINT_POS, DEPLOY_DAMPING, DEPLOY_STIFFNESS, Run5HardwareControllerCfg

HOLD_S = 1.0
CRAWL_STATES = ("hold_then_down", "crawl", "standing_up", "hold_then_run")
SKILL_HATS = {"heel": "right", "side": "left", "power": "rb", "rollf": "rollf", "rollb": "rollb", "rolll": "rolll", "rollr": "rollr", "rollp": "rollp"}
RUN_MODEL = "models/run5_stand.onnx"
RESTART_MARKER = "/tmp/run5_restart_after_b"
CRAWL_GAIN = {"vx_fwd": 0.4, "vx_back": 1.6, "vy": 0.5, "wz": 0.6}
CRAWL_MAX = (0.8, 0.5, 1.2)
SHOULDER_OUT = float(os.environ.get("K1_SHOULDER_OUT", "0"))
SHOULDER_RAMP_S = 1.0
SHOULDER_SKIP = tuple(x for x in os.environ.get("K1_SHOULDER_SKIP", "ball,kick,heel,hand,stair,sitdown,skate,skategetup,skatetrack,skatearab").split(",") if x)


def shoulder_out(names, out=SHOULDER_OUT):
    ids = [i for i, n in enumerate(names) if "shoulder_roll" in n.lower()]
    assert len(ids) == 2 and "left" in names[ids[0]].lower(), names
    return ids, torch.tensor([out, -out])


STATE_FILE = os.environ.get("K1_STATE_FILE", "/dev/shm/k1_state")


def publish_state(state: str, phase: str) -> None:
    try:
        with open(STATE_FILE + ".tmp", "w") as f:
            f.write(f"{state} {phase or '-'} {time.monotonic():.3f}\n")
        os.replace(STATE_FILE + ".tmp", STATE_FILE)
    except OSError:
        pass


HEAD_FILE = os.environ.get("K1_WEB_FILE", "/dev/shm/k1_web")
HEAD_RATE = (1.2, 0.9)
HEAD_YAW_LIM, HEAD_PITCH_LIM = (-math.radians(58), math.radians(58)), (-math.radians(17), math.radians(51))
HEAD_HOLD_S, HEAD_IN_S, HEAD_OUT_S = 10.0, 0.25, 1.5
HEAD_STALE_S = 0.35


class HeadCmd:

    def __init__(self, names, dt: float):
        self.ids = [next(i for i, n in enumerate(names) if "head" in n.lower() and k in n.lower()) for k in ("yaw", "pitch")]
        self.dt, self.mm, self.cmd, self.idle, self.w = dt, None, None, 1e9, 0.0
        self.applied = None
        self.off = np.zeros(2, np.float32)

    def _stick(self):
        try:
            if self.mm is None:
                if not os.path.exists(HEAD_FILE) or os.path.getsize(HEAD_FILE) < 11 * 8:
                    return None
                self.mm = np.memmap(HEAD_FILE, dtype=np.float64, mode="r", shape=(11,))
            v = np.array(self.mm[:11])
        except (OSError, ValueError):
            self.mm = None
            return None
        if v[0] <= 0 or time.monotonic() - v[10] > HEAD_STALE_S:
            return None
        x, y = float(np.clip(v[8], -1, 1)), float(np.clip(v[9], -1, 1))
        return (x, y) if max(abs(x), abs(y)) > .05 else None

    def step(self, own: np.ndarray) -> np.ndarray:
        push = self._stick()
        if push is not None:
            if self.cmd is None:
                self.cmd = (self.applied if self.applied is not None and self.w > 0 else own).astype(np.float64).copy()
            self.cmd[0] = np.clip(self.cmd[0] - push[0] * HEAD_RATE[0] * self.dt, *HEAD_YAW_LIM)
            self.cmd[1] = np.clip(self.cmd[1] - push[1] * HEAD_RATE[1] * self.dt, *HEAD_PITCH_LIM)
            self.idle = 0.0
        else:
            self.idle += self.dt
        goal = 1.0 if self.cmd is not None and self.idle < HEAD_HOLD_S else 0.0
        rate = self.dt / (HEAD_IN_S if goal > self.w else HEAD_OUT_S)
        self.w = float(np.clip(self.w + np.clip(goal - self.w, -rate, rate), 0, 1))
        if self.w == 0.0:
            self.cmd = None
        ws = self.w * self.w * (3 - 2 * self.w)
        out = own if self.cmd is None else own + ws * (self.cmd - own)
        self.applied = out.astype(np.float32)
        self.off = (self.applied - own).astype(np.float32)
        return self.applied


ANKLE_ROLL_ALPHA = float(os.environ.get("K1_ANKLE_ROLL_ALPHA", "0.5"))
STAIR_HANDOFF_STEPS = 20


class Run5CrawlPolicy(Policy):
    def __init__(self, cfg: "Run5CrawlPolicyCfg", controller: BaseController):
        super().__init__(cfg, controller)
        self.cfg = cfg
        self.run = cfg.run_policy.constructor(cfg.run_policy, controller)
        try:
            self.crawl = cfg.crawl_policy.constructor(cfg.crawl_policy, controller)
            self.crawl.command_fn = self._crawl_command
        except Exception as exc:
            self.crawl = None
            print(f"[run5_crawl] crawl mode off: {exc}", flush=True)
        try:
            from .ball_mode import BallMode
            self.ball = BallMode(controller, cfg.run_policy.device)
        except Exception as exc:
            self.ball = None
            print(f"[run5_crawl] ball mode off: {exc}", flush=True)
        try:
            from .flip_mode import FlipMode
            self.flip = FlipMode(controller, cfg.run_policy.device)
        except Exception as exc:
            self.flip = None
            print(f"[run5_crawl] flip mode off: {exc}", flush=True)
        try:
            from .hand_mode import HandMode
            self.hand = HandMode(controller, cfg.run_policy.device)
        except Exception as exc:
            self.hand = None
            print(f"[run5_crawl] hand mode off: {exc}", flush=True)
        try:
            from .getup_mode import GetupMode
            self.getup = GetupMode(controller, cfg.run_policy.device)
        except Exception as exc:
            self.getup = None
            print(f"[run5_crawl] getup mode off: {exc}", flush=True)
        try:
            from .sit_mode import SitMode
            self.sit = SitMode(controller, cfg.run_policy.device)
        except Exception as exc:
            self.sit = None
            print(f"[run5_crawl] sit mode off: {exc}", flush=True)
        try:
            from .stair_mode import StairMode
            self.stair = StairMode(controller, cfg.run_policy.device)
        except Exception as exc:
            self.stair = None
            print(f"[run5_crawl] stair mode off: {exc}", flush=True)
        try:
            from .sitdown_mode import SitdownMode
            self.sitdown = SitdownMode(controller, cfg.run_policy.device)
        except Exception as exc:
            self.sitdown = None
            print(f"[run5_crawl] sitdown mode off: {exc}", flush=True)
        try:
            from .skate_mode import SkateMode
            self.skate = SkateMode(controller, cfg.run_policy.device)
        except Exception as exc:
            self.skate = None
            print(f"[run5_crawl] skate mode off: {exc}", flush=True)
        try:
            from .skate_track_mode import SkateTrackMode
            self.skatetrack = SkateTrackMode(controller, cfg.run_policy.device)
        except Exception as exc:
            self.skatetrack = None
            print(f"[run5_crawl] speed skate mode off: {exc}", flush=True)
        self.skatearab = None
        if self.skate is not None:
            try:
                from .skate_arab_mode import SkateArabMode
                self.skatearab = SkateArabMode(controller, cfg.run_policy.device)
            except Exception as exc:
                print(f"[run5_crawl] arabesque mode off: {exc}", flush=True)
        self.skatekip = None
        if os.environ.get("K1_SKATEUP_KIP", "0") == "1":
            try:
                from .skate_kip_mode import SkateKipMode
                self.skatekip = SkateKipMode(controller, cfg.run_policy.device)
            except Exception as exc:
                print(f"[run5_crawl] kip-up mode off: {exc}", flush=True)
        try:
            from .skate_getup_mode import SkateGetupMode
            self.skate_getup = SkateGetupMode(controller, cfg.run_policy.device)
        except Exception as exc:
            self.skate_getup = None
            print(f"[run5_crawl] skate getup mode off: {exc}", flush=True)
        self.heel = self.side = self.power = self.rollf = self.rollb = self.rolll = self.rollr = self.rollp = None
        for attr, maker in (("heel", "HeelMode"), ("side", "SideMode"), ("power", "PowerMode"), ("rollf", "RollMode_rollf"), ("rollb", "RollMode_rollb"), ("rolll", "RollMode_rolll"), ("rollr", "RollMode_rollr"), ("rollp", "RollMode_rollp")):
            try:
                from . import heel_mode
                setattr(self, attr, getattr(heel_mode, maker)(controller, self.run, cfg.run_policy.device))
            except Exception as exc:
                print(f"[run5_crawl] {attr} mode off: {exc}", flush=True)
        self.sim_sit_on_start = False
        self.seen_balls, self.sim_balls, self.still_steps = None, 0, 0
        self.seen_hat = {"down": None, "lb": None, "lt": None, "right": None, "left": None, "rb": None, "rollf": None, "rollb": None, "rolll": None, "rollr": None, "rollp": None, "hand": None, "hand2": None, "hand3": None, "stairup": None, "stairdown": None, "sitdown": None, "liftl": None, "liftr": None, "skate": None, "skateup": None, "skatetrack": None, "skatearab": None}
        self.sim_hat = {name: 0 for name in self.seen_hat}
        self.sim_getup_on_start = False
        self.dt = controller.cfg.policy_dt
        self.state, self.timer, self.seen_toggles, self.sim_toggles = "run", 0.0, None, 0
        self.run_blend_from, self.run_blend_step = None, 0

    def request_toggle(self) -> None:
        self.sim_toggles += 1

    def request_ball(self) -> None:
        self.sim_balls += 1

    def request_hat(self, name: str) -> None:
        self.sim_hat[name] += 1

    def request_getup_on_start(self) -> None:
        self.sim_getup_on_start = True

    def request_sit_on_start(self) -> None:
        self.sim_sit_on_start = True

    def _take_sit_on_start(self) -> bool:
        flag = getattr(getattr(self.controller, "portal", None), "sit_on_start", None)
        hit = self.sim_sit_on_start or (flag is not None and flag.value != 0)
        self.sim_sit_on_start = False
        if flag is not None and flag.value != 0:
            flag.value = 0
        return hit

    def _take_getup_on_start(self) -> bool:
        flag = getattr(getattr(self.controller, "portal", None), "getup_on_start", None)
        hit = self.sim_getup_on_start or (flag is not None and flag.value != 0)
        self.sim_getup_on_start = False
        if flag is not None and flag.value != 0:
            flag.value = 0
        return hit

    def _hat_pressed(self, name: str) -> bool:
        counter = getattr(getattr(self.controller, "portal", None), f"{name}_toggle", None)
        n = (counter.value if counter is not None else 0) + self.sim_hat[name]
        pressed = self.seen_hat[name] is not None and n != self.seen_hat[name]
        self.seen_hat[name] = n
        return pressed

    def _balls(self) -> int:
        counter = getattr(getattr(self.controller, "portal", None), "ball_toggle", None)
        return (counter.value if counter is not None else 0) + self.sim_balls

    def _toggles(self) -> int:
        portal = getattr(self.controller, "portal", None)
        counter = getattr(portal, "crawl_toggle", None)
        return (counter.value if counter is not None else 0) + self.sim_toggles

    def _crawl_command(self):
        c = self.controller.vel_command
        clip = lambda v, m: max(-m, min(m, v))
        gx = CRAWL_GAIN["vx_fwd"] if c.lin_vel_x >= 0 else CRAWL_GAIN["vx_back"]
        return (clip(c.lin_vel_x * gx, CRAWL_MAX[0]), clip(c.lin_vel_y * CRAWL_GAIN["vy"], CRAWL_MAX[1]),
                clip(c.ang_vel_yaw * CRAWL_GAIN["wz"], CRAWL_MAX[2]))

    def reset(self) -> None:
        if self.state == "ball" and self.ball is not None:
            self.ball.stop()
        if self.state == "flip" and self.flip is not None:
            self.flip.stop()
        if self.state == "hand" and self.hand is not None:
            self.hand.stop()
        if self.state == "getup" and self.getup is not None:
            self.getup.stop()
        if self.state == "sit" and self.sit is not None:
            self.sit.stop()
        if self.state in SKILL_HATS and getattr(self, self.state) is not None:
            getattr(self, self.state).stop()
        if self.state == "stair" and self.stair is not None:
            self.stair.stop()
        if self.state == "sitdown" and self.sitdown is not None:
            self.sitdown.stop()
        if self.state == "skate" and self.skate is not None:
            self.skate.stop()
        if self.state == "skategetup" and self.skate_getup is not None:
            self.skate_getup.stop()
        if self.state == "skatekip" and self.skatekip is not None:
            self.skatekip.stop()
        if self.state == "skatetrack" and self.skatetrack is not None:
            self.skatetrack.stop()
        if self.state == "skatearab" and self.skatearab is not None:
            self.skatearab.stop()
            if self.skate is not None:
                self.skate.stop()
        self.run.reset()
        self.run_blend_from, self.run_blend_step = None, 0
        self.state, self.timer = "run", 0.0
        self.seen_toggles = self._toggles()
        self.seen_balls = self._balls()
        for name in self.seen_hat:
            self._hat_pressed(name)

    def _step_flip(self, ball_pressed: bool, pressed: bool) -> bool:
        from .ball_mode import STILL_STEPS
        down, lb = self._hat_pressed("down"), self._hat_pressed("lb")
        if self.state == "run":
            if not lb:
                return False
            if self.still_steps < STILL_STEPS:
                print("[run5_crawl] LB ignored: let go of the sticks and stand still for half a second first", flush=True)
                return False
            self.flip.enter()
            self.state = "flip"
            print("[run5_crawl] LB: flip mode", flush=True)
            return True
        if lb and self.state != "flip":
            print(f"[run5_crawl] LB ignored while {self.state}: the flip mode starts from run mode only", flush=True)
        if self.state != "flip":
            return False
        if pressed and self.flip.can_leave():
            self.flip.stop()
            self.run.reset()
            self.state = "run"
            print("[run5_crawl] Y: left flip mode before the flip, back to run5", flush=True)
        elif (ball_pressed or down) and self.flip.can_go():
            kind = "hero" if ball_pressed else "sym5"
            self.flip.go(kind)
            print(f"[run5_crawl] {kind} flip: go (1.3 s to takeoff)", flush=True)
        elif self.flip.done():
            self.flip.stop()
            self.run.reset()
            self.state = "run"
            print("[run5_crawl] flip over: back to run5", flush=True)
        return True

    def _step_hand(self) -> bool:
        from .ball_mode import STILL_STEPS
        hats = [h for h in ("hand", "hand2", "hand3") if self._hat_pressed(h)]
        pressed = bool(hats)
        if self.state == "run":
            if not pressed:
                return False
            if self.hand is not None and hats[0] not in self.hand.policies:
                print(f"[run5_crawl] hand button ignored: {hats[0]} has no model", flush=True)
                return False
            if self.hand is None:
                print("[run5_crawl] hand button ignored: hand mode is off", flush=True)
                return False
            if self.still_steps < STILL_STEPS:
                print("[run5_crawl] hand button ignored: let go of the sticks and stand still for half a second first", flush=True)
                return False
            self.hand.enter(hats[0])
            self.state = "hand"
            print(f"[run5_crawl] hand: handstand mode {hats[0]} (up in 1 s; any handstand button again = come down)", flush=True)
            return True
        if pressed and self.state != "hand":
            print(f"[run5_crawl] hand button ignored while {self.state}: the handstand starts from run mode only", flush=True)
        if self.state != "hand":
            return False
        for name in self.seen_hat:
            if name not in ("hand", "hand2", "hand3", "lt"):
                self._hat_pressed(name)
        if pressed:
            self.hand.toggle()
            if self.hand.phase == "down":
                print("[run5_crawl] hand: coming down", flush=True)
        if self.hand.done():
            self.hand.stop()
            self.run.reset()
            self.state = "run"
            print("[run5_crawl] handstand over: back to run5", flush=True)
        return True

    def _fall_watch(self) -> bool:
        if self.state == "run":
            return True
        mode = getattr(self, self.state, None) if self.state in SKILL_HATS else None
        return mode is not None and mode.phase != "kick"

    def _step_skill(self, name: str, hat: str) -> bool:
        from .ball_mode import STILL_STEPS
        mode, pressed = getattr(self, name), self._hat_pressed(hat)
        if self.state == "run" and pressed:
            if mode is None:
                print(f"[run5_crawl] D-pad {hat} ignored: {name} mode is off", flush=True)
                return False
            if self.still_steps < STILL_STEPS:
                print(f"[run5_crawl] D-pad {hat} ignored: let go of the sticks and stand still for half a second first", flush=True)
                return False
            why = mode.start()
            if why:
                print(f"[run5_crawl] D-pad {hat} ignored: {why}", flush=True)
                return False
            self.state = name
            print(f"[run5_crawl] D-pad {hat}: {mode.label} mode (find the ball, walk to it, kick; a stick push cancels)", flush=True)
            return True
        if pressed and self.state != name:
            print(f"[run5_crawl] D-pad {hat} ignored while {self.state}: the {name} kick starts from run mode only", flush=True)
        if self.state != name:
            return False
        why = mode.finished()
        if why:
            mode.stop()
            self.run.reset()
            self.state = "run"
            print(f"[run5_crawl] {mode.label} mode over ({why}): back to run5", flush=True)
            return False
        return True

    def _step_getup(self, pressed: bool, ball_pressed: bool) -> bool:
        l2, at_start = self._hat_pressed("lt"), self._take_getup_on_start()
        if self.getup is None:
            if l2 or at_start:
                print("[run5_crawl] L2 ignored: getup mode is off (run5 stands instead)", flush=True)
            return False
        if self.state != "getup":
            if l2 and self.state in CRAWL_STATES:
                print("[run5_crawl] L2 ignored while crawling: Y stands up", flush=True)
                l2 = False
            why = ("L2 in X/B standby" if at_start else "L2" if l2
                   else "falling while running" if self._fall_watch() and self.getup.falling() else None)
            if why is None:
                return False
            if self.state == "flip":
                self.flip.stop()
            elif self.state == "ball":
                self.ball.stop()
            elif self.state == "sit":
                self.sit.stop()
            elif self.state == "hand":
                self.hand.stop()
            elif self.state in SKILL_HATS:
                getattr(self, self.state).stop()
            elif self.state == "stair":
                self.stair.stop()
            elif self.state == "sitdown":
                self.sitdown.stop()
            self.getup.enter(f"{why}, from {self.state}")
            self.state, self.timer = "getup", 0.0
            return True
        down, lb = self._hat_pressed("down"), self._hat_pressed("lb")
        if l2 or pressed or ball_pressed or down or lb:
            print("[run5_crawl] buttons ignored while getting up (B still stops)", flush=True)
        if self.getup.done() or (self.getup.timed_out() and self.getup.upright()):
            if not self.getup.done():
                print("[run5_crawl] getup: standing but not still at the timeout, run5 takes over", flush=True)
            self.getup.stop()
            self.run.reset()
            self.state = "run"
        elif self.getup.timed_out():
            print("[run5_crawl] getup: not up after the timeout, stopping (X to re-arm)", flush=True)
            try:
                with open(RESTART_MARKER, "w") as f:
                    f.write("getup_timeout\n")
            except OSError as exc:
                print(f"[run5_crawl] could not re-arm controller: {exc}")
            self.controller.stop()
        return True

    def _step_stair(self, pressed: bool, ball_pressed: bool) -> bool:
        from .ball_mode import STILL_STEPS, sticks_off

        up, down = self._hat_pressed("stairup"), self._hat_pressed("stairdown")
        if self.state == "run":
            if not (up or down):
                return False
            if up and down:
                print("[run5_crawl] stair request ignored: press only one stair button", flush=True)
                return False
            if self.stair is None:
                print("[run5_crawl] stair request ignored: stair mode is off", flush=True)
                return False
            if self.still_steps < STILL_STEPS or not sticks_off(self.controller.vel_command):
                print("[run5_crawl] stair request ignored: release the sticks and stand still for half a second", flush=True)
                return False
            self.stair.start("up" if up else "down")
            self.state, self.timer = "stair", 0.0
            return True
        if self.state != "stair":
            if up or down:
                print(f"[run5_crawl] stair request ignored while {self.state}", flush=True)
            return False

        other = [self._hat_pressed(name) for name in self.seen_hat if name not in ("stairup", "stairdown", "lt")]
        if up or down or pressed or ball_pressed or any(other):
            print("[run5_crawl] buttons ignored during the stair skill (B still stops, L2 starts get-up)", flush=True)
        if self.stair.done():
            handoff = self.stair.last_target.clone()
            self.stair.stop()
            self.run.reset()
            self.run_blend_from, self.run_blend_step = handoff, 0
            self.state, self.timer = "run", 0.0
            print("[run5_crawl] stair skill over: run5 restored for manual platform driving", flush=True)
        return True

    def _step_skate(self, pressed: bool, ball_pressed: bool) -> bool:
        from .ball_mode import sticks_off

        arab = self._hat_pressed("skatearab")
        if self.state == "skatearab":
            if self.skatearab.finished():
                self.skatearab.finish(); self.state, self.timer = "skate", 0.0
            elif arab or pressed or ball_pressed or any(self._hat_pressed(name) for name in self.seen_hat if name != "skatearab"):
                print("[run5_crawl] buttons ignored during the arabesque (B stops)", flush=True)
            return True
        if arab:
            why = "it is off" if self.skatearab is None else self.skatearab.can_start(self.skate) if self.state == "skate" else f"轮滑 (hands-behind) first, now {self.state}"
            if not why and not sticks_off(self.controller.vel_command):
                why = "release the sticks first"
            if why:
                print(f"[run5_crawl] 燕式 ignored: {why}", flush=True)
            else:
                self.skatearab.start(self.skate, self.skatetrack); self.state, self.timer = "skatearab", 0.0
                return True
        go = {"skate": self._hat_pressed("skate"), "skatetrack": self._hat_pressed("skatetrack")}
        want = "skatetrack" if go["skatetrack"] else "skate" if go["skate"] else None
        mode = lambda name: self.skate if name == "skate" else self.skatetrack
        if self.state == "run":
            if want is None:
                return False
            if mode(want) is None:
                print(f"[run5_crawl] {want} request ignored: that mode is off", flush=True)
                return False
            if not sticks_off(self.controller.vel_command):
                print(f"[run5_crawl] {want} request ignored: release the sticks first", flush=True)
                return False
            mode(want).start()
            self.state, self.timer = want, 0.0
            return True
        if self.state not in ("skate", "skatetrack"):
            if want is not None:
                print(f"[run5_crawl] {want} request ignored while {self.state}", flush=True)
            return False
        if want is not None and want != self.state:
            cur = mode(self.state)
            if mode(want) is None:
                print(f"[run5_crawl] {want} request ignored: that mode is off", flush=True)
            elif not (sticks_off(self.controller.vel_command) and abs(cur.cmd[0]) < 0.05 and abs(cur.cmd[1]) < 0.05):
                print(f"[run5_crawl] {want} request ignored: release the sticks and let it stop first", flush=True)
            else:
                cur.stop(); mode(want).start(); self.state, self.timer = want, 0.0
                print(f"[run5_crawl] skates: switched to {want}", flush=True)
            return True
        other = [self._hat_pressed(name) for name in self.seen_hat if name not in ("skate", "skatetrack", "skatearab")]
        if want is not None or pressed or ball_pressed or any(other):
            print("[run5_crawl] buttons ignored while skating (sticks steer, B stops)", flush=True)
        return True

    def _step_sitdown(self, pressed: bool, ball_pressed: bool) -> bool:
        from .ball_mode import STILL_STEPS, sticks_off

        sit, left, right = self._hat_pressed("sitdown"), self._hat_pressed("liftl"), self._hat_pressed("liftr")
        up = self._hat_pressed("skateup")
        if up and self.state == "sitdown":
            if self.sitdown.phase != "prop" or (self.skate_getup is None and self.skatekip is None) or self.skate is None:
                print(f"[run5_crawl] 穿好起身 ignored: sitdown {self.sitdown.phase}, skate getup {self.skate_getup is not None}, skate {self.skate is not None} (both feet down first)", flush=True)
            elif self.skatekip is not None:
                self.sitdown.stop(); self.skatekip.start(); self.state, self.timer = "skatekip", 0.0
                return True
            else:
                self.sitdown.stop(); self.skate_getup.enter(); self.state, self.timer = "skategetup", 0.0
                return True
        elif up:
            print(f"[run5_crawl] 穿好起身 ignored while {self.state}: sit down first", flush=True)
        if self.state == "run":
            if left or right:
                print("[run5_crawl] foot button ignored: sit down first (坐下)", flush=True)
            if not sit:
                return False
            if self.sitdown is None:
                print("[run5_crawl] sitdown request ignored: sitdown mode is off", flush=True)
                return False
            if self.still_steps < STILL_STEPS or not sticks_off(self.controller.vel_command):
                print("[run5_crawl] sitdown request ignored: release the sticks and stand still for half a second", flush=True)
                return False
            self.sitdown.start()
            self.state, self.timer = "sitdown", 0.0
            return True
        if self.state != "sitdown":
            if sit or left or right:
                print(f"[run5_crawl] sitdown request ignored while {self.state}", flush=True)
            return False
        if left and right:
            print("[run5_crawl] sitdown: press only one foot button", flush=True)
        elif left or right:
            self.sitdown.press("left" if left else "right")
        other = [self._hat_pressed(name) for name in self.seen_hat if name not in ("sitdown", "liftl", "liftr", "lt", "skateup")]
        if sit or pressed or ball_pressed or any(other):
            print("[run5_crawl] buttons ignored while sitting (抬左脚 / 抬右脚, L2 gets up, B stops)", flush=True)
        return True

    def _step_sit(self, pressed: bool, ball_pressed: bool) -> bool:
        if self.state != "sit":
            if not self._take_sit_on_start():
                return False
            if self.sit is None:
                print("[run5_crawl] D-pad down ignored: sit mode is off (run5 instead)", flush=True)
                return False
            self.sit.enter()
            self.state, self.timer = "sit", 0.0
            return True
        down, lb = self._hat_pressed("down"), self._hat_pressed("lb")
        if pressed or ball_pressed or down or lb:
            print("[run5_crawl] buttons ignored while sitting: L2 gets up (B still stops)", flush=True)
        return True

    def _step_state(self) -> None:
        n = self._toggles()
        pressed = n != self.seen_toggles
        self.seen_toggles = n
        self.timer += self.dt
        b = self._balls()
        ball_pressed = self.seen_balls is not None and b != self.seen_balls
        self.seen_balls = b
        from .ball_mode import STILL_STEPS, standing_still, sticks_off
        self.still_steps = self.still_steps + 1 if standing_still(self.controller.vel_command, self.controller.robot) else 0
        if self.state in ("skate", "skatetrack", "skatearab") and self._step_skate(pressed, ball_pressed):
            return
        if self.state == "skatekip":
            if any(self._hat_pressed(name) for name in self.seen_hat) or pressed or ball_pressed:
                print("[run5_crawl] buttons ignored during the kip-up (B stops)", flush=True)
            if self.skatekip.result == "done":
                self.skatekip.stop(); self.skate.start(); self.state, self.timer = "skate", 0.0
            elif self.skatekip.result == "fell":
                from .skate_track_mode import _rearm
                print("[run5_crawl] kip-up: stopping (damping, X to stand by again)", flush=True)
                self.skatekip.stop(); _rearm("kip_not_up"); self.controller.stop()
            return
        if self.state == "skategetup":
            if any(self._hat_pressed(name) for name in self.seen_hat) or pressed or ball_pressed:
                print("[run5_crawl] buttons ignored while getting up on the skates (B stops)", flush=True)
            if self.skate_getup.done():
                self.skate_getup.stop(); self.skate.start(); self.state, self.timer = "skate", 0.0
            elif self.skate_getup.timed_out():
                print("[run5_crawl] skate getup: not up after the timeout, stopping", flush=True)
                self.controller.stop()
            return
        if self._step_getup(pressed, ball_pressed):
            return
        if self._step_sit(pressed, ball_pressed):
            return
        if self._step_stair(pressed, ball_pressed):
            return
        if self._step_sitdown(pressed, ball_pressed):
            return
        if self._step_skate(pressed, ball_pressed):
            return
        if self.flip is not None and self._step_flip(ball_pressed, pressed):
            return
        if self._step_hand():
            return
        steps = [self._step_skill(name, hat) for name, hat in SKILL_HATS.items()]
        if any(steps):
            return
        if ball_pressed and self.state not in ("run", "ball"):
            print(f"[run5_crawl] RS ignored while {self.state}: the ball chain starts from run mode only", flush=True)
        if self.state == "run" and ball_pressed and not pressed:
            if self.ball is None:
                print("[run5_crawl] RS ignored: ball mode is off", flush=True)
            elif self.still_steps < STILL_STEPS:
                print("[run5_crawl] RS ignored: let go of the sticks and stand still for half a second first", flush=True)
            else:
                self.ball.start()
                self.state, self.timer = "ball", 0.0
                print("[run5_crawl] RS: ball chain (step out, pick up, throw), run5 takes over after the throw", flush=True)
                return
        if self.state == "ball":
            if pressed or ball_pressed:
                print("[run5_crawl] Y/RS ignored during the ball chain", flush=True)
            if self.ball.policy.step == 0 and not sticks_off(self.controller.vel_command):
                self.ball.stop()
                self.run.reset()
                self.state = "run"
                print("[run5_crawl] ball chain cancelled: a stick moved before it started", flush=True)
                return
            if self.ball.done():
                self.ball.stop()
                self.run.reset()
                self.state = "run"
                print("[run5_crawl] ball chain over: back to run5", flush=True)
            return
        if self.state == "run" and pressed and self.crawl is None:
            print("[run5_crawl] Y ignored: crawl mode is off", flush=True)
            return
        if self.state == "run" and pressed:
            self.crawl.reset()
            self.state, self.timer = "hold_then_down", 0.0
            print("[run5_crawl] Y: crawl policy holds the stance 1 s, then gets down")
        elif self.state == "hold_then_down" and self.timer >= HOLD_S:
            self.crawl.set_mode(1)
            self.state = "crawl"
        elif self.state == "crawl" and pressed:
            self.crawl.set_mode(0)
            self.state, self.timer = "standing_up", 0.0
            print("[run5_crawl] Y: standing up, run5 takes over 1 s after")
        elif self.state == "standing_up" and self.crawl.progress() <= 0.0:
            self.state, self.timer = "hold_then_run", 0.0
        elif self.state == "hold_then_run" and self.timer >= HOLD_S:
            self.run.reset()
            self.state = "run"
            print("[run5_crawl] back to run5")
        elif pressed and self.state in ("hold_then_down", "standing_up", "hold_then_run"):
            print(f"[run5_crawl] Y ignored while {self.state}")

    def _shoulder(self):
        if not SHOULDER_OUT:
            return None
        if self.state in SHOULDER_SKIP or (
                "kick" in SHOULDER_SKIP and getattr(getattr(self, self.state, None), "phase", None) == "kick"):
            self._sh_k = 0.0
            return None
        if not hasattr(self, "_sh"):
            self._sh = shoulder_out(list(self.controller.robot.cfg.joint_names))
        self._sh_k = min(1.0, getattr(self, "_sh_k", 1.0) + self.controller.cfg.policy_dt / SHOULDER_RAMP_S)
        ids, off = self._sh
        return ids, off * self._sh_k

    def inference(self) -> torch.Tensor:
        if not hasattr(self, "_head"):
            self._head = HeadCmd(list(self.controller.robot.cfg.joint_names), self.controller.cfg.policy_dt)
        q = self.controller.robot.data.joint_pos.view(-1)
        sh, hd = self._shoulder(), self._head
        shift = torch.zeros_like(q)
        if sh is not None:
            shift[sh[0]] += sh[1].to(q.dtype).to(q.device)
        shift[hd.ids] += torch.as_tensor(hd.off, dtype=q.dtype, device=q.device)
        q -= shift
        try:
            target = self._inference()
        finally:
            q += shift
        phase = str(getattr(getattr(self, self.state, None), "phase", "") or "")
        now = time.monotonic()
        if (self.state, phase) != getattr(self, "_pub", None) or now - getattr(self, "_pub_t", 0.0) > 0.5:
            self._pub, self._pub_t = (self.state, phase), now
            publish_state(self.state, phase)
        target = target.clone()
        tv = target.view(-1)
        if sh is not None:
            tv[sh[0]] += sh[1].to(target.dtype).to(target.device)
        own = tv[hd.ids].detach().cpu().numpy().astype(np.float32)
        tv[hd.ids] = torch.as_tensor(hd.step(own), dtype=target.dtype, device=target.device)
        return target

    def _inference(self) -> torch.Tensor:
        self._step_state()
        if self.state == "run":
            target = self.run.inference()
            if self.run_blend_from is not None and self.run_blend_step < STAIR_HANDOFF_STEPS:
                alpha = (self.run_blend_step + 1) / STAIR_HANDOFF_STEPS
                target = self.run_blend_from * (1.0 - alpha) + target * alpha
                self.run_blend_step += 1
                if self.run_blend_step >= STAIR_HANDOFF_STEPS:
                    self.run_blend_from = None
            return target
        if self.state == "ball":
            return self.ball.inference()
        if self.state == "flip":
            return self.flip.inference()
        if self.state == "hand":
            return self.hand.inference()
        if self.state == "getup":
            return self.getup.inference()
        if self.state == "sit":
            return self.sit.inference()
        if self.state == "stair":
            return self.stair.inference()
        if self.state == "sitdown":
            return self.sitdown.inference()
        if self.state == "skate":
            return self.skate.inference()
        if self.state == "skatetrack":
            return self.skatetrack.inference()
        if self.state == "skatearab":
            return self.skatearab.inference()
        if self.state == "skatekip":
            return self.skatekip.inference()
        if self.state == "skategetup":
            return self.skate_getup.inference()
        if self.state in SKILL_HATS:
            return getattr(self, self.state).inference()
        if self.crawl is None:
            return self.run.inference()
        if self.crawl.cfg.enable_safety_fallback and self.crawl.tipped():
            try:
                with open(RESTART_MARKER, "w") as f:
                    f.write("crawl_tipped\n")
            except OSError as exc:
                print(f"[run5_crawl] could not re-arm controller: {exc}")
        return self.crawl.inference()


@configclass
class Run5CrawlPolicyCfg(PolicyCfg):
    constructor = Run5CrawlPolicy
    checkpoint_path: str = "unused"
    run_policy: object = None
    crawl_policy: object = None


assert list(CRAWL_KP) == list(DEPLOY_STIFFNESS) and list(CRAWL_KD) == list(DEPLOY_DAMPING), "run5 and k1_crawl gains differ"
assert max(abs(a - b) for a, b in zip(STAND, DEFAULT_JOINT_POS)) <= 0.12, "run5 and k1_crawl stances too far apart"


@configclass
class Run5CrawlControllerCfg(Run5HardwareControllerCfg):
    def __post_init__(self):
        super().__post_init__()
        run_policy = self.policy.replace(checkpoint_path=RUN_MODEL, head_follow=False, heading_hold_gain=3.0, ankle_roll_alpha=ANKLE_ROLL_ALPHA)
        if SHOULDER_OUT:
            ids, off = shoulder_out(list(self.robot.joint_names))
            jp = list(self.robot.prepare_state.joint_pos)
            for i, o in zip(ids, off.tolist()):
                jp[i] += o
            self.robot = self.robot.replace(prepare_state=self.robot.prepare_state.replace(joint_pos=jp))
        self.policy = Run5CrawlPolicyCfg(run_policy=run_policy, crawl_policy=K1CrawlPolicyCfg(ankle_roll_alpha=ANKLE_ROLL_ALPHA))


register_task("run5_crawl", Run5CrawlControllerCfg())
