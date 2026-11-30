#!/usr/bin/env python3
import glob
import json
import math
import os
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
WEB = ROOT / "web"
WEB_FILE = os.environ.get("K1_WEB_FILE", "/dev/shm/k1_web")
BALL_FILE = os.environ.get("K1_BALL_FILE", "/dev/shm/k1_ball")
PORT = int(os.environ.get("K1_WEB_PORT", "8080"))
BOOST_LOG = "/tmp/run5_forward_boost.log"
STATE_FILE = os.environ.get("K1_STATE_FILE", "/dev/shm/k1_state")
POLICY_MODES = {"run": "站稳", "hold_then_down": "爬行", "crawl": "爬行", "standing_up": "爬起中", "hold_then_run": "爬起中",
                "flip": "后空翻准备", "ball": "抱球投球", "heel": "后脚跟踢球", "side": "侧踢", "power": "推射", "getup": "起身", "sit": "坐姿", "stair": "楼梯", "sitdown": "坐下穿鞋", "skate": "轮滑", "skategetup": "穿鞋起身", "skatetrack": "速滑"}
CRAWL_VIEW = ("hold_then_down", "crawl")
LOGS = os.environ.get("K1_WEB_LOGS", str(ROOT / "logs/crawl_controller_*.log"))
OWN_S = 1.5
VIDEO_W, VIDEO_DT = 512, 0.1

MODES = [
    (r"Press X when ready|switched to Damping|Robot mode at start|Damping mode", "standby", "阻尼待命"),
    (r"Custom mode started", "stand", "X 站立"),
    (r"\[run5-vx\] RL_START|back to run5|run5 takes over|LB ignored|RS ignored|D-pad \w+ ignored", "run", "站稳"),
    (r"Y: crawl policy holds", "crawl", "爬行"),
    (r"Y: standing up", "standup", "爬起中"),
    (r"LB: flip mode|flip policy balancing", "flip", "后空翻准备"),
    (r"flip: go", "flipping", "后空翻"),
    (r"RS: ball chain", "ball", "抱球投球"),
    (r"D-pad right: heel", "heel", "后脚跟踢球"),
    (r"D-pad left: side", "side", "侧踢"),
    (r"D-pad rb: |power kick mode \(find", "power", "推射"),
    (r"D-pad rollf: ", "rollf", "踩球向前送"),
    (r"D-pad rollb: ", "rollb", "踩球向后拉"),
    (r"D-pad rolll: ", "rolll", "踩球向左拨"),
    (r"D-pad rollr: ", "rollr", "踩球向右拨"),
    (r"D-pad rollp: ", "rollp", "踩球往后蹬"),
    (r"hand: handstand mode", "hand", "倒立"),
    (r"hand: coming down", "handdown", "倒立下来"),
    (r"stair skill started: up", "stair", "上楼"),
    (r"stair skill started: down", "stair", "下楼"),
    (r"stair skill over", "run", "站稳"),
    (r"skate skill started", "skate", "轮滑"),
    (r"skate getup started", "skategetup", "穿鞋起身"),
    (r"speed skate started", "skatetrack", "速滑"),
    (r"sitdown skill started", "sitdown", "坐下中"),
    (r"sitdown: sitting, leaning", "sitprop", "坐着后撑"),
    (r"sitdown: lifting the left|sitdown: left foot up", "liftl", "抬左脚"),
    (r"sitdown: lifting the right|sitdown: right foot up", "liftr", "抬右脚"),
    (r"sitdown: putting the", "sitdown", "放下脚"),
    (r"getup: (?!up and|not up|standing but)", "getup", "起身"),
    (r"sit: sitting up", "sit", "坐姿"),
    (r"Watchdog:|safety stop|SAFETY STOP|body_tilt|joint_speed", "standby", "保护停机"),
]
MODES = [(re.compile(p), k, l) for p, k, l in MODES]
GEAR = re.compile(r"\[run5-vx\] (MODE_2P5|MODE_2P0|RL_START|EMERGENCY_STOP)")


class CamHeal:
    CHECK_S, BLACK_S, COOLDOWN_S, MAX_PER_HOUR = 20.0, 10.0, 150.0, 4
    BOARD = ["sshpass", "-p", os.environ.get("K1_BOARD_PW", ""), "ssh", "-n", "-o", "StrictHostKeyChecking=no", "-o", "ConnectTimeout=4",
             "root@" + os.environ.get("K1_BOARD_IP", "192.168.127.10")]

    def __init__(self):
        self.last_y, self.last_t, self.black_since = None, 0.0, None
        self.sub_since = 0.0
        self.last_action, self.reboots, self.busy, self.note = -1e9, [], False, ""

    def frame(self, y_mean: float) -> None:
        now = time.monotonic()
        self.last_y, self.last_t = y_mean, now
        self.black_since = (self.black_since or now) if y_mean < 2.0 else None

    def _run(self, what: str, steps) -> None:
        import subprocess
        def go():
            print(f"k1_web: camera heal: {what}", flush=True)
            self.note = what
            for cmd, wait in steps:
                try:
                    subprocess.run(cmd, shell=isinstance(cmd, str), timeout=30, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                except Exception as exc:
                    print(f"k1_web: camera heal step failed: {exc}", flush=True)
                time.sleep(wait)
            self.busy, self.note = False, ""
            self.black_since = None
        self.busy, self.last_action = True, time.monotonic()
        threading.Thread(target=go, daemon=True).start()

    RECEIVER = ("set -a; . /opt/booster/env/containerd.env; set +a; export PATH=/opt/booster/bin:$PATH; "
                "bdb service kill ros.booster.x5_camera.head; sleep 3; bdb service boot ros.booster.x5_camera.head")

    def check(self, watching: bool) -> None:
        now = time.monotonic()
        if self.busy or now - self.last_action < self.COOLDOWN_S or os.environ.get("K1_CAM_HEAL", "1") == "0":
            return
        if watching and self.sub_since and now - max(self.last_t, self.sub_since) > 5.0:
            self._run("相机接收程序重启中", [(self.RECEIVER, 10)])
        elif self.black_since is not None and now - self.black_since > self.BLACK_S:
            self.reboots = [t for t in self.reboots if now - t < 3600]
            if len(self.reboots) >= self.MAX_PER_HOUR:
                return
            self.reboots.append(now)
            self._run("相机板重启中（画面全黑）", [(self.BOARD + ["systemctl reboot"], 50), (self.RECEIVER, 15)])


HEAL = CamHeal()

BITS = {"x": 1, "a": 2, "b": 4, "y": 8, "up": 16, "down": 32, "left": 64, "right": 128, "lb": 256, "lt": 512, "rb": 1024, "start": 2048,
        "rollf": 4096, "rollb": 8192, "rolll": 16384, "rollr": 32768, "rollp": 65536, "hand": 131072, "hand2": 262144, "hand3": 524288, "stairup": 1048576, "stairdown": 2097152, "sitdown": 4194304, "liftl": 8388608, "liftr": 16777216, "skate": 33554432, "skateup": 67108864, "skatetrack": 134217728}
STAIR_BITS = BITS["stairup"] | BITS["stairdown"]
STAIRS_ENABLED = os.environ.get("K1_ENABLE_STAIRS", "0") == "1"
SND = WEB / "snd"
try:
    import re as _re
    PAGE_V = (_re.search(r'const PAGE_V = "([^"]+)"', (WEB / "index.html").read_text(encoding="utf-8")) or [None, ""])[1]
except OSError:
    PAGE_V = ""


def clip_for(button: str, mode: str) -> str:
    if button == "a":
        return "gear" if mode == "run" else "run"
    if button == "y":
        return "exit" if mode == "flip" else "standup" if mode == "crawl" else "crawl"
    if button == "up":
        return "hero" if mode == "flip" else "ball"
    if button == "down":
        return "flipb" if mode == "flip" else "sit"
    if button.startswith("roll"):
        return button
    if button.startswith("stair") or button in ("sitdown", "liftl", "liftr", "skate", "skateup", "skatetrack"):
        return button
    return {"x": "x", "b": "b", "left": "side", "right": "heel", "lb": "flip", "lt": "getup", "rb": "power", "start": "start"}.get(button, "")


TEXTS = {"rollf": "向前送", "rollb": "向后拉", "rolll": "向左拨", "rollr": "向右拨", "rollp": "往后蹬", "x": "站立", "run": "站稳", "gear": "换挡", "crawl": "爬行", "standup": "起立", "b": "阻尼", "ball": "抱球投球",
         "hero": "英雄翻", "flipb": "B式翻", "sit": "坐下", "side": "侧踢", "heel": "后脚跟", "flip": "后空翻准备", "getup": "起身",
         "power": "推射", "start": "官方步态", "exit": "退出后空翻", "stairup": "上楼", "stairdown": "下楼", "sitdown": "让我坐一会", "liftl": "抬左脚", "liftr": "抬右脚", "skate": "轮滑", "skateup": "穿好了，起身", "skatetrack": "速滑"}
LUI_VOICE = os.environ.get("K1_TTS_VOICE", "zh_male_tiancaitongsheng_uranus_bigtts")


OFF = {'gear', 'ball', 'seeball', 'crawl', 'flip', 'flipb', 'hero', 'heel', 'power', 'side', 'rollb', 'rollf', 'rolll', 'rollp', 'rollr', 'getup', 'upagain', 'sit', 'stairup', 'stairdown', 'hand', 'hand2', 'hand3', 'exit'}


class Voice:

    def __init__(self):
        self.proc, self.node, self.cli, self.started = None, None, None, False
        self.online, self.q = False, []
        self.cv = threading.Condition()
        threading.Thread(target=self._net, daemon=True).start()
        threading.Thread(target=self._worker, daemon=True).start()

    def attach(self, node) -> None:
        from booster_interface.srv import RpcService
        self.RpcService = RpcService
        self.node, self.cli = node, node.create_client(RpcService, "booster_lui_service")

    def _net(self) -> None:
        import socket
        while True:
            try:
                socket.create_connection(("openspeech.bytedance.com", 443), timeout=2).close()
                ok = True
            except OSError:
                ok = False
            if ok != self.online:
                print(f"k1_web: voice {'cloud' if ok else 'local clips (offline)'}", flush=True)
                if not ok:
                    self.started = False
            self.online = ok
            time.sleep(20)

    def _rpc(self, api: int, body: dict):
        if self.cli is None or not self.cli.service_is_ready():
            return False
        req = self.RpcService.Request()
        req.msg.api_id, req.msg.body = api, json.dumps(body, ensure_ascii=False)
        done = threading.Event()
        fut = self.cli.call_async(req)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(3.0):
            return False
        res = fut.result()
        return res is not None and int(res.msg.status) == 0

    def _cloud(self, text: str) -> bool:
        if os.environ.get("K1_TTS_CLOUD", "0") != "1":
            return False
        """a fresh session per utterance: the lui service's TTS connection goes dead when idle (11-12: a session started
        27 s before the text never played and waited out its 33 s timeout). Stop (cuts the previous one), start, text."""
        if not self.online or self.cli is None:
            return False
        self._rpc(1051, {})
        if not self._rpc(1050, {"voice_type": LUI_VOICE, "ignore_bracket_text": [1]}):
            return False
        time.sleep(1.0)
        return self._rpc(1052, {"text": text})

    def _local(self, name: str) -> None:
        f = SND / f"{name}.wav"
        if not f.is_file():
            return
        import subprocess
        try:
            if self.proc is not None and self.proc.poll() is None:
                self.proc.kill()
            self.proc = subprocess.Popen(["paplay", str(f)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError as exc:
            print(f"k1_web: voice failed: {exc}", flush=True)

    def _worker(self) -> None:
        while True:
            with self.cv:
                self.cv.wait_for(lambda: self.q)
                name, text = self.q.pop(0)
            if not self._cloud(text) and name:
                self._local(name)

    def say(self, name: str) -> None:
        if name in OFF:
            return
        self.say_text(TEXTS.get(name, ""), name)

    def say_text(self, text: str, name: str = "") -> None:
        if os.environ.get("K1_WEB_VOICE", "1") == "0" or not text:
            return
        with self.cv:
            self.q = self.q[-1:] + [(name, text)]
            self.cv.notify()


VOICE = Voice()


class Announce:

    def __init__(self):
        self.ball_gone_since, self.ball_said, self.bat_said, self.prev_mode = time.monotonic(), -1e9, -1e9, ""
        self.people_hist, self.people_said, self.people_t, self.nobody_since = [], 0, -1e9, None

    def _people(self, now: float) -> None:
        with S.lock:
            d = S.dets
        n = 0
        if d and now - d[0] < 1.0:
            n = sum(1 for o in d[1] if o["l"].lower() == "person" and (o["c"] if o["c"] > 1 else o["c"] * 100) >= 50)
        self.people_hist = [(t, k) for t, k in self.people_hist if now - t < 2.0] + [(now, n)]
        counts = [k for _, k in self.people_hist]
        stable = max(set(counts), key=counts.count) if len(counts) >= 3 else 0
        if stable == 0:
            self.nobody_since = self.nobody_since or now
            if now - self.nobody_since > 5.0:
                self.people_said = 0
            return
        self.nobody_since = None
        if stable > self.people_said and now - self.people_t > 6.0:
            VOICE.say_text("诶，有个人" if stable == 1 else f"诶，有{stable}个人", f"person{stable}" if stable <= 5 else "personN")
            self.people_said, self.people_t = stable, now

    def step(self, st: dict) -> None:
        if os.environ.get("K1_WEB_NEWS", "1") == "0":
            return
        now = time.monotonic()
        b = st.get("ball")
        seen = b is not None and b.get("age", 99) < 1.0
        if seen:
            if self.ball_gone_since is not None and now - self.ball_gone_since > 10 and now - self.ball_said > 15:
                VOICE.say_text(f"看到球了，{math.hypot(b['x'], b['y']):.1f}米", "seeball")
                self.ball_said = now
            self.ball_gone_since = None
        elif self.ball_gone_since is None:
            self.ball_gone_since = now
        with S.lock:
            bat = S.battery
        if bat and bat.get("soc", 100) < 20 and now - self.bat_said > 600:
            VOICE.say_text(f"电量只剩百分之{int(bat['soc'])}，该充电了", "lowbat")
            self.bat_said = now
        self._people(now)
        mode = st.get("mode", "")
        if mode == "getup" and self.prev_mode not in ("getup", "standby", "stand", "sit", "unknown", ""):
            import random
            VOICE.say_text("啊！", random.choice(["fall_a", "fall_b", "fall_c"]))
            self.fell = True
        if self.prev_mode == "getup" and mode == "run":
            if getattr(self, "fell", False):
                import random
                VOICE.say_text(*random.choice([("吓死我了", "phew1"), ("好险", "phew2")]))
            else:
                VOICE.say_text("我起来了", "upagain")
            self.fell = False
        self.prev_mode = mode


ANNOUNCE = Announce()


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.mm = np.memmap(WEB_FILE, dtype=np.float64, mode="w+", shape=(11,))
        self.mm[:] = 0.0
        self.seq = 0
        self.owner, self.owner_t = None, 0.0
        self.prev_bits = 0
        self.user_head_t, self.track_t = -1e9, -1e9
        self.status = {"mode": "unknown", "label": "连接中", "gear": "2.0", "event": "", "controller_log": None}
        self.battery = None
        self.det = None
        self.dets = None
        self.img_wh = None
        self.jpeg, self.jpeg_seq = None, 0
        self.cond = threading.Condition()
        self.viewers, self.viewers_t = 0, 0.0
        self.rotate = False
        self.depth = None
        self.djpeg, self.djpeg_seq, self.depth_view_t = None, 0, -1e9
        self.fx, self.fy, self.cx, self.cy = 209.08, 209.08, 254.65, 208.05

    def command(self, body: dict) -> bool:
        cid = str(body.get("id", ""))[:40]
        now = time.monotonic()
        with self.lock:
            if self.owner is None or now - self.owner_t > OWN_S or body.get("take"):
                self.owner = cid
            if cid != self.owner:
                return False
            self.owner_t = now
            clip = lambda v: max(-1.0, min(1.0, float(v)))
            bits = int(body.get("b", 0)) & 0xFFFFFFF
            if not STAIRS_ENABLED:
                bits &= ~STAIR_BITS
            self.seq += 1
            self.mm[1:6] = (now, clip(body.get("vx", 0)), clip(body.get("vy", 0)), clip(body.get("wz", 0)), bits)
            hx, hy = clip(body.get("hx", 0)), clip(body.get("hy", 0))
            if hx or hy:
                self.user_head_t = now
            if hx or hy or now - self.track_t > 0.5:
                self.mm[8:11] = (hx, hy, now)
            self.mm[0] = self.seq
            rise, self.prev_bits = bits & ~self.prev_bits, bits
            for name, bit in BITS.items():
                if rise & bit:
                    VOICE.say(clip_for(name, self.status.get("mode", "")))
                    break
            return True


S = Shared()


def tail(path: str, n: int = 24000) -> list[str]:
    with open(path, "rb") as f:
        f.seek(0, 2)
        size = f.tell()
        f.seek(max(0, size - n))
        return f.read().decode("utf-8", "replace").splitlines()


def status_loop():
    while True:
        st = {}
        try:
            logs = sorted(glob.glob(LOGS), key=os.path.getmtime)
            if logs:
                lines = tail(logs[-1])
                mode, label, gear, event = "unknown", "未知", "2.0", ""
                for ln in lines:
                    for rx, k, lab in MODES:
                        if rx.search(ln):
                            mode, label = k, lab
                    g = GEAR.search(ln)
                    if g:
                        gear = "2.5" if g.group(1) == "MODE_2P5" else "2.0"
                    if "[run5_crawl]" in ln or "CRITICAL" in ln or "Custom mode" in ln or "Press X" in ln:
                        event = ln.split("[run5_crawl]")[-1].strip()[-140:]
                st.update(mode=mode, label=label, gear=gear, event=event, controller_log=os.path.basename(logs[-1]),
                          log_age=round(time.time() - os.path.getmtime(logs[-1]), 1))
        except OSError as exc:
            st.update(mode="unknown", label="读不到日志", event=str(exc)[:120])
        try:
            parts = open(STATE_FILE).read().split()
            if len(parts) == 3 and time.monotonic() - float(parts[2]) < 1.5:
                k = parts[0]
                mode = {"hold_then_down": "crawl", "standing_up": "standup", "hold_then_run": "standup"}.get(k, k)
                if k == "flip" and parts[1] not in ("-", "flip", "off"):
                    mode = "flipping"
                if k == "sitdown":
                    mode = {"prop": "sitprop", "up_left": "liftl", "held_left": "liftl", "up_right": "liftr", "held_right": "liftr"}.get(parts[1], "sitdown")
                    st.update(mode=mode, label={"sitprop": "坐着后撑", "liftl": "抬左脚", "liftr": "抬右脚"}.get(mode, "坐下 / 放脚"), policy_state=k)
                else:
                    st.update(mode=mode, label=POLICY_MODES.get(k, k) if mode != "flipping" else "后空翻", policy_state=k)
        except (OSError, ValueError):
            pass
        st["page_v"] = PAGE_V
        try:
            tv = open("/dev/shm/k1_tilt").read().split()
            if len(tv) == 2 and time.monotonic() - float(tv[1]) < 1.5:
                st["tilt"] = round(float(tv[0]), 1)
        except (OSError, ValueError):
            pass
        try:
            with open(BOOST_LOG, "rb") as f:
                f.seek(0, 2); f.seek(max(0, f.tell() - 2000))
                g = GEAR.findall(f.read().decode("utf-8", "replace"))
            if g:
                st["gear"] = "2.5" if g[-1] == "MODE_2P5" else "2.0"
        except OSError:
            pass
        try:
            v = np.fromfile(BALL_FILE, dtype=np.float64, count=5)
            if len(v) == 5 and v[0] > 0:
                st["ball"] = {"x": round(float(v[2]), 2), "y": round(float(v[3]), 2), "age": round(time.monotonic() - float(v[1]), 1)}
        except OSError:
            pass
        ANNOUNCE.step(st)
        with S.lock:
            S.status = st
            S.rotate = st.get("policy_state") in CRAWL_VIEW
        time.sleep(0.5)


def ros_thread():
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
    except Exception as exc:
        print(f"k1_web: no ROS ({exc}); no video / battery / detection", flush=True)
        fake = os.environ.get("K1_WEB_FAKECAM")
        if fake:
            jpg = Path(fake).read_bytes()
            with S.lock:
                S.img_wh, S.battery = (512, 416), {"soc": 78.0, "v": 24.1, "t": 1e18}
            while True:
                with S.cond:
                    S.jpeg, S.jpeg_seq = jpg, S.jpeg_seq + 1
                    S.cond.notify_all()
                with S.lock:
                    S.det = (time.monotonic(), [300, 250, 352, 300], 0.91)
                    S.dets = (time.monotonic(), [{"l": "Ball", "c": .91, "b": [300, 250, 352, 300]}, {"l": "Person", "c": .78, "b": [150, 20, 260, 300]},
                                                 {"l": "Goalpost", "c": .66, "b": [430, 60, 452, 240]}, {"l": "LCross", "c": .55, "b": [60, 330, 100, 360]}])
                time.sleep(VIDEO_DT)
        return
    import cv2
    rclpy.init()
    node = Node("k1_web")
    try:
        VOICE.attach(node)
    except Exception as exc:
        print(f"k1_web: no cloud voice ({exc})", flush=True)
    state = {"img_sub": None, "last_frame": 0.0, "bat": None}

    def on_image(m):
        now = time.monotonic()
        if now - state.get("last_y", 0.0) > 0.5 and m.encoding.lower() == "nv12":
            state["last_y"] = now
            HEAL.frame(float(np.frombuffer(m.data, dtype=np.uint8)[:m.width * m.height:211].mean()))
        if now - state["last_frame"] < VIDEO_DT:
            return
        state["last_frame"] = now
        w, h, enc = m.width, m.height, m.encoding.lower()
        buf = np.frombuffer(m.data, dtype=np.uint8)
        try:
            if enc in ("nv12",):
                bgr = cv2.cvtColor(buf.reshape(h * 3 // 2, w), cv2.COLOR_YUV2BGR_NV12)
            elif enc in ("rgb8", "bgr8"):
                bgr = buf.reshape(h, m.step // 3 if m.step else w, 3)[:, :w]
                if enc == "rgb8":
                    bgr = cv2.cvtColor(bgr, cv2.COLOR_RGB2BGR)
            elif enc in ("yuv422", "yuyv", "yuv422_yuy2"):
                bgr = cv2.cvtColor(buf.reshape(h, w, 2), cv2.COLOR_YUV2BGR_YUY2)
            else:
                print(f"k1_web: camera encoding {enc} not handled", flush=True)
                return
        except ValueError as exc:
            print(f"k1_web: bad frame {w}x{h} {enc}: {exc}", flush=True)
            return
        if w > VIDEO_W:
            bgr = cv2.resize(bgr, (VIDEO_W, int(h * VIDEO_W / w)), interpolation=cv2.INTER_LINEAR)
        if S.rotate:
            bgr = cv2.rotate(bgr, cv2.ROTATE_90_COUNTERCLOCKWISE)
        ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 62])
        if ok:
            with S.cond:
                S.img_wh = (w, h)
                S.jpeg, S.jpeg_seq = jpg.tobytes(), S.jpeg_seq + 1
                S.cond.notify_all()

    from rclpy.serialization import deserialize_message

    def on_depth(raw):
        now = time.monotonic()
        if now - state.get("depth_t", 0.0) < 0.2:
            return
        state["depth_t"] = now
        m = deserialize_message(raw, Image)
        if m.encoding.lower() != "32fc1":
            return
        a = np.frombuffer(m.data, dtype=np.float32).reshape(m.height, m.step // 4)[:, :m.width]
        small = a[::2, ::2].copy()
        with S.lock:
            S.depth = (now, small, m.width, m.height)
            show = now - S.depth_view_t < 3.0
        if show:
            d = np.clip(small, 150.0, 12000.0)
            v = np.clip((np.log(d) - np.log(200.0)) / (np.log(8000.0) - np.log(200.0)), 0, 1)
            img = cv2.applyColorMap(((1.0 - v) * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
            img = cv2.resize(img, (VIDEO_W, int(m.height * VIDEO_W / m.width)), interpolation=cv2.INTER_LINEAR)
            if S.rotate:
                img = cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
            ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                with S.cond:
                    S.djpeg, S.djpeg_seq = jpg.tobytes(), S.djpeg_seq + 1
                    S.cond.notify_all()

    def manage():
        now = time.monotonic()
        viewing = S.viewers > 0 or now - S.viewers_t < 3.0
        if not viewing and now - state.get("probe_t", -1e9) > CamHeal.CHECK_S:
            state["probe_t"] = now
        probing = now - state.get("probe_t", -1e9) < 2.0
        if viewing or not probing:
            HEAL.check(viewing or state.get("img_sub") is not None)
        watched = viewing or probing
        want_depth = viewing and os.environ.get("K1_WEB_DEPTH", "1") != "0"
        if want_depth and state.get("depth_sub") is None:
            state["depth_sub"] = node.create_subscription(Image, "/boostercamera/head/depth", on_depth, qos_profile_sensor_data, raw=True)
        elif not want_depth and state.get("depth_sub") is not None:
            node.destroy_subscription(state["depth_sub"])
            state["depth_sub"] = None
        if watched and state["img_sub"] is None:
            state["img_sub"] = node.create_subscription(Image, "/boostercamera/head/rgb", on_image, qos_profile_sensor_data)
            HEAL.sub_since = time.monotonic()
            print("k1_web: camera on", flush=True)
        elif not watched and state["img_sub"] is not None:
            node.destroy_subscription(state["img_sub"])
            state["img_sub"] = None
            HEAL.sub_since = 0.0
            print("k1_web: camera off", flush=True)
        if state["bat"] is None and time.monotonic() - state.get("bat_t", -9.0) > 5.0:
            state["bat_t"] = time.monotonic()
            for name, types in node.get_topic_names_and_types():
                if "booster_interface/msg/BatteryState" in types:
                    from booster_interface.msg import BatteryState

                    def on_bat(m):
                        with S.lock:
                            S.battery = {"soc": round(float(m.soc), 1), "v": round(float(m.voltage), 1), "t": time.monotonic()}
                    state["bat"] = node.create_subscription(BatteryState, name, on_bat, 1)
                    print(f"k1_web: battery from {name}", flush=True)
                    break

    node.create_timer(0.5, manage)
    try:
        from vision_interface.msg import Detections

        def on_det(m):
            best, allv = None, []
            for o in m.detected_objects:
                allv.append({"l": str(o.label), "c": round(float(o.confidence), 2), "b": [int(o.xmin), int(o.ymin), int(o.xmax), int(o.ymax)]})
                if o.label.lower() == "ball" and (best is None or o.confidence > best.confidence):
                    best = o
            with S.lock:
                S.dets = (time.monotonic(), allv[:30])
            if best is not None:
                with S.lock:
                    S.det = (time.monotonic(), [int(best.xmin), int(best.ymin), int(best.xmax), int(best.ymax)], round(float(best.confidence), 2))
        node.create_subscription(Detections, "/booster_vision/detection", on_det, 1)
    except Exception as exc:
        print(f"k1_web: no detections ({exc})", flush=True)
    rclpy.spin(node)


def object_range(b):
    _, d, W, H = S.depth
    sx, sy = d.shape[1] / W, d.shape[0] / H
    x0, y0, x1, y1 = b
    qx, qy = (x1 - x0) / 4, (y1 - y0) / 4
    patch = d[max(0, int((y0 + qy) * sy)):max(1, int((y1 - qy) * sy) + 1), max(0, int((x0 + qx) * sx)):max(1, int((x1 - qx) * sx) + 1)]
    patch = patch[np.isfinite(patch) & (patch > 0)]
    if patch.size == 0:
        return None
    z = float(np.median(patch)) / 1000.0
    u, v = (x0 + x1) / 2, (y0 + y1) / 2
    return round(z * math.sqrt(1 + ((u - S.cx) / S.fx) ** 2 + ((v - S.cy) / S.fy) ** 2), 2)


class Net:
    IFACE, SUDO_PW = os.environ.get("K1_WIFI_IFACE", "wlP1p1s0"), os.environ.get("K1_SUDO_PW", "")

    def __init__(self):
        self.lock = threading.Lock()
        self.job = {"state": "idle", "ssid": "", "msg": ""}
        self.scan_cache, self.scan_t = [], -1e9

    def _run(self, args, timeout=40, sudo=False):
        import subprocess
        cmd = (["sudo", "-S", "-p", ""] if sudo else []) + args
        try:
            r = subprocess.run(cmd, input=(self.SUDO_PW + "\n") if sudo else None, capture_output=True, text=True, timeout=timeout)
            return r.returncode, (r.stdout or "") + (r.stderr or "")
        except Exception as exc:
            return -1, str(exc)

    @staticmethod
    def _split(line):
        out, cur, esc = [], "", False
        for ch in line:
            if esc:
                cur += ch; esc = False
            elif ch == "\\":
                esc = True
            elif ch == ":":
                out.append(cur); cur = ""
            else:
                cur += ch
        out.append(cur)
        return out

    def info(self, rescan=False):
        now = time.monotonic()
        cur = {}
        _, out = self._run(["nmcli", "-t", "-f", "GENERAL.CONNECTION,IP4.ADDRESS", "dev", "show", self.IFACE], timeout=8)
        for line in out.splitlines():
            k, _, v = line.partition(":")
            if k == "GENERAL.CONNECTION":
                cur["ssid"] = v
            elif k.startswith("IP4.ADDRESS") and "ip" not in cur:
                cur["ip"] = v.split("/")[0]
        if rescan or now - self.scan_t > 30:
            _, out = self._run(["nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY,FREQ", "dev", "wifi", "list", "ifname", self.IFACE,
                                "--rescan", "yes" if rescan else "auto"], timeout=25)
            seen = {}
            for line in out.splitlines():
                f = self._split(line)
                if len(f) < 5 or not f[1]:
                    continue
                ssid, sig, inuse = f[1], int(f[2] or 0), f[0] == "*"
                e = {"ssid": ssid, "signal": sig, "secure": f[3] not in ("", "--"), "ghz": "5" if f[4].startswith("5") else "2.4", "inuse": inuse}
                old = seen.get(ssid)
                if old is None or (inuse and not old["inuse"]) or (sig > old["signal"] and not old["inuse"]):
                    seen[ssid] = e
            self.scan_cache, self.scan_t = sorted(seen.values(), key=lambda x: -x["signal"])[:25], now
        with self.lock:
            job = dict(self.job)
        return {"current": cur, "hotspot": {"ssid": os.environ.get("K1_HOTSPOT_SSID", ""), "url": "http://10.42.0.1:8080"}, "networks": self.scan_cache, "job": job}

    def connect(self, ssid: str, password: str):
        if not ssid or len(ssid) > 32 or len(password) > 63 or (password and len(password) < 8):
            return False, "名称或密码长度不对（密码 8–63 位）"
        with self.lock:
            if self.job["state"] == "connecting":
                return False, "正在连接别的网络"
            self.job = {"state": "connecting", "ssid": ssid, "msg": ""}

        def go():
            args = ["nmcli", "dev", "wifi", "connect", ssid, "ifname", self.IFACE] + (["password", password] if password else [])
            code, out = self._run(args, timeout=45, sudo=True)
            ok = code == 0 and "successfully" in out
            print(f"k1_web: wifi connect {ssid}: {'ok' if ok else out.strip()[-160:]}", flush=True)
            if not ok:
                self._run(["nmcli", "dev", "connect", self.IFACE], timeout=30, sudo=True)
            msg = "已连上" if ok else ("密码不对" if "Secrets were required" in out or "802-11-wireless-security" in out else "没连上：" + out.strip()[-80:])
            with self.lock:
                self.job = {"state": "ok" if ok else "failed", "ssid": ssid, "msg": msg}
            self.scan_t = -1e9
        threading.Thread(target=go, daemon=True).start()
        return True, "开始连接"


NET = Net()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        data = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _status(self, owner=None):
        now = time.monotonic()
        with S.lock:
            st = dict(S.status)
            st["battery"] = S.battery if S.battery and now - S.battery["t"] < 10 else None
            if S.det and now - S.det[0] < 0.5 and S.img_wh:
                st["box"] = {"xyxy": S.det[1], "conf": S.det[2], "w": S.img_wh[0], "h": S.img_wh[1]}
            if S.dets and now - S.dets[0] < 0.5 and S.img_wh:
                W, H = S.img_wh
                objs = S.dets[1]
                if S.depth and now - S.depth[0] < 0.6:
                    objs = [dict(o, z=object_range(o["b"])) for o in objs]
                if S.rotate:
                    objs = [dict(o, b=[o["b"][1], W - o["b"][2], o["b"][3], W - o["b"][0]]) for o in objs]
                    W, H = H, W
                st["dets"] = {"objs": objs, "w": W, "h": H}
            st["driver"] = S.owner is not None and now - S.owner_t < OWN_S
            if HEAL.note:
                st["cam_heal"] = HEAL.note
        if owner is not None:
            st["owner"] = owner
        return st

    def do_POST(self):
        if self.path == "/net/connect":
            try:
                n = int(self.headers.get("Content-Length", "0"))
                body = json.loads(self.rfile.read(min(n, 4096)) or b"{}")
            except (ValueError, json.JSONDecodeError):
                return self._json({"error": "bad json"}, 400)
            with S.lock:
                mode = S.status.get("mode", "")
            if mode not in ("standby", "stand", "unknown"):
                return self._json({"ok": False, "msg": "机器人在动，先按阻尼或站立再换网络"})
            ok, msg = NET.connect(str(body.get("ssid", "")), str(body.get("password", "")))
            return self._json({"ok": ok, "msg": msg})
        if self.path != "/cmd":
            return self._json({"error": "not found"}, 404)
        try:
            n = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(min(n, 4096)) or b"{}")
        except (ValueError, json.JSONDecodeError):
            return self._json({"error": "bad json"}, 400)
        self._json(self._status(owner=S.command(body)))

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/net":
            return self._json(NET.info(rescan="rescan=1" in self.path))
        if path == "/status":
            return self._json(self._status())
        if path == "/frame.jpg":
            return self._frame()
        if path == "/video.mjpg":
            return self._video()
        f = (WEB / (path.lstrip("/") or "index.html")).resolve()
        if WEB.resolve() not in f.parents or not f.is_file():
            return self._json({"error": "not found"}, 404)
        data = f.read_bytes()
        ctype = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css", ".png": "image/png",
                 ".json": "application/manifest+json", ".woff2": "font/woff2", ".svg": "image/svg+xml"}.get(f.suffix, "application/octet-stream")
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _frame(self):
        try:
            after = int(self.path.split("after=")[1].split("&")[0]) if "after=" in self.path else -1
        except ValueError:
            after = -1
        depth = "view=depth" in self.path
        with S.cond:
            S.viewers_t = time.monotonic()
            if depth:
                S.depth_view_t = S.viewers_t
                S.cond.wait_for(lambda: S.djpeg is not None and S.djpeg_seq != after, timeout=1.5)
                jpg, seq = S.djpeg, S.djpeg_seq
            else:
                S.cond.wait_for(lambda: S.jpeg is not None and S.jpeg_seq != after, timeout=1.5)
                jpg, seq = S.jpeg, S.jpeg_seq
        if jpg is None or seq == after:
            self.send_response(204); self.send_header("Content-Length", "0"); self.end_headers(); return
        self.send_response(200)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Seq", str(seq))
        self.send_header("Content-Length", str(len(jpg)))
        self.end_headers()
        self.wfile.write(jpg)

    def _video(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        with S.cond:
            S.viewers += 1
        last = -1
        try:
            while True:
                with S.cond:
                    S.cond.wait_for(lambda: S.jpeg_seq != last, timeout=2.0)
                    jpg, last = S.jpeg, S.jpeg_seq
                if jpg is None:
                    continue
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
            pass
        finally:
            with S.cond:
                S.viewers -= 1
                S.viewers_t = time.monotonic()
        self.close_connection = True


def track_loop():
    if os.environ.get("K1_SIT_TRACK", "1") == "0":
        return
    while True:
        time.sleep(0.05)
        now = time.monotonic()
        with S.lock:
            mode = S.status.get("mode")
            d = S.dets
            if mode != "sit" or now - S.user_head_t < 3.0 or not d or now - d[0] > 0.6:
                continue
            people = [o for o in d[1] if o["l"].lower() == "person" and (o["c"] if o["c"] > 1 else o["c"] * 100) >= 40]
            if not people:
                continue
            x0, y0, x1, y1 = max(people, key=lambda o: (o["b"][2] - o["b"][0]) * (o["b"][3] - o["b"][1]))["b"]
            u, v = (x0 + x1) / 2, y0 + 0.3 * (y1 - y0)
            yaw_err = math.atan2(S.cx - u, S.fx)
            pitch_err = math.atan2(v - S.cy, S.fy)
            dead = math.radians(4)
            px = 0.0 if abs(yaw_err) < dead else -max(-1.0, min(1.0, yaw_err / 0.6)) * 0.5
            py = 0.0 if abs(pitch_err) < dead else -max(-1.0, min(1.0, pitch_err / 0.6)) * 0.5
            if px or py:
                S.seq += 1
                S.mm[8:11] = (px, py, now)
                S.mm[0] = S.seq
                S.track_t = now


def main():
    threading.Thread(target=track_loop, daemon=True).start()
    threading.Thread(target=status_loop, daemon=True).start()
    threading.Thread(target=ros_thread, daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    srv.daemon_threads = True
    print(f"k1_web: http://<robot ip>:{PORT}/  -> {WEB_FILE}", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
