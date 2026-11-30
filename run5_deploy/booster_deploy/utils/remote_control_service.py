from typing import Optional
import os
import threading
from dataclasses import dataclass
import time
import termios
import tty
import select
import atexit
import sys

try:
    import evdev
except ImportError:
    evdev = None

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from booster_interface.msg import RemoteControllerState

# Calibration runs: forward cap in m/s. No file means the normal stick map.
VX_CAP_PATH = "/tmp/run5_vx_cap_mps"


SWAP_STICKS = os.environ.get("K1_SWAP_STICKS", "0") == "1"
# 11-12 web remote (scripts/k1_web.py): float64 [seq, t_monotonic, vx, vy, wz, held buttons]; K1_WEB=0 ignores it
WEB_FILE = os.environ.get("K1_WEB_FILE", "/dev/shm/k1_web")
WEB_STALE_S = 0.35
ROLL_SIDES = ("rollf", "rollb", "rolll", "rollr", "rollp", "hand", "hand2", "hand3", "stairup", "stairdown", "sitdown", "liftl", "liftr", "skate", "skateup", "skatetrack")
WEB_BITS = {"x": 1, "a": 2, "b": 4, "y": 8, "up": 16, "down": 32, "left": 64, "right": 128, "lb": 256, "lt": 512, "rb": 1024, "start": 2048, "rollf": 4096, "rollb": 8192, "rolll": 16384, "rollr": 32768, "rollp": 65536, "hand": 131072, "hand2": 262144, "hand3": 524288, "stairup": 1048576, "stairdown": 2097152, "sitdown": 4194304, "liftl": 8388608, "liftr": 16777216, "skate": 33554432, "skateup": 67108864, "skatetrack": 134217728}


@dataclass
class JoystickConfig:
    max_vx: float = 1.
    max_vy: float = 1.
    max_vyaw: float = 1.
    control_threshold: float = 0.1
    forward_cruise_ratio: float = 2.0 / 2.5
    # Command rate limits: an instant 0 to 2 m/s stick step stumbled the real robot.
    vx_accel_mps2: float = 1.4
    vx_decel_mps2: float = 1.8
    vy_rate_mps2: float = 1.5
    vyaw_rate_radps2: float = 2.8
    yaw_cruise_ratio: float = 0.75  # stick 100% = 1.5 rad/s after the 2 rad/s downstream scale
    # logitech
    custom_mode_button: int = 307  # BTN_X
    rl_gait_button: int = 304  # BTN_A
    emergency_stop_button: int = 305  # BTN_B
    x_axis: int = 1  # ABS_Y
    y_axis: int = 0  # ABS_X
    yaw_axis: int = 2  # ABS_Z

    # xiaoji (use the same X=Custom, A=RL mode mapping)
    # x_axis: evdev.ecodes = evdev.ecodes.ABS_Y
    # y_axis: evdev.ecodes = evdev.ecodes.ABS_X
    # yaw_axis: evdev.ecodes = evdev.ecodes.ABS_RX


class RemoteControlService:
    """Service for handling joystick remote control input without display dependencies."""

    def __init__(self, config: Optional[JoystickConfig] = None):
        """Initialize remote control service with optional configuration."""
        self.config = config or JoystickConfig()
        self._lock = threading.Lock()
        self._running = True
        self.vx = 0.0
        self.vy = 0.0
        self.vyaw = 0.0
        self._vx_profile_output = 0.0
        self._vx_profile_last_time = time.monotonic()
        self._vx_fast_mode = False
        self._vx_settling = False  # easing from 2.5 back to the 2 m/s map after leaving fast mode
        self._rl_active = False
        self._topic_a_down = False
        self._vy_output = 0.0
        self._vy_last_time = time.monotonic()
        self._vyaw_output = 0.0
        self._vyaw_last_time = time.monotonic()

        self.joystick = None
        self.joystick_runner = None
        self.keyboard_runner = None
        self.ros_node = None
        self.ros_executor = None
        self.ros_runner = None
        self._topic_custom_mode = False
        self._topic_rl_gait = False
        # Y button: crawl toggle for run5_crawl, counted on the rising edge
        self._crawl_toggle_presses = 0
        self._topic_y_down = False
        self._joy_y_down = False
        # D-pad up (was RS, the right stick press): ball chain for run5_crawl, counted on the rising edge (user 2026-11-05)
        self._ball_presses = 0
        self._topic_rs_down = False
        self._joy_rs_down = False
        self._down_presses = 0  # D-pad down: in the backflip mode = the B flip (user 2026-11-08)
        self._topic_down_down = False
        self._joy_down_down = False
        # LB presses: run5_crawl's backflip mode (user 2026-11-08); D-pad left / right are counted but unused
        self._side_presses = {name: 0 for name in ("left", "right", "lb", "lt", "rb") + ROLL_SIDES}
        self._topic_side_down = {name: False for name in self._side_presses}
        self._joy_side_down = {name: False for name in self._side_presses}
        self._start_presses = 0  # Start: hand the robot to the official gait (user 2026-11-08)
        self._topic_start_down = False
        self._joy_start_down = False
        self._topic_emergency_stop = False
        self._remote_v = (0.0, 0.0, 0.0)  # the Booster remote's sticks
        self._web_v = None  # the web page's sticks while fresh
        self._web_prev = 0

        self._init_keyboard_control()
        self._start_keyboard_thread()

        try:
            self._init_joystick()
            self._start_joystick_thread()
        except Exception as e:
            print(f"{e}, trying /remote_controller_state topic fallback...")
            try:
                self._init_topic_fallback()
            except Exception as topic_error:
                print(f"{topic_error}, downgrade to keyboard control")
        if os.environ.get("K1_WEB", "1") != "0":
            threading.Thread(target=self._run_web, daemon=True).start()

    def get_operation_hint(self) -> str:
        if hasattr(self, "joystick") and getattr(self, "joystick") is not None:
            return "Joystick axes control velocity; press B for software emergency damping."
        if self.ros_node is not None:
            return "Remote controller controls velocity; press B for software emergency damping. Space only zeros commands."
        return "Keyboard controls velocity; press 'b' for software emergency damping. Space only zeros commands."

    def get_custom_mode_operation_hint(self) -> str:
        if hasattr(self, "joystick") and getattr(self, "joystick") is not None:
            return "Press joystick button X to start custom mode."
        if self.ros_node is not None:
            return "Press remote controller button X or keyboard 'x' to start custom mode."
        return "Press keyboard 'x' to start custom mode."

    def get_rl_gait_operation_hint(self) -> str:
        # Keep the mode-switch prompt consistent across joystick, ROS topic,
        # and keyboard input paths.
        return "Press remote controller button A or keyboard 'r' to start RL mode."

    def _init_keyboard_control(self):
        self.keyboard_start_custom_mode = False
        self.keyboard_start_rl_gait = False
        self.keyboard_emergency_stop = False

    def _start_keyboard_thread(self):
        # Start a thread that reads stdin in cbreak mode and dispatches presses.
        self.keyboard_runner = threading.Thread(target=self._keyboard_listener, daemon=True)
        # Save original terminal attrs so we can restore later
        try:
            if sys.stdin.isatty():
                self._stdin_tty = True
                self._old_termios = termios.tcgetattr(sys.stdin.fileno())
            else:
                self._stdin_tty = False
                self._old_termios = None
        except Exception:
            self._stdin_tty = False
            self._old_termios = None

        # Ensure we attempt to clean up terminal on process exit
        try:
            atexit.register(self.close)
        except Exception:
            pass

        self.keyboard_runner.start()

    def _keyboard_listener(self):
        # Use cbreak mode so we can read key presses without requiring Enter.
        fd = None
        try:
            if not getattr(self, "_stdin_tty", False):
                # stdin is not a tty; nothing to do
                return
            fd = sys.stdin.fileno()
            tty.setcbreak(fd)
            while self._running:
                # small timeout to allow clean shutdown
                rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
                if rlist:
                    ch = sys.stdin.read(1)
                    if ch == "\x03":  # Ctrl-C
                        # Let the main program handle KeyboardInterrupt
                        continue
                    if ch == " ":
                        key = "space"
                    else:
                        key = ch
                    try:
                        self._handle_keyboard_press(key)
                    except Exception:
                        # swallow handler errors to keep listener alive
                        pass
        finally:
            # restore terminal settings if we changed them
            try:
                if fd is not None and getattr(self, "_old_termios", None) is not None:
                    termios.tcsetattr(fd, termios.TCSADRAIN, self._old_termios)
            except Exception:
                pass

    def _handle_keyboard_press(self, key):
        message = None
        with self._lock:
            if key == "x":
                self.keyboard_start_custom_mode = True
            if key == "r":
                if self._rl_active:
                    self._toggle_vx_mode()
                else:
                    self.keyboard_start_rl_gait = True
            if key == "b":
                self.keyboard_emergency_stop = True
                self.vx = 0
                self.vy = 0
                self.vyaw = 0
                message = "SOFTWARE EMERGENCY STOP: requesting damping mode"
            if key == "w":
                old_x = self.vx
                self.vx = min(self.vx + 0.1, self.config.max_vx)
                message = f"VX: {old_x:.1f} => {self.vx:.1f}"
            if key == "s":
                old_x = self.vx
                self.vx = max(self.vx - 0.1, -self.config.max_vx)
                message = f"VX: {old_x:.1f} => {self.vx:.1f}"
            if key == "a":
                old_y = self.vy
                self.vy = min(self.vy + 0.1, self.config.max_vy)
                message = f"VY: {old_y:.1f} => {self.vy:.1f}"
            if key == "d":
                old_y = self.vy
                self.vy = max(self.vy - 0.1, -self.config.max_vy)
                message = f"VY: {old_y:.1f} => {self.vy:.1f}"
            if key == "q":
                old_yaw = self.vyaw
                self.vyaw = min(self.vyaw + 0.1, self.config.max_vyaw)
                message = f"VYaw: {old_yaw:.1f} => {self.vyaw:.1f}"
            if key == "e":
                old_yaw = self.vyaw
                self.vyaw = max(self.vyaw - 0.1, -self.config.max_vyaw)
                message = f"VYaw: {old_yaw:.1f} => {self.vyaw:.1f}"
            if key == "space":
                self.vx = 0
                self.vy = 0
                self.vyaw = 0
                message = "FULL STOP"
        if message is not None:
            print(message)

    def _init_topic_fallback(self) -> None:
        """Subscribe to the ROS2 remote-controller state as a fallback input."""
        if not rclpy.ok():
            raise RuntimeError("rclpy is not initialized")

        self.ros_node = rclpy.create_node("remote_control_topic_sub")
        self.ros_executor = SingleThreadedExecutor()

        def topic_callback(msg: RemoteControllerState):
            with self._lock:
                # user 2026-11-05: right stick up/down = forward/back, right left/right = yaw, left left/right = lateral.
                # K1_SWAP_STICKS=1 (second K1, user 2026-11-10: "左右摇杆互换"): left and right sticks swapped.
                fb, turn, side = (msg.ly, msg.lx, msg.rx) if SWAP_STICKS else (msg.ry, msg.rx, msg.lx)
                vx = -float(fb) * self.config.max_vx
                # D-pad left/right no longer turn (user 2026-11-08): together they enter run5_crawl's backflip mode
                self._remote_v = (vx, -float(side) * self.config.max_vy, -float(turn) * self.config.max_vyaw)
                self._mix_sticks()

                # Keep the topic mapping aligned with the physical controller:
                # X starts Custom mode and A starts RL mode. ``getattr`` keeps
                # the callback compatible with older message definitions.
                # Button messages can be followed by an axis update before the
                # controller's 10 Hz polling loop runs. Latch the press until
                # it is consumed so short X/A presses are not missed.
                if getattr(msg, "x", False):
                    self._topic_custom_mode = True
                a_down = bool(getattr(msg, "a", False))
                if a_down and not self._topic_a_down:
                    self._on_a_press()
                self._topic_a_down = a_down
                y_down = bool(getattr(msg, "y", False))
                if y_down and not self._topic_y_down:
                    self._crawl_toggle_presses += 1
                self._topic_y_down = y_down
                self._topic_skate_keys(msg)
                start_down = bool(getattr(msg, "start", False))
                if start_down and not self._topic_start_down:
                    self._start_presses += 1
                self._topic_start_down = start_down
                if getattr(msg, "b", False):
                    self._topic_emergency_stop = True
                    self.vx = 0.0
                    self.vy = 0.0
                    self.vyaw = 0.0

        self.ros_node.create_subscription(
            RemoteControllerState,
            "/remote_controller_state",
            topic_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.ros_executor.add_node(self.ros_node)

        def ros_spinner():
            while self._running and rclpy.ok():
                self.ros_executor.spin_once(timeout_sec=0.1)

        self.ros_runner = threading.Thread(target=ros_spinner, daemon=True)
        self.ros_runner.start()
        print("Subscribed to /remote_controller_state topic as fallback")

    def _topic_skate_keys(self, msg) -> None:
        """Booster remote, skate package: D-pad down = sit down, D-pad left / right = lift that foot (again: put it down),
        D-pad up = skates on, kip-up, LB = hands-behind skating, RB = speed skating, L2 kept. Rising edges count."""
        for side, now in (("sitdown", bool(msg.hat_d)), ("liftl", bool(msg.hat_l)), ("liftr", bool(msg.hat_r)), ("skateup", bool(msg.hat_u)),
                          ("skate", bool(getattr(msg, "lb", False))), ("skatetrack", bool(getattr(msg, "rb", False))), ("lt", bool(getattr(msg, "lt", False)))):
            if now and not self._topic_side_down[side]:
                self._side_presses[side] += 1
            self._topic_side_down[side] = now

    def _mix_sticks(self) -> None:
        """Caller holds the lock. The web page's sticks while one is pushed, else the remote's."""
        w = self._web_v
        self.vx, self.vy, self.vyaw = w if w is not None and max(abs(v) for v in w) > 0.05 else self._remote_v

    def _run_web(self) -> None:
        import numpy as np
        mm = None
        while self._running:
            time.sleep(0.02)
            try:
                if mm is None:
                    if not os.path.exists(WEB_FILE):
                        time.sleep(0.5)
                        continue
                    mm = np.memmap(WEB_FILE, dtype=np.float64, mode="r", shape=(8,))
                v = np.array(mm[:6])
            except (OSError, ValueError):
                mm = None
                continue
            fresh = v[0] > 0 and time.monotonic() - v[1] < WEB_STALE_S
            with self._lock:
                if fresh:
                    self._web_v = tuple(max(-1.0, min(1.0, float(x))) for x in v[2:5])
                    self._web_buttons(int(v[5]))
                elif self._web_v is not None:  # page gone: its sticks to zero, buttons released
                    self._web_v = None
                    self._web_buttons(0)
                else:
                    continue
                self._mix_sticks()

    def _web_buttons(self, bits: int) -> None:
        """Caller holds the lock. Rising edges, as the remote topic's; B holds the stop while pressed."""
        rise, self._web_prev = bits & ~self._web_prev, bits
        if rise & WEB_BITS["x"]:
            self._topic_custom_mode = True
        if rise & WEB_BITS["a"]:
            self._on_a_press()
        if bits & WEB_BITS["b"]:
            self._topic_emergency_stop = True
            self._web_v = (0.0, 0.0, 0.0)
        if rise & WEB_BITS["y"]:
            self._crawl_toggle_presses += 1
        if rise & WEB_BITS["up"]:
            self._ball_presses += 1
        if rise & WEB_BITS["down"]:
            self._down_presses += 1
        for side in ("left", "right", "lb", "lt", "rb") + ROLL_SIDES:  # 11-12 step-roll: web only
            if rise & WEB_BITS[side]:
                self._side_presses[side] += 1
        if rise & WEB_BITS["start"]:
            self._start_presses += 1

    def _init_joystick(self) -> None:
        """Initialize and validate joystick connection using evdev."""
        if evdev is None:
            raise RuntimeError("python evdev is unavailable")
        try:
            devices = [evdev.InputDevice(path) for path in evdev.list_devices()]
            joystick = None

            for device in devices:
                caps = device.capabilities()
                # print(f"Device {device.name}:")
                # print(f"Capabilities: {device.capabilities(verbose=True)}")

                # Check for both absolute axes and keys
                if evdev.ecodes.EV_ABS in caps and evdev.ecodes.EV_KEY in caps:
                    abs_info = caps.get(evdev.ecodes.EV_ABS, [])
                    # Look for typical gamepad axes
                    axes = [code for (code, info) in abs_info]
                    if all(code in axes for code in [self.config.x_axis, self.config.y_axis, self.config.yaw_axis]):
                        absinfo = {}
                        for code, info in abs_info:
                            absinfo[code] = info
                        self.axis_ranges = {
                            self.config.x_axis: absinfo[self.config.x_axis],
                            self.config.y_axis: absinfo[self.config.y_axis],
                            self.config.yaw_axis: absinfo[self.config.yaw_axis],
                        }
                        print(f"Found suitable joystick: {device.name}")
                        joystick = device
                        break

            if not joystick:
                raise RuntimeError("No suitable joystick found")

            self.joystick = joystick
            print(f"Selected joystick: {joystick.name}")
        except Exception as e:
            raise RuntimeError(f"Failed to initialize joystick: {e}")

    def _start_joystick_thread(self):
        """Start joystick polling thread."""
        self.joystick_runner = threading.Thread(target=self._run_joystick)
        self.joystick_runner.daemon = True
        self.joystick_runner.start()

    def start_custom_mode(self) -> bool:
        """Check if custom mode button is pressed."""
        joystick_triggered = (
            self.joystick is not None
            and self.config.custom_mode_button in self.joystick.active_keys()
        )
        with self._lock:
            triggered = (
                joystick_triggered
                or self._topic_custom_mode
                or self.keyboard_start_custom_mode
            )
            self._topic_custom_mode = False
            self.keyboard_start_custom_mode = False
            return triggered

    def _raw_crawl_toggle_presses(self) -> int:
        """Y presses since the last call (rising edges only)."""
        joy_down = False
        if self.joystick is not None:
            try:
                joy_down = evdev.ecodes.BTN_Y in self.joystick.active_keys()
            except Exception:
                joy_down = False
        with self._lock:
            if joy_down and not self._joy_y_down:
                self._crawl_toggle_presses += 1
            self._joy_y_down = joy_down
            n, self._crawl_toggle_presses = self._crawl_toggle_presses, 0
            return n

    def _raw_ball_toggle_presses(self) -> int:
        """D-pad up presses since the last call (rising edges only)."""
        joy_down = False
        if self.joystick is not None:
            try:
                joy_down = self.joystick.absinfo(evdev.ecodes.ABS_HAT0Y).value < 0
            except Exception:
                joy_down = False
        with self._lock:
            if joy_down and not self._joy_rs_down:
                self._ball_presses += 1
            self._joy_rs_down = joy_down
            n, self._ball_presses = self._ball_presses, 0
            return n

    def _raw_down_toggle_presses(self) -> int:
        """D-pad down presses since the last call (rising edges only)."""
        joy_down = False
        if self.joystick is not None:
            try:
                joy_down = self.joystick.absinfo(evdev.ecodes.ABS_HAT0Y).value > 0
            except Exception:
                joy_down = False
        with self._lock:
            if joy_down and not self._joy_down_down:
                self._down_presses += 1
            self._joy_down_down = joy_down
            n, self._down_presses = self._down_presses, 0
            return n

    def _raw_side_presses(self, side: str) -> int:
        """D-pad left / right, LB or L2 ("lt") presses since the last call (rising edges only)."""
        joy_down = False
        if self.joystick is not None:
            try:
                if side == "lb":
                    joy_down = evdev.ecodes.BTN_TL in self.joystick.active_keys()
                elif side == "lt":
                    joy_down = evdev.ecodes.BTN_TL2 in self.joystick.active_keys()
                elif side == "hand":  # 11-17 handstand: R2
                    joy_down = evdev.ecodes.BTN_TR2 in self.joystick.active_keys()
                elif side == "sitdown":
                    joy_down = self.joystick.absinfo(evdev.ecodes.ABS_HAT0Y).value > 0
                elif side == "skateup":
                    joy_down = self.joystick.absinfo(evdev.ecodes.ABS_HAT0Y).value < 0
                elif side in ("liftl", "liftr"):
                    x = self.joystick.absinfo(evdev.ecodes.ABS_HAT0X).value
                    joy_down = x < 0 if side == "liftl" else x > 0
                elif side == "skate":
                    joy_down = evdev.ecodes.BTN_TL in self.joystick.active_keys()
                elif side == "skatetrack":
                    joy_down = evdev.ecodes.BTN_TR in self.joystick.active_keys()
                elif side in ROLL_SIDES:
                    joy_down = False
                elif side == "rb":
                    joy_down = evdev.ecodes.BTN_TR in self.joystick.active_keys()
                else:
                    x = self.joystick.absinfo(evdev.ecodes.ABS_HAT0X).value
                    joy_down = x < 0 if side == "left" else x > 0
            except Exception:
                joy_down = False
        with self._lock:
            if joy_down and not self._joy_side_down[side]:
                self._side_presses[side] += 1
            self._joy_side_down[side] = joy_down
            n, self._side_presses[side] = self._side_presses[side], 0
            return n

    def side_presses(self, side: str) -> int:
        n = self._raw_side_presses(side)
        return n if side in ('sitdown', 'liftl', 'liftr', 'skateup', 'skate', 'skatetrack') else 0

    def crawl_toggle_presses(self) -> int:
        self._raw_crawl_toggle_presses(); return 0

    def ball_toggle_presses(self) -> int:
        self._raw_ball_toggle_presses(); return 0

    def down_toggle_presses(self) -> int:
        self._raw_down_toggle_presses(); return 0

    def official_presses(self) -> int:
        """Start presses since the last call (rising edges only)."""
        joy_down = False
        if self.joystick is not None:
            try:
                joy_down = evdev.ecodes.BTN_START in self.joystick.active_keys()
            except Exception:
                joy_down = False
        with self._lock:
            if joy_down and not self._joy_start_down:
                self._start_presses += 1
            self._joy_start_down = joy_down
            n, self._start_presses = self._start_presses, 0
            return n

    def start_rl_gait(self) -> bool:
        """Check if gait button is pressed."""
        joystick_triggered = (
            self.joystick is not None
            and self.config.rl_gait_button in self.joystick.active_keys()
        )
        with self._lock:
            triggered = (
                joystick_triggered
                or self._topic_rl_gait
                or self.keyboard_start_rl_gait
            )
            if triggered:
                self._reset_forward_profile()
                self._rl_active = True
                self._log_forward_profile("RL_START")
            self._topic_rl_gait = False
            self.keyboard_start_rl_gait = False
            return triggered

    def drop_rl_gait(self) -> None:
        """Waiting for X: forget A presses (user 11-11: an A pressed long before X started run5 on a lying robot)."""
        with self._lock:
            self._topic_rl_gait = False
            self.keyboard_start_rl_gait = False

    def start_rl_gait_by_getup(self) -> None:
        """L2 started the controller (get-up first, run5 after): the same state as an A start, so A later switches the speed map."""
        with self._lock:
            self._reset_forward_profile()
            self._rl_active = True
            self._topic_rl_gait = False
            self.keyboard_start_rl_gait = False
            self._log_forward_profile("RL_START_L2")

    def emergency_stop(self) -> bool:
        """Consume a B-button/software emergency-stop request."""
        joystick_triggered = (
            self.joystick is not None
            and self.config.emergency_stop_button in self.joystick.active_keys()
        )
        with self._lock:
            triggered = (
                joystick_triggered
                or self._topic_emergency_stop
                or self.keyboard_emergency_stop
            )
            if triggered:
                self.vx = 0.0
                self.vy = 0.0
                self.vyaw = 0.0
                self._reset_forward_profile()
                self._rl_active = False
                self._log_forward_profile("EMERGENCY_STOP")
            self._topic_emergency_stop = False
            self.keyboard_emergency_stop = False
            return triggered

    def _run_joystick(self):
        """Poll joystick events."""
        while self._running:
            try:
                # read one event
                event = self.joystick.read_one()
                if event:
                    if event.type == evdev.ecodes.EV_ABS:
                        self._handle_axis(event.code, event.value)
                    elif (
                        event.type == evdev.ecodes.EV_KEY
                        and event.code == self.config.rl_gait_button
                        and event.value == 1
                    ):
                        with self._lock:
                            if self._rl_active:
                                self._toggle_vx_mode()
                else:
                    time.sleep(0.01)
            except Exception as e:
                if not self._running:  # If the exception was caused by shutdown, no need to log
                    break
                print(f"Error in joystick polling loop: {e}")
                time.sleep(0.05)

    def _handle_axis(self, code: int, value: int):
        """Handle axis events."""
        with self._lock:
            if code == self.config.x_axis:
                self.vx = self._scale(value, self.config.max_vx, self.config.control_threshold, code)
                # print("value x:", self.vx)
            elif code == self.config.y_axis:
                self.vy = self._scale(value, self.config.max_vy, self.config.control_threshold, code)
                # print("value y:", self.vy)
            elif code == self.config.yaw_axis:
                self.vyaw = self._scale(value, self.config.max_vyaw, self.config.control_threshold, code)
                # print("value yaw:", self.vyaw)

    def _scale(self, value: float, max: float, threshold: float, axis_code: int) -> float:
        """Scale joystick input to velocity command using actual axis ranges."""
        absinfo = self.axis_ranges[axis_code]
        min_in = absinfo.min
        max_in = absinfo.max

        mapped_value = ((value - min_in) / (max_in - min_in) * 2 - 1) * max
        # print(f"Axis {axis_code}, value {value} min_in {min_in}, max_in {max_in}: {value} => {mapped_value}")

        if abs(mapped_value) < threshold:
            return 0.0
        return -mapped_value

    def _read_vx_cap(self, now: float):
        """Normalized forward cap, re-read five times a second without restarting the controller."""
        if now - getattr(self, "_vx_cap_checked", -1.0) >= 0.2:
            self._vx_cap_checked = now
            try:
                with open(VX_CAP_PATH, encoding="ascii") as stream:
                    self._vx_cap = max(0.0, min(2.0, float(stream.read()))) / 2.5
            except FileNotFoundError:
                self._vx_cap = None
            except (OSError, ValueError):
                pass  # a bad read keeps the last cap rather than jumping to the full map
        return getattr(self, "_vx_cap", None)

    def _on_a_press(self) -> None:
        """Caller holds the lock. First press starts walking; later presses switch the speed map."""
        if self._rl_active:
            self._toggle_vx_mode()
        else:
            self._topic_rl_gait = True

    def _toggle_vx_mode(self) -> None:
        self._vx_fast_mode = not self._vx_fast_mode
        self._vx_settling = not self._vx_fast_mode
        self._log_forward_profile("MODE_2P5" if self._vx_fast_mode else "MODE_2P0")

    @staticmethod
    def _slew(current: float, target: float, step: float) -> float:
        return current + max(-step, min(step, target - current))

    def get_vx_cmd(self) -> float:
        """Map the stick to 2 m/s, or 2.5 after A, always rate limited; lateral and yaw only smooth in fast mode."""
        with self._lock:
            now = time.monotonic()
            dt = min(max(now - self._vx_profile_last_time, 0.0), 0.1)
            self._vx_profile_last_time = now
            vx_cap = self._read_vx_cap(now)
            raw_vx = max(min(self.vx, 1.0), -1.0)
            # Normalized output: forward full scale is 2.5 m/s, backward 0.5 m/s, applied downstream.
            ratio = 1.0 if self._vx_fast_mode else self.config.forward_cruise_ratio
            target = raw_vx * ratio if raw_vx > 0.0 else raw_vx
            if vx_cap is not None:
                target = min(target, vx_cap)
            current = self._vx_profile_output
            scale = 2.5 if current > 0.0 or (current == 0.0 and target > 0.0) else 0.5
            speeding_up = abs(target) > abs(current) and target * current >= 0.0
            rate = self.config.vx_accel_mps2 if speeding_up else self.config.vx_decel_mps2
            next_output = self._slew(current, target, rate / scale * dt)
            if current * next_output < 0.0:
                next_output = 0.0  # stop at zero first: forward and backward have different scales
            self._vx_profile_output = next_output
            if next_output == target:
                self._vx_settling = False
            return self._vx_profile_output

    def _smoothing(self) -> bool:
        return self._vx_fast_mode or self._vx_settling

    def _reset_forward_profile(self) -> None:
        """Start RL mode at zero speed on the regular 2 m/s map."""
        self._vx_profile_output = 0.0
        self._vx_profile_last_time = time.monotonic()
        self._vx_fast_mode = False
        self._vx_settling = False
        self._vy_output = 0.0
        self._vy_last_time = time.monotonic()
        self._vyaw_output = 0.0
        self._vyaw_last_time = time.monotonic()

    def _log_forward_profile(self, event: str, raw_vx: float | None = None) -> None:
        raw = self.vx if raw_vx is None else raw_vx
        scale = 2.5 if self._vx_profile_output >= 0.0 else 0.5
        applied_mps = self._vx_profile_output * scale
        message = (
            f"[run5-vx] {event} raw={raw:+.3f} "
            f"normalized={self._vx_profile_output:+.3f} "
            f"applied={applied_mps:+.3f}m/s"
        )
        print(message)
        try:
            with open("/tmp/run5_forward_boost.log", "a", encoding="utf-8") as stream:
                timestamp = time.strftime("%Y-%m-%dT%H:%M:%S%z")
                stream.write(f"{timestamp} {message}\n")
        except OSError:
            pass

    def get_vy_cmd(self) -> float:
        """Get lateral velocity command, rate limited."""
        with self._lock:
            now = time.monotonic()
            dt = min(max(now - self._vy_last_time, 0.0), 0.1)
            self._vy_last_time = now
            self._vy_output = self._slew(self._vy_output, self.vy, self.config.vy_rate_mps2 * dt) if self._smoothing() else self.vy
            return self._vy_output

    def get_vyaw_cmd(self) -> float:
        """Map the stick linearly to 1.5 rad/s, rate limited only in fast mode."""
        with self._lock:
            now = time.monotonic()
            dt = min(max(now - self._vyaw_last_time, 0.0), 0.1)
            self._vyaw_last_time = now
            target = max(min(self.vyaw, 1.0), -1.0) * self.config.yaw_cruise_ratio
            # Output is normalized against the 2 rad/s scale applied downstream.
            self._vyaw_output = self._slew(self._vyaw_output, target, self.config.vyaw_rate_radps2 / 2.0 * dt) if self._smoothing() else target
            return self._vyaw_output

    def close(self):
        """Clean up resources."""
        self._running = False
        # try restore stdin terminal settings if we changed them
        try:
            if getattr(self, "_stdin_tty", False) and getattr(self, "_old_termios", None) is not None:
                termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self._old_termios)
        except Exception:
            pass
        if hasattr(self, "joystick") and getattr(self, "joystick") is not None:
            try:
                self.joystick.close()
            except Exception as e:
                print(f"Error closing joystick: {e}")
        if hasattr(self, "joystick_runner") and getattr(self, "joystick_runner") is not None:
            try:
                self.joystick_runner.join(timeout=1.0)
                if self.joystick_runner.is_alive():
                    print("Joystick thread didn't exit within the time limit")
            except Exception as e:
                print(f"Error waiting for joystick thread to end: {e}")
        if hasattr(self, "keyboard_runner") and getattr(self, "keyboard_runner") is not None:
            try:
                self.keyboard_runner.join(timeout=1.0)
                if self.keyboard_runner.is_alive():
                    print("Keyboard thread didn't exit within the time limit")
            except Exception as e:
                print(f"Error waiting for keyboard thread to end: {e}")
        if hasattr(self, "ros_runner") and getattr(self, "ros_runner") is not None:
            try:
                self.ros_runner.join(timeout=1.0)
                if self.ros_runner.is_alive():
                    print("ROS topic thread didn't exit within the time limit")
            except Exception as e:
                print(f"Error waiting for ROS topic thread to end: {e}")
        if hasattr(self, "ros_node") and getattr(self, "ros_node") is not None:
            try:
                self.ros_node.destroy_node()
            except Exception as e:
                print(f"Error destroying ROS topic node: {e}")
        if hasattr(self, "ros_executor") and getattr(self, "ros_executor") is not None:
            try:
                self.ros_executor.shutdown()
            except Exception as e:
                print(f"Error shutting down ROS topic executor: {e}")

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()
