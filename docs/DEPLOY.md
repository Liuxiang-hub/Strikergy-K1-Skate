# Deployment

English | [中文](DEPLOY.zh-CN.md)

How to install `run5_deploy/` on a Booster K1, and how to run the whole sequence from sitting down to skating.

## 1. What you need

**Robot**

- Booster K1 (22 DoF) with the stock system: BoosterRos2Interface, python3, torch and onnxruntime are already there. Development and the real-robot runs used a K1 Geek edition on system 1.7.1.0.
- The program directory is fixed: `/opt/booster/Gait/custom/run5_deploy` (the launcher and the service file use this path).
- Battery above 60 % before a kip-up.

**Skates**

- Our skates (Gaibang or DragonTeeth, see [hardware](../hardware/README.md)). The policies are tuned for these two; other skates are not supported.

**Floor and safety**

- Flat, clean, hard floor (wood, epoxy, tiles). The wheels do not roll on carpet or grass.
- Use a safety rope or a gantry for the first runs. The kip-up lies down and swings the legs up: keep 1.5 m clear around the robot.
- Be ready to press B (damping). On skates the robot goes limp at once: hold it before pressing B.

**Phone or PC**

Sit down, lift a foot, kip-up, skate and speed skate work from the remote (keys in section 4) or from the web App. For the App, put the phone on the same Wi-Fi as the robot (or on the robot's own hotspot) and open `http://<robot IP>:8080`. The web App has no login: anyone on the same network as the robot can open it and drive the robot. Use the robot's own hotspot with a password, not a public Wi-Fi.

## 2. Install

On the robot, as user `booster`:

1. **Make sure nobody is driving the robot.** Look at the last mode switch in the newest controller log:

   ```bash
   cd /opt/booster/Gait/custom/run5_deploy 2>/dev/null && \
   grep -E "Robot switched to (Custom|Damping) mode" $(ls -t logs/crawl_controller_*.log | head -1) | tail -1
   ```

   If the last line says Custom, wait until the operator presses B.

2. **Stop the old program** (if one is installed): `systemctl --user stop run5-crawl`, then check that `pgrep -af scripts/deploy.py` prints nothing.

3. **Keep the old directory**:

   ```bash
   sudo mv /opt/booster/Gait/custom/run5_deploy /opt/booster/Gait/custom/run5_deploy_old_$(date +%Y%m%d_%H%M%S)
   ```

4. **Unpack** `run5_deploy` from `K1-Skate-Deploy-<version>.zip` into `/opt/booster/Gait/custom/`, then:

   ```bash
   cd /opt/booster/Gait/custom
   sudo chown -R booster:booster run5_deploy && cd run5_deploy
   chmod +x run_run5_crawl_hw.sh run_run5_crawl_boot.sh && mkdir -p logs backups
   md5sum -c MD5SUMS.txt | grep -v ": OK$" ; echo "md5 check done"
   ```

   The md5 check should print only `md5 check done`. Unpack again if any file differs.

5. **Set this robot's values** at the top of `run_run5_crawl_hw.sh` (section 3).

6. **Import and model-loading check**:

   ```bash
   source /opt/booster/BoosterRos2Interface/install/setup.bash
   python3 -c "import sys,glob,importlib,pkgutil,torch; sys.path.insert(0,'.'); import tasks; from booster_deploy.utils.policy_runner import create_policy_runner as r; [importlib.import_module('tasks.'+m.name) for m in pkgutil.iter_modules(tasks.__path__)]; [r(f,torch.device('cpu')) for f in glob.glob('tasks/**/*.onnx',recursive=True)]; print('ok')"
   ```

   The model files are encrypted and decrypted by the program when it loads them; a changed file is refused.

7. **Start at boot**:

   ```bash
   mkdir -p ~/.config/systemd/user && cp run5-crawl.service ~/.config/systemd/user/
   systemctl --user daemon-reload && systemctl --user enable run5-crawl
   sudo loginctl enable-linger booster
   systemctl --user start run5-crawl
   ```

   The service waits 40 s, starts the controller, which then waits for X on the remote. Logs: `logs/crawl_controller_<time>.log`, the web server's in `logs/k1_web.log`.

**Rollback**: stop the service, rename the new directory, rename the old one back to `run5_deploy`, start the service.

## 3. Launcher settings

The top of `run_run5_crawl_hw.sh` has two groups.

**Per robot**

| Variable | In the package | Meaning |
|---|---|---|
| `K1_SWAP_STICKS` | 0 | 0: right stick = forward / back and turn, left stick = sideways. 1: swapped |
| `K1_ANKLE_ROLL_ALPHA` | 0.5 | Ankle-roll target low-pass while standing barefoot. 0.3 if the ankles chatter at 14–16 Hz |
| `K1_ANKLE_KD_SCALE` | 1.0 | Ankle damping factor while standing barefoot. 1.5 on a robot with weakly damped ankles |
| `K1_WIFI_IFACE` | wlan0 | Wi-Fi card for the web page's network panel: wlan0 (Geek edition) or wlP1p1s0 (Education edition) |
| `K1_HOTSPOT_SSID` | empty | The robot's own hotspot name, shown on the network panel |
| `K1_SUDO_PW` | unset | The robot's sudo password, used to raise the controller's priority (renice −10) and to switch Wi-Fi from the web page. Unset: both are skipped; the program still runs |
| `K1_BOARD_PW` | unset | The camera board's root password: lets the web page reboot a black camera. Skating does not use the camera |

Keep `K1_SUDO_PW` only in this file on the robot and never commit it. Passwordless sudo for `renice` works too.

**Skating (the real-robot values; normally left alone)**

| Variable | Value | Meaning |
|---|---|---|
| `K1_SKATEUP_KIP` | 1 | "Skates on, get up" uses the kip-up policy |
| `K1_SITDOWN_ANKLE_KD` / `K1_SITDOWN_ANKLE_ALPHA` | 1.5 / 1.0 | Sit-down: ankle damping ×1.5, no low-pass |
| `K1_KIP_ANKLE_KD` / `K1_KIP_ANKLE_ALPHA` | 1.5 / 0.3 | Kip-up, lying back: ankle damping ×1.5 and an ankle-roll low-pass. One robot's ankles rang at 14 Hz there |
| `K1_SKATE_VX_MAX` | 2.0 | Speed command at full forward stick (m/s) |
| `K1_SKATE_FWD_CAP` | 1.5 | Most the forward policy is asked for. It reaches about 1.3 m/s; asked for much more it stalls |
| `K1_SKATE_VX_BACK` | 1.3 | Speed command at full back stick (m/s) |
| `K1_SKATE_WZ_MAX` | 1.2 | Turn rate at full stick (rad/s) |
| `K1_SKATE_ACCEL` / `K1_SKATE_DECEL` | 1.0 / 1.0 | Command ramps (m/s²). Releasing the stick glides to a stop at this rate; there is no emergency stop |
| `K1_TRACK_VX_MAX` | 1.2 | Speed skating: speed at full stick (m/s); the real-robot value, set in the launcher |
| `K1_SITDOWN_ELBOW_RELAX_KP` | 8 | While sitting on the hands both elbow-yaw joints go soft so the right one does not overheat (see the [FAQ](FAQ.md)). `off` disables it |

The `K1_SKATE_*` values and `K1_SITDOWN_ELBOW_RELAX_KP` are not in the launcher; the code defaults apply. Add an `export` to the launcher to change them.

## 4. Running it

Order: power on → wait for the service (about 1 min) → **X** on the remote → **A** (barefoot standing) → open the web App. In barefoot standing the robot only balances in place; the sticks do not make it walk.

| Step | Do | The robot |
|---|---|---|
| 1 | Barefoot, after A, sticks released, standing still for 0.5 s: D-pad down (App "穿鞋 → 坐下", Shoes → Sit down) | Squats, sits on the floor, leans back on both hands and waits |
| 2 | D-pad left (App "抬左脚", Lift left) | Lifts the left foot and holds it. Put the left skate on and strap it |
| 3 | D-pad left again | Puts the left foot down |
| 4 | D-pad right (App "抬右脚", Lift right), strap it, press again | The same for the right foot |
| 5 | Both feet down: D-pad up (App "穿好起身", Skates on, get up) | Kip-up: lies back, tucks, kicks up and lands on the wheels (about 4 s), then the hands-behind skating policy takes over standing still |
| 6 | Push the stick | Hands-behind "hourglass" skating. Up / down sets the speed, left / right turns. Pulling back switches to the backward policy by itself |
| 7 | Release the stick | Slows at 1 m/s² and glides to a stop |
| 7a | Standing still: RB (App "轮滑 → 速滑", Speed skate, optional) | The speed-skating policy takes over: alternating push-offs with arm swing. LB (App "轮滑") switches back to hands-behind. They switch only while standing still |
| 8 | Done: hold the robot, press B | Damping, the robot goes limp. Take the skates off, stand it up by hand, press X, then A for barefoot standing |

Notes:

- Sat down but not putting skates on: this package has no barefoot get-up policy, so L2 does nothing. Press B, stand the robot up by hand, then X and A.
- During the kip-up all buttons except B are ignored. From frame 190 the robot counts as up once the trunk tilt stays under 15° and the body rate under 1.5 rad/s for 0.1 s; skating takes over then. After frame 280, a tilt over 50° for 0.5 s, any joint faster than 35 rad/s for 0.1 s, or not up 3 s after the motion ends, all switch to damping.
- While skating, a trunk tilt over 55° for 0.3 s switches to damping; the program then waits for X.
- There is no way back to barefoot standing on skates: the standing policy is barefoot. B is the only way out of skating.
- This package carries only the skating models and the barefoot standing model. The joint program's other modes (crawling, getting up barefoot, backflips, handstands, the ball and so on) have no models and switch themselves off at start-up (`… mode off` in the log). Their buttons still show on the web App, and Y and L2 are still on the remote; pressing them does nothing.

**Buttons**

| | Remote | Web App |
|---|---|---|
| Sit down | D-pad down | 穿鞋 → 坐下 (Shoes → Sit down) |
| Lift left foot / put it down | D-pad left | 抬左脚 (Lift left) |
| Lift right foot / put it down | D-pad right | 抬右脚 (Lift right) |
| Skates on, get up (kip-up) | D-pad up | 穿好起身 (Skates on, get up) |
| Hands-behind skating | LB | 轮滑 → 轮滑 (Skate) |
| Speed skating | RB | 轮滑 → 速滑 (Speed skate) |
| Damping | B | B |

**Sticks** (`K1_SWAP_STICKS=0`)

| | Remote | Web App |
|---|---|---|
| Forward / back | Right stick up / down | Left stick up / down |
| Turn (hands-behind) | Right stick left / right | Left stick left / right |
| Turn (speed skating) | Left stick left / right | Right stick left / right |

Measured in the deploy simulation (real latency, motor torque-speed curve, 2.25× wheel drag):

| Stick | Speed |
|---|---|
| Forward half / full | 1.0 / 1.3 m/s |
| Back half / full | 1.0 / 1.2 m/s |
| Full turn while going 1 m/s | about 0.6–0.7 rad/s |
| Full turn in place | about 0.85 rad/s |
| Speed skating half / full | 0.9 / 1.0 m/s (a momentary 51° trunk tilt when pushing off at full stick, see the FAQ) |
| Speed skating, full stick + turn | about 0.5–0.6 rad/s |
| Speed skating, full back | 0.5 m/s |

## 5. Checks before release

This version was checked before release in the deploy simulation (the robot's controller, real joint latency, motor torque-speed curve); results in the [README](../README.md#validation) and [validation/](validation/). The deploy-simulation scripts are not part of the package.

## 6. Black box

The launcher also runs `scripts/run5_blackbox_recorder.py`, which saves a few seconds of joint data around falls and safety stops to `logs/blackbox/`. The sit-down, the kip-up and skating also record their whole run (`logs/kip_*.npz` and black-box triggers). When something goes wrong on the robot, look at these first and compare with the same part in the deploy simulation.
