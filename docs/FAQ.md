# FAQ

English | [中文](FAQ.zh-CN.md)

Most of these happened on the robot or in the deploy simulation. Start with the controller log `logs/crawl_controller_<time>.log`: it usually says why a button was ignored.

## A button does nothing

**"Sit down" does nothing; the log says `sitdown request ignored: release the sticks and stand still for half a second`.**
Sitting down starts from barefoot standing (A) with the sticks released and the robot standing still for 0.5 s. Not from the X stance: press A first.

**"Skates on, get up" does nothing; the log says `穿好起身 ignored: ... (both feet down first)`.**
Both feet must be down and the robot sitting on its hands. If a foot is still up, press that foot's button once more to put it down. Also check `K1_SKATEUP_KIP=1` in the launcher and `kip-up mode ready` in the start-up log.

**"Skate" or "Speed skate" does nothing; the log says `request ignored: release the sticks first`.**
Release the sticks before switching. Hands-behind and speed skating switch to each other only while standing (speed command back at 0).

**Nothing works during the kip-up.**
On purpose, so the motion is not cut off half way. Only B (damping) works.

**Y, L2, or the web App's crawl, backflip or stairs buttons do nothing.**
This package only has the skating models and the barefoot standing model. The other features' buttons stay on the screen and do nothing. The `… mode off` lines in the start-up log (crawl, get-up, ball, backflip, handstand and so on) are expected.

**Which remote keys sit down, lift a foot or skate?**
D-pad down sits down, D-pad left / right lifts that foot (again puts it down), D-pad up gets up on skates, LB is hands-behind skating, RB is speed skating. The web App has the same buttons, and steering works from either.

## Sitting down and putting the skates on

**While sitting the right arm reports a high motor temperature and then goes limp.**
This happened on the robot on 11-28: leaning on the hands twists the forearm, the right elbow-yaw motor holds against it, heats up and drops out until a reboot. This package makes both elbow-yaw joints soft while sitting, lifting the feet and waiting (`K1_SITDOWN_ELBOW_RELAX_KP=8`); in the deploy simulation the joint's holding torque falls from 14 to about 1.8 N·m and the kip-up is unchanged. Strap the skates on within a minute or two; do not leave the robot sitting on its hands for long.

**The foot does not go into the boot, or it is tight.**
The boot leaves about 0.5 mm around the K1 foot; it has to go in straight down, at an angle it jams. If it still does not fit, contact us, see [hardware](../hardware/README.md).

**The heel strap touches the ankle linkage.**
The heel strap passes a few millimetres behind the ankle linkage's ball joint. After strapping, move the ankle to both ends; if it touches, use only the front two straps.

## Kip-up

**The ankles chatter (about 14 Hz) while lying back before the kick.**
One robot's ankle rolls rang there. This package raises the ankle damping ×1.5 for that part and low-passes the ankle-roll targets (`K1_KIP_ANKLE_KD=1.5`, `K1_KIP_ANKLE_ALPHA=0.3`). If it still chatters, check in `logs/kip_*.npz` that it is the ankle roll, then change one value at a time.

**It lands and then falls forward.**
An early version did this on the robot: up, then leaning further forward until the ankles hit their stops. The current version stays up in the deploy simulation with a 1.6 rad/s forward pitch rate added at landing, also with weak ankles. If it still happens on the robot: check the battery and whether the floor is slippery, and compare `logs/kip_*.npz` with the same part in the deploy simulation.

**The program switched to damping right after getting up.**
Find the line in the log: `not up at frame …` (trunk still over 50° after frame 280), `joint speed … rad/s` (a joint over 35 rad/s for 0.1 s), `not done … after the clip` (not up 3 s after the motion ended). These are the protections; the robot waits for X again.

## Skating

**Full stick forward only gives about 1.3 m/s.**
That is what the forward policy reaches. Its speed command is capped at `K1_SKATE_FWD_CAP=1.5`; asked for much more it stalls.

**Going backward the robot slowly turns to one side.**
The backward policy also yaws about 0.1–0.2 rad/s in the deploy simulation. Steer against it.

**After releasing the stick it rolls on for a while.**
The speed command ramps to 0 at `K1_SKATE_DECEL=1.0` m/s², about 1.5 s from 1.3 m/s plus coasting. There is no emergency stop; B stops everything but the robot goes limp, so hold it first.

**Speed skating at full stick crouches very low.**
The speed-skating policy leans far forward when it pushes off hard. At full stick (1.2 m/s) the deploy simulation saw a momentary 51° trunk tilt before it recovered; the skating safety stop is 55° for 0.3 s. Use half stick for the first runs on the robot.

**Speed skating turns with the sideways stick.**
Speed skating reads the turn from the sideways stick (App right stick, remote left stick left / right; `K1_TRACK_SPLIT_STICKS=1`), unlike hands-behind skating.

**The wheels slip or the skate slides sideways in turns.**
Use the wheels that come with the skates (Gaibang's PU wheels or DragonTeeth's light-up wheels), not printed or other wheels.

**How do I get back to barefoot standing with skates on?**
There is no way: the standing policy is for bare feet. Press B (the robot goes limp), take the skates off, stand it up by hand, then X and A.

**It fell while skating and went limp.**
A trunk tilt over 55° for 0.3 s switches to damping; the program then waits for X.

## Program and installation

**The service exits at once (exit 1) with no error in the log.**
Under `set -e` the launcher exited when killing a web process that was already gone. This package has `|| true` there; keep it if you edit the launcher.

**The controller hangs, the robot stays stiff, or the inference process segfaults.**
FastDDS' shared-memory transport deadlocked while publishing. `FASTRTPS_DEFAULT_PROFILES_FILE=…/fastdds_udp_only.xml` in the launcher keeps it on UDP; do not remove it.

**A sudden safety stop to damping.**
The 0.5 s command watchdog fires when the robot's 4 cores are saturated. Set `K1_SUDO_PW` or allow passwordless sudo for renice so the controller runs at −10; `renice skipped` in the log means it did not. Do not compile or screen-record on the robot at the same time.

**`a run5 controller is already running` when starting something else.**
The controller holds `/tmp/run5_hw.lock`. Run `systemctl --user stop run5-crawl` first.

**The web page does not open.**
Look at `logs/k1_web.log`. If an old, hand-started web process holds port 8080, restart the service.

**The start-up log says `model file damaged or changed`.**
A model file was damaged in copying or has been changed, and the program refuses it. Unpack the package again and check it with `md5sum -c MD5SUMS.txt`.

**It behaves differently from this description after installing.**
Check the models with `md5sum -c MD5SUMS.txt`. Copying a program tree once brought another robot's old models along.

**Pressing L2 and R2 together dropped the robot.**
The Booster system treats that combination as damping. Do not press both.
