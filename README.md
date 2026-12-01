<p align="center"><img src="docs/media/banner.gif" width="100%" alt="K1 inline skating"></p>

<p align="center">
  <a href="MODEL_LICENSE.md"><img src="https://img.shields.io/badge/models-use--only-orange" alt="models"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/code-Apache--2.0-blue" alt="code"></a>
  <a href="https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases/latest"><img src="https://img.shields.io/github/v/release/Liuxiang-hub/Strikergy-K1-Skate" alt="release"></a>
  <img src="https://img.shields.io/badge/robot-Booster%20K1-222" alt="robot">
  <img src="https://img.shields.io/badge/real%20robot-deployed-2ea44f" alt="real robot">
</p>

<p align="center">English | <a href="README.zh-CN.md">中文</a></p>

# K1 Inline Skating

Everything a Booster K1 humanoid needs to go inline skating: it sits down, lifts each foot so a person can strap a skate on, kips up onto the skates, then skates hands-behind in an "hourglass" stroke forward and backward, or switches to speed skating. The package is the controller and the 5 skating policies installed on the real robot, free to deploy and use on the terms under [Licence](#licence). Two skates are for sale.

<p align="center"><img src="docs/media/real_robot.webp" width="88%" alt="Real robot"></p>
<p align="center"><sub>The real robot, looped at normal speed. Full video with sound: <a href="https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases/download/v2026.11.30/K1-Skate-RealRobot.mp4">K1-Skate-RealRobot.mp4</a></sub></p>

## Downloads

| File | Contents |
|---|---|
| [K1-Skate-Deploy-v2026.11.30.zip](https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases/download/v2026.11.30/K1-Skate-Deploy-v2026.11.30.zip) | Deployment package: controller, all models, deployment guide and FAQ (English and Chinese) |
| [K1-Skate-FullFlow-DeploySim.mp4](https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases/download/v2026.11.30/K1-Skate-FullFlow-DeploySim.mp4) | The whole sequence in the deploy simulation, 2 min 34 s |
| [K1-Skate-RealRobot.mp4](https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases/download/v2026.11.30/K1-Skate-RealRobot.mp4) | Real-robot video, 66 s |

All versions: [Releases](https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases).

## Models

The 5 skating policies, the same weights as on the real robot:

| Motion | File (`run5_deploy/tasks/k1_backflip/models/`) | Version |
|---|---|---|
| Sit down, lift the feet for the skates | `sitdown/k1_backflip.onnx` | 2026.11.25 |
| Kip-up onto the skates | `skate_kip/k1_skate_kip.onnx` | 2026.11.28 |
| Hands-behind hourglass, forward | `skate/k1_skate.onnx` | 2026.11.28 |
| Hands-behind hourglass, backward | `skate_back/k1_skate.onnx` | 2026.11.27 |
| Speed skating | `skate_track/k1_skate_track.onnx` | 2026.11.27 |

The joint program cannot start without a barefoot standing policy, so it is included (it balances standing in place; it does not walk or run):

| Used for | File |
|---|---|
| Standing barefoot (A), where sitting down starts | `tasks/run5/models/run5_stand.onnx` |

The joint program's other motions (crawling, getting up barefoot, backflips, handstands, the ball and so on) have no models in this package and switch themselves off at start-up. Every file's md5 is in `run5_deploy/MD5SUMS.txt`.

## The sequence

<p align="center"><img src="docs/media/flow.gif" width="100%" alt="The sequence"></p>

1. **Sit down, skates on**: D-pad down on the remote (or App "Shoes → Sit down"), then D-pad left and right (App "Lift left", "Lift right"); strap each skate on while the foot is up, press again to put it down.
2. **Kip-up**: both feet down, press D-pad up (App "Skates on, get up"): it lies back, tucks, kicks up and lands on the wheels, about 4 s.
3. **Hands-behind, forward**: the stick sets speed and turn, up to about 1.3 m/s.
4. **Backward, turning in place**: pulling back switches to the backward policy, up to about 1.2 m/s.
5. **Speed skating**: press RB (App "Speed skate") while standing: alternating push-offs with arm swing, about 1.0 m/s.
6. **Done**: hold the robot first, then press B.

The whole sequence in the deploy simulation (2 min 34 s): [K1-Skate-FullFlow-DeploySim.mp4](https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases/download/v2026.11.30/K1-Skate-FullFlow-DeploySim.mp4)

## Getting started

1. **Get a pair of skates**: [hardware](hardware/README.md).
2. **Install**: put `run5_deploy` from the deployment package into `/opt/booster/Gait/custom/` on the robot, check the md5 sums and install the boot service: [deployment guide](docs/DEPLOY.md).
3. **Go**: X, A, then D-pad down on the remote. Or open `http://<robot IP>:8080` on a phone and use the App.

If something goes wrong, see the [FAQ](docs/FAQ.md).

## Validation

Checked before release in the deploy simulation (the robot's controller, real joint latency, motor torque-speed curve, 2.25× wheel drag); result files in [docs/validation](docs/validation/):

| Check | Conditions | Result |
|---|---|---|
| Sit down → lift left → lift right | nominal; weak ankle damping | pass, both feet up to 0.30 m |
| Kip-up from sitting → hands-behind skating | nominal | up and handed over at about frame 200; forward, backward, turns and glide stops all fine |
| Kip-up from sitting → hands-behind skating | 1.6 rad/s forward pitch at landing; also with weak ankles | pass |
| Hands-behind, forward / backward switches | nominal | pass |
| Hands-behind, stick slammed to full and released | higher wheel drag | pass |
| Hands-behind, all kinds of turns | weak ankle damping | pass |
| Speed skating: speed up, turn, plow stop, backward | nominal; weak ankle damping | pass, largest tilt 22° / 26° |

Known limits are in the FAQ, mainly: forward tops out near 1.3 m/s; going backward it slowly yaws; speed skating at full stick leans to about 51° for a moment when pushing off, not far from the 55° safety stop.

## The skates

<p align="center"><img src="hardware/images/skates_lineup.jpg" width="100%" alt="The two skates"></p>

| | V1 Gaibang (丐帮款) | V2 DragonTeeth (龙牙追风款) |
|---|---|---|
| Price | **$55** | **$75** |
| Build | Printed boot, flat side plates, 3 spacer blocks | Printed boot, flared open side plates, one-piece keel |
| Wheels | 64 × 24 mm PU inline wheels | 64 × 24 mm light-up spoked wheels (translucent red tyre, LED ring, gold spokes) |
| Service | Parts only, self-assembly, no warranty | Assembled, six-month warranty |
| All views | — | [view](hardware/images/skate_v2_sheet.jpg) |

**Custom colours +$20. To order or customise: WeChat 13045130126, or email 2337964079@qq.com.**

Notes for use are in [hardware](hardware/README.md). The skate designs are not open source.

## Safety

- Use a safety rope or gantry for the first runs and keep 1.5 m clear around the robot.
- Pressing B on skates makes the robot go limp at once: hold it first.
- There is no way back to the standing mode with skates on; the standing policy is barefoot. There is no get-up policy in this package either: after a fall, stand the robot up by hand, then X and A.
- Battery above 60 % before a kip-up.
- The web App has no login: anyone on the same network as the robot can open it and drive the robot. Use the robot's own hotspot with a password, not a public Wi-Fi.

## Repository layout

```
run5_deploy/        what goes on the robot (joint program run5_crawl, models, web App)
docs/               deployment guide, FAQ, validation results, images
hardware/           the two skates: product notes and images
```

## Licence

- **Models** (the files under `run5_deploy/tasks/**/models/`): free to deploy and use on your own K1; for commercial use contact us first; all other rights reserved. See [MODEL_LICENSE.md](MODEL_LICENSE.md).
- **Program code**: [Apache-2.0](LICENSE). `run5_deploy/booster_deploy` and other parts come from Booster Robotics' [booster_deploy](https://github.com/BoosterRobotics/booster_deploy) (Apache-2.0); see [NOTICE](NOTICE).
- **Skates**: the designs and the images in `hardware/` are all rights reserved.
