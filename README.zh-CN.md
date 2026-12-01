<p align="center"><img src="docs/media/banner.gif" width="100%" alt="K1 轮滑"></p>

<p align="center">
  <a href="MODEL_LICENSE.md"><img src="https://img.shields.io/badge/models-use--only-orange" alt="models"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/code-Apache--2.0-blue" alt="code"></a>
  <a href="https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases/latest"><img src="https://img.shields.io/github/v/release/Liuxiang-hub/Strikergy-K1-Skate" alt="release"></a>
  <img src="https://img.shields.io/badge/robot-Booster%20K1-222" alt="robot">
  <img src="https://img.shields.io/badge/real%20robot-deployed-2ea44f" alt="real robot">
</p>

<p align="center"><a href="README.md">English</a> | 中文</p>

# K1 轮滑

Booster K1 人形机器人穿直排轮滑鞋的一整套程序：坐下，抬脚让人穿鞋，穿着鞋鲤鱼打挺站起来，然后背手画葫芦前进、后退，或者换成速滑。包里是装在真机上的控制程序和 5 个轮滑策略，可以免费部署使用，使用条件见[许可](#许可)。轮滑鞋有两款在售。

<p align="center"><img src="docs/media/real_robot.webp" width="88%" alt="真机"></p>
<p align="center"><sub>真机，原速循环。完整视频（带声音）：<a href="https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases/download/v2026.11.30/K1-Skate-RealRobot.mp4">K1-Skate-RealRobot.mp4</a></sub></p>

## 下载

| 文件 | 内容 |
|---|---|
| [K1-Skate-Deploy-v2026.11.30.zip](https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases/download/v2026.11.30/K1-Skate-Deploy-v2026.11.30.zip) | 部署包：控制程序 + 全部模型 + 部署说明 + 常见问题（中英文） |
| [K1-Skate-FullFlow-DeploySim.mp4](https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases/download/v2026.11.30/K1-Skate-FullFlow-DeploySim.mp4) | 部署仿真全流程，2 分 34 秒 |
| [K1-Skate-RealRobot.mp4](https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases/download/v2026.11.30/K1-Skate-RealRobot.mp4) | 真机视频，66 秒 |

所有版本见 [Releases](https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases)。

## 模型

轮滑相关的 5 个策略，和真机上装的是同一份权重：

| 动作 | 文件（`run5_deploy/tasks/k1_backflip/models/`） | 版本 |
|---|---|---|
| 坐下、抬脚配合穿鞋 | `sitdown/k1_backflip.onnx` | 2026.11.25 |
| 穿鞋后鲤鱼打挺站起 | `skate_kip/k1_skate_kip.onnx` | 2026.11.28 |
| 背手画葫芦 前进 | `skate/k1_skate.onnx` | 2026.11.28 |
| 背手画葫芦 后退 | `skate_back/k1_skate.onnx` | 2026.11.27 |
| 速滑 | `skate_track/k1_skate_track.onnx` | 2026.11.27 |

联合程序启动时必须加载一个光脚站立策略，一并附带（只能原地站立平衡，不能走跑）：

| 用途 | 文件 |
|---|---|
| 光脚站立（按 A），坐下前的起点 | `tasks/run5/models/run5_stand.onnx` |

联合程序里的其他动作（爬行、光脚起身、后空翻、倒立、抱球等）在本包里没有模型，启动时自动关闭。全部文件的 md5 在 `run5_deploy/MD5SUMS.txt`。

## 流程

<p align="center"><img src="docs/media/flow.gif" width="100%" alt="流程"></p>

1. **坐下，抬脚穿鞋**：遥控器十字键下（或 App「穿鞋 → 坐下」）坐下，再按十字键左、右（App「抬左脚」「抬右脚」），抬着的时候把鞋绑上，再按一次放下。
2. **鲤鱼打挺**：两只脚都放下后按十字键上（App「穿好起身」），躺下、收腿、甩腿蹬起，落在轮子上站住，约 4 秒。
3. **背手画葫芦前进**：摇杆控制速度和转向，最快约 1.3 m/s。
4. **后退、原地转**：往后拉自动换成后退模型，最快约 1.2 m/s。
5. **速滑**：站着时按 RB（App「速滑」），左右腿交替蹬地、摆臂，约 1.0 m/s。
6. **结束**：先扶住机器人，再按 B。

部署仿真全流程视频（2 分 34 秒）：[K1-Skate-FullFlow-DeploySim.mp4](https://github.com/Liuxiang-hub/Strikergy-K1-Skate/releases/download/v2026.11.30/K1-Skate-FullFlow-DeploySim.mp4)

## 三步上手

1. **买一双轮滑鞋**，见 [hardware](hardware/README.zh-CN.md)。
2. **装程序**：把部署包里的 `run5_deploy` 放到机器人的 `/opt/booster/Gait/custom/`，核对 md5，装成开机自启的服务，见 [部署说明](docs/DEPLOY.zh-CN.md)。
3. **开始**：遥控器按 X、A，再按十字键下坐下。也可以用手机打开 `http://<机器人 IP>:8080` 在网页上按。

遇到问题先看 [常见问题](docs/FAQ.zh-CN.md)。

## 验证

发布前在部署仿真里检查过（真机控制程序、真机关节延迟、电机转速曲线、轮子阻力 2.25 倍），结果文件在 [docs/validation](docs/validation/)：

| 检查 | 条件 | 结果 |
|---|---|---|
| 坐下 → 抬左脚 → 抬右脚 | 正常；踝阻尼减弱 | 通过，两只脚都抬到 0.30 m |
| 坐姿鲤鱼打挺 → 背手滑行 | 正常 | 约第 200 帧站起交接，之后前进、后退、转向、滑停都正常 |
| 坐姿鲤鱼打挺 → 背手滑行 | 落地时加 1.6 rad/s 前倾扰动；同时踝变弱 | 通过 |
| 背手滑行 前后来回切换 | 正常 | 通过 |
| 背手滑行 摇杆猛推到底再松开 | 轮子阻力加大 | 通过 |
| 背手滑行 各种转弯 | 踝阻尼减弱 | 通过 |
| 速滑 加速、转弯、刹停、后退 | 正常；踝阻尼减弱 | 通过，最大倾角 22° / 26° |

已知的限制写在常见问题里，主要是：前进最快约 1.3 m/s；后退时会慢慢偏航；速滑推满加速时躯干瞬时前倾到约 51°，离 55° 的安全停机线较近。

## 轮滑鞋

<p align="center"><img src="hardware/images/skates_lineup.jpg" width="100%" alt="两款轮滑鞋"></p>

| | 第一版 丐帮款 | 第二版 龙牙追风款 DragonTeeth |
|---|---|---|
| 价格 | **$55** | **$75** |
| 结构 | 打印鞋壳 + 平板侧板 + 3 个垫块 | 打印鞋托 + 外翻镂空侧板 + 整条龙骨 |
| 轮子 | 64 × 24 mm PU 直排轮 | 64 × 24 mm 发光辐条轮（红色半透明胎面 + LED 灯环 + 金色辐条） |
| 服务 | 只给配件，自行组装，不质保 | 包组装，质保半年 |
| 全部视角 | — | [查看](hardware/images/skate_v2_sheet.jpg) |

**+$20 可定制颜色。购买或定制：微信搜索 13045130126，或发邮件到 2337964079@qq.com。**

使用注意见 [hardware](hardware/README.zh-CN.md)。轮滑鞋的设计不开源。

## 安全

- 头几次上真机挂保护绳或吊架，身边留出 1.5 m 空地。
- 穿着轮滑鞋按 B 时机器人会直接软倒，先扶住它。
- 穿着轮滑鞋时回不到站立模式，站立策略是光脚的。本包也没有起身模型：机器人倒地后要人扶起来，再按 X、A。
- 鲤鱼打挺前电量 60% 以上。
- 网页 App 没有登录密码，和机器人在同一个网络里的人都能打开它操作机器人。用机器人自己的热点并设好热点密码，不要在公共 Wi-Fi 上开着。

## 仓库结构

```
run5_deploy/        装到机器人上的程序（联合程序 run5_crawl + 模型 + 网页 App）
docs/               部署说明、常见问题、验证结果、图片
hardware/           两款轮滑鞋的介绍和图片
```

## 许可

- **模型**（`run5_deploy/tasks/**/models/` 下的文件）：可以免费部署在自己的 K1 上使用，商用请先联系我们，其余权利保留。见 [MODEL_LICENSE.md](MODEL_LICENSE.md)。
- **程序代码**：[Apache-2.0](LICENSE)。`run5_deploy/booster_deploy` 等部分来自 Booster Robotics 的 [booster_deploy](https://github.com/BoosterRobotics/booster_deploy)（Apache-2.0），见 [NOTICE](NOTICE)。
- **轮滑鞋**：设计和 `hardware/` 里的图片保留所有权利。
