# 部署说明

[English](DEPLOY.md) | 中文

本文说明怎样把 `run5_deploy/` 装到 Booster K1 上，以及从坐下穿鞋到滑行的完整操作。

## 1. 准备

**机器人**

- Booster K1，22 自由度，原厂系统里自带 BoosterRos2Interface、python3、torch、onnxruntime。开发和真机部署用的是极客版，系统 1.7.1.0。
- 程序目录固定为 `/opt/booster/Gait/custom/run5_deploy`，启动脚本和服务文件里写的是这个路径。
- 电量 60% 以上再做鲤鱼打挺。

**轮滑鞋**

- 用我们的轮滑鞋（丐帮款或龙牙追风款，见 [hardware](../hardware/README.zh-CN.md)）。策略是按这两款鞋调好的，换别的鞋不保证能用。

**场地和保护**

- 平整、干净的硬地面（木地板、环氧地坪、瓷砖都行）。地毯、草地上轮子滚不动。
- 头几次上真机挂保护绳或吊架。鲤鱼打挺时机器人会先躺下再把腿甩起来，身边留出 1.5 m 空地。
- 准备好随时按 B（阻尼）。穿着轮滑鞋按 B 时机器人会直接软倒，按之前先扶住它。

**手机或电脑**

坐下、抬脚、穿好起身、轮滑、速滑既可以用遥控器按（按键见第 4 节），也可以用网页 App 按。用网页时，手机和机器人连同一个 Wi-Fi，或连机器人自己的热点，用浏览器打开 `http://<机器人 IP>:8080`。网页 App 没有登录密码，和机器人在同一个网络里的人都能打开它操作机器人。用机器人自己的热点并设好热点密码，不要在公共 Wi-Fi 上开着。

## 2. 安装

在机器人上用 `booster` 用户操作：

1. **确认没人在用机器人。** 看最近一次控制日志里最后一条模式切换：

   ```bash
   cd /opt/booster/Gait/custom/run5_deploy 2>/dev/null && \
   grep -E "Robot switched to (Custom|Damping) mode" $(ls -t logs/crawl_controller_*.log | head -1) | tail -1
   ```

   最后一条是 Custom 时先别动，等操作的人按 B 停下。

2. **停掉旧程序**（如果装过）：`systemctl --user stop run5-crawl`，然后确认 `pgrep -af scripts/deploy.py` 没有输出。

3. **旧目录改名保留**：

   ```bash
   sudo mv /opt/booster/Gait/custom/run5_deploy /opt/booster/Gait/custom/run5_deploy_old_$(date +%Y%m%d_%H%M%S)
   ```

4. **解压部署包**：把 `K1-Skate-Deploy-<版本>.zip` 里的 `run5_deploy` 放到 `/opt/booster/Gait/custom/`，然后：

   ```bash
   cd /opt/booster/Gait/custom
   sudo chown -R booster:booster run5_deploy && cd run5_deploy
   chmod +x run_run5_crawl_hw.sh run_run5_crawl_boot.sh && mkdir -p logs backups
   md5sum -c MD5SUMS.txt | grep -v ": OK$" ; echo "md5 check done"
   ```

   md5 检查只应该打印 `md5 check done`。有文件对不上时重新解压。

5. **按机器人改启动脚本** `run_run5_crawl_hw.sh` 开头的参数，见第 3 节。

6. **导入和模型加载检查**：

   ```bash
   source /opt/booster/BoosterRos2Interface/install/setup.bash
   python3 -c "import sys,glob,importlib,pkgutil,torch; sys.path.insert(0,'.'); import tasks; from booster_deploy.utils.policy_runner import create_policy_runner as r; [importlib.import_module('tasks.'+m.name) for m in pkgutil.iter_modules(tasks.__path__)]; [r(f,torch.device('cpu')) for f in glob.glob('tasks/**/*.onnx',recursive=True)]; print('ok')"
   ```

   模型文件经过加密，由程序加载时自动解密；文件被改动过会拒绝加载。

7. **开机自启**：

   ```bash
   mkdir -p ~/.config/systemd/user && cp run5-crawl.service ~/.config/systemd/user/
   systemctl --user daemon-reload && systemctl --user enable run5-crawl
   sudo loginctl enable-linger booster
   systemctl --user start run5-crawl
   ```

   服务启动后等 40 秒才拉起控制程序，之后进入待命，等遥控器按 X。日志在 `logs/crawl_controller_<时间>.log`，网页服务的日志在 `logs/k1_web.log`。

**回滚**：停服务，把新目录改名，把旧目录改回 `run5_deploy`，再启动服务。

## 3. 启动脚本里的参数

`run_run5_crawl_hw.sh` 开头分两组。

**每台机器人自己的**

| 变量 | 包里的值 | 说明 |
|---|---|---|
| `K1_SWAP_STICKS` | 0 | 0：右摇杆管前后和转向，左摇杆管横移。1：左右互换 |
| `K1_ANKLE_ROLL_ALPHA` | 0.5 | 光脚站立时踝横滚目标的低通。踝出现 14–16 Hz 抖动时改 0.3 |
| `K1_ANKLE_KD_SCALE` | 1.0 | 光脚站立时踝阻尼倍数。踝阻尼偏小的机器人用 1.5 |
| `K1_WIFI_IFACE` | wlan0 | 网页 Wi-Fi 面板用的网卡。极客版 wlan0，教育版 wlP1p1s0 |
| `K1_HOTSPOT_SSID` | 空 | 机器人自己的热点名，显示在网页 Wi-Fi 面板上 |
| `K1_SUDO_PW` | 不设 | 机器人的 sudo 密码。用于把控制进程优先级调到 −10，以及网页上切换 Wi-Fi。不设时这两件事跳过，程序照常运行 |
| `K1_BOARD_PW` | 不设 | 相机板 root 密码。设了以后，网页发现相机黑屏时可以重启相机板。轮滑不用相机 |

`K1_SUDO_PW` 只写在机器人上的这个文件里，不要提交到任何仓库。也可以给 `renice` 配免密 sudo，代替这个变量。

**轮滑相关（真机上用的值，一般不用改）**

| 变量 | 值 | 说明 |
|---|---|---|
| `K1_SKATEUP_KIP` | 1 | 「穿好起身」用鲤鱼打挺策略 |
| `K1_SITDOWN_ANKLE_KD` / `K1_SITDOWN_ANKLE_ALPHA` | 1.5 / 1.0 | 坐下时踝阻尼 ×1.5，不加低通 |
| `K1_KIP_ANKLE_KD` / `K1_KIP_ANKLE_ALPHA` | 1.5 / 0.3 | 鲤鱼打挺躺下阶段踝阻尼 ×1.5、踝横滚低通。一台真机在这一段出现过 14 Hz 踝抖 |
| `K1_SKATE_VX_MAX` | 2.0 | 摇杆推满前进对应的速度指令（m/s） |
| `K1_SKATE_FWD_CAP` | 1.5 | 前进策略最多收到的速度指令。前进模型实际能到约 1.3 m/s，再往上要它会卡住不前 |
| `K1_SKATE_VX_BACK` | 1.3 | 摇杆拉满后退对应的速度指令（m/s） |
| `K1_SKATE_WZ_MAX` | 1.2 | 转向推满对应的角速度（rad/s） |
| `K1_SKATE_ACCEL` / `K1_SKATE_DECEL` | 1.0 / 1.0 | 速度指令的加速、减速斜率（m/s²）。松杆后按这个斜率滑停，没有急停 |
| `K1_TRACK_VX_MAX` | 1.2 | 速滑摇杆推满对应的速度（m/s），真机用的值，写在启动脚本里 |
| `K1_SITDOWN_ELBOW_RELAX_KP` | 8 | 坐着手撑地时两个肘偏航关节放软，防止右肘电机过热，见 [FAQ](FAQ.zh-CN.md)。`off` 关闭 |

`K1_SKATE_*` 和 `K1_SITDOWN_ELBOW_RELAX_KP` 在包里没有写进启动脚本，用的是代码里的默认值，要改时在启动脚本里加 `export`。

## 4. 操作流程

先后顺序：开机 → 等服务启动（约 1 分钟） → 遥控器按 **X** → 按 **A** 进入光脚站立 → 打开网页 App。光脚站立时机器人只原地站稳，推摇杆不会走。

| 步骤 | 操作 | 机器人做什么 |
|---|---|---|
| 1 | 光脚，按 A 站立后松开摇杆站稳 0.5 s，按十字键下（App「穿鞋 → 坐下」） | 下蹲、坐到地上、身体后仰用两手撑地，然后等着 |
| 2 | 十字键左（App「抬左脚」） | 抬起左脚并保持。把左鞋套上、绑好扎带 |
| 3 | 再按一次十字键左 | 放下左脚 |
| 4 | 十字键右（App「抬右脚」），绑好后再按一次 | 同上，右脚 |
| 5 | 两只脚都放下后，十字键上（App「穿好起身」） | 鲤鱼打挺：躺下、收腿、甩腿蹬起、落到轮子上站住（约 4 s），站稳后自动交给背手轮滑策略原地站着 |
| 6 | 推摇杆 | 背手画葫芦滑行。前后控制速度，左右控制转向。往后拉时自动换成后退模型 |
| 7 | 松开摇杆 | 按 1 m/s² 减速，滑停 |
| 7a | 站稳后按 RB（App「轮滑 → 速滑」，可选） | 换成速滑策略：左右腿交替蹬地、摆臂。按 LB（App「轮滑」）回到背手画葫芦。两者只在站着不动时互相切换 |
| 8 | 结束：扶住机器人，按 B | 阻尼，机器人软下来。脱掉鞋，扶着它站好，按 X 再按 A 回到光脚站立 |

几点说明：

- 坐下以后不想穿鞋：本包没有光脚起身模型，L2 不起作用。按 B，把机器人扶起来站好，再按 X、A。
- 鲤鱼打挺过程中其他按键都不响应，只有 B 有效。从第 190 帧起，躯干倾斜小于 15°、角速度小于 1.5 rad/s 保持 0.1 s 就算站起，交给背手轮滑策略。第 280 帧以后躯干倾斜超过 50° 持续 0.5 s、任一关节速度超过 35 rad/s 持续 0.1 s、或者动作结束 3 s 还没站起，都会自动阻尼。
- 滑行中躯干倾斜超过 55° 持续 0.3 s 就自动阻尼。之后程序回到待命，等 X。
- 穿着轮滑鞋时没有回到光脚站立的办法，站立策略是光脚的。离开滑行只能按 B。
- 本包只带轮滑相关的模型和光脚站立模型。联合程序里的其他模式（爬行、光脚起身、后空翻、倒立、抱球等）没有模型，启动时自动关闭，日志里是 `… mode off`。网页 App 上这些功能的按钮照常显示，遥控器的 Y、L2 也还在，按了都不起作用。

**按键**

| 动作 | 遥控器 | 网页 App |
|---|---|---|
| 坐下 | 十字键下 | 穿鞋 → 坐下 |
| 抬左脚 / 放下 | 十字键左 | 抬左脚 |
| 抬右脚 / 放下 | 十字键右 | 抬右脚 |
| 穿好起身（鲤鱼打挺） | 十字键上 | 穿好起身 |
| 背手轮滑 | LB | 轮滑 → 轮滑 |
| 速滑 | RB | 轮滑 → 速滑 |
| 阻尼 | B | B |

**摇杆**（`K1_SWAP_STICKS=0`）

| 动作 | 遥控器 | 网页 App |
|---|---|---|
| 前进 / 后退 | 右摇杆上下 | 左摇杆上下 |
| 转向（背手轮滑） | 右摇杆左右 | 左摇杆左右 |
| 转向（速滑） | 左摇杆左右 | 右摇杆左右 |

部署仿真里实测（真机延迟、电机转速曲线、轮子阻力 2.25 倍）：

| 摇杆 | 速度 |
|---|---|
| 前进半杆 / 推满 | 1.0 / 1.3 m/s |
| 后退半杆 / 拉满 | 1.0 / 1.2 m/s |
| 1 m/s 前进中转向推满 | 约 0.6–0.7 rad/s |
| 原地转向推满 | 约 0.85 rad/s |
| 速滑 半杆 / 推满 | 0.9 / 1.0 m/s（推满加速时躯干瞬时前倾到约 51°，见 FAQ） |
| 速滑 推满加转向 | 约 0.5–0.6 rad/s |
| 速滑 后退拉满 | 0.5 m/s |

## 5. 发布前的检查

这一版发布前在部署仿真里（真机控制程序、真机关节延迟、电机转速曲线）检查过，结果见 [README](../README.zh-CN.md#验证) 和 [validation/](validation/)。部署仿真脚本不随包提供。

## 6. 黑匣子

启动脚本同时运行 `scripts/run5_blackbox_recorder.py`，摔倒、安全停机时保存前后几秒的关节数据到 `logs/blackbox/`。坐下、鲤鱼打挺、滑行各自也会录整段数据（`logs/kip_*.npz` 等）。真机上出问题时先看这些文件，再和部署仿真里同一段对比。
