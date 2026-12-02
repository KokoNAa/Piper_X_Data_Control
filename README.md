# PiPER-X Data Control

Ubuntu 上的 PiPER-X 单臂和双臂数据采集平台。工作台支持按任务策略管理录制、监看固定与双腕相机、查看双臂反馈、关节点动、保存关节位姿，以及 Quest 3 透视遥操和虚拟模型调试。

当前发行环境为 **Ubuntu 22.04、ROS 2 Humble、系统 Python 3.10**。实机需要 PiPER-X、每臂一只 SocketCAN 兼容的 USB-CAN，和各自的现场工作区。Quest 3 通过支持数据传输的 USB 线和 ADB 接入。默认实机通道是本机 ROS 域 0，Quest 虚拟模型使用本机 ROS 域 87。

## 安装

1. 在 Ubuntu 启用 Universe，按 [ROS 2 Humble 安装文档](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 配置 ROS 2 APT 源。已有 Humble 的电脑可以直接继续。
2. 从普通 Ubuntu 用户的终端运行以下命令。APT 步骤需要管理员权限。当前版本约定工作区位于 `~/agx_arm_ws`，本机设备配置和工作台都从此处读取。

```bash
git clone https://github.com/KokoNAa/Piper_X_Data_Control.git ~/agx_arm_ws
cd ~/agx_arm_ws
./install.sh
./piperx open
```

安装会建立独立 Python 环境，固定版本下载 AgileX SDK 和 ROS 驱动，并编译 ROS 软件包。已有全部系统依赖的 Ubuntu 可用 `./install.sh --skip-apt`。桌面或应用菜单的入口是 **PiPER-X 数据采集工作台**。首次打开可先查看界面和任务策略。

使用源码包时，将包内文件解压到 `~/agx_arm_ws` 后运行 `./install.sh`。通过 Git 接收更新的用户请使用上面的克隆命令。

## 登记设备和查看反馈

```bash
cd ~/agx_arm_ws
./piperx devices
```

设备列表的第一部分显示 USB-CAN 序列号及当前 Linux 接口，第二部分显示 RealSense SDK 序列号。逐一插接适配器确认它固定接到哪只臂，再按下列格式登记。将示例变量替换为现场读到的序列号。

```bash
./piperx configure --right-can "$RIGHT_CAN_SERIAL" --left-can "$LEFT_CAN_SERIAL"
./piperx configure --camera fixed D435IF "$FIXED_CAMERA_SERIAL" \
  --camera left D405 "$LEFT_CAMERA_SERIAL" --camera right D405 "$RIGHT_CAMERA_SERIAL"
./piperx open
./piperx doctor
```

单右臂可省略 `--left-can`，相机按实际型号和角色登记。工作台按已登记的适配器序列号识别左右，并在两路停用时纠正互换的 Linux 接口编号。初次连接只启动反馈，确认 **双臂反馈** 中关节数据持续刷新后再进入实机验收。相机独立启动用 `./piperx cameras --roles fixed left right`，也可只指定实际接入的角色。三路预览与每个策略所要求的录制视角分别由界面和策略配置决定。

## 实机控制

初次安装生成的控制配置为未验收。先核对两臂分别响应正确的桌面选择、机械安装与夹爪、实体急停和各臂基座坐标系中的工作区。由现场操作者确认后，在 Ubuntu 上为每只需要控制的机械臂写入实际参数。

```bash
./piperx commission --arm right --workspace-mm \
  "$XMIN" "$YMIN" "$ZMIN" "$XMAX" "$YMAX" "$ZMAX" \
  --tool-id "$TOOL_CONFIGURATION" --note "$ON_SITE_VERIFICATION" --quest
```

上例使用现场毫米坐标。左臂使用 `--arm left` 和左臂自己的工作区，`--quest` 表示同时启用该臂的 Quest 接入。关闭旧工作台后再次打开，使界面加载新配置。在 **机械臂控制** 页选对左右臂，先按现场流程 **切回 CAN 并保持当前位置**，再用低速小幅点动验证。保存位姿与返回也在该页。启用控制需要本地操作和有效反馈。

## Quest 3 测试

在 Quest 开启开发者模式，用数据线连接 Ubuntu，并在头显授权 USB 调试。在 Ubuntu 运行 `adb devices` 应显示 `device`。

- **虚拟机械臂**。从 Ubuntu 桌面终端执行 `./piperx quest-sim`。打开头显页面后选择虚拟模型调试或真实环境透视，观察 Ubuntu 上的 RViz。结束用 `./piperx stop-sim`。
- **实机**。先结束仿真。完成本机设备登记和选中机械臂的实机验收后，在工作台 **通用采集** 顶部选择双臂或右臂，点击 **开启 Quest 遥操**。在头显点 **进入真实环境透视**，松开握键并用左 X 校准，再按住同侧握键接管该臂。松开握键保持。双臂模式需要两只已验收且启用 Quest 的机械臂。
- **录制**。在头显用右 A 选择任务，右 B 开始或保存，左 Y 推进阶段。工作台按所选策略显示录制。右臂录制可对齐起点后按住右握键回放。随包提供 FastWAM 双臂毛巾对折任务配置及 RC3 正式计划。
- **高跟随模式**。右臂单臂与双臂使用 [StairVLA 的手柄映射、PiPER-X 运动学和 IK](right_j1_handover/stairvla_backend/NOTICE.md)，以目标 30 Hz 请求 100% 固件高跟随。左右手柄分别以各自对应的机械臂方向校准，同侧握键接管，松手按实测姿态保持。触发关节限位时，该臂暂停发令，头显会显示原因。松开握键，恢复到限位内并确认 CAN 保持后，重新握键继续。

## 更新发行版

```bash
cd ~/agx_arm_ws
./piperx update --check
./piperx update --apply
```

更新从本仓库的 `main` 获取并以 fast-forward 合入，然后在独立目录构建。成功后切换软件版本。配置和录制保存在本机，安装及更新均保留已有配置。应用更新前，退出遥操、结束录制并关闭工作台与设备进程。若终端打印占用设备的 PID，请在安全停稳后关闭对应进程，再执行更新。发行版本见 `VERSION`，Apt 依赖变化时可再次运行 `./install.sh`。

机器配置位于 `rc3_capture_config/`、`robot_control_config/`、`pea_capture_config/`。通用录制位于 `quest_collection/episodes/`，其他录制和保存位姿位于用户主目录下各自的项目数据目录。本机目录适合独立备份。

## 反馈掉线

结束录制和遥操，确认机械臂停稳。检查掉线侧的电源与 USB-CAN，然后重新打开工作台。若提示 CAN 已有控制驱动，用 `pgrep -af '[o]perator_panel\.py --integrated driver'` 核对两侧进程，结束掉线侧的旧驱动后再打开。带 `--arm left` 的是左臂进程。通过 `./piperx doctor` 和工作台确认关节回读已恢复。

## 上游

平台组件见 [MIT 许可证](LICENSE)。安装时独立获取 [agx_arm_ros](https://github.com/agilexrobotics/agx_arm_ros) 和 [pyAgxArm](https://github.com/agilexrobotics/pyAgxArm)，分别沿用上游许可证。双臂毛巾对折配置参考 [Fast-WAM 的叠毛巾任务](https://arxiv.org/abs/2603.16666)，采用本项目的一次对折采集协议。
