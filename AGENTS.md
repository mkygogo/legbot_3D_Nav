# Legbot 3D Nav 开发指南

本仓库面向 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。默认仿真使用 GO2 和 `Building.sdf`。具体操作流程见 [运行指南](运行指南.md)，依赖清单见 [中文 README](README_CN.md)。

## 构建与启动

- 在 Ubuntu 22.04 宿主机上用 Jazzy 容器编译和运行。构建脚本使用 `/opt/ros/jazzy` 和系统 Python 3.12。容器里的工作区挂载路径保持为 `/workspace/legbot`，现有 colcon 产物和本地依赖可能包含这个绝对路径。
- 克隆后确认 Git LFS 模型和点云文件已下载。首次编译前，若 `src/livox_ros_driver2/package.xml` 缺失，复制同目录的 `package_ROS2.xml`。按 README 准备 `third_party/` 中的 SDK、LibTorch 和 ONNX Runtime，以及 `tools/env.sh` 所需的 diagnostic_updater 库。
- 在 Jazzy 环境中运行 `./tools/build.sh`，平地仿真可以使用 `./tools/build.sh --base-paths src --packages-ignore pct_planner`。只改 Web 端或 ROS 启动文件时通常重编 `legbot_bringup` 即可，修改机器人 Xacro 时也重编 `go2_description`。
- 在宿主机运行 `./tools/start_web_console.sh` 启动 Web 与无界面仿真。加 `--gui` 同时打开 Gazebo 和 RViz，需要从 Ubuntu 桌面终端运行。脚本默认使用本机已准备好的 `legbot-jazzy-local:gui` 镜像，可通过 `LEGBOT_IMAGE` 指定其他兼容镜像。直接在 Jazzy 环境中使用 `./tools/run_web_simulation.sh [监听地址] [端口] [--gui]`。
- 宿主机脚本为新端口默认选择局域网地址。省略 `--bind` 时会沿用同端口已有容器的地址，实际地址以脚本输出为准。用 `--bind 127.0.0.1 --port 18765` 启动独立测试。同端口切换 GUI 模式会重启仿真并重置位置。
- 用 `./tools/fastlivo2/build.sh` 构建可选的 FAST-LIVO2 Jazzy overlay。启动 Web 仿真时用 `--slam fast-livo2-livo` 启用视觉融合，或用 `--slam fast-livo2-lio` 对照。

## 导航与 Web 入口

| 入口 | 作用 |
| --- | --- |
| `src/legbot_bringup/launch/simulation.launch.py` | 启动 Gazebo、控制器和 Gazebo 到 ROS 的桥接。 |
| `src/legbot_bringup/scripts/web_console` | 提供 HTTP 接口并接入 ROS。用 `/api/state` 看状态，`/api/cloud` 看注册点云，`/api/cloud/rgb` 看着色点云，`/api/camera` 看 JPEG，`/api/goal` 发送目标。 |
| `src/legbot_bringup/web_console/` | Three.js 地图、局部地面网格、点击选点、键盘和 FPS 相机。Three.js 随仓库提供。 |
| `src/legbot_bringup/scripts/scan_waypoint_mission` | 接收 Web 和 RViz 共用的 `/scan/waypoint_input`，发给 SCAN，并跟踪轨迹与到达反馈。 |
| `src/legbot_bringup/scripts/go2_demo_sequencer` | 控制站立、切换 RL 步态以及到达后恢复站立。 |

- 两种 SLAM 后端都通过 `/fast_lio/cloud_registered` 和 `/fast_lio/odometry_base` 向 SCAN 提供点云和里程计。前置相机经 `/go2/front_camera/image` 桥接到网页图像预览。FAST-LIVO2 视觉模式也使用该图像做视觉融合，并发布 `/fast_livo2/cloud_rgb` 供网页渲染。
- ROS 导航坐标使用 `odom`。Web 三维坐标映射为 `(x, z, -y)`。网页选点发送二维目标并固定 `z=0.0`，SCAN 根据当前里程计计算规划高度。直接携带里程计的负高度可能触发 SCAN 对 `z < -0.1` 的过滤。
- 以 SCAN 的 `/scan/goal_stop_ack` 匹配目标时间戳来确认到达。HTTP 接收成功、生成轨迹、控制器已切换步态是不同阶段。快速连续选点时，保留覆盖站立插值时段的恢复步态指令，并用 ROS 时钟处理 Gazebo 的实时倍率变化。
- WASD、Q/E 和 FPS 操作只移动网页观察相机。Q 下降、E 上升，重复点击 FPS 回到机器人位置。单击地图可以发送目标，拖动地图和操作视频小窗应避免触发目标发送。

## 验证与排查

- 在独立仿真中验证短距离选点、SCAN 轨迹和到达确认。改相机时同时检查 JPEG 帧号继续增长，以及点云和导航仍然正常。改步态切换时，验证刚切回站立就发送下一目标的场景。
- 地图或机器人停滞时，先看 `/api/state` 的 `ready`、`cloud_seq`、`goal`、`mission`、位置和轨迹，再看 `log/web-simulation.*` 下的 `web.log`、`scan.log`、`waypoints.log`、`stand.log` 和 `gazebo.log`。结合日志区分目标占用、缺少有效轨迹和控制器未进入 RL。
- 改 JS 用 `node --check`，改 Python 用 `python3 -m py_compile`，改启动脚本用 `bash -n`，提交前运行 `git diff --check`。全量离线检查是 `./tools/check_offline.sh`，其中包含 PCT 原生依赖和策略检查。跳过 PCT 的构建只覆盖平地仿真和相应的验证项。
- 回归默认在仿真里运行。真实硬件使用独立的 `real.launch.py` 和现场预检流程。构建产物、本地 SDK、日志和录制数据放在仓库已有的忽略目录中。
