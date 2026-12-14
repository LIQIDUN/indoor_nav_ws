# TiltGuided 多项式 Replay

## 启动和操作

在已建立的 MAVROS 链路上启动此 launch。单独启动 Replay，现有 V0 航点控制和旧安全监督 launch 应处于关闭状态。该节点监控旧系统的控制开关、位置指令发布者和原始 MAVLink 发布者。航点程序、传感器、ESC 遥测及声学录包链路沿用各自现有配置。

```bash
source /opt/ros/noetic/setup.bash
source ~/github/indoor_nav_ws/devel/setup.bash
roslaunch indoor_nav tilt_guided_replay.launch config:=/absolute/path/to/replay.yaml
```

配置必须显式传入。`config/replay/sitl.yaml` 只用于随附的原生六旋翼 SITL 环境，内有仿真用 2 m 起飞高度和围栏。实际场地以测量得到的 EKF 原点 ENU 围栏及本场地允许的速度、加速度为准。准备实机配置时，先生成相同起点高度的轨迹，核对 MAVROS 原有链路、FCU 和发送者 ID、固定航向、场地余量、仿真参数与实机参数的差异。串口参数沿用 MAVROS 既有配置。

1. 在原生模式以遥控器方向舵或辅助开关解锁，地面保持静止并手动切入 Mode 33。
2. Replay 从原生 MAVLink HEARTBEAT 辨识数字模式进入沿并检查有效接地、解锁、EKF 及链路。有界等待用于确认起飞命令和悬停条件。
3. 确认实际位置、高度、速度和机头方向持续相容后从 t=0 开始。Replay 到点后持续发送静止终点，随后请求原生 LAND。状态以 LAND 心跳、接地和解除解锁为准。
4. RC 或飞控退出 33 会终止任务。飞手接管后的降落由飞手决定。降落后重新解锁和切入 33 才开始新的会话。Replay 在启动时若先看到 33，会等待非 33，再等待新的进入沿。

从 33 退出前已送达飞控并获接受的命令仍由飞控执行。Replay 依据最新心跳处理后续命令，RC 切换与同一时刻在途命令的先后由飞控实际收帧决定。首点条件长时间未达到而导航和 33 反馈仍可靠时，Replay 请求一次原生 LAND。活动轨迹流异常则停止发送，由飞控看门狗处理。首包前若链路丢失，固件仍执行其原生起飞或等待首包的悬停状态，按原有飞控 failsafe 或飞手接管。

## 配置、坐标和线协议

- 配置启动时预检，进入沿再加载并锁定该会话的文件和参数。`trajectory.file` 相对配置所在目录，`publish_rate` 默认示例为 50 Hz，可用 25–100 Hz。`flight.takeoff_height` 是地面起飞点以上米数，须和文件第一个 Up 值一致。起点和终点保持时间独立配置。
- 文件的固定导航轴为 `takeoff_enu`，相对于地面起飞点，东西、南北和高度分别用 East、North、Up。每段按 `duration` 秒计时，`coefficients` 是区间局部时间 t 的降幂系数。轨迹的 XYZ、速度和加速度必须 C² 连续，首末速度和加速度须为零。速度范数、加速度范数及全段坐标极值通过导数实根和区间端点检查。配置围栏给出相对 EKF 原点的**固定** ENU 盒。
- 用起飞前成对采样的 `LOCAL_POSITION_NED` 和 `GLOBAL_POSITION_INT.relative_alt` 锁定地面坐标及 Home 相对关系。若地面 NED 的 Down 为 \(d_g\)，地面相对 Home 高度为 \(h_g\)，原生起飞命令的高度为 \(h_g+h_{takeoff}\)。轨迹位置为 \(p_{g,NED} + (N,E,-U)\)。导数与机头方向只换轴。初始实际航向用于起点相容性检查，固定航向为 ENU 从东朝北的角度，不随地面机头旋转路径。
- `/mavlink/from` 提供飞控原始状态。`/mavlink/to` 通过同一个 MAVROS FCU 连接发送 MAVLink 2，OACT 消息 20000、载荷定义 104 B、CRC 230，序号和发送时间戳采用各自独立的计数。兼容 MAVLink 2 尾部零字节截短。默认飞控 ID 1，发送者 SysID 255、CompID 191，按现场已有 ID 分配核对。飞控看门狗仍按本地收包时间计时。
- `/tilt_guided_replay/status` 为低频 JSON 事件，包含任务编号、轨迹名、模式、地面原点、执行阶段、起止时间及中止原因。`/tilt_guided_replay/reference` 为 JSON 采样，包含 NED 期望位置、速度、加速度、实际位置、实际速度及误差。`time_usec` 为固件协议排序时间，`elapsed` 为当前轨迹时间。ROS 接收时间可用于现有包记录。
- 音频与惯性采集节点无需变更。需要合并记录时，将以上两个话题加入录制话题清单。使用同一 ROS master。

## 离线样例与 SITL 验证

```bash
python3 tools/generate_tilt_replay.py --generate /absolute/path/trajectories --height 0.8
python3 tools/generate_tilt_replay.py --inspect /absolute/path/trajectories/circle.yaml --plot /tmp/circle.png
```

工具提供定点悬停、1.3 m 平滑直线、一般分段、闭合路径和圆形近似五份文件。圆轨迹离线按平滑角速度的圆解析解取样，再用匹配位置、速度及加速度的五次多项式拟合各段。运行时只解析预存系数。绘图需要 Matplotlib。

```bash
python3 tools/tilt_replay_sitl.py --ardupilot ~/github/ardupilot \
  --sitl /absolute/path/arducopter --sha256 <Phase-1.1-SITL-ELF-sha256> \
  --config ~/github/indoor_nav_ws/src/indoor_nav/config/replay/sitl.yaml \
  --output /tmp/replay-line50 --port 20100 --trajectory line --rate 50 --case nominal
```

脚本以 SHA-256 固定飞控二进制，启动单独 ROS master、回环地址的 MAVROS 和原生 hexa SITL，并通过模拟 RC 装置解锁及切换模式。启动时回读 Motor Fail 关闭和原生解锁检查状态。不同试验用不同未占用的本机端口和新日志目录。
