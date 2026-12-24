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
3. 起飞保持原航向。实际位置、高度和速度满足原有悬停条件后，保持轨迹首点，按最短方向渐变航向。实际航向误差、偏航角速度和悬停条件连续达标后，从 t=0 执行轨迹。Replay 到点后持续发送静止终点，随后请求原生 LAND。完成由 LAND 心跳、接地和解除解锁确认。
4. RC 或飞控退出 33 会终止任务。飞手接管后的降落由飞手决定。降落后重新解锁和切入 33 才开始新的会话。Replay 在启动时若先看到 33，会等待非 33，再等待新的进入沿。

从 33 退出前已送达飞控并获接受的命令仍由飞控执行。Replay 依据最新心跳处理后续命令，RC 切换与同一时刻在途命令的先后由飞控实际收帧决定。首点或航向稳定超时，且仍确认 Mode 33、离地、指令独占和导航健康时，Replay 标记异常并请求一次原生 LAND。已经发送过首点参考时，在确认 LAND 接管前继续发送静止参考。活动参考流异常则停止发送，由飞控看门狗处理。首包前若链路丢失，固件仍执行其原生起飞或等待首包的悬停状态，按原有飞控 failsafe 或飞手接管。

## 配置、坐标和线协议

- 配置启动时预检，进入沿再加载并锁定该会话的文件和参数。`trajectory.file` 相对配置所在目录，`publish_rate` 默认示例为 50 Hz，可用 25–100 Hz。`flight.takeoff_height` 是地面起飞点以上米数，须和文件第一个 Up 值一致。起点和终点保持时间独立配置。
- 文件的固定导航轴为 `takeoff_enu`，相对于地面起飞点，东西、南北和高度分别用 East、North、Up。每段按 `duration` 秒计时，`coefficients` 是区间局部时间 t 的降幂系数。轨迹的 XYZ、速度和加速度必须 C² 连续，首末速度和加速度须为零。速度范数、加速度范数及全段坐标极值通过导数实根和区间端点检查。配置围栏给出相对 EKF 原点的**固定** ENU 盒。
- 用起飞前成对采样的 `LOCAL_POSITION_NED` 和 `GLOBAL_POSITION_INT.relative_alt` 锁定地面坐标及 Home 相对关系。若地面 NED 的 Down 为 \(d_g\)，地面相对 Home 高度为 \(h_g\)，原生起飞命令的高度为 \(h_g+h_{takeoff}\)。轨迹位置为 \(p_{g,NED} + (N,E,-U)\)。导数与机头方向只换轴。现有 `heading.yaw_deg` 定义整条轨迹的绝对航向（ENU 从东朝北），位置多项式文件不含航向。预对齐以新鲜的实际航向初始化并沿上一帧参考推进，坐标轴不随航向旋转。
- `/mavlink/from` 提供飞控原始状态。`/mavlink/to` 通过同一个 MAVROS FCU 连接发送 MAVLink 2，OACT 消息 20000、载荷定义 104 B、CRC 230，序号和发送时间戳采用各自独立的计数。兼容 MAVLink 2 尾部零字节截短。默认飞控 ID 1，发送者 SysID 255、CompID 191，按现场已有 ID 分配核对。飞控看门狗仍按本地收包时间计时。
- `/tilt_guided_replay/status` 在阶段切换时立即发布，平时约每秒刷新一次。JSON 保留任务编号、轨迹名、模式、地面原点、阶段、起止时间和终止原因。`/tilt_guided_replay/reference` 同步记录阶段、NED 位置和速度、期望加速度及位置误差，新增 NED 期望航向、实际航向和实际欧拉偏航速率（rad、rad/s）。`stamp_ros_ns` 是节点发送时的 ROS 时间（纳秒），可与同一时钟下的传感器记录对齐。`t_monotonic` 或 `monotonic` 是本机单调秒，`time_usec` 用于 OACT 参考排序，`elapsed` 为正式轨迹时间，预对齐阶段为 0。
- 音频与惯性采集节点无需变更。需要合并记录时，将以上两个话题加入录制话题清单。使用同一 ROS master。

## AM Full3D Phase II 轨迹

`trajectory.file` 可指向 AM 的 `am.phase2.playback.v1` JSON 或五方法实验的
`*.raw.json`（HB、B0、DS-10、DS-50、DS-100）。以现有 Replay YAML 为配置入口，
将文件路径换为所需 JSON，并在 `limits` 下填写与目标 QuadTilt 配置一致的
`tilt_max_deg`、`tilt_rate_deg_s` 和 `tilt_accel_deg_s2`。原有场地围栏、速度、
加速度、首点及跟踪检查仍适用。轨迹的固定航向由 JSON 的 `yaw_rad` 给出，
`heading` 中的对齐和平稳时间参数继续生效。

加载后将原始首点平移至起飞点正上方的 `flight.takeoff_height`。整条位置曲线
使用同一偏移，保留原有航向、倾转曲线和各段物理时长。正式重放阶段发送 AM
Full3D 的 NED 机头方向及其一、二阶导数。终点保持期间固定机头方向，保持终端
倾转参考，经过 `end_hold_time` 后请求原生 LAND。符合条件的 QuadTilt LAND 由
固件处理回正等待。参考日志增加计划倾转角、角速度、角加速度及 NED 机头方向
和导数，实际倾转需从飞控和机构观测获取。

HB 的原场景证书和当前场地的执行条件分别核对。导入器检查轨迹和 Replay
配置的运动约束，五方法 raw 的通用验收状态用于检查记录是否可读作候选参考，
DS 与 B0 的原始认证结论见实验报告。AM 输入描述飞行参考与旋翼倾转。

## 航向预对齐参数

| YAML 键 | 单位 | 缺省值 |
| --- | --- | ---: |
| `heading.align_rate_deg_s` | °/s | 5 |
| `limits.heading_error_deg` | ° | 3 |
| `heading.settle_rate_deg_s` | °/s | 3 |
| `heading.settle_time` | s | 5 |
| `heading.align_timeout` | s | 60 |

旧配置可直接读取。已显式配置的 `limits.heading_error_deg` 延用原值，用于对齐后的实际误差判定。对齐或稳定阶段不会推进轨迹时钟。发送端用单调时钟按实际发送间隔推进参考，单步按最多 50 ms 计算，参考流超过原有 200 ms 上限时终止。飞控利用 OACT `head` 生成姿态目标，`head_rate` 和 `head_acc` 沿用零值。航向参考限速设置的是期望值的变化速度。

## 飞行阶段

| phase_id | phase_name | 解释 |
| ---: | --- | --- |
| 0 | IDLE | 等待任务 |
| 10 | ARMED_WAIT | 已确认解锁且接地 |
| 20 | TAKEOFF | 自动起飞至满足首点位置、高度和速度条件 |
| 30 | HOVER_SETTLE | 起飞后悬停稳定 |
| 40 | HEADING_ALIGN | 航向参考渐变 |
| 50 | HEADING_SETTLE | 定向悬停并检查实际稳定性 |
| 60 | REPLAY | 正式轨迹执行，含定点悬停轨迹 |
| 70 | END_HOLD | 终点保持 |
| 80 | LANDING | 正常的自动降落流程 |
| 90 | COMPLETED | 正常接地并解除解锁 |
| 100 | MANUAL_OVERRIDE | 健康、解锁状态下退出到可识别的飞手控制模式 |
| 110 | ABORTED | 任务异常终止，含异常后的安全降落 |

两条日志同源生成 `phase_id`、`phase_name` 和 `trajectory_active`，仅 60 为 `true`。STATUS 中的传统 `stage` 字段保留，人工接管仍同时给出传统 `ABORT`。HEARTBEAT 只提供模式与健康状态，健康且解锁的 Stabilize/Loiter 交接标记为 `MANUAL_OVERRIDE`，BRAKE、其他无法归因的外部模式切换和飞控故障标记为 `ABORTED`。初始航向与目标相差至多一个标称发送步长时可跳过 `HEADING_ALIGN`。终止阶段持续记录，观察到新一轮地面解锁才进入新的任务等待。阶段字段只供观测和分析。

## 离线样例与 SITL 验证

```bash
python3 tools/generate_tilt_replay.py --generate /absolute/path/trajectories --height 0.8
python3 tools/generate_tilt_replay.py --inspect /absolute/path/trajectories/circle.yaml --plot /tmp/circle.png
```

工具提供定点悬停、1.3 m 平滑直线、一般分段、闭合路径和圆形近似五份文件。圆轨迹离线按平滑角速度的圆解析解取样，再用匹配位置、速度及加速度的五次多项式拟合各段。运行时只解析预存系数。绘图需要 Matplotlib。

```bash
python3 tools/tilt_replay_sitl.py --ardupilot ~/github/ardupilot \
  --sitl /absolute/path/arducopter --sha256 <Phase-3.1-A-SITL-ELF-sha256> \
  --config ~/github/indoor_nav_ws/src/indoor_nav/config/replay/sitl.yaml \
  --output /tmp/replay-line50 --port 20100 --trajectory line --rate 50 --case nominal
```

脚本以 SHA-256 固定飞控二进制，启动单独 ROS master、回环地址的 MAVROS 和原生 hexa SITL，并通过模拟 RC 装置解锁及切换模式。启动时回读 Motor Fail 关闭和原生解锁检查状态。不同试验用不同未占用的本机端口和新日志目录。脚本单独录制 `flight.bag`，同一目录保留 DataFlash `logs/*.BIN`、参考和状态 JSONL 以及试验事件。用 `--yaw` 指定 ENU 目标航向，`--home-yaw` 指定仿真起始 NED 航向。

## HB 等五方法共用的机械臂作业

`config/replay/am/sitl.yaml` 读取 Indoor Nav 目录中的 HB 飞行 JSON 和已通过 AM
采样验收的 `arm_operation.json`。其他四种方法可替换飞行文件路径，共用关节
作业文件。加载时核对飞行控制点、段时长与航向的身份。保存的机械臂验收适用
原始规划终点与走廊。

飞行段按原 16.7 s 执行，机械臂保持收纳。到点后保持飞行终端参考，先等待
`end_hold_time`，再执行 1.75 s 展开、1.50 s 保持和 1.75 s 收回。发布最后一帧
收纳指令后请求原生 LAND。

`/tilt_guided_replay/arm_command` 为带时间戳的 `sensor_msgs/JointState`，记录
`joint_2`、`joint_3`、`joint_4` 的期望角，单位 rad。开启下述 Bag 入口时会一并录制该话题。
`trajectory.arm_sitl_pwm: true` 启用仿真 PWM 映射与 MAVLink 舵机指令，默认关闭。
该话题记录期望关节位置。

### 收纳中断处理

飞控心跳确认退出 Mode 33 后，Replay 停止飞行参考和原机械臂作业指令。
如果最后发布的关节角仍未收纳，继续用同一 `arm_command` 话题发布从该组角度
到收纳位的五次曲线，逐关节峰值速度上限为 15°/s。收纳只使用已发布指令，
关节反馈可独立录包。收纳完成前不会启动新的飞行会话，重新进入 Mode 33 需要
新的进模沿。正常结束时已发过收纳位，自动 LAND 继续走原流程。

### 同一份 Bag 录制飞行和机械臂数据

传入 `bag_prefix:=/path/to/experiment` 启动一个录包器。录包由
`/mavros/state.armed` 触发，解锁开启，上锁后通过 SIGINT 正常关闭 Bag，再
立即执行系统 sync。每次解锁生成独立的带时间戳文件。MAVROS 掉线本身不会
结束录包。关闭 launch 时也会尝试正常关闭并同步仍打开的 Bag。`arm_bag_prefix` 仍可作为同一个录制入口的旧参数名。
例如：

```bash
roslaunch indoor_nav tilt_guided_replay.launch config:=/path/to/replay.yaml bag_prefix:=/path/to/experiment
```

话题清单包含 onboard_ros_sensor 中原有的 12 个 MAVROS 话题、4 个飞行诊断话题，
以及 Replay 状态、飞行参考、机械臂指令和 `/arm_control/joint_states`，共 20 个。
如果另有机载录包器，请只启用一个负责本次实验的录包入口。

开启录包时，等 MAVROS 确认连上飞控后，按 onboard_ros_sensor 的方式通过
`/mavros/set_stream_rate` 请求全流 50 Hz。重连后重新请求。`bag_stream_rate:=0` 可跳过
这次请求，沿用已有流率。Bag 按话题实际发布事件记录，缺少发布者的话题没有
消息。机械臂反馈只用于记录。飞控自定义倾转字段仍从 BIN 飞后对齐合并。
