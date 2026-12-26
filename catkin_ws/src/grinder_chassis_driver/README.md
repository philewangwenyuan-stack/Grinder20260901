# grinder_chassis_driver

`grinder_chassis_driver` 是一个面向 `RK3588 + ROS1 Noetic` 的小车底盘驱动包，使用 `Python` 实现，通过 `RS485 / Modbus RTU` 与底盘控制器通信。

这个包的目标是提供一个能直接在板端运行的纯 Python 驱动节点，完成底盘运动控制和基础状态回读，并把底层寄存器接口整理成 ROS 话题和服务，方便上层导航、调度或调试工具接入。

## 1. 工程能力

当前版本已经实现：

- 左右轮速度控制
- 磨盘转速控制
- 磨盘开关控制
- 工作模式切换
- 磨盘升降控制
- 照明控制
- 启动安全置零
- 命令超时自动停轮
- 通信失败后的降级处理
- 基础状态发布
- `/diagnostics` 诊断信息发布
- 读取 `0x4017/0x4018` 电机实际转速并发布轮式 `nav_msgs/Odometry`
- `/cmd_vel` 到轮速的转换，以及仅有效反馈的 `/chassis/wheel_twist` 融合观测

当前版本暂未实现：

- 轮式里程计 TF 发布（轮式反馈不广播 TF，由定位系统统一发布）
- 故障清除寄存器的真实写入
- 更完整的底盘状态寄存器解析

## 2. 工程结构

### Super-LIO 轮速观测

同一次 Modbus 实际转速读取同时供给 `/odom_wheel`（RPP 原接口）和
`/chassis/wheel_twist`（`geometry_msgs/TwistWithCovarianceStamped`）。后者只在
反馈有效且换算成功时发布；有效静止仍发布零速，读取失败则不发布假零速。
前向速度保持正负号以支持倒车，角速度沿用左转为正、右转为负，frame 为
`base_link`，不提供位置、不广播 TF、不增加串口轮询。

`config/chassis_driver.yaml` 可配置 `wheel_twist_topic`、
`wheel_feedback_delay_sec`（默认 0 秒）、`wheel_twist_linear_variance` 和
`wheel_twist_angular_variance`（分别默认 0.04，单位 `(m/s)^2`、`(rad/s)^2`）
以及 `wheel_twist_cross_covariance`（默认 0）。方差须为正、联合矩阵须正定；
索引 0/35 为方差，5/30 为交叉项，其他未测速度的对角线标为 1e6。

融合观测时间为成功的实际转速读取事务中点减去估计反馈延迟；总控缓存年龄未知，
它不是伺服硬件采样时刻。请用正常定位区域的前进、倒车、转弯及磨盘开关工况
标定延迟和噪声，避免直接减小方差来“强行相信”轮速。Super-LIO 两模式默认不融合，
开启步骤和诊断见 [Super-LIO 说明](../localization/Super-LIO/UPSTREAM.md#optional-internal-wheel-fusion)。

主要文件如下：

- [scripts/chassis_driver_node.py](/home/chersxir/work/Grinder/grinder_chassis_driver/scripts/chassis_driver_node.py)
  ROS 可执行入口
- [src/grinder_chassis_driver/chassis_driver_node.py](/home/chersxir/work/Grinder/grinder_chassis_driver/src/grinder_chassis_driver/chassis_driver_node.py)
  主节点逻辑，负责 ROS 话题/服务、命令缓存、轮询、状态发布
- [src/grinder_chassis_driver/modbus_transport.py](/home/chersxir/work/Grinder/grinder_chassis_driver/src/grinder_chassis_driver/modbus_transport.py)
  纯 Python 串口与 Modbus RTU 传输层
- [src/grinder_chassis_driver/register_map.py](/home/chersxir/work/Grinder/grinder_chassis_driver/src/grinder_chassis_driver/register_map.py)
  寄存器地址、枚举值、`int16` 编解码和命令结构
- [msg/WheelSpeedCommand.msg](/home/chersxir/work/Grinder/grinder_chassis_driver/msg/WheelSpeedCommand.msg)
  左右轮速度控制消息
- [msg/WheelSpeedState.msg](/home/chersxir/work/Grinder/grinder_chassis_driver/msg/WheelSpeedState.msg)
  左右轮目标值和反馈值
- [msg/ChassisStatus.msg](/home/chersxir/work/Grinder/grinder_chassis_driver/msg/ChassisStatus.msg)
  底盘基础状态
- [srv/EnableChassis.srv](/home/chersxir/work/Grinder/grinder_chassis_driver/srv/EnableChassis.srv)
  底盘使能/停机服务
- [srv/ClearFault.srv](/home/chersxir/work/Grinder/grinder_chassis_driver/srv/ClearFault.srv)
  故障清除服务占位
- [config/chassis_driver.yaml](/home/chersxir/work/Grinder/grinder_chassis_driver/config/chassis_driver.yaml)
  默认参数配置
- [launch/chassis_driver.launch](/home/chersxir/work/Grinder/grinder_chassis_driver/launch/chassis_driver.launch)
  启动文件

## 3. 寄存器映射

当前实现按下面这组寄存器写死：

- `0x4010` 左轮速度 `LeftWheelSpeed`
- `0x4011` 右轮速度 `RightWheelSpeed`
- `0x4012` 磨盘转速 `DiscSpeed`
- `0x4013` 磨盘开关 `DiscControl`
- `0x4014` 工作模式 `WorkMode`
- `0x4015` 磨盘升降
- `0x4016` 照明控制
- `0x4017` 左电机实时速度（只读，`int16`，默认按 rpm）
- `0x4018` 右电机实时速度（只读，`int16`，默认按 rpm）
- `0x4019` 左电机故障码（只读，`int16`）
- `0x401A` 右电机故障码（只读，`int16`）

寄存器使用方式：

- `0x4010/0x4011` 保留轮速命令写入；其回显不携带可靠的运动方向，不用于实际轮速判断
- `0x4012` 按有符号 `int16` 读取；`0x4013 ~ 0x4016` 按 `uint16` 读取
- `0x4017/0x4018` 按有符号 `int16` 读取，用于轮速反馈和 `/odom_wheel`
- `0x4019/0x401A` 按有符号 `int16` 原值发布到 `/chassis/status` 的
  `left_motor_fault_code` / `right_motor_fault_code` 和 `/diagnostics` 同名字段。
  码值含义需厂家另行提供；读取失败时保留上次值，`status.connected=false`，结合
  `last_error` 和诊断 `status_age_sec` 判断数据有效性。修改消息后，部署前须在目标 Linux
  执行 `PROFILE=runtime ./build_grinder_platform.sh`，同步重建底盘和订阅该消息的调度包。

如果厂家的“读寄存器地址表”与这份假设不一致，需要同步调整 [register_map.py](/home/chersxir/work/Grinder/grinder_chassis_driver/src/grinder_chassis_driver/register_map.py) 和状态轮询逻辑。

## 4. 节点说明

节点名：

- `grinder_chassis_driver`

核心运行逻辑：

1. 节点启动后读取 ROS 参数并初始化串口
2. 启动／通信恢复时强制下发安全值；`startup_zero_output` 保留兼容但不能关闭安全同步屏障
3. 订阅 `/chassis/...` 控制话题，将命令写入对应寄存器
4. 按 `poll_rate_hz` 读取 `0x4017 ~ 0x4018` 的有符号实际电机速度；按 `status_poll_rate_hz` 合并读取 `0x4012 ~ 0x401A`（状态、轮速与故障码）
5. 轮速状态与 `/odom_wheel` 跟随轮速轮询发布，普通状态与诊断分别按配置频率发布
6. 自动导航超过 `command_timeout`（默认0.5秒）、手动轮速超过 `manual_command_timeout`（默认1秒）未收到新命令，则自动停轮；双轮零速命令绕过轮速斜坡，轮速订阅仅保留最新一条待处理消息
7. 如果通信连续失败，节点标记为掉线并尝试进入安全状态

软件急停由 `/chassis/emergency_stop=true` 触发，运动锁存独立保存到
`~/.ros/grinder_safety/chassis_emergency.json`（参数 `motion_emergency_file`），跨重启保留。
急停、关闭输出和通信故障停车绕过缓存与斜坡；轮速命令超时直接停轮并保留原磨盘策略。
单寄存器／轮速写入使整块缓存失效，通信异常或部分写失败清空全部缓存。
所有输出共用串行提交入口，旧代号不能晚于安全帧提交运动；安全同步成功前不接受新运动。

`/chassis/reset_emergency_stop`（std_srvs/Trigger）要求在线、安全写入确认和3秒内两次新的停止读数。
停止读数要求两轮实际转速及磨盘转速读值均为零；`0x4013` 磨盘开关读值不作为解除条件。
安全输出仍将磨盘开关写为关闭，并检查写入确认。
成功仅解除软件锁存，目标仍清零、task_enable仍false。新急停可中断复位。
用户应使用协调入口 `/scheduler/reset_emergency_stop`，以同时解除调度锁存并排队清灯。
`/chassis/motion_safety`（JSON String）及诊断提供 emergency_latched、safe_write_confirmed、
outputs_ready、reset_error；ACK及磨盘既有读回值不能证明实机机械停车。

### 4.1 串口与诊断日志调度

`modbus_transport.py` 在完整 RTU 事务之间优先处理待写输出，避免连续状态轮询挤占轮速写入。
`timeout`（默认 0.1 秒）为发送和响应头/数据/CRC 共用的总时限；收到部分字节不会续期。
事务异常在仍持有串口锁时关闭端口，避免失败读操作关闭另一个写事务重开的描述符。

原始收发日志使用 `raw_log.py` 的后台有界队列，串口线程不执行文件写入。
队列最多 256 条、每条最多 4096 字符，每批最多 64 条；满时丢弃最旧待写日志，
后续文件包含 `RAW_LOG_DROPPED` 标记。诊断字段 `raw_log_dropped` / `raw_log_errors`
报告丢弃/写盘失败；日志文件仍按原格式追加。队列有界不等于文件大小有界，长期留档需另配轮转。
关闭节点先停车，再关闭串口和有界等待日志线程。重连不创建额外日志线程。

`test_serial_scheduling.py`、`test_raw_log.py`、`test_modbus_transport.py` 不连接硬件，
分别验证整次事务时限、写优先、磁盘阻塞隔离及原协议编解码。
自动导航命令500ms超时，手动轮速命令1秒超时；急停锁存及安全输出提交顺序不变。超时判断与清零在运动/状态锁内原子完成，
防止先读到旧时间、等待锁期间收到新命令后仍误清零。

## 5. 话题说明

### 5.1 订阅话题

#### `/chassis/wheel_speed_cmd`

类型：`grinder_chassis_driver/WheelSpeedCommand`

字段：

- `int16 left_wheel_speed`
- `int16 right_wheel_speed`

作用：

- 直接控制左右轮速度
- 节点收到消息后会先做限幅，再分别写入 `0x4010` 和 `0x4011`
- 该话题也会刷新运动命令超时计时器

#### `/chassis/disc_speed_cmd`

类型：`std_msgs/Int16`

字段：

- `data`

作用：

- 控制磨盘转速
- 写入寄存器 `0x4012`

#### `/chassis/disc_enable_cmd`

类型：`std_msgs/Bool`

字段：

- `data`

作用：

- 控制磨盘开关
- `true` 对应 `0x0001`
- `false` 对应 `0x0000`
- 写入寄存器 `0x4013`

#### `/chassis/work_mode_cmd`

类型：`std_msgs/UInt16`

字段：

- `data`

作用：

- 控制工作模式
- 当前约定：
- `1` 表示自动模式
- `2` 表示手动模式
- 写入寄存器 `0x4014`

#### `/chassis/disc_lift_cmd`

类型：`std_msgs/UInt16`

字段：

- `data`

作用：

- 控制磨盘升降
- 当前约定：
- `1` 表示下降
- `2` 表示升起
- 写入寄存器 `0x4015`

#### `/chassis/light_cmd`

类型：`std_msgs/Bool`

字段：

- `data`

作用：

- 控制照明开关
- `true` 对应 `0x0001`
- `false` 对应 `0x0000`
- 写入寄存器 `0x4016`

### 5.2 发布话题

#### `/chassis/wheel_speed_state`

类型：`grinder_chassis_driver/WheelSpeedState`

字段：

- `std_msgs/Header header`
- `int16 target_left_wheel_speed`
- `int16 target_right_wheel_speed`
- `int16 feedback_left_wheel_speed`
- `int16 feedback_right_wheel_speed`
- `bool feedback_valid`

作用：

- 发布左右轮目标速度和轮询回读速度
- `feedback_valid=false` 表示当前通信异常或设备未连通

#### `/chassis/status`

类型：`grinder_chassis_driver/ChassisStatus`

字段：

- `std_msgs/Header header`
- `bool connected`
- `bool enabled`
- `uint16 work_mode`
- `int16 disc_speed_target`
- `int16 disc_speed_feedback`
- `bool disc_enabled`
- `uint16 disc_lift_state`
- `bool light_enabled`
- `uint32 consecutive_failures`
- `string last_error`

作用：

- 发布底盘驱动当前的综合状态
- `connected` 表示最近一次读写是否成功
- `enabled` 表示节点是否允许对外输出控制命令
- `consecutive_failures` 表示连续通信失败次数
- `last_error` 用于诊断串口打开失败、超时、CRC 错误等问题

#### `/odom_wheel`

类型：`nav_msgs/Odometry`

作用：

- `twist.twist.linear.x` 为左右轮实际速度平均得到的底盘线速度（m/s）
- `twist.twist.angular.z` 为差速模型计算得到的底盘角速度（rad/s）
- 计算过程为：电机 rpm ÷ 减速比得到轮 rpm，再按轮半径和轮距换算
- 该消息不发布 TF；`pose` 被标记为不可用，避免与 Super-LIO 的位姿/TF 来源冲突

#### `/diagnostics`

类型：`diagnostic_msgs/DiagnosticArray`

作用：

- 与 ROS 诊断体系兼容
- 当前包含：
- 串口名
- 波特率
- 从站 ID
- 连续失败次数
- 在线/离线状态

## 6. 服务说明

### `/chassis/enable`

类型：`grinder_chassis_driver/EnableChassis`

请求：

- `bool enable`

响应：

- `bool success`
- `string message`

作用：

- 使能时先清除旧目标，强制写入双轮零速、磨盘零转速和磨盘关闭指令。仅在串口应答成功且安全状态仍有效时开放输出。急停锁存期间拒绝使能。
- 禁用期间的轮速、磨盘指令和任务使能请求不缓存。重新使能后需重新下达控制指令，导航还需重新获得任务使能。
- 撤销任务使能会使旧导航回调失效，并在已提交的串口事务后强制写入双轮零速。手动接管仍走独立的轮速控制。
- `enable=false` 时进入停机状态，并主动下发安全停止

### `/chassis/clear_fault`

类型：`grinder_chassis_driver/ClearFault`

请求：

- 无字段

响应：

- `bool success`
- `string message`

作用：

- 当前只是占位服务
- 由于厂家尚未提供故障清除寄存器，所以目前固定返回失败说明

## 7. 参数说明

默认参数文件见 [chassis_driver.yaml](/home/chersxir/work/Grinder/grinder_chassis_driver/config/chassis_driver.yaml)。

主要参数如下：

- `~port`
  默认 `/dev/ttyS0`
- `~baudrate`
  默认 `115200`
- `~slave_id`
  默认 `1`
- `~timeout`
  默认 `0.1`
- `~poll_rate_hz`
  默认 `20.0`
- `~status_poll_rate_hz`
  默认 `2.0`，普通状态读取频率，不高于轮速轮询频率
- `~diagnostics_rate_hz`
  默认 `1.0`
- `~status_combined_read`
  默认 `true`；合并读返回非法地址或非法数值时自动退回分段读取
- `~command_timeout`
  默认 `0.5`，用于自动导航 `/cmd_vel`
- `~manual_command_timeout`
  默认 `1.0`，用于手动轮速；重新使能自动任务后恢复导航超时
- `~write_verify`
  默认 `false`
- `~max_retries`
  默认 `3`
- `~stop_on_timeout`
  默认 `true`
- `~startup_zero_output`
  默认 `true`
- `~left_speed_min`
  默认 `-32768`
- `~left_speed_max`
  默认 `32767`
- `~right_speed_min`
  默认 `-32768`
- `~right_speed_max`
  默认 `32767`
- `~disc_speed_min`
  默认 `-32768`
- `~disc_speed_max`
  默认 `32767`
- `~max_cmd_step_rpm`
  默认 `50`
- `~safe_stop_on_error_interval`
  默认 `1.0`
- `~wheel_odom_topic`
  默认 `/odom_wheel`
- `~wheel_odom_frame_id`
  默认 `odom`
- `~wheel_odom_child_frame_id`
  默认 `base_link`
- `~actual_motor_speed_scale`
  默认 `1.0`；如果寄存器不是直接 rpm，可用该参数换算为 rpm
- `~actual_speed_left_sign`、`~actual_speed_right_sign`
  默认 `1`；用于修正实际速度正负方向
- `~actual_speed_swap_lr`
  默认 `false`；用于修正左右反馈寄存器顺序

参数含义：

- `write_verify`
  写寄存器后是否再回读校验
- `stop_on_timeout`
  是否在控制命令超时后自动停轮
- `startup_zero_output`
  节点启动时是否先发送安全零输出
- `max_cmd_step_rpm`
  左右轮每次下发允许变化的最大步进（斜坡限制）
- `status_combined_read`
  一次读取 `0x4012 ~ 0x401A`；不支持时分别读取普通状态、故障码和实际轮速
- `safe_stop_on_error_interval`
  通信异常触发“安全全量写入”的最小时间间隔（秒），用于避免总线刷屏

### 7.1 `modbus_20260427.cpp` 算法参数对照表

下表用于对照 `third_party/modbus_20260427.cpp` 与当前 ROS 驱动中的同类参数，便于现场调参与一致性检查。

| `modbus_20260427.cpp` 常量 | ROS 参数名 | 默认值 | 作用 |
| --- | --- | --- | --- |
| `MAX_INPUT_V` | `~cmd_vel_max_input_v` | `0.083` | 线速度输入限幅（m/s） |
| `MAX_INPUT_W` | `~cmd_vel_max_input_w` | `0.1` | 角速度输入限幅（rad/s） |
| `MAX_ABS_WHEEL_RPM` | `~cmd_vel_max_abs_wheel_rpm` | `1500.0` | 左右轮目标转速绝对值限幅（rpm） |
| `MAX_CMD_STEP_RPM` | `~max_cmd_step_rpm` | `50` | 每次控制周期轮速步进上限（斜坡限制） |
| `WHEEL_BASE` | `~cmd_vel_wheel_track_m` | `0.5` | 左右轮中心距（m） |
| `WHEEL_RADIUS` | `~cmd_vel_wheel_radius_m` | `0.1` | 轮半径（m） |
| `GEAR_RATIO` | `~cmd_vel_gear_ratio` | `60.0` | 轮速换算齿比 |
| `REG_LEFT_CMD` | 固定寄存器 `0x4010` | `0x4010` | 左轮速度目标寄存器 |
| `REG_RIGHT_CMD` | 固定寄存器 `0x4011` | `0x4011` | 右轮速度目标寄存器 |

## 8. 消息与服务定义

### `WheelSpeedCommand.msg`

```text
int16 left_wheel_speed
int16 right_wheel_speed
```

### `WheelSpeedState.msg`

```text
std_msgs/Header header
int16 target_left_wheel_speed
int16 target_right_wheel_speed
int16 feedback_left_wheel_speed
int16 feedback_right_wheel_speed
bool feedback_valid
```

### `ChassisStatus.msg`

```text
std_msgs/Header header
bool connected
bool enabled
uint16 work_mode
int16 disc_speed_target
int16 disc_speed_feedback
bool disc_enabled
uint16 disc_lift_state
bool light_enabled
uint32 consecutive_failures
string last_error
```

### `EnableChassis.srv`

```text
bool enable
---
bool success
string message
```

### `ClearFault.srv`

```text
---
bool success
string message
```

## 9. 构建与运行

### 9.1 编译

如果包已经放到 catkin 工作空间的 `src/` 下：

```bash
cd /home/chersxir/work/Grinder/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

### 9.2 启动

```bash
roslaunch grinder_chassis_driver chassis_driver.launch
```

如果要临时覆盖串口：

```bash
roslaunch grinder_chassis_driver chassis_driver.launch port:=/dev/ttyS0
```

## 10. 调试示例

发送左右轮速度：

```bash
rostopic pub /chassis/wheel_speed_cmd grinder_chassis_driver/WheelSpeedCommand "{left_wheel_speed: 100, right_wheel_speed: 100}" -r 10
```

关闭底盘输出：

```bash
rosservice call /chassis/enable "enable: false"
```

打开磨盘：

```bash
rostopic pub /chassis/disc_enable_cmd std_msgs/Bool "data: true" -1
```

设置磨盘转速：

```bash
rostopic pub /chassis/disc_speed_cmd std_msgs/Int16 "data: 800" -1
```

查看状态：

```bash
rostopic echo /chassis/status
```

查看诊断：

```bash
rostopic echo /diagnostics
```

## 11. 当前限制和注意事项

- 当前状态轮询合并读取 `0x4012 ~ 0x401A`，高频实际轮速读取 `0x4017/0x4018`
- 如果实际设备的读地址和写地址不同，需要改轮询实现
- 当前节点已实现 `/cmd_vel -> 左右轮速` 转换
- 当前节点发布速度来源为真实电机反馈的 `/odom_wheel`，不发布轮式里程计 TF
- 当前节点没有实现故障清除真实功能
- 若串口不存在或权限不足，`last_error` 会直接反映在 `/chassis/status` 和 `/diagnostics`
- 该驱动当前面向单从站设备，默认 `slave_id=1`

## 12. 后续建议

建议下一步继续补：

- 串口收发十六进制日志
- 厂家故障码含义解码
- 真实底盘联调记录
- Modbus 从站模拟器，便于离线自测

## HONGTU 磨盘写入单位与故障采集

APP、SL-LinkA、调度、`/chassis/disc_speed_cmd`、命令缓存及`disc_speed_target`统一使用RPM。
最终485输出由`register_map.encode_disc_output_block`仅转换`0x4012`：
`level = round(abs(rpm)*100/disc_speed_full_scale_rpm)`，保留方向、限制0～100。
单写、整块写、无升降机型的拆块写均使用此入口，不转换左右轮或读回反馈。
默认`disc_speed_full_scale_rpm: 1500`（启动参数，经原有YAML加载）：100→7、600→40、1500→100。
这是一阶名义量程映射，并非机械转速闭环或标定结果；档位分辨率名义15 RPM，极低值会量化为0。
满量程修改后需停机重启底盘节点。HONGTU样本固件取写入低8位并限制100，因此不可再原样写600等RPM值。

当前硬件故障采集包括：串口超时/Modbus异常、连接状态、连续失败次数、实际轮速和状态读取年龄、
驱动急停锁存/安全输出同步/解除错误，以及`0x4019/0x401A`左右电机原始有符号16位故障字。
后两项已进入`/chassis/status`、诊断和设备状态协议；具体原始码含义仍由电机厂家手册解释。
读失败或过期不能当作故障字0/设备正常。

分析的2026-09 HONGTU样本内部还处理从机1的`0x3100`变频器故障字、从机2/3的`0x0025`电机故障字。
这些是主控内部从机寄存器，不能直接向板端接口读取。该样本的对外表只有`0x4010～0x4016`，
与现场扩展到4017～401A的接口不一致；不能据样本认定当前主控版本或扩展功能。
变频器故障新增采集需要主控提供明确的对外映射，再同步ROS消息、协议和APP；本次不虚构寄存器或厂家错误码。
内部原因2/4只是固件的变频器/电机停机类别，不是厂家原始故障码。
候选`0x002B`写零动作尚未确认复位语义，本次不增加远程复位。
