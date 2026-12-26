# SL-LinkA 单下位机协议

## 1. 总览

SL-LinkA 当前面向单下位机模型：
- `0x01` 为 `APP`
- `0x10` 为唯一 `LOWER`
- `0x20` 已删除

协议能力分为 6 类：
- 配网
- 参数读写
- 运行数据读取
- 控制指令下发
- 任务调度
- 地图与视频服务

## 2. 帧格式

### 双端口与连接组

生成使用 protoc 25.1；`scripts/generate_proto.sh all` 将同一编译器加入 PATH，保证 nanopb 不会调用系统旧版本。
重新生成后的 C SDK 使用 `has_*` 表示 proto3 optional 字段；使用旧合成 oneof 字段的 C 调用方须同步编译适配。

同一 IP 的 8002 为数据通道，8003 为控制通道，既有帧头/CRC/业务消息 ID 保持不变。
`0x0403 ChannelSessionRequest` / `0x0404 ChannelSessionResponse` 是 SL-LinkA 消息，不是 Modbus 地址。

请求字段：`action`（OPEN/BIND/HEARTBEAT/RELEASE/RECOVER）、`role`（DATA/CONTROL）、`token`。
响应：`result/message`、`role/token`、`heartbeat_interval_ms/session_timeout_ms`、
`control_ready/emergency_stop_latched`。ACK_SEQ 对应请求 SEQ，按通道与连接代号隔离。

1. DATA OPEN：空闲设备签发随机令牌；被占用时 RESULT_BUSY 并关闭。
2. CONTROL BIND：携带同一令牌，每组最多一条 DATA 和一条 CONTROL；TCP 接入本身不获取控制权。
3. 每秒 HEARTBEAT，3 秒无有效活动清理通道；明确断开立即处理。心跳不续期遥控速度。
4. RECOVER/BIND 的有效令牌可替换同角色旧连接，不影响另一健康通道；旧连接收尾不能取消新连接。
5. RELEASE 释放整组，全部通道失效后令牌作废；原令牌不可用时重新 OPEN，禁止接管其他平板。

8003 仅接受 ControlCommand、TaskCommand(PAUSE/STOP) 及会话消息，并返回对应控制确认。
8002 承载其他数据业务及 START/RESUME；开始/继续还要求控制通道就绪。请求绑定接收时执行代号，
停止/急停使旧启动请求失效。控制断连/遥控超时清零遥控，不暂停独立自动任务；重连不重放速度。
旧客户端首个合法只读查询可建立只读占用（兼容原 NUL 心跳），不能升级为控制或执行写操作。
拒绝返回 RESULT_BUSY/RESULT_UNSUPPORTED 或对应业务失败响应，不存在单端口控制回退。

### 既有帧头

| 偏移 | 字段 | 长度 | 说明 |
|------|------|------|------|
| 0 | `STX1` | 1 | `0xFD` |
| 1 | `STX2` | 1 | `0x55` |
| 2 | `VER` | 1 | 协议版本 |
| 3 | `FLAGS` | 1 | 标志位 |
| 4 | `SEQ` | 2 | 序列号，小端 |
| 6 | `ACK_SEQ` | 2 | 确认序列号，小端 |
| 8 | `SRC_ID` | 1 | 源设备 ID |
| 9 | `DST_ID` | 1 | 目标设备 ID |
| 10 | `COMP_ID` | 1 | 组件 ID |
| 11 | `MSG_ID` | 2 | 消息 ID，小端 |
| 13 | `LEN` | 2 | Payload 长度，小端 |
| 15 | `PAYLOAD` | N | protobuf 数据 |
| 15+N | `CRC16` | 2 | CRC16-CCITT |
| 17+N | `TAIL` | 1 | `0xFE` |

## 3. 设备与组件

### 3.1 设备 ID

| ID | 名称 |
|----|------|
| `0x01` | `APP` |
| `0x10` | `LOWER` |
| `0xFF` | `BROADCAST` |

### 3.2 组件 ID

| ID | 名称 |
|----|------|
| `0x00` | `COMP_SYSTEM` |
| `0x04` | `COMP_WIFI` |
| `0x05` | `COMP_SETTINGS` |
| `0x06` | `COMP_MEDIA` |
| `0x07` | `COMP_CONTROL` |
| `0x08` | `COMP_SCHEDULER` |

## 4. 消息定义

### 4.1 配网

| MSG_ID | 名称 | 方向 | 说明 |
|--------|------|------|------|
| `0x0201` | `WifiConfig` | `APP -> LOWER` | 下发 WiFi 配网 |
| `0x0202` | `WifiStatusReport` | `LOWER -> APP` | 返回配网结果 |

```proto
message WifiConfig {
  string ssid = 1;
  string password = 2;
}

message WifiStatusReport {
  WifiResult result = 1;
  string message = 2;
}
```

### 4.2 参数读取与写入

| MSG_ID | 名称 | 方向 | 说明 |
|--------|------|------|------|
| `0x0203` | `SettingsReadRequest` | `APP -> LOWER` | 读取参数 |
| `0x0204` | `SettingsReadResponse` | `LOWER -> APP` | 返回参数 |
| `0x0205` | `SettingsWriteRequest` | `APP -> LOWER` | 写入参数 |
| `0x0206` | `SettingsWriteResponse` | `LOWER -> APP` | 返回写入结果 |

参数按两组组织：

#### 底盘相关 `ChassisSettings`

- 运行速度 `run_speed`，单位 m/s；设置为 `0` 时立即停止车辆并禁止任务及手动移动，重新设置为正值后恢复速度许可
- 磨盘转速 `disc_speed_rpm`
- 磨盘开关 `disc_enabled`
- 模式设置 `work_mode`
- 最大转弯速度比例 `max_turn_speed_ratio`，范围 `(0,1]`；例如 70% 传 `0.7`

#### 地图相关 `MapSettings`

- 小车宽度 `vehicle_width`
- 小车长度 `vehicle_length`
- 默认路径间距 `default_path_spacing`
- 转弯半径 `turn_radius`
- 重叠比例 `overlap_ratio`
- 膨胀半径 `inflation_radius`
- 扫掠线起止点留边 `endpoint_margin`
- 输出路径补点间距 `output_point_spacing`，设为 `0` 时关闭补点
- 角度对齐后的柱体外接矩形膨胀距离 `aligned_obstacle_inflation`
- 柱体识别最大边长 `aligned_obstacle_max_extent`，超过后按墙体处理
- 绕柱进入/退出角度 `obstacle_corner_angle_deg`
- 额外避让距离 `obstacle_avoidance_distance`
- 障碍区域 `obstacle_regions[]`
- 运行区域 `work_regions[]`
- 机器人 footprint 顶点 `footprint[]`，坐标在 `base_link`，当前默认矩形为 `x=[-0.60,1.00]`、`y=±0.47`
- `base_link -> base_laser_link` 外参：`base_laser_x/y/z` 单位 m，`base_laser_roll/pitch/yaw_deg` 单位 deg

#### RPP 导航相关 `RppSettings`

`SettingsReadRequest.read_rpp=true` 读取当前 RPP 参数。`SettingsWriteRequest.rpp` 写入参数；
`apply_rpp_temporarily=true` 通过 dynamic_reconfigure 立即应用，`save_rpp_default=true` 同步保存默认 YAML。
两者可以同时设置。重点参数包括：

任务启动时，调度器在底盘使能前将工艺参数 `ChassisSettings.run_speed` 下发到导航控制器，
例如工艺速度为 `0.03 m/s`、RPP 原目标速度为 `0.05 m/s`，启动时将 RPP 目标速度设为 `0.03 m/s`。
下发失败则保持底盘停止；底盘最大速度、RPP 最大速度、转弯减速及碰撞停车仍然生效。

如果只修改部分字段，使用 `rpp_field_mask`（bit N 对应 `RppSettings` 的字段号 N+1）；
传 `0` 表示发送完整参数快照。这样布尔值也能明确写入 `false`。

- 目标/最大线速度、最大角速度、线/角加速度
- 固定/速度自适应前视距离、曲率前视距离及曲率减速
- 前向碰撞预测、固定距离停车、footprint 膨胀、前/侧安全距离、确认帧数
- 障碍物代价减速、原地对正、目标距离/角度容差、是否允许倒车

footprint 若 costmap 正在运行会尝试动态更新；`base_link -> base_laser_link` 属于静态 TF，
写入后由 Super-LIO 下一次模式重载使用，响应中的 `geometry_requires_restart=true` 表示当前静态 TF/未运行的 costmap 仍需重启或重载。

区域统一使用多边形结构：

```proto
message PolygonPoint {
  float x = 1;
  float y = 2;
}

enum RegionType {
  REGION_TYPE_UNKNOWN = 0;
  REGION_TYPE_WORK = 1;
  REGION_TYPE_OBSTACLE = 2;
  REGION_TYPE_ERASE = 3;
  REGION_TYPE_CROP = 4;
}

message PolygonRegion {
  string name = 1;
  repeated PolygonPoint points = 2;
  string region_id = 3;
  uint32 priority = 4;
  bool enabled = 5;
  uint32 color_argb = 6;
  bool closed = 7;
  RegionType region_type = 8;
}
```

因此 `障碍区域1/2/3/N` 与 `运行区域1/2/3/N` 都通过数组表达，不再为每个区域单独定义消息。

`PolygonRegion` 扩展字段说明：

| 字段 | 含义 |
|------|------|
| `region_id` | 区域唯一 ID，用于更新/删除同一区域（推荐 UUID 或业务唯一字符串） |
| `priority` | 区域优先级，冲突时高优先级覆盖低优先级 |
| `enabled` | 区域是否启用；`false` 时仅保留不参与生效 |
| `color_argb` | 区域显示颜色（`0xAARRGGBB`） |
| `closed` | 多边形是否闭合；建议 `true` 才作为有效区域 |
| `region_type` | 区域类型（工作区/障碍区/擦除区/裁减区） |

### 4.3 上位机读取的数据

#### 4.3.1 运行状态

| MSG_ID | 名称 | 方向 | 说明 |
|--------|------|------|------|
| `0x0301` | `DeviceStatusReport` | `LOWER -> APP` | 自动 `1Hz` 上报运行状态 |

磨盘工艺设定为 `disc_setpoint_rpm=29`，底盘驱动缓存的目标指令为 `disc_target_rpm=30`，该值不能证明盘轴已达速。
仅有新鲜且已配置的测速来源时填写 `disc_measured_rpm=31`，普通反馈仍用 `disc_speed_rpm`。
`disc_control_mode=32` 描述调度工况，`disc_feedback_valid=33` 表示底盘反馈是否有效。
无效时忽略转速回读和底盘使能位。旧端缺字段时应根据字段存在性回退，缺失值不能当作 0 RPM。

`DeviceStatusReport` 新增 `optional localization_ready=23`、`optional localization_pause_latched=24` 与
`localization_status_reason=25`。可选字段缺省表示旧板端未知状态；APP 仅在定位暂停锁存时报警，
恢复连续合格后仍保留暂停并提示手动继续。原因码由 APP 映射为本地文案。

字段包括：
- 左轮速度 `left_wheel_speed`
- 右轮速度 `right_wheel_speed`
- 整车速度 `vehicle_speed`，来源底盘驱动 `/odom_wheel.twist.twist.linear.x`
- 磨盘设置转速 `disc_speed_rpm`
- 磨盘开关 `disc_enabled`
- 工作模式 `work_mode`
- 磨盘升降状态 `disc_lift_state`
- 照明灯 `light_enabled`
- 位置 `position`
- 底盘开关状态 `chassis_enabled`
- 地图旋转角 `alignment_yaw_deg`
- 定位质量 `localization_quality_available`、`localization_quality`（0～100）
- 避障雷达状态 `collision_imminent`，来源 `/rpp/collision_imminent`，`true` 表示导航检测到即将碰撞
- 激光雷达系统状态 `radar_system_status_available`、`radar_system_status`，来源 `/slamware_ros_sdk_server_node/system_status`

角度约定：
- `position.heading_deg`：小车在当前上报坐标系下的朝向角，`0°` 表示地图坐标 `+X`，`90°` 表示地图坐标 `+Y`，逆时针为正。
- `alignment_yaw_deg`：地图从原始 `map` 坐标系旋转到 `map_aligned` 坐标系的角度；当 `frame_id=map_aligned` 时，`position.x/y/heading_deg` 已经应用该旋转角。
- APP 若以“屏幕正上方为 0°、顺时针为正”渲染车辆图标，可使用 `screen_angle = 90 - position.heading_deg`，不要再额外叠加 `alignment_yaw_deg`。

#### 4.3.2 视像头画面

| MSG_ID | 名称 | 方向 | 说明 |
|--------|------|------|------|
| `0x0302` | `CameraFrameRequest` | `APP -> LOWER` | 请求画面快照 |
| `0x0303` | `CameraFrameChunk` | `LOWER -> APP` | 返回画面分片 |

说明：
- 当前按“快照 + 分片回传”定义
- `CameraFrameChunk.data` 为单片数据
- `chunk_index` 与 `total_chunks` 用于上位机重组完整画面

#### 4.3.3 地图

| MSG_ID | 名称 | 方向 | 说明 |
|--------|------|------|------|
| `0x0304` | `MapRequest` | `APP -> LOWER` | 请求地图快照 |
| `0x0305` | `MapChunk` | `LOWER -> APP` | 返回地图分片 |
| `0x0306` | `MapRequestResult` | `LOWER -> APP` | 地图请求结果；成功时先于分片发送 |

说明：
- 当前按“快照 + 分片回传”定义
- `MapRequest.map_id` 可选；空值或 `LIVE_MAP` 表示请求实时原始地图，非空历史地图 ID 表示读取该地图保存的离线原始栅格并分片返回
- `MapRequest.request_id` 由 APP 为每次请求生成；`MapRequestResult` 和每个 `MapChunk` 原样回传。APP 每条连接最多保持一个地图请求在途。
- 板端对每个请求先返回 `MapRequestResult`：`READY` 后发送分片；实时 `/map` 尚未到达时返回 `NOT_READY + retry_after_ms`；保存地图缺失返回 `NOT_FOUND`；构建失败返回 `ERROR`。非 `READY` 结果不发送分片。
- 每个 `READY` 响应分配新的 `snapshot_id`，其 `total_chunks/payload_size/payload_crc32` 描述同一张完整图。APP 只组合同一 `request_id + snapshot_id` 的分片，并在大小及 CRC32 校验通过后显示；超时、切图、断线时丢弃未完成组包。
- `MapChunk.map_id` 为版本或时间戳与几何计算的 32 位标识，不代表每次请求唯一；`utc_time` 也不能代替 `snapshot_id`。
- `MapRequest.snapshot` 表示请求当前地图快照；`max_chunk_size` 控制单个分片大小，默认 `4096`，有效范围 `256~4096`；`map_id` 为字符串地图 ID
- `MapRequest` 返回原始 `map` 坐标系栅格，不应用 `alignment_yaw`、APP 旋转角或二者差值；PNG 按 `preview_max_edge_cap` 等比例缩小，默认最大边为 `640px`，小图不放大
- `MapPreviewRequest` 同样基于原始 `map` 坐标生成图片，可按请求叠加区域，但不应用三个旋转角；三个角度字段仅作为元数据返回给 APP
- 支持 `OCCUPANCY_GRID / PNG / JSON` 三种编码标识
- `MapChunk` 的基本信息与 `MapPreviewResponse` 保持一致：`map_version/width/height/resolution/origin/frame_id/preview_scale_x/preview_scale_y`
- `map_version` 是区域编辑版本；`map_revision` 是已保存 PCD/PGM/YAML 资产的 SHA-256 版本。两者用途不同，初始位姿请求必须使用 `map_id + map_revision`
- `width/height` 为原始栅格尺寸；PNG 图片尺寸为 `width * preview_scale_x`、`height * preview_scale_y`（取整），原点通过 `origin.x/origin.y/origin.heading_deg` 返回

## 5. 控制指令

| MSG_ID | 名称 | 方向 | 说明 |
|--------|------|------|------|
| `0x0401` | `ControlCommand` | `APP -> LOWER` | 控制指令 |
| `0x0402` | `ControlCommandResponse` | `LOWER -> APP` | 控制结果 |

当前支持的控制项：
- 磨盘升降控制 `DiscLiftControl`
- 磨盘控制 `DiscControl`（`enabled + speed_rpm`）
- 照明控制 `LightingControl`
- 手动控制 `ManualDriveControl`
  - 兼容旧模式：`motion + speed_ratio`
  - 摇杆模式：`remote_x + remote_y + speed_ratio`
  - 可选 `max_speed_mps`：本次手动遥控的最大速度，单位 m/s；大于 `0` 时以该值为准，不受调度程序 `max_chassis_run_speed` 限制
  - 可选 `max_turn_speed_ratio`：最大转弯差速比例，范围 `(0,1]`；例如 70% 传 `0.7`
  - `max_speed_mps` 未传或传 `0` 时使用 `SettingsWriteRequest.chassis.run_speed` 保存的速度上限
  - 手动遥控最终基础速度为：本次有效速度上限 × `speed_ratio`；底盘写入时仍受 `manual_drive_max_wheel_speed` 最终安全限速
  - `max_speed_mps` 不会保存，也不影响任务使用的 `run_speed`
  - `max_turn_speed_ratio` 未传或传 `0` 时使用已保存的最大转弯速度比例
  - 坐标约定：
    - 上：`(0.00, -1.00)`
    - 下：`(0.00, 1.00)`
    - 左：`(-1.00, 0.00)`
    - 右：`(1.00, 0.00)`

摇杆控制示例：

```json
{
  "manual_drive": {
    "remote_x": 0.2,
    "remote_y": -0.8,
    "speed_ratio": 1.0,
    "max_speed_mps": 0.15,
    "max_turn_speed_ratio": 0.7
  }
}
```
- 底盘开关控制 `ChassisPowerControl`

## 5.1 调度扩展

| MSG_ID | 名称 | 方向 | 说明 |
|--------|------|------|------|
| `0x0500` | `TaskConfig` | `APP -> LOWER` | 下发任务配置 |
| `0x0501` | `TaskConfigResponse` | `LOWER -> APP` | 返回任务配置结果 |
| `0x0502` | `TaskCommand` | `APP -> LOWER` | 开始/暂停/继续/停止 |
| `0x0503` | `TaskCommandResponse` | `LOWER -> APP` | 返回任务控制结果 |
| `0x0504` | `TaskStatusReport` | `LOWER -> APP` | 周期上报任务状态 |
| `0x0505` | `PathPointPlanRequest` | `APP -> LOWER` | 请求路径规划并返回完整路径点，不生成预览图 |
| `0x0506` | `PathPointPlanResponse` | `LOWER -> APP` | 返回路径规划点位，数据过大时分片 |
| `0x0507` | `MapPreviewRequest` | `APP -> LOWER` | 请求地图缩略图 |
| `0x0508` | `MapPreviewResponse` | `LOWER -> APP` | 返回地图缩略图与编辑层 |
| `0x0509` | `MapEditCommand` | `APP -> LOWER` | 下发地图编辑 |
| `0x050A` | `MapEditResponse` | `LOWER -> APP` | 返回地图编辑结果 |
| `0x050B` | `MapEditStatusReport` | `LOWER -> APP` | 上报地图编辑应用状态 |
| `0x050C` | `VideoStreamInfoRequest` | `APP -> LOWER` | 请求视频流信息 |
| `0x050D` | `VideoStreamInfoResponse` | `LOWER -> APP` | 返回视频流信息 |
| `0x050E` | `PathPlanRequest` | `APP -> LOWER` | 请求立即路径规划 |
| `0x050F` | `PathPlanResponse` | `LOWER -> APP` | 返回路径规划摘要结果 |
| `0x0510` | `MapSyncRequest` | `APP -> LOWER` | 选择本地保存地图并启动 Super-LIO 定位（下载操作不支持） |
| `0x0511` | `MapSyncResponse` | `LOWER -> APP` | 返回地图同步结果 |
| `0x0512` | `MapModeRequest` | `APP -> LOWER` | 请求雷达切换建图/定位模式 |
| `0x0513` | `MapModeResponse` | `LOWER -> APP` | 返回模式切换结果、生命周期状态、地图身份和残留节点 |
| `0x0514` | `MapCatalogRequest` | `APP -> LOWER` | 请求本地地图列表（名称/数量） |
| `0x0515` | `MapCatalogResponse` | `LOWER -> APP` | 返回本地地图列表（含面积/预计耗时/缩略图/map_revision） |
| `0x0516` | `MapDeleteRequest` | `APP -> LOWER` | 按 map_id 删除本地地图及文件服务器对应目录 |
| `0x0517` | `MapDeleteResponse` | `LOWER -> APP` | 返回本地删除、远端删除/待重试结果；默认本地成功即 `RESULT_SUCCESS` |
| `0x0518` | `MapSaveRequest` | `APP -> LOWER` | 请求从雷达保存地图到本地 |
| `0x0519` | `MapSaveResponse` | `LOWER -> APP` | 返回保存结果、资产版本、建图停止状态和独立的定位启动状态 |
| `0x051A` | `MapMetricsRequest` | `APP -> LOWER` | 按 map_id 请求地图面积与预计耗时 |
| `0x051B` | `MapMetricsResponse` | `LOWER -> APP` | 返回 map_id/name + 工作区域面积/耗时明细 |
| `0x051C` | `TaskResultRequest` | `APP -> LOWER` | 请求上次任务执行结果（可带 map_id/task_id） |
| `0x051D` | `TaskResultResponse` | `LOWER -> APP` | 返回任务结果图与区域执行结果明细 |
| `0x051E` | `LiveMapCacheClearRequest` | `APP -> LOWER` | 请求清除 LIVE_MAP 缓存（区域缓存/原始地图缓存） |
| `0x051F` | `LiveMapCacheClearResponse` | `LOWER -> APP` | 返回清理结果 |
| `0x0520` | `RadarMapCacheClearRequest` | `APP -> LOWER` | 请求清除雷达侧地图缓存/地图数据 |
| `0x0521` | `RadarMapCacheClearResponse` | `LOWER -> APP` | 返回雷达清图指令下发结果 |
| `0x0522` | `MapImportToRadarRequest` | `APP -> LOWER` | 按 map_id 将本地保存地图导入雷达（先清雷达地图缓存，导入后进入纯定位模式） |
| `0x0523` | `MapImportToRadarResponse` | `LOWER -> APP` | 返回地图选择结果、map_revision 和生命周期状态 |
| `0x0524` | `MapAlignmentRequest` | `APP -> LOWER` | 设置独立的 APP 地图规划/显示旋转角，不覆盖雷达启动对齐角 |
| `0x0525` | `MapAlignmentResponse` | `LOWER -> APP` | 返回 APP 旋转角、雷达对齐角及二者差值 |
| `0x0526` | `RadarSystemStatusRequest` | `APP -> LOWER` | 查询 `/slamware_ros_sdk_server_node/system_status` 最新状态 |
| `0x0527` | `RadarSystemStatusResponse` | `LOWER -> APP` | 返回状态可用性、原始状态字符串和时间戳 |
| `0x0528` | `RadarMapSyncRequest` | `APP -> LOWER` | 触发 `/slamware_ros_sdk_server_node/sync_map` 地图同步 |
| `0x0529` | `RadarMapSyncResponse` | `LOWER -> APP` | 返回地图同步消息是否成功发布 |
| `0x052A` | `RadarRelocalizationRequest` | `APP -> LOWER` | 携带当前 map_id/map_revision 和初始位姿，请求 Super-LIO 重定位 |
| `0x052B` | `RadarRelocalizationResponse` | `LOWER -> APP` | 返回是否接受初始位姿及地图身份/生命周期状态 |
| `0x052C` | `RadarRelocalizationStatusRequest` | `APP -> LOWER` | 查询 Super-LIO 定位质量和生命周期状态 |
| `0x052D` | `RadarRelocalizationStatusResponse` | `LOWER -> APP` | 返回 READY 帧数、配准质量、地图身份和残留节点 |
| `0x052E` | `MapRegionPointRequest` | `APP -> LOWER` | 按地图查询区域及点位，不生成预览图 |
| `0x052F` | `MapRegionPointResponse` | `LOWER -> APP` | 返回区域多边形顶点及工作区起终点 |
| `0x0530` | `TaskExecutionHistoryRequest` | `APP -> LOWER` | 按地图、任务和开始时间范围查询任务执行记录 |
| `0x0531` | `TaskExecutionHistoryChunk` | `LOWER -> APP` | 分块返回任务执行记录及每次执行的预览图 |
| `0x0532` | `TaskTrajectoryRequest` | `APP -> LOWER` | 按执行记录查询任务过程中的位置和速度轨迹 |
| `0x0533` | `TaskTrajectoryChunk` | `LOWER -> APP` | 分块、分页返回任务轨迹点 |
| `0x0534` | `TaskExecutionDeleteRequest` | `APP -> LOWER` | 按执行 ID 删除一条任务执行记录 |
| `0x0535` | `TaskExecutionDeleteResponse` | `LOWER -> APP` | 返回任务执行记录删除结果 |
| `0x0536` | `SystemCacheClearRequest` | `APP -> LOWER` | 清除安全缓存、临时文件及历史日志，不清除 LIVE_MAP 和业务数据 |
| `0x0537` | `SystemCacheClearResponse` | `LOWER -> APP` | 返回缓存清理数量与释放空间 |

#### 5.1.1 新增协议速查（建议优先对接）

- `TaskConfig/TaskConfigResponse`：`0x0500/0x0501`
- `PathPlanRequest/PathPlanResponse`：`0x050E/0x050F`
- `MapCatalog/MapSave/MapDelete/MapMetrics`：`0x0514~0x051B`
- `TaskResultRequest/TaskResultResponse`：`0x051C/0x051D`
- `LiveMapCacheClearRequest/Response`：`0x051E/0x051F`
- `RadarMapCacheClearRequest/Response`：`0x0520/0x0521`
- `MapImportToRadarRequest/Response`：`0x0522/0x0523`
- `RadarRelocalizationRequest/Response`：`0x052A/0x052B`
- `RadarRelocalizationStatusRequest/Response`：`0x052C/0x052D`
- `MapRegionPointRequest/Response`：`0x052E/0x052F`
- `TaskExecutionHistoryRequest/Chunk`：`0x0530/0x0531`
- `TaskTrajectoryRequest/Chunk`：`0x0532/0x0533`
- `TaskExecutionDeleteRequest/Response`：`0x0534/0x0535`
- `SystemCacheClearRequest/Response`：`0x0536/0x0537`

`TaskConfig (0x0500)` 关键字段：

| 字段 | 说明 |
|------|------|
| `task_id` | 必填，任务唯一 ID，用于绑定地图、临时障碍区、路径及执行状态 |
| `map_id` | 任务绑定地图 ID（空值表示当前运行地图） |
| `selected_work_region_ids[]` | 本次执行区域 ID 列表 |
| `region_repeats[]` | 每区域重复次数（`{region_id, repeat}`，默认 `repeat=1`） |
| `obstacle_regions[]` | 当前任务绑定的临时障碍区完整列表；重新下发时整体替换，传空列表表示清空 |

`PathPlanRequest (0x050E)` 关键字段：

| 字段 | 说明 |
|------|------|
| `request_id` | 请求跟踪 ID |
| `map_id` | 目标地图 ID；空值或 `LIVE_MAP` 表示使用实时地图路径规划，非空历史地图 ID 表示使用该地图保存的离线栅格与区域状态进行路径规划 |
| `global_direction` | 规划方向 `x`/`-x`/`y`/`-y`；正负号控制首条作业线行进方向，非法或缺省默认 `x` |
| `start_pose` / `end_pose` | 可选起终点（不传由 LOWER 自动选取） |

`task_id` 为空时，LOWER 仅使用当前地图的工作区和公共区域信息规划，不继承上一个
任务的工作区选择、重复次数、起终点或临时障碍区。`task_id` 非空时，按已下发的
`TaskConfig` 任务信息进行规划。

`TaskConfig.obstacle_regions` 仅表示该任务绑定的临时障碍区，不会写入地图公共 overlay，也不会影响
其他任务。处理 `PathPlanRequest` 时，LOWER 按 `map_id + task_id` 读取这些临时障碍区，在地图公共
障碍区基础上追加后参与路径规划。路径规划预览图使用相同的合并结果；普通地图预览不显示任务临时
障碍区。

任务配置示例：

```json
{
  "taskId": "task_001",
  "mapId": "map_001",
  "selectedWorkRegionIds": ["work_001"],
  "obstacleRegions": [
    {
      "regionId": "task_obstacle_001",
      "name": "临时堆料区",
      "points": [
        {"x": 1.0, "y": 1.0},
        {"x": 2.0, "y": 1.0},
        {"x": 2.0, "y": 2.0},
        {"x": 1.0, "y": 2.0}
      ]
    }
  ]
}
```

`TaskTrajectoryRequest (0x0532)` 用于读取某一次任务执行期间以固定 `1Hz` 保存的运行轨迹。
无论车辆静止还是移动都会记录，不根据速度判断是否跳过采样。单次任务最长按 `4` 小时
保存，最多约 `14400` 个轨迹点。
每次执行的轨迹独立保存为：

```text
temp/grinder_scheduler_state/task_executions/<execution_id>/trajectory.pbstream
```

文件中每个点采用“`2` 字节小端长度 + `TaskTrajectoryPoint` Protobuf”格式连续存储，
不使用 JSON 文本。

请求示例：

```json
{
  "execution_id": "task_001_1780000000123",
  "task_id": "",
  "start_time": 0,
  "end_time": 0,
  "start_index": 0,
  "max_points": 3600,
  "sample_step": 1,
  "max_chunk_size": 2048
}
```

| 字段 | 说明 |
|------|------|
| `execution_id` | 推荐填写，精确指定某一次任务执行 |
| `task_id` | `execution_id` 为空时，可按任务 ID 选择其最新一次执行；两者都空时选择全局最新执行 |
| `start_time` / `end_time` | 可选，epoch 秒闭区间；`0` 表示不限制 |
| `start_index` | 分页起点，从 `0` 开始 |
| `max_points` | 本次最多返回点数，默认 `3600`（约 1 小时），当前上限 `14400`（4 小时） |
| `sample_step` | 降采样步长；`1` 返回每个采样点，`5` 表示每 5 个点取 1 个 |
| `max_chunk_size` | 每个分块的目标数据字节数，默认 `2048`，有效范围 `256~4096` |

返回消息为 `TaskTrajectoryChunk (0x0533)`。每个分块直接携带 `points`，APP 按
`chunk_index` 顺序遍历各分块即可，不需要拼接或解析 JSON：

```json
{
  "result": "RESULT_SUCCESS",
  "message": "task_trajectory_ready",
  "executionId": "task_001_1780000000123",
  "chunkIndex": 0,
  "totalChunks": 48,
  "totalPointCount": 7200,
  "returnedPointCount": 3600,
  "startIndex": 0,
  "nextIndex": 3600,
  "hasMore": true,
  "startedAtMs": "1780000000123",
  "taskId": "task_001",
  "mapId": "map_001",
  "sampleStep": 1,
  "mapAvailable": true,
  "mapMessage": "ok_saved_raw_map",
  "mapVersion": 12,
  "mapSourceWidth": 643,
  "mapSourceHeight": 464,
  "mapResolution": 0.05,
  "mapOrigin": {"x": -21.45, "y": -14.1, "headingDeg": 0},
  "mapFrameId": "map",
  "mapImageFormat": "jpg",
  "mapImageWidth": 640,
  "mapImageHeight": 462,
  "mapPreviewScaleX": 0.995334,
  "mapPreviewScaleY": 0.99569,
  "mapImageData": "<bytes，仅地图图片分块携带>",
  "mapImageChunkIndex": 0,
  "mapImageTotalChunks": 9,
  "alignmentYawDeg": 91.8732,
  "appRotationDeg": 0,
  "rotationAlignmentDeltaDeg": -91.8732,
  "points": [
    {
      "index": 0,
      "offsetMs": 0,
      "xMm": 1250,
      "yMm": 3680,
      "headingMdeg": 92500,
      "linearSpeedMmps": 150,
      "angularSpeedMradps": 20,
      "discSpeedRpm": 1200,
      "speedAvailable": true,
      "discEnabled": true,
      "taskState": "TASK_STATE_RUNNING"
    }
  ]
}
```

缩放还原公式如下：

```text
timestamp_ms        = started_at_ms + offset_ms
x_m                 = x_mm / 1000.0
y_m                 = y_mm / 1000.0
heading_deg         = heading_mdeg / 1000.0
linear_speed_mps    = linear_speed_mmps / 1000.0
angular_speed_radps = angular_speed_mradps / 1000.0
```

`speed_available` 表示底盘速度反馈是否新鲜；线速度和角速度来自底盘驱动发布的
`/odom_wheel`，不是导航目标速度。`disc_speed_rpm` 为当前设置的研磨转速，
`disc_enabled` 为底盘反馈的磨盘启停状态。若 `has_more=true`，下一次请求将
`start_index` 设置为本次返回的 `next_index`。

任务开始创建执行记录时，会立即把当时 `map_id` 对应的原始地图和基础信息保存到：

```text
temp/grinder_scheduler_state/task_executions/<execution_id>/raw_map.jpg
temp/grinder_scheduler_state/task_executions/<execution_id>/raw_map_metadata.json
```

保存地图直接读取 `raw_grid`，实时地图直接读取雷达原始 OccupancyGrid；不会使用组合覆盖
栅格，也不绘制车辆、区域、点位和路径。轨迹查询只读取本次执行开始时保存的文件，
不会根据查询时的当前地图实时生成。地图基础信息在每个响应分块中重复携带；
图片字节只出现在地图图片分块中。APP 按 `map_image_chunk_index` 顺序拼接
所有非空的 `map_image_data`，共 `map_image_total_chunks` 块。轨迹点分块和地图图片分块
共用外层 `chunk_index/total_chunks`，一个外层分块只承载轨迹点或地图图片，避免单包超限。
若任务开始时地图快照保存失败，或者查询旧任务没有快照，`map_available=false` 且
`map_message` 给出原因，已保存的轨迹点仍正常返回。

删除部分障碍区时，重新下发 `TaskConfig` 并只保留仍需使用的 `obstacleRegions`。清空当前任务全部
临时障碍区时传空列表：

```json
{
  "taskId": "task_001",
  "mapId": "map_001",
  "selectedWorkRegionIds": ["work_001"],
  "obstacleRegions": []
}
```

任务临时障碍区配置持久化到：

```text
temp/grinder_scheduler_state/task_obstacle_regions.json
```

`TaskResultRequest (0x051C)` 关键字段：

| 字段 | 说明 |
|------|------|
| `map_id` | 查询目标地图 ID（可空；不传时可根据 `task_id` 从任务绑定中反查对应地图） |
| `task_id` | 查询目标任务 ID（可空；仅传 `task_id` 时按任务绑定的 `map_id` 查询；两者都空时返回最近任务结果） |
| `max_execution_records` | 最多返回的执行历史数，默认 `100`，最大 `500` |

`TaskResultResponse (0x051D)` 关键字段：

| 字段 | 说明 |
|------|------|
| `map_id` / `task_id` | 返回结果对应地图与任务 |
| `final_state` / `all_completed` / `stop_reason` | 任务结束状态 |
| `execution_id` / `started_at` / `finished_at` | 最新一次执行的唯一 ID、开始时间和结束时间（epoch 秒） |
| `planned_area_m2` / `executed_area_m2` | 最新一次执行的计划面积和已执行面积（平方米） |
| `execution_progress` | 最新一次执行进度，范围 `0~1` |
| `image_data` / `image_format` / `image_width` / `image_height` | 任务结果图（二进制） |
| `selected_work_region_ids[]` | 本次任务实际执行区域 |
| `region_results[]` | 每区域目标遍数、执行遍数、是否完成、未完成原因 |
| `execution_records[]` | 符合 `map_id/task_id` 过滤条件的多次执行历史，按开始时间倒序 |

为避免超过 SLINK 单帧约 `65000` 字节的安全上限，每条 `execution_records[]` 不携带结果图，
响应顶层只返回最新一次结果图。默认最多返回最近 `100` 条历史，请求最大 `500`
条；序列化后仍超限时，LOWER 会先从最旧记录开始裁剪并在 `message` 追加
`execution_records_truncated_oversize`。若仅结果图已导致超限，则省略图片并追加
`result_image_omitted_oversize`。

```json
{
  "map_id": "map_001",
  "task_id": "task_001",
  "max_execution_records": 100
}
```

`execution_records[]` 元素示例：

```json
{
  "execution_id": "task_001_1780000000123",
  "map_id": "map_001",
  "task_id": "task_001",
  "final_state": "TASK_STATE_COMPLETED",
  "stop_reason": "completed",
  "started_at": 1780000000,
  "finished_at": 1780000463,
  "planned_area_m2": 75.0,
  "executed_area_m2": 75.0,
  "progress": 1.0,
  "path_version": 6,
  "all_completed": true
}
```

说明：如果指定 `map_id` 但该地图尚无任务执行结果，LOWER 会返回 `RESULT_SUCCESS`，`message` 为 `fallback_to_map_thumbnail: ...`，并在 `image_data` 中返回该 `map_id` 对应的地图缩略图；此时 `all_completed=false`、`stop_reason=no_task_result`、`region_results[]` 为空。

`TaskExecutionHistoryRequest (0x0530)` 用于查询多次任务执行记录，并通过多个
`TaskExecutionHistoryChunk (0x0531)` 返回，避免任务数量增加后超过单帧长度限制。

```json
{
  "map_id": "map_001",
  "task_id": "task_001",
  "start_time": 1780000000,
  "end_time": 1780086400,
  "max_chunk_size": 2048
}
```

| 字段 | 说明 |
|------|------|
| `map_id` | 可选；空值表示不按地图过滤 |
| `task_id` | 可选；空值表示不按任务过滤 |
| `start_time` | 可选，epoch 秒；筛选 `started_at >= start_time`，`0` 表示不限制开始时间 |
| `end_time` | 可选，epoch 秒；筛选 `started_at <= end_time`，`0` 表示不限制结束时间 |
| `max_chunk_size` | 每块 `data` 的目标字节数，默认 `2048`，有效范围 `256~4096` |

不填写时间范围时返回全部符合 `map_id/task_id` 条件的历史记录；四个过滤字段都不填时返回全部任务记录：

```json
{
  "map_id": "",
  "task_id": "",
  "start_time": 0,
  "end_time": 0,
  "max_chunk_size": 2048
}
```

每个返回块包含：

```json
{
  "result": "RESULT_SUCCESS",
  "message": "task_execution_history_ready",
  "chunk_index": 0,
  "total_chunks": 3,
  "total_record_count": 125,
  "data": "<完整 JSON 的部分 UTF-8 字节>",
  "start_time": 1780000000,
  "end_time": 1780086400
}
```

APP 必须按 `chunk_index` 从小到大排列全部返回块，直接拼接每块的 `data` 字节，再按
UTF-8 解析完整 JSON。完整 JSON 中的 `records[]` 按 `started_at` 从新到旧排列。每条
记录除 `TaskResultResponse.execution_records[]` 的执行信息外，还包含该次执行独立保存的
`image_format`、`image_width`、`image_height` 和 `image_base64`。图片数据较大时会自然拆成
更多 `TaskExecutionHistoryChunk`，不会按记录数量或单张图片大小截断；若
`start_time > end_time`，返回 `RESULT_INVALID_PARAM`。

完整历史JSON根对象可附带独立的设备计时对象（2026-10-26起）：

```json
{
  "work_time_statistics": {
    "schema_version": 1,
    "available": true,
    "total_work_seconds": 3175,
    "today_work_seconds": 0,
    "day": "2026-10-26",
    "incomplete_record_count": 2,
    "message": ""
  }
}
```

它与同级 `records[]` 分开：计数由板端独立持久化，删除历史不减、不清零，查询过滤条件也不改变它。
`day` 是板端本地日期，今日时间按本地午夜切分，单位均为秒，口径为任务经过时长（含暂停）。
首次迁移仅覆盖仍保留的有效已结束记录；`incomplete_record_count>0` 表示历史/掉电尾段缺失，
秒数应显示为已确认的下界，不能通过删除历史消除该标记。`available=false` 表示计数存储异常，
客户端显示读取异常而非0。缺少整个对象表示旧板端，新APP不应把历史求和冒充独立累计时间。
此扩展仍通过原有 `TaskExecutionHistoryChunk.data` 拼接，无protobuf二进制布局变更；旧客户端可忽略它。

```json
{
  "execution_id": "task_001_1780000000123",
  "map_id": "map_001",
  "task_id": "task_001",
  "final_state": "COMPLETED",
  "stop_reason": "completed",
  "started_at": 1780000000,
  "finished_at": 1780000463,
  "planned_area_m2": 75.0,
  "executed_area_m2": 75.0,
  "progress": 1.0,
  "path_version": 6,
  "all_completed": true,
  "image_format": "jpg",
  "image_width": 640,
  "image_height": 480,
  "image_base64": "\/9j\/4AAQSk..."
}
```

`TaskExecutionDeleteRequest (0x0534)` 使用历史查询返回的 `execution_id` 精确删除某一次
任务执行记录。同一个 `task_id` 的其他执行记录不受影响。

```json
{
  "execution_id": "task_001_1780000000123"
}
```

返回 `TaskExecutionDeleteResponse (0x0535)`：

```json
{
  "result": "RESULT_SUCCESS",
  "message": "task_execution_deleted",
  "execution_id": "task_001_1780000000123",
  "task_id": "task_001",
  "map_id": "map_001",
  "deleted": true,
  "execution_files_deleted": true
}
```

删除成功后，LOWER 同时删除任务注册表中的该条记录，以及
`temp/grinder_scheduler_state/task_executions/<execution_id>/` 下的轨迹、预览图和原始地图
快照。正在执行的记录返回 `RESULT_BUSY`；`execution_id` 为空返回
`RESULT_INVALID_PARAM`；记录不存在返回 `RESULT_FAILED`。

`SystemCacheClearRequest (0x0536)` 支持选择清理范围：

```json
{
  "clear_memory_cache": true,
  "clear_temporary_files": true,
  "clear_logs": false
}
```

| 字段 | 说明 |
|------|------|
| `clear_memory_cache` | 清除地图预览、路径预览、规划请求结果和实时地图旋转结果的内存缓存 |
| `clear_temporary_files` | 清除路径调试、SL-Link 调试、临时预览图和超过 60 秒的遗留 `*.tmp` |
| `clear_logs` | 清除 `catkin_ws/logs/` 与 `~/.ros/log/` 日志；当前运行日志清空内容但保留文件 |

三个字段可以任意组合；如果全部为 `false`，返回 `RESULT_INVALID_PARAM` 且不执行清理。无论如何选择，该接口都不会清除 `temp/live_map/`、雷达地图或业务数据。

清理只针对可重新生成的数据，不修改当前任务状态、当前执行路径、地图、区域、任务轨迹、参数和设备控制状态，因此任务运行中调用也不会中断业务流程。

具体安全清理范围如下：

- 清除地图预览、路径预览、规划请求结果和实时地图旋转结果的内存缓存；
- 清除 `temp/path_debug/`、`temp/sl_linka_debugger/`、临时预览图和遗留 `*.tmp`；
- 清除 `catkin_ws/logs/` 与 `~/.ros/log/` 的历史日志；当前运行日志只清空内容，保留文件；
- 不清除 `temp/live_map/`、雷达地图、已保存地图、任务记录、任务轨迹和持久化配置。

返回 `SystemCacheClearResponse (0x0537)`：

```json
{
  "result": "RESULT_SUCCESS",
  "message": "cache_cleared",
  "memory_cache_cleared": true,
  "temporary_files_cleared": 6,
  "temporary_bytes_released": 1048576,
  "log_files_cleared": 24,
  "log_bytes_released": 8388608,
  "failed_items": 0
}
```

如果部分文件正在被其他进程占用或权限不足，已成功清理的内容不会回滚，返回
`RESULT_FAILED`、`message=cache_clear_partially_failed`，并通过 `failed_items` 返回失败数量。

`LiveMapCacheClearRequest (0x051E)` 关键字段：

| 字段 | 说明 |
|------|------|
| （无） | 该请求不带参数；清理范围由 LOWER（调度程序）本地配置决定 |

`LiveMapCacheClearResponse (0x051F)` 关键字段：

| 字段 | 说明 |
|------|------|
| `result` / `message` | 清理执行结果 |

`RadarMapCacheClearRequest (0x0520)` 关键字段：

| 字段 | 说明 |
|------|------|
| （无） | 该请求不带参数；LOWER 收到后向雷达 SDK 发布清图命令，并在清图指令发出后切换雷达到建图模式 |

`RadarMapCacheClearResponse (0x0521)` 关键字段：

| 字段 | 说明 |
|------|------|
| `result` / `message` | 雷达清图与建图模式切换指令下发结果；成功表示已向雷达 SDK 发送清图请求并发送建图模式请求，不代表雷达地图已重新构建完成 |

`MapImportToRadarRequest (0x0522)` 关键字段：

| 字段 | 说明 |
|------|------|
| `map_id` | 必填；本地地图列表中的地图 ID。若与当前活动地图 ID 相同，则直接成功返回并跳过清图、STCM 导入、模式切换和重定位；否则先清除雷达地图缓存，再导入雷达，成功后进入纯定位模式 |

`MapImportToRadarResponse (0x0523)` 关键字段：

| 字段 | 说明 |
|------|------|
| `result` / `message` | 导入结果 |
| `map_id` / `map_name` | 实际导入的地图 ID 与名称 |
| `imported` | 是否实际调用雷达 SDK 完成导入；地图已是当前活动地图而跳过导入时为 `false`，同时 `result=RESULT_SUCCESS`、`message=map_already_active_import_skipped` |

`MapEditOperation` 推荐使用（独立操作，不混用）：

- `MAP_EDIT_OP_UPSERT_WORK_REGION`：新增/更新工作区
- `MAP_EDIT_OP_UPSERT_OBSTACLE_REGION`：新增/更新障碍区
- `MAP_EDIT_OP_UPSERT_ERASE_REGION`：新增/更新擦除区
- `MAP_EDIT_OP_UPSERT_CROP_REGION`：新增/更新裁减区
- `MAP_EDIT_OP_DELETE_REGION`：删除区域
- `MAP_EDIT_OP_PAINT_FREE / OCCUPIED / UNKNOWN`：即时刷图

`MapSyncOperation` 语义（同步）：

- `MAP_SYNC_OP_DOWNLOAD_FROM_AURORA`：Super-LIO 后端不支持，LOWER 返回失败
- `MAP_SYNC_OP_UPLOAD_TO_AURORA`：按 `map_id` 选择本地保存的 Super-LIO 地图，并启动 map_server/relocation_node；`MapSyncResponse` 返回 `map_revision` 与 `lifecycle_state`

本地地图管理新增独立消息（不再依赖 `MapSyncOperation`，并以 `map_id` 作为唯一操作标识）：

- `MapSaveRequest/Response`：从实时建图保存地图到本地（支持中文地图名 + 时间戳），并记录当前任务工作区总面积、预计耗时与地图旋转角；请求 `map_id` 为空或为 `LIVE_MAP` 时，LOWER 生成唯一正式 ID 并在响应中返回，`LIVE_MAP` 不会写入已保存地图注册表；请求已有正式 `map_id` 时只更新该地图的名称、区域、缩略图等元数据，不重新导出 PCD/PGM。PCD/PGM/YAML/元数据先写入唯一临时目录并 `fsync`，再原子发布；`MapSaveResponse.mapping_stopped` 和 `localization_started` 分开表示，保存成功不代表定位已启动。若停止超时，响应带 `lifecycle_state=TIMEOUT` 和 `residual_nodes[]`
- `MapCatalogItem.map_revision`、`MapPreviewResponse.map_revision`、`MapSyncResponse.map_revision` 与 `MapImportToRadarResponse.map_revision` 表示不可变地图资产版本。`MapPreviewResponse.map_version` 仍仅表示区域编辑版本
- `MapModeResponse.lifecycle_state` 可为 `STARTING/STOPPING/MAPPING/LOCALIZING/RELOCALIZING/READY/IDLE/TIMEOUT/ERROR`；服务可用或节点出现只代表正在启动，不代表 READY
- `MapSaveResponse.created_at`：地图创建时间（`YYYY-MM-DD HH:MM:SS`，精确到秒）
- `MapCatalogRequest/Response`：查询本地地图名称与数量，并返回地图元信息（面积/预计耗时/缩略图base64）
- `MapDeleteRequest/Response`：按 `map_id` 删除本地地图，并递归删除文件服务器 `GrinderProject/maps/<map_id>` 下的文件及目录；服务器不存在该目录时按幂等成功处理
- `MapMetricsRequest/Response`：按 `map_id` 查询地图区域指标，返回 `map_name` 与区域明细
- `TaskResultRequest/Response`：按 `map_id/task_id` 查询任务执行结果（结果图 + 区域遍数完成情况）
- `TaskExecutionHistoryRequest/Chunk`：按 `map_id/task_id` 和可选开始时间范围分块查询全部任务执行记录及每次执行的预览图
- `TaskExecutionDeleteRequest/Response`：按 `execution_id` 删除单次任务执行记录及其轨迹、预览图和原始地图快照
- `TaskTrajectoryRequest/Chunk`：按 `execution_id` 分块、分页查询任务过程中的位置、底盘反馈速度和研磨转速
- `MapMetricsResponse.region_metrics[]`：工作区域明细（`region_id`、`region_name`、`repeat`、`area_m2`、`estimated_time_h`）
- `LiveMapCacheClearRequest/Response`：清除 LIVE_MAP 缓存（区域状态 + live_map 目录缓存）
- `RadarMapCacheClearRequest/Response`：清除雷达侧地图缓存/地图数据（调度程序转发到 `/slamware_ros_sdk_server_node/clear_map`，随后向 `/slamware_ros_sdk_server_node/set_map_update` 下发建图模式）
- `MapImportToRadarRequest/Response`：Super-LIO 后端按 `map_id` 选择本地保存的 PCD/PGM/YAML 资产并启动定位，不调用 Slamware 的 STCM 导入接口；响应返回 `map_revision` 与 `lifecycle_state`
- `MapAlignmentRequest/Response`：按 `map_id` 保存 APP 地图旋转角及其与雷达 `alignment_yaw` 的角差；路径规划角为 `alignment_yaw_deg + rotation_alignment_delta_deg`，LOWER 保持地图和区域在原始 `map` 坐标系并将该角度直接传给 mst27，生成的路径也保持原始 `map` 坐标和朝向；`map_id` 为空时作用于当前地图
- `RadarRelocalizationRequest/Response`：请求必须包含当前活动的 `map_id` 与 `map_revision`。LOWER 验证地图身份后才接受初始位姿；`accepted=true` 仅表示请求已进入重定位流程
- `RadarRelocalizationStatusResponse`：`raw_status=RelocalizationSuccess` 仅在生命周期为 `READY` 时返回；同时可读 `good_frames/required_frames/registration_quality_valid/registration_fitness/registration_inlier_ratio`、地图身份、`detail` 和 `residual_nodes[]`

`PathPlanResponse` 地图信息字段（用于上位机直接渲染坐标）：

- `width / height`
- `resolution`
- `origin (x, y, heading_deg)`
- `frame_id`
- `preview_scale_x / preview_scale_y`
- `total_work_area_m2`（工作区总面积，平方米）
- `estimated_time_s`（本次规划预计执行时间，秒，`<0` 表示暂不可估计）

### 5.2 坐标系约定（当前工程）

当前联调配置下，地图与导航主链路统一使用以下 TF 关系：

- `slamware_map -> odom -> base_link -> laser`

说明：

- `frame_id` 表示坐标所属坐标系名；返回坐标（`origin`、路径点、区域点）都需与该 `frame_id` 一起使用。
- `MapChunk (0x0305)`、`MapPreviewResponse (0x0508)`、`PathPlanResponse (0x050F)` 均携带 `frame_id`、地图几何信息（`width/height/resolution/origin`）以及地图旋转信息（`alignment_yaw_deg/app_rotation_deg/rotation_alignment_delta_deg`）。
- 历史示例或测试中可能出现 `map`，以运行时返回的 `frame_id` 为准。

## 6. 时序约定

### 6.1 配网

1. APP 发送 `WifiConfig`
2. LOWER 返回 `WifiStatusReport`

### 6.2 参数读取

1. APP 发送 `SettingsReadRequest`
2. LOWER 返回 `SettingsReadResponse`

### 6.3 参数写入

1. APP 发送 `SettingsWriteRequest`
2. LOWER 应用参数
3. LOWER 返回 `SettingsWriteResponse`

### 6.4 状态上报

1. LOWER 建立链路后自动上报 `DeviceStatusReport`
2. 默认周期固定为 `1Hz`

### 6.5 媒体/地图读取

1. APP 发送 `CameraFrameRequest` 或 `MapRequest`；`MapRequest.map_id` 为空取实时地图，非空取历史保存地图
2. LOWER 按分片返回 `CameraFrameChunk` 或 `MapChunk`
3. APP 根据 `chunk_index/total_chunks` 重组数据

### 6.6 控制下发

软件急停行为：`ControlCommand.emergency_stop.enabled=true` 锁存禁止运动并请求安全停车；
`enabled=false` 显式请求解除（旧实现曾忽略false）。结构、消息ID和字段不变，无需重新生成SDK。
正式解除必须经过底盘安全写入和两次新的停止读回确认，成功后保持STOPPED，不恢复原任务。
`ControlCommandResponse.result` 在正式解除或无底盘测试解除完成时返回成功；失败原因放入message。
`ignore_chassis_status=true` 且底盘缺失／断连时允许解除调度锁存，message明确测试模式、底盘未确认；不解除驱动锁存。
`false` 时必须通过底盘验证，已连接底盘验证失败也不能通过测试模式绕过。解除后仍保持停止。
解除成功后自动申请清灯；通信故障等原因仍可红色慢闪，不能仅凭灯色判断停车。
物理急停及厂商硬件故障不由此协议自动复位。

1. APP 发送 `ControlCommand`
2. LOWER 执行后返回 `ControlCommandResponse`

### 6.7 任务调度

1. APP 发送 `TaskConfig`
2. LOWER 返回 `TaskConfigResponse`（成功后缓存任务参数并准备规划）
3. APP 发送 `TaskCommand`
4. LOWER 返回 `TaskCommandResponse`
5. LOWER 周期性发送 `TaskStatusReport`
6. APP 发送 `PathPointPlanRequest` 后，LOWER 使用与 `PathPlanRequest` 相同的规划逻辑，但不生成预览图
7. LOWER 按 `PathPointPlanResponse` 返回完整路径，数据过大时分片；路径点和分段区分区域内作业路径与区域间连接路径
8. APP 可发送 `TaskResultRequest`
9. LOWER 返回 `TaskResultResponse`（最新任务结果图 + 区域明细 + 同一任务的多次执行记录）
10. APP 需要查询大量历史记录时发送 `TaskExecutionHistoryRequest`，LOWER 通过多个 `TaskExecutionHistoryChunk` 返回
11. APP 按某次执行回溯运行轨迹时发送 `TaskTrajectoryRequest`，LOWER 通过多个 `TaskTrajectoryChunk` 分页返回

`PathPointPlanRequest (0x0505)` 是不生成预览图的通用路径规划点位请求：

```json
{
  "request_id": "plan_points_001",
  "task_id": "task_001",
  "map_id": "map_001",
  "force_replan": true,
  "start_pose": {"x": 1.0, "y": 2.0, "heading_deg": 0.0},
  "end_pose": {"x": 8.0, "y": 5.0, "heading_deg": 90.0},
  "global_direction": "x",
  "max_chunk_size": 2048
}
```

规划能力与 `PathPlanRequest (0x050E)` 一致，具体规则如下：

- `task_id` 非空：根据对应任务配置规划，并合并地图公共障碍区和任务临时障碍区。
- `task_id` 为空：只根据当前地图工作区和公共障碍区规划，不继承上一次任务的区域选择、重复次数和临时障碍区。
- 支持通过 `map_id` 指定地图；未指定时按当前实时地图处理。
- 支持可选起点 `start_pose`、终点 `end_pose`、规划方向 `global_direction` 和 `force_replan`。

此接口不会生成路径预览图，只把完整 JSON 按
`PathPointPlanResponse.data` 分片返回；APP 按 `chunk_index` 排序、拼接全部 `data` 后再解析 JSON：

每个 `PathPointPlanResponse` 还直接携带 `request_id`、`map_id`、`result`、`message`、
`planned`、`map_version`、`path_version`、`path_point_count`、`path_length_m`、
`total_work_area_m2`、`estimated_time_s` 和 `frame_id`，无需等待 JSON 拼接即可判断
规划是否成功。协议中没有任何预览图字段。

```json
{
  "result": "success",
  "message": "task_path_planned",
  "planned": true,
  "task_id": "task_001",
  "path_version": 6,
  "frame_id": "map",
  "alignment_yaw": 0.0,
  "path_point_count": 320,
  "path_length_m": 48.6,
  "total_work_area_m2": 75.0,
  "estimated_time_s": 486.0,
  "segments": [
    {
      "segment_index": 0,
      "path_scope": "between_regions",
      "path_category": "connection",
      "region_id": "",
      "lap_index": 0,
      "from_region_id": "",
      "to_region_id": "work_001",
      "start_point_index": 0,
      "end_point_index": 15,
      "point_count": 16
    },
    {
      "segment_index": 1,
      "path_scope": "within_region",
      "path_category": "coverage",
      "region_id": "work_001",
      "lap_index": 1,
      "from_region_id": "",
      "to_region_id": "",
      "start_point_index": 16,
      "end_point_index": 180,
      "point_count": 165
    }
  ],
  "points": [
    {
      "index": 0,
      "x": 1.2,
      "y": 2.3
    },
    {
      "index": 16,
      "x": 2.0,
      "y": 3.0
    }
  ]
}
```

- `points` 使用紧凑格式，每个点仅返回 `index`、`x`、`y`，坐标单位为米；
  行列坐标、方向、时间戳和四元数不重复发送。
- 点所属区域、覆盖/连接类型及重复轮次由外层 `segments` 的
  `start_point_index/end_point_index` 区间确定。
- `within_region`：区域内部的研磨覆盖路径。
- `between_regions`：机器人到首个区域或两个区域之间的连接路径。
- `total_work_area_m2`：本次规划工作区总面积，单位平方米，与 `PathPlanResponse`
  的同名字段保持一致。
- `estimated_time_s`：根据路径长度和 `SettingsWriteRequest.chassis.run_speed` 保存的
  最大速度上限估算，有效巡航速度按上限的 `70%` 计算；规划失败或速度上限为 `0`
  时返回 `-1`，单位秒。
- 规划失败时仍返回一个分片，`planned=false`、`result=failed`、`points=[]`，失败原因在 `message`。

`TaskConfig` 地图绑定字段：

| 字段 | 含义 |
|------|------|
| `map_id` | 任务绑定地图 ID。传空表示使用当前运行地图；传非空时 LOWER 会校验是否与当前地图一致，不一致将拒绝。 |
| `selected_work_region_ids` | 本次任务要执行的工作区 `region_id` 列表（由安卓侧勾选）。为空时默认执行全部有效工作区。 |
| `region_repeats` | 每个工作区的重复执行次数数组，元素为 `{region_id, repeat}`，`repeat>=1`。未配置的区域默认执行 `1` 次。 |

实现约定：
- 实时建图阶段，当前运行地图 ID 固定为 `LIVE_MAP`（可通过参数 `~live_map_id` 调整）。
- 执行 `MapSave` 成功后，LOWER 会切换到保存生成的真实地图 ID（如 `20260427_102229`）。

`TaskStatusReport` 补充字段（用于任务看板）：

| 字段 | 含义 |
|------|------|
| `progress` | 任务进度（0~1 小数，不是百分比） |
| `total_work_area_m2` | 工作区总面积（平方米） |
| `remaining_work_area_m2` | 按路径进度估算的计划剩余面积（平方米） |
| `covered_area_m2` (18) | 本次执行的磨盘几何覆盖并集（平方米）。有值时直接显示，旧端无此字段时才能回退到计划进度估计 |
| `coverage_segment` (19) | 0 表示不绘制覆盖，非零编号变化时断开笔画 |
| `coverage_started_at_ms` (20) | 本次执行开始时间戳，变化时清除上次轨迹 |
| `coverage_partial` (21) | 采样不完整，历史 JSON 同名字段标记 `executed_area_m2` 只含已采集部分 |
| `remaining_time_s` | 预计剩余时间（秒，`<0` 表示暂不可估计） |
| `current_region_id` | 当前执行中的基础工作区 `region_id`（不带 `__lap_N` 后缀） |
| `current_region_repeat_index` | 当前区域执行到第几遍（从 `1` 开始） |
| `current_region_repeat_total` | 当前区域总共需要执行几遍 |
| `alignment_yaw_deg` | 地图从原始 `map` 坐标系旋转到当前上报坐标系的角度，单位度 |

`PathPlanRequest` 方向字段：

| 字段 | 含义 |
|------|------|
| `global_direction` | 全局覆盖方向，支持 `x` / `-x` / `y` / `-y`；正负号控制首条作业线行进方向。未传或非法值时默认按 `x`。 |

`PathPlanResponse` 关键字段（新增关注）：

| 字段 | 含义 |
|------|------|
| `path_version` | 路径版本号 |
| `path_point_count` | 路径点数 |
| `path_length_m` | 路径总长度（米） |
| `total_work_area_m2` | 工作区总面积（平方米） |
| `estimated_time_s` | 预计执行时间（秒） |
| `preview_image` / `preview_format` | 路径预览图（二进制 + 格式） |
| `alignment_yaw_deg` | 当前预览图实际使用的地图对齐旋转角，单位度 |
| `app_rotation_deg` | APP 最后明确设置并随地图保存的旋转角，单位度 |
| `rotation_alignment_delta_deg` | `app_rotation_deg - alignment_yaw_deg` 的原始有符号差值，不做角度范围规范化 |

### 6.8 地图预览与编辑

1. APP 发送 `MapPreviewRequest`
2. LOWER 返回 `MapPreviewResponse`
3. APP 发送 `MapEditCommand`
4. LOWER 返回 `MapEditResponse`
5. LOWER 可额外发送 `MapEditStatusReport`

`MapPreviewRequest` 地图选择字段：

| 字段 | 含义 |
|------|------|
| `map_id` | 区域信息/预览读取目标地图 ID。传空表示当前运行地图；传非空时 LOWER 会校验是否与当前地图一致。 |

本地地图管理消息（`0x0514~0x051B`）入参建议：

| 消息 | 核心入参 | 说明 |
|------|----------|------|
| `MapCatalogRequest` | 无必填 | 旧端空载荷，新端协商后发送 `map_contract_version=1` |
| `MapSaveRequest` | `map_name`（建议）、`map_id`（可选）、`has_rotation_deg`、`rotation_deg` | 必须在建图模式仍活动时发送；`map_id` 为空或为 `LIVE_MAP` 时导出当前地图并生成唯一正式 ID，成功后返回该 ID、面积、耗时和创建时间；已有正式 `map_id` 只更新离线元数据；`has_rotation_deg=true` 时保存 `rotation_deg`，否则沿用当前地图已记录旋转角 |
| `MapDeleteRequest` | `map_id` | 按 ID 删除，不依赖本地文件名 |
| `MapMetricsRequest` | `map_id` | 返回区域面积/耗时明细（单位小时） |

APP 应读取以下响应字段：

- `MapCatalogItem.map_revision`：目录中每张已保存地图的资产版本。
- `MapSaveResponse.map_revision`：刚保存或更新元数据的地图资产版本。
- `MapSaveResponse.mapping_stopped`：映射节点是否全部停止并通过复查；若为 `false`，检查 `lifecycle_state/residual_nodes[]`。
- `MapSaveResponse.localization_started`：是否另行启动定位。当前地图保存操作不会自动启动定位，成功保存时该字段为 `false`。

`MapAlignmentRequest (0x0524)` 关键字段：

| 字段 | 含义 |
|------|------|
| `map_id` | 目标地图 ID。为空时使用当前地图；为 `LIVE_MAP` 时记录实时地图的 APP 角度；为历史地图时写入该地图记录 |
| `rotation_deg` | APP 设置的、基于地图 X 轴正方向的规划/显示旋转角，单位度，APP 图片坐标中顺时针为正；保存其与 `alignment_yaw` 的差值，但不会覆盖 `alignment_yaw` |

`MapAlignmentResponse (0x0525)` 关键字段：

| 字段 | 含义 |
|------|------|
| `map_id` | 实际应用的地图 ID |
| `rotation_deg` | 实际保存的 APP 显示旋转角，单位度 |
| `rotation_rad` | 实际保存的 APP 显示旋转角，单位弧度 |
| `alignment_yaw_deg` | 雷达启动时确定且未被本接口修改的地图对齐旋转角，单位度 |
| `rotation_alignment_delta_deg` | 保存的 `rotation_deg - alignment_yaw_deg` 原始有符号差值，不做范围规范化；路径规划直接使用 `alignment_yaw_deg + rotation_alignment_delta_deg`，结果应与 APP 下发的 `rotation_deg` 一致 |

`MapEditCommand` 新增细化控制字段：

| 字段 | 含义 |
|------|------|
| `map_id` | 地图编辑目标地图 ID。传空表示当前运行地图；传非空时 LOWER 会校验是否与当前地图一致，不一致直接拒绝编辑。 |
| `target_region_id` | 指定目标区域 ID（尤其用于 `DELETE_REGION` / 定点更新） |
| `target_region_type` | 指定目标区域类型（工作区/障碍区） |
| `expected_map_version` | 乐观锁版本；不匹配时可拒绝编辑，避免并发覆盖 |
| `dry_run` | 仅校验不落库；用于预检查编辑是否合法 |

`MapPreviewResponse` 关键字段说明：

| 字段 | 含义 |
|------|------|
| `result` / `message` | 结果码与说明 |
| `map_version` | 地图版本号（编辑或刷新后递增） |
| `map_id` / `map_revision` | 保存地图的身份与资产 SHA-256；`map_revision` 与编辑版本 `map_version` 不同 |
| `width` / `height` | 地图原始栅格尺寸（cell） |
| `resolution` | 地图分辨率（米/格） |
| `origin.x` / `origin.y` | 地图原点在 `frame_id` 坐标系下的位置 |
| `frame_id` | 地图坐标系名（如 `slamware_map`） |
| `preview_scale_x` / `preview_scale_y` | 预览图相对原始栅格的缩放比例（像素换算可用） |
| `image_data` | 缩略图二进制（`jpg/png`） |
| `overlay_json` | 编辑层 JSON（区域、多边形、掩膜等） |
| `alignment_yaw_deg` | 当前预览图实际使用的地图对齐旋转角，单位度 |
| `app_rotation_deg` | APP 最后明确设置并随地图保存的旋转角，单位度 |
| `rotation_alignment_delta_deg` | `app_rotation_deg - alignment_yaw_deg` 的原始有符号差值，不做角度范围规范化 |

### 6.8.1 区域与点位查询

`MapRegionPointRequest (0x052E)` 用于只读取区域及点位数据，不生成地图预览图，也不返回图片、Base64 或掩膜数据。

请求字段：

| 字段 | 含义 |
|------|------|
| `map_id` | 目标地图 ID；空值表示当前活动地图，`LIVE_MAP` 表示实时地图 |

`MapRegionPointResponse (0x052F)` 返回：

| 字段 | 含义 |
|------|------|
| `result` / `message` | 查询结果 |
| `map_id` | 实际读取的地图 ID |
| `map_version` | 区域编辑版本号 |
| `work_regions[]` | 工作区；`region.points[]` 为多边形顶点，并包含 `start_pose_available/start_pose`、`end_pose_available/end_pose` |
| `obstacle_regions[]` | 公共障碍区及其多边形顶点 |
| `erase_regions[]` | 擦除区及其多边形顶点 |
| `crop_region_available` / `crop_region` | 是否存在裁剪区及其多边形顶点 |

示例：

```json
{
  "result": "RESULT_SUCCESS",
  "message": "region_point_info_ready",
  "mapId": "map_001",
  "mapVersion": 12,
  "workRegions": [
    {
      "region": {
        "regionId": "work_001",
        "name": "一号工作区",
        "enabled": true,
        "closed": true,
        "regionType": "REGION_TYPE_WORK",
        "globalDirection": "x",
        "points": [
          {"x": 0.0, "y": 0.0},
          {"x": 8.0, "y": 0.0},
          {"x": 8.0, "y": 5.0},
          {"x": 0.0, "y": 5.0}
        ]
      },
      "startPoseAvailable": true,
      "startPose": {"x": 0.0, "y": 5.0, "headingDeg": 0.0},
      "endPoseAvailable": true,
      "endPose": {"x": 8.0, "y": 0.0, "headingDeg": 0.0}
    }
  ],
  "obstacleRegions": [],
  "eraseRegions": [],
  "cropRegionAvailable": false
}
```

### 6.9 视频流信息

1. APP 发送 `VideoStreamInfoRequest`
2. LOWER 返回 `VideoStreamInfoResponse`

### 6.10 安卓请求地图示例（联调用）

1. APP 发送 `MapPreviewRequest`（`MSG_ID=0x0507`）
2. LOWER 返回 `MapPreviewResponse`（`MSG_ID=0x0508`）

请求示例（逻辑字段）：

```json
{
  "msg_id": "0x0507",
  "payload": {
    "max_edge": 512,
    "image_format": "jpg",
    "include_overlay": true,
    "map_id": "20260427_102229"
  }
}
```

响应示例（逻辑字段）：

```json
{
  "msg_id": "0x0508",
  "payload": {
    "result": "RESULT_OK",
    "message": "ok",
    "map_version": 12,
    "width": 260,
    "height": 211,
    "resolution": 0.05,
    "origin": {"x": -5.35, "y": -5.70, "heading_deg": 0.0},
    "frame_id": "slamware_map",
    "preview_scale_x": 1.0,
    "preview_scale_y": 1.0,
    "image_data": "<jpg/png binary>",
    "overlay_json": "{\"work_regions\":[],\"obstacle_regions\":[],\"updated_at\":1776145413}"
  }
}
```

说明：
- `image_data` 是二进制，不是文本；TCP 层会按帧长度分包传输，接收端按协议重组。
- 安卓端可直接使用 `width/height/resolution/origin` 做像素坐标与地图米制坐标换算。
- 如仅需底图，可请求时设置 `include_overlay=false`。

### 6.11 雷达模式切换

1. APP 发送 `MapModeRequest`。
2. LOWER 返回 `MapModeResponse`，其中 `lifecycle_state=STARTING` 表示启动流程已受理，不能据此开始任务。
3. APP 轮询 `RadarRelocalizationStatusRequest`；只有状态为 `READY` 且 `registration_quality_valid=true` 才允许任务启动。停止超时时读取 `residual_nodes[]`。

请求示例（进入建图模式）：

```json
{
  "msg_id": "0x0512",
  "payload": {
    "mode": "MAP_MODE_MAPPING",
    "enabled": true,
    "map_kind": 0
  }
}
```

### 6.12 雷达地图重定位

APP 先从地图目录/预览或地图选择响应取得当前 `map_id` 和 `map_revision`。启动
Super-LIO 定位模式后，APP 发送 `RadarRelocalizationRequest (0x052A)`，同时提供这两个
身份字段和地图坐标系中的初始位姿：

```json
{
  "map_id": "map-20260923-001",
  "map_revision": "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
  "initial_pose_available": true,
  "initial_pose": {
    "x": 1.2,
    "y": -0.5,
    "heading_deg": 30.0
  },
  "initial_pose_covariance": {
    "valid": true,
    "x_variance": 0.25,
    "y_variance": 0.25,
    "yaw_variance": 0.06853892
  }
}
```

字段约定：

- `x/y`：ROS `map` 坐标系，单位米。
- `heading_deg`：从地图 X 正方向逆时针旋转，单位度。
- `map_id/map_revision` 必须与当前已加载的不可变地图资产完全匹配；缺失或过期会被拒绝。
- `initial_pose_available` 必须为 `true`；空请求会被拒绝，避免误将机器人设置到原点。
- `initial_pose_covariance.valid=false` 时，LOWER 使用调度配置中的默认协方差。

LOWER 校验地图身份后，通过带 `map_id/map_revision` 的本地服务发布一次
`geometry_msgs/PoseWithCovarianceStamped` 到 `/initialpose`，生命周期进入 `RELOCALIZING`。

返回 `RadarRelocalizationResponse (0x052B)`：

```json
{
  "result": "RESULT_SUCCESS",
  "message": "initial_pose_accepted",
  "accepted": true,
  "status": "running",
  "map_id": "map-20260923-001",
  "map_revision": "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
  "lifecycle_state": "RELOCALIZING"
}
```

`accepted=true` 只表示带地图身份的初始位姿已被接受，不表示三维配准已经完成。请求缺少
身份/位姿、包含非有限数值、协方差非法或地图版本过期时，返回
`accepted=false / status=rejected`。定位模式未启动或任务仍在规划、运行、暂停时返回
`RESULT_BUSY`。必须先停止任务再重新定位。

APP 可发送空的 `RadarRelocalizationStatusRequest (0x052C)` 查询最终状态：

```json
{}
```

返回 `RadarRelocalizationStatusResponse (0x052D)`：

```json
{
  "raw_status": "RelocalizationSuccess",
  "lifecycle_state": "READY",
  "map_id": "map-20260923-001",
  "map_revision": "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
  "good_frames": 8,
  "required_frames": 8,
  "registration_quality_valid": true,
  "registration_fitness": 0.012,
  "registration_inlier_ratio": 0.67,
  "timestamp_ns": 1780000000000000000
}
```

Super-LIO 状态含义：

- `RelocalizationRunning`：定位节点运行中，仍在等待初始位姿或连续稳定帧。
- `RelocalizationSuccess`：生命周期达到 `READY`；连续 N 帧配准指标、位姿协方差、TF 和位姿跳变均通过。
- `RelocalizationFailed`：模式管理器处于 `ERROR` 或 `TIMEOUT`；检查 `detail` 与 `residual_nodes[]`。
- `Idle`：当前没有运行定位模式。

请求示例（进入定位模式）：

```json
{
  "msg_id": "0x0512",
  "payload": {
    "mode": "MAP_MODE_LOCALIZATION",
    "enabled": true,
    "map_kind": 0
  }
}
```

## 7. 方向约定

- 下发类消息：`SRC_ID=0x01`，`DST_ID=0x10`
- 上报类消息：`SRC_ID=0x10`，`DST_ID=0x01`

## 8. 端口约定

- 默认 TCP 端口使用 `8002`
- 模拟器与测试客户端如未显式指定端口，均按 `8002` 处理

### 作业区域工艺独立保存

SettingsWriteRequest.process（7）/process_map_id（8）/process_region_id（9）保存指定地图中已存在的作业区工艺；region_id必填，不切图、不驱动硬件，与chassis/map/rpp混合写入会拒绝。活动任务期间返回BUSY。
成功响应回显SettingsWriteResponse.process（9）/process_map_id（10）/process_region_id（11），APP以精确ACK和区域身份关联。旧端忽略新字段的通用success不能确认保存。
MapRegionPointResponse.work_regions[].region.process（PolygonRegion字段10）返回每区工艺，包含run_speed、disc_speed_rpm、process_type、grinding_parameter、concrete_strength、pressure。
保存地图保留各区域工艺；启动/进入区域时应用对应执行快照，重复轮次复用本区工艺，连接段保持转场策略。缺失区域工艺需明确补存，禁止从其他区域或遥控参数推断。


## 固定地图编辑草稿（0x053C / 0x053D）

`MapDraftRequest` 带 `request_id`，支持 QUERY/FREEZE/RESUME/RESTART/DISCARD；响应回显请求编号、`feature_version=1`、`exists`、`mapping_stopped` 和 `MapDraftBinding(map_id, base_revision, edit_version)`。FREEZE 响应成功且 mapping_stopped 后 APP 才进入编辑。QUERY 不切换地图；普通退出保留草稿；RESTART 创建新扫描、不继承旧编辑。请求与响应走数据通道。

草稿的 MapEditCommand、PathPlanRequest、PathPointPlanRequest、DrawingDraftRequest、MapAlignmentRequest、区域工艺 SettingsWriteRequest 和 MapSaveRequest 必须携带 `edit_binding`。MapEditResponse、SettingsWriteResponse 返回更新后的绑定；迟到回复只更新相同地图和底图 revision 的客户端会话。旧客户端缺少绑定不能修改隐藏草稿。正式地图的原接口保持兼容。

最终 MapSaveRequest 携带固定草稿 ID、请求编号及绑定发布；重试同一发布请求返回已提交响应。MapDraft DISCARD 只标记放弃，不隐式删文件。底图资产不可变，编辑层单独持久化，图纸地基仍仅作用于全局规划内存副本。

## 地图目录只读契约 v1

数据通道 OPEN / RECOVER 在 0x0403 的字段 4、5 声明版本 1 和能力位 0（掩码 1）。0x0404 成功响应字段 9、10 返回双方支持的版本和能力交集。此位仅授予目录读取能力，显式激活另用掩码 2。控制通道与心跳不变。断线重新协商，字段缺失、未知版本或无共同位时仍发送旧空请求。

0x0514 请求体样本为十六进制 `08 01`。0x0515 只有成功且响应版本为 1 时解析新增信息。device_id、project_id 为空表示未配置，不能凭名称绑定。目录条目 asset_state 的 0、1、2、3 分别表示未知、四文件存在且非空、缺失或空文件、已发布资产与登记版本冲突。存在性检查不校验文件内容。map_revision 仍指本地四文件，drawing_layer_version 独立。publish_seq 为 0 或 publication_id 为空时没有可展示的本地发布，不能推断云端确认。

目录沿用单帧 65000 字节预算和原条数限制，超限先去缩略图，再整体降级到旧字段，仍过大则返回失败和空列表。超时可重查目录，没有启动或保存副作用。S1 没有远程写操作，操作结果查询仅限本地索引。

## S2 显式用图与状态确认

- 数据口握手版本仍为 1。双方协商掩码 3 后使用新版入口。仅有掩码 1 时沿用旧作业流程。
- DeviceStatusReport 34～38 上传定位地图、资产版本、生命周期、运行期会话号和最近的激活操作号。会话号仅供比较相等，跨重启不能排序。READY 还需 localization_ready，APP 用接收端单调时钟限制状态年龄为 3 秒。断线后清空。
- 0x0512 的定位开启操作可带 target_map_id、expected_map_revision、activation_id 和 expected_map_session，必须成组给出。旧空字段请求仍针对当前选择。0x0513 使用原 ACK 序号关联，操作超时由设备上报核对，不自动重发切图或停止定位。已选同图可复用定位中的实际状态，不能据此开始任务。
- TaskConfig 13～14 校验已预览地图的底图版本和运行期会话号。新端在规划和启动前都发送。成功切图或接受初始位姿会清除原任务的启动资格。仍由原任务命令执行启动，暂停、停止和急停不等待切图锁。此会话号不承担后续阶段的预览指纹或启动幂等凭据功能。

### CAD 配准能力 v2

沿用 DrawingDraftRequest、分片上传、校验和 MapSaveRequest 提交。DRAWING_CAPABILITIES 的 DrawingDraftResponse 以 feature_version ≥ 2 表示可复核手动配准。device_id 来自板端设备编号，asset_revision 指当前底图版本。二者与图纸层 info.version 含义不同。未配置设备号时客户端只在当前连接内复用本地草稿。

- DrawingLayerPayload.registration_version 为 2 时，DrawingTransform 的角度、平移、比例和误差始终是最终值。adjustment 记录自动刚体解、绕原图毫米坐标支点的角度增量、之后施加的地图米坐标平移、最大残差和 DXF 单位。pivot_control 从 1 开始，0 表示图纸中心。坐标已换算为毫米，units 仅用于重新解析原始文件。
- 每个地基以 drawing_ref 唯一关联 source_contours 中的一条轮廓，xy_mm 按 x、y 交替，与 points 顺序一致。手绘轮廓也采用同一约定。板端独立复算控制点和最终轮廓。移除层需明确 remove_layer 且不带地基和源轮廓。
- 缺省版本和 1 兼容旧自动配准。已升级的图层禁止降级覆盖或移除。旧板端不能提交手调结果。按 expected_layer_version 做并发校验，保存失败须保留本地修改。

### S4 任务预览与启动回执

数据通道地图契约 v1 在显式激活基础上协商 `map_capabilities & 0x04`。
仅在协商成功后使用以下字段。禁止把快照转换为旧版地图编辑或旧版 TaskConfig。

- `PathPointPlanRequest.snapshot`（13）携带 TaskPlanSnapshot v1。区域顺序即执行顺序，entry/exit 以字段存在性区分自动端点和坐标零值。request_id 是本次预览 ID。分片响应需同时匹配 map_id、task_id 和 request_id。
- `TaskCommand` 的 START 携带 confirmed_plan_id（3）和唯一 start_operation_id（4）。相同三元组 task_id、plan_id、operation_id 重复提交只读取已受理记录。超时使用 TASK_CMD_QUERY_START（4）查询同一三元组。pending 或无法确认时不得自动重发启动。
- TaskCommandResponse 追加 start_state（4）、start_operation_id（5）、execution_id（6）。状态 0 为旧协议未提供，1 等待，2 运行中，3 已结束，4 失败，5 已中断，6 未知。运行中与已结束须核对操作编号、成功结果及非空执行编号。已结束不再进入运行画面。等待、未知或操作不匹配只查原记录。旧协议保留 result 和 message。
- `DeviceStatusReport` 39 至 44 提供停止执行、原任务、区域、遍次、方向及续作起点。显式续作以新 task_id 和原 parent_execution_id 重新请求预览。此字段不用于暂停恢复。断点无效时不得静默从头执行。

### S5 版本和回放扩展

目录契约 v1 保留原字段。MapCatalogItem 20～25 顺序为 sync_state、cloud_ack_seq、cloud_publication_id、sync_attempts、sync_stage、retry_after_unix（秒）。省略时按未知处理。local、unbound、queued、uploading、retry、uploaded、confirmed、conflict 分别表示仅本机、待绑定、待上传、上传中、待重试、已上传未确认、已确认、冲突。confirmed 必须同时匹配本地发布编号和序号。同步阶段可能对应同一张图尚未传完的早期版本。

常规 MapCatalogRequest 不改变状态。仅用户要求重试时同时设置 retry_publication_id（2）和 retry_map_id（3），校验当前发布身份和失败状态后提前下次尝试时间，仍返回原目录响应。旧节点会忽略新增字段，APP 根据新响应刷新，不将查询成功视为上传成功。

TaskTrajectoryRequest.omit_archived_map（9）默认 false。仅 execution_id 非空、start_index 大于零且显式指定此字段时省略底图。首包使用执行时归档的原图与坐标，不按同名地图回查。旧请求保留逐页带图行为。

### S6 增量验证只读状态

DeviceStatusReport 字段 45～49 依次为 expansion_state（recording、sealed、failed）、expansion_keyframes、expansion_reason、expansion_tracking（base_only）、expansion_candidate（offline_only 或 motion_locked）。空值表示无有效实验遥测。只在当前会话的定位地图 ID 和资产摘要一致时显示。采集心跳 1.5 秒、结束提示 15 秒过期。sealed 表示采集文件封存，不能据此判断候选有效、改变定位就绪、允许移动或发布地图。旧客户端忽略这些字段。

### S7 续建会话

数据通道 0x0540 / 0x0541 使用 MapExpansionRequest / MapExpansionResponse。握手 map_capabilities 新增掩码 8（采集）、16（持久草稿）、32（受控提交），均依赖原图会话。无脱离原图跟踪能力。未协商不得写入。独立草稿不调用旧地图重扫、覆盖或普通草稿命令。

- query 首次按地图查询，后续使用响应 binding 原样回传，活跃时 6 秒内续约。start 绑定地图会话、原图资产摘要和父发布号。pause 封存，resume 重新锚定并开启独立段，stash 暂存，freeze 异步校验，discard 放弃。重连先查询。request_id 每次唯一，写入超时先查询，禁止盲重发。
- publish 必须携带 review 返回的 candidate_id、草稿及修订、采集段标识、inherit_layers 和 keep_crop 确认。pending 只代表重启装载意图已落盘，随后从地图目录重新核对正式版本及云确认。preview_png 是独立完整对比图，不得送入普通地图流或定位。
- 续建手控复用控制口 ManualDriveControl.expansion_segment_id 字段 7，仅接受活跃段。普通手控留空。松手、停止和急停保留原安全链路。


### 目录分页与历史版本

数据通道契约 v1 协商能力位 512。旧请求保持单响应。新请求指定 paged 和 UUID request_id。响应按同一请求返回 1 至 512 页，每页不超过 65000 字节，page_index 从零起，每页重复总条数、设备、项目及契约版本。可去掉超大缩略图。客户端只在页序、数量、地图 ID 唯一性与身份核验完成后发布目录。

history_map_id 选择历史查询，必须绑定 expected_device、expected_project、expected_head。每次最多 15 条，按序号倒序，history_before 为下一批的排他上界，零表示没有更多。历史响应独立处理，不替换当前地图列表。restore_publication_id 指定恢复目标，history_before 必须为零。成功仅表示恢复意图已落盘。重启服务装载后核对新序号并重新定位。只读历史不会触发装载。

### 平台版本回执约定

查询与提交 POST 相同的展示清单，含 projectId、deviceId、mapId、publicationId、publishSeq、parentId、assetRevision、mapName、scope、deleted 和 exportManifestId。scope 固定为 display。平台按项目、设备、地图、发布 ID 幂等核对，按父版本和序号验证更新，禁止以同 ID 覆盖不同内容。parentId 使用上次平台确认的发布编号。仅上传文件时使用上一个导出编号。被拒绝的试用版仅保留在本机，publishSeq 允许跳号。与本机直接父版本不同时，localParentId 保存本机直接父编号。恢复产生的新版本可携带 restoredFrom 指向恢复来源。可选字段参与 exportManifestId 计算和回执逐字段核对。平台无法证明父链时返回冲突，人工核对只重查回执，不强行覆盖。

查询未找到仅返回 `{"found":false}`。命中或提交成功必须原样返回全部清单字段并附加 `"committed":true`。HTTP 409 或 `{"conflict":true}` 表示冲突。超时或无有效回执先重查。展示文件与业务地图分离，上传成功不能充当确认。

版本路径沿用平台基址和 token 请求头。允许直接回执，也允许在明确成功的业务响应内使用 data、response、result 其中一项包装回执。success 和 successful 若存在必须为布尔真，code 若存在必须是平台成功码。查询未找到的 found 必须为布尔假。错误配置对应 configuration_error，文件上传成功对应 uploaded，清单逐字段核对一致才返回 confirmed。

motion_locked 表示板端正在限制普通遥控和开盘，可能在没有采集遥测时单独出现。补扫段仍须独立验证段号、时限和定位质量。旧端可忽略此字符串，安全检查由板端执行。缺少此值不代表运动授权。

#### 目录、历史和补扫的请求关联

同步重试使用已有 expected_device、expected_project 和 expected_head，发布头须与 retry_publication_id 相同。三项都省略时兼容老客户端，仍校验本机发布头。历史与同步操作必须分开。history_before 是上一页最后一条本机版本的序号，下一页从更早一版开始。云端跳过被拒绝试用版不影响本机历史序号。

补扫的 query 仅在地图会话、父发布编号、底图摘要、草稿与采集段均一致且原租约有效时续期。返回状态用于显示。仅用户显式 start、resume 或 recheck 后确认的新段可绑定摇杆。重复命令在状态已变时返回失败并提示刷新。

#### 地图核验提示兼容

沿用目录 asset_state=3 和 sync_state=grid_mismatch 表示作业栅格与发布资产不一致。APP 禁止从此地图直接进入作业或编辑。设备状态 expansion_reason 可单独出现 disc_unconfigured（无可信测速源）或 disc_wait（等待实测停稳）。这些字段只解释板端的限制，不能用作运动授权。定位样本编号在板端内部传递，不改变旧 APP 的帧结构。

### 地图扩展与任务回执补充

数据通道协商 map_capabilities 的 0x400 位。以下新写操作必须同时满足各自原有能力和控制通道要求。未协商时使用原有顺序复测、只读查询和 schema 1，不能静默丢弃用户选择的终点策略。

- MapExpansionResponse.parts 按原采集顺序返回 segment_id、validation 和 reason。validation 可为 missing、recorded、failed、passed。blocked_reason 表示当前地图不允许补扫。指定段复测发送 recheck_part 和 recheck_segment_id，仍核对原图、发布号、会话、草稿号、修订及候选号。旧 recheck 保持原顺序。
- TASK_CMD_RESOLVE_START 取值 5。使用与原启动一致的 task_id、confirmed_plan_id 和 start_operation_id。该操作不会触发运动。封存后的回执为 START_RECEIPT_INTERRUPTED、execution_outcome=retired、空 execution_id。RESULT_FAILED 表示未启动，客户端随后只读查询持久化结果。PENDING、超时和编号不匹配都不能当作封存成功。
- TaskCommandResponse.execution_outcome 可为 completed、manual_stop、emergency_stop、localization_failure、failed、start_failed、interrupted 或 retired。运行中和旧板端可为空。FINISHED 表示执行已结束，具体结论以 outcome 为准。
- TaskPlanSnapshot.schema_version=2 才可使用 TaskAreaSnapshot.return_to_entry，不能同时设置 exit。无此策略时继续使用版本 1。
- 平台展示版本的非删除请求增加 fileSha256，键为实际上传的四个带前缀文件名，值为小写十六进制 SHA-256。map_info.json 内部只列其余三项，外部请求再绑定该 JSON 的实际字节，避免自引用。exportManifestId 仍标识原发布元数据。服务端应先校验实存文件再确认，不能简单回显请求。删除操作不携带文件。
