# grinder_scheduler 包说明

## MQTT 当前路径版本

基础设备数据 Topic 的周期状态包含 `pathVersion`，与 `task/path` 中的版本使用同一份
`current_path.path_version`。云端按设备、`taskId + mapId + pathVersion` 关联路径；
没有已存路径时版本为 0，暂停/停止后可能保留已存路径，须结合 `taskState` 判断是否执行中。
任务成功启动，以及运行中重规划并恢复成功后，发送一次完整 `task/path`。
上报失败不影响任务控制；消息非 retained，当前没有业务确认或离线重试保证。
版本计数在调度器重启后重新开始；跨重启复用 taskId 时不能将上述组合视为永久唯一的执行 ID。

## 导航页只读路径查询

`PathPointPlanRequest.read_only=true`（0x0505）只返回当前任务已保存的完整路径，允许在运行或暂停中查询，沿用0x0506分片响应及request_id。不调用规划器、不切换地图、不修改任务、路径版本或执行游标；任务/地图不匹配或没有已存路径时明确返回失败。`read_only=false`保留原规划语义及运行中拒绝重规划的行为。APP导航页使用只读请求，补取失败或超时保留同任务旧路线，成功后替换。此字段需要两端配套更新。离线回归：`test/test_current_task_path.py`。

## 无相机设备的 ROS 输入

纯 Super-LIO 调度不再订阅旧 Slamware `system_status` 和
`relocalization_status`；定位就绪、质量和状态仍来自 Super-LIO 管理器。
当前公开默认配置按无相机板端设置：

```yaml
image_inputs_enabled: false
local_rtsp_enabled: false
```

前者同时关闭左右图像或深度彩图订阅，地图、里程计订阅保持启用；后者关闭本地
RTSP 服务链路。两项均在节点初始化时读取，重启后生效。有相机设备须在自己的
`scheduler.local.yaml` 显式开启这两项；Gazebo 在独立仿真覆盖配置中开启图像和 RTSP。
设备账号、端点等覆盖配置保存在被 Git 忽略的 `scheduler.local.yaml`；复制板端部署时
同时携带该设备文件，不要将它提交到仓库或用于仿真。
输入订阅验证见 `test/test_optional_ros_inputs.py`，在 ROS Noetic 环境运行，使用 mock，
不连接 ROS master 或硬件。

## 双通道通信

调度同时监听数据 8002 与控制 8003。`channel_sessions.py` 管理单平板连接组及共享大数据预算，
`sl_linka_adapter.py` 按通道准入，控制断开/遥控过期时撤销遥控，自动任务继续受既有保护。
协议 `0x0403/0x0404` 为握手/心跳/恢复/释放，需同步升级 APP；数据端拒绝运动控制。
配置、亮屏恢复、日志与受控验收见根 README 7.7。无新增 ROS 消息/服务。

控制会话心跳回复通过有界 TX 队列发送，避免接收线程等待发送锁或 socket。
`sl_linka_adapter.py` 的 `channel_close` 事件区分接收遥控超时、发送截止、对端断开、
会话替换/释放/租约失效及服务停止；先执行控制撤销，再记录关闭事件。
`channel_{data,control}_wire_wait_ms` 与 `channel_{data,control}_socket_send_ms` 分别统计
发送锁等待和 socket 写入。旧 `control_ack_wait_ms` 是两端口控制类响应的锁等待，不能当作遥控 RTT。
接收轮询100ms、控制每帧发送1秒、会话3秒门限。回归包括心跳写入受阻时遥控/停车继续接收，
以及 EOF、发送超时、接收遥控超时的原因归属；不连接真实设备。

本文档说明 `catkin_ws/src/grinder_scheduler` 目录下各文件/子目录的作用，便于开发、联调和排障。

## 原始地图取图与缓存

保存地图后的云平台上传仅包含 `loc_map.pcd`、`map.pgm`、`map.yaml`、`map_info.json`，
不上传 `plan_map.pcd` 或目录中的其他文件。本地完整资产包仍保留原文件名供 Super-LIO 使用。
云端目录仍为 `GrinderProject/maps/<mapId>/`，文件名加地图名称前缀，例如
`一楼大厅_loc_map.pcd`、`一楼大厅_map.pgm`、`一楼大厅_map.yaml`、`一楼大厅_map_info.json`。
名称中的路径分隔符、控制字符和 Windows 文件名非法字符替换为下划线，名称前缀最多 80 个字符；
名称为空时使用地图 ID。上传版 YAML 的 `image` 和元数据的 `files`、对应资产路径同步指向新文件名，
这些转换只发生在上传内容中。已有云端旧文件不自动删除，地图改名后的旧文件也不自动清理。
离线回归：`test/test_platform_integration.py`。

平台地图 multipart 上传使用明确的 Content-Length，文件按 64 KiB 分块读取发送，
不再将 PCD/PGM 整体读入内存或拼接完整请求体；上传失败仍由现有任务流程报告。

`map_grid_utils.py` 不依赖 ROS。保存地图的 MapRequest PNG 直接从 PGM 以 LUT
映射为底图，不再经过 OccupancyGrid 整数列表往返；任务结果的原始地图快照复用同一条路径。
规划/导航仍使用原来的栅格坐标方向。RosDataBridge 用 `numpy_msg(OccupancyGrid)` 接收地图，
保留接收缓冲上的只读 int8 数组视图，不先解成 Python 元组，也不在取图时再次遍历转换。
同一进程同一地图话题的其他订阅也必须使用相同的 NumPy 消息类；独立模式管理器进程不受影响。
若将 NumPy 数据发布为 ROS 地图，Publisher 同样应声明 `numpy_msg(OccupancyGrid)`。
MapService 持有原始数组；保存地图通过 `set_raw_grid(source, grid)` 直接交付元数据和只读数组，
不创建 OccupancyGrid 整数列表。合成、擦除前复制为可写 int16，彩色叠加逻辑保持原样。
兼容入口仍接受普通 ROS 平面整数序列，仅在交付时转换一次；生产实时入口不依赖它。

实时转换的消息身份缓存已移除，消息/MapService的数组引用负责快照生命周期，
新实时帧不会挤占离线栅格。保存图像4项/32MiB、保存栅格4项/32MiB、编码负载8项/32MiB。
这些缓存同时限制条数和保留数据的估算字节。超大项仍可处理，
但不进入缓存；上限不包含正在处理的请求及其他业务内存。同一键的并发构建合并，
耗时转换期间不持有全局缓存锁。保存文件以路径、设备/inode、mtime_ns、ctime_ns和大小
校验，并在读取前后复查；删除不复用旧缓存，项目保存/删除也主动清理缓存。
仅缓存图像/栅格/编码字节，每次请求重新分片并填写 request_id、snapshot_id、地图版本及位姿信息。

`map_preview_grayscale` 默认 `false`，经平板和任务结果接收平台核对后可开启。
只影响原始底图 PNG/JPEG，不影响带区域叠加的彩色预览；关闭时维持旧三通道像素路径。
参数可通过 scheduler.yaml、本地覆盖或 scheduler.launch 同名参数设置，launch 参数留空时
保留 YAML 值。没有修改 cloud_to_occupancy_grid 的建图/发布频率。

细分指标：`map_saved_file_read_ms`（PGM读取）、`map_saved_gray_to_grid_ms`、
`map_colorize_ms`
（LUT与实时图翻转）、`map_resize_ms`、`map_png_encode_ms`/`map_jpg_encode_ms`。
`map_payload_cache_hit_total`/`map_payload_cache_miss_total` 统计编码缓存，保存图像另有
`map_saved_cache_*`。`map_saved_grid_to_list_ms`、`map_grid_convert_ms`、`map_grid_cache_*`
随对应链路删除而下线。命中不重复记录转换/编码耗时，因此须结合计数解读；
`map_load_ms`、`map_build_ms`、`map_request_total_ms` 等外层指标继续保留。

`socket_io.py` 将100ms接收轮询与发送总期限分离。数据通道每帧发送默认2秒
（限制0.1～5秒），控制通道默认1秒（限制0.05～1秒），分别配置
`sl_linka_data_send_timeout_sec` 和 `sl_linka_control_send_timeout_sec`。
非阻塞发送期间检查会话有效性，超过期限关闭连接，不能在部分帧后直接重发整帧。
遥控指令有效期为1秒，断线停车及急停保护保持原样。

离线验证：`test/test_map_request_payload.py`、`test/test_numpy_map_transport.py`（ROS生成消息）、`test/test_socket_io.py`、
`test/test_dual_channel.py`、`test/test_continuous_manual.py`。实际背压用目标Linux环境验证；
Windows回环会缓冲完整写入，对应3项背压用例在Windows跳过。

## 磨盘轨迹覆盖面积

每个 execution_id 建立一份覆盖记录。同次执行的多遍、折返、绕柱和暂停恢复共用一份记录。独立启动分别计算，包括停止后重新启动。平板按执行 ID 去重并相加，跨午夜或跨月的整次面积归到开始日。导航页今日与累计面积使用保留的记录（包括运行中采样值），作业统计按已结束记录汇总。删除记录会减少面积，旧记录不回算。

按 APP 的圆头笔画取直径 0.90 m，盘心为车体轮廓最前端向后 0.45 m、左右边界的中点。调度按定位姿态换算世界坐标，把相邻盘心之间的扫掠区域写入 1 cm 位图，按格心是否落入区域计数。结果表示几何覆盖估算，未裁剪到计划区域，也不能证明研磨质量。计划面积和按路径进度估算的计划剩余面积单独显示。

仅在自动作业段、行走放行且磨盘使能和非零转速指令有效时采样。暂停、连接段、静止关盘或定位异常会断开笔画。板端独立采样，平板断开不影响计数，重连后可能只看到部分轨迹。定位数据缺失、跳变或超过 8192 个分块（位图净容量 64 MiB）时标记 coverage_partial，平板用 ≥ 提示。内存位图在结算时释放，最终面积随任务记录落盘。异常退出后未结算记录仅保留上次写入值，重启后标为不完整，不跨进程续算。

## 独立作业时间累计

`work_time_statistics.py` 将任务起止经过时长（含暂停，不含手动遥控/空闲/服务停机）独立保存在
`persist_state_dir/work_time_statistics.json`，不受 `persist_runtime_task_state` 或历史删除影响。
今日值按板端本地午夜切分；累计值为全部日期之和。APP从历史响应JSON根对象中的
`work_time_statistics` 读取秒数，即使 `records=[]` 或查询带地图/日期过滤，计数仍为设备全局值。
面积仍使用原有历史口径，本次不改变面积统计。

首次部署从尚保留的历史迁入有效的开始/结束时长，同一执行ID只迁一次；后续启动只读独立计数，
不再根据历史重新求和。已经删除的旧任务和无有效结束时间的任务无法恢复为完整累计值。
缺失计时保留 `incomplete_record_count`，APP以“≥”和“计时不完整”标明下界；删除遗留任务也不清除此标记。
升级前应保留现有 `task_registry.json`，不要先清空历史或整个状态目录。

任务开始、结束与结果图片生成解耦；结果材料失败不影响独立计时停止。计时基于进程单调时钟，
写盘由独立线程处理，每5秒及开始/结束时唤醒，原子替换并fsync，空闲无变化时不重复写盘。
正常关闭等待保存；突然掉电仅恢复最后成功检查点，不把停机间隔加入累计，可能未落盘的尾段
（通常不超过5秒，磁盘阻塞/故障时可能更长）标为不完整。重启不自动恢复任务时钟。

损坏或不支持版本的独立文件会明确返回不可用，绝不静默清零/从剩余历史重建；写盘失败保留旧文件并后台重试。
计数不可用时拒绝删除历史，以保留迁移/恢复来源。备份和迁移设备时应同时保留独立计数文件，
不提供普通历史删除入口清零它。修改运行代码需同时更新 `scheduler_node.py` 和新模块；无新增ROS消息或protobuf字段。

离线验证：`python3 -m unittest discover -s catkin_ws/src/grinder_scheduler/test -p test_work_time_statistics.py -v`。

## 1. 目录结构与作用

```text
grinder_scheduler/
├── CMakeLists.txt
├── package.xml
├── launch/
├── config/
├── msg/
├── scripts/
├── src/grinder_scheduler/
├── test/
└── README.md
```

## 2. 顶层文件

- `CMakeLists.txt`  
  Catkin 构建配置。定义消息生成、安装脚本、依赖链接等。

- `package.xml`  
  ROS 包元信息与依赖声明（编译依赖、运行依赖、版本、维护者等）。

## 3. 子目录说明

## 3.1 launch/

- 存放调度系统启动文件（`.launch`）。
- 常见用途：
  - 启动调度节点；
  - 组合启动底盘驱动、导航、雷达相关节点；
  - 暴露可配置参数（如 IP、地图路径、是否启用导航等）。

## 3.2 config/

- 调度程序 YAML 配置目录。
- `scheduler.yaml`：受控公共默认配置，外部服务默认关闭。
- `scheduler.local.example.yaml`：无凭据的设备覆盖示例。
- `scheduler.local.yaml`：可选的本地覆盖，被 Git 忽略且不随 Catkin 安装；
  真实启动脚本自动发现，直接 roslaunch 使用 `scheduler_local_config:=绝对路径`。
- 典型内容：
  - 机器人参数（宽度、长度、路径间距、转弯半径等）；
  - 运行时策略参数（话题名、频率、功能开关、持久化路径等）。

## 3.3 msg/

- 自定义 ROS 消息定义目录（`.msg`）。
- 例如：
  - `SchedulerStatus.msg`：调度状态发布结构；
  - `MapPreviewMetadata.msg`：地图预览元信息结构。

## 3.4 scripts/

- 可执行脚本入口（通常包含 ROS 节点启动脚本）。
- 常见是将 `src/grinder_scheduler/` 中核心 Python 模块通过脚本方式运行。

## 3.5 src/grinder_scheduler/

核心业务代码目录（Python 模块）。

- `scheduler_node.py`  
  调度主节点。  
  负责：
  - 任务配置/任务控制（TaskConfig/TaskCommand）；
  - 路径规划请求与状态推进；
  - 地图管理（保存、查询、删除、切换、预览）；
  - 与导航、底盘、雷达、SL-LinkA 协议的总调度逻辑；
  - 状态上报与本地持久化（map/task registry 等）。

- `models.py`  
  数据模型定义（任务配置、路径模型、状态模型等），用于统一内部结构体。

- `planner_adapter.py`  
  规划器适配层。把调度输入转换为规划器可用输入，并标准化输出路径结果。

- `map_service.py`  
  地图数据处理服务。包含地图叠加区域管理、地图预览相关处理等。

- `ros_data_bridge.py`
  通用 ROS 数据桥接层。接收地图、里程计和相机帧，适用于 MID-360＋Super-LIO 等数据来源。

- `sl_linka_adapter.py`  
  SL-LinkA 协议适配入口。解析协议消息并分发到调度处理函数。

- `map_catalog_response.py`  
  地图查询返回拼装工具（如 MapCatalogResponse 填充、缩略图预算控制）。

- `local_rtsp_server.py`  
  本地 RTSP 服务封装（配合 mediamtx/ffmpeg），用于视频流转发。

- `media_streamer.py`  
  媒体流推送状态管理，维护流在线状态与流地址信息。

## 3.6 test/

- 测试或联调用脚本目录（若存在）。  
- 用于本地开发验证，不属于线上运行主链路。

## 4. 运行主链路（简要）

1. 上位机/安卓通过 SL-LinkA 下发请求；  
2. `sl_linka_adapter.py` 解析后调用 `scheduler_node.py` 对应处理函数；  
3. `scheduler_node.py` 调用地图/规划/底盘/导航接口执行；  
4. 通过 TaskStatus/DeviceStatus/MapCatalog 等消息回传状态与结果。

## 5. 常见排查入口

APP 未指定规划起点时，路径从当前车位出发；区域未指定起点时不再自动补外接矩形左上角。
用户指定的区域起点作为覆盖入口，车位到入口的连接段也包含在无任务 ID 的路径预览中。
旧地图里未记录来源、且恰好等于旧默认左上角的起点按自动值忽略，以消除正矩形和倾斜区域的差异。
若旧地图的这个角点原本是手工指定的，需要重新设置一次；新编辑使用内部 `start_pose_explicit`
标记保留用户选择，保存和重新加载后仍有效，不改变协议。

手动停止后，在同一调度进程中再次开始同一任务，可恢复停止时的路径进度和往返方向。
停止先清零运动并关闭磨盘，不将未完成轮次标记为完成；重复停止保留同一个检查点。
地图修订、几何和任务配置未变时复用原路径，并将位置投影限制在停止时的执行段。
需要重新规划时，用原路径推导当前/下一条未完成作业线的方向，跳过已经完成的区域和轮次；
只缩短中断轮次，后续完整轮次仍使用原起终点。连接段和转弯朝向不作为扫描方向。

检查点保存在当前调度进程的内存中。同一任务使用原有 0.5 米停车位置匹配。
APP 重开研磨页面产生新任务 ID 时，板端只有在地图版本、对齐角、选区、轮次及规划输入均匹配，
且没有显式起终点时才尝试接续。车体到未完成作业线的保存起点不得超过 0.20 米或线距的四分之一
（取较小值），车头与该线行进方向的夹角不得超过 45°。已确认的续跑预览在启动前会再次核验，
条件变化时要求重新预览。完成任务后清除检查点，新规划按区域配置的 `x/-x/y/-y` 开始。
`TaskConfigModel.continuation` 是规划内部数据，不修改协议、区域配置或 APP 中保存的方向。

- 任务不启动：优先看 `scheduler_node.py` 中 `handle_task_config` / `handle_task_command`。  
- 地图查询异常：看 `handle_map_catalog_request` 和 `map_registry` 持久化文件。  
- 路径预览异常：看 `handle_path_plan_request`、`planner_adapter.py`、预览图生成逻辑。  
- 底盘无动作：看 `cmd_vel` 转发、底盘驱动话题连接和 `chassis_driver` 日志。

任务开始需要匹配当前任务 ID。执行中拒绝重复开始、替换任务配置和通用 RPP 写入，继续只针对当前暂停任务。
停止后的续跑仍使用开始命令和已有检查点。地图预览与指标查询读取请求指定的地图，活动地图绑定不变。
RPP 部分更新按照 Protobuf 字段号选取写入项，零掩码仍表示完整快照。

规划器加载失败、选中的区域无法生成作业线或连接路径不可用时，规划请求返回失败。
区域级错误在现有响应 `message` 中携带区域 ID 和原因。旧版本保存的路径会在首次启动任务时重新规划。
连接段使用规划栅格校验，图纸仍只在规划输入中合成。

## 5.1 稀疏全局路径与局部导航段

`planner_adapter.py` 对 MST27 固定设置 `output_point_spacing=0`，使用 `path_geometry.py`
只移除语义相同且同向共线的中间点，保留转折、回退、连接/区域/轮次边界。
全局 ROS/协议路径是关键点折线；旧协议 `output_point_spacing` 保留兼容，不再补全局点。

`scheduler_node.py` 的方向段以边为单位推进，共享边界点。切片和进度投影按弧长二分定位当前窗口；
工艺状态使用当前所在边，任务进度按路径米数计算。续跑检查点仍以原路径和弧长恢复。
中间段交接允许距下一段起点 0.12 米，与 RPP 的 `goal_dist_tol: 0.12` 配合，
避免导航已到达停车而调度仍等待毫米级进度；最终任务完成仍使用原有到达判据。
`active_segment_point_spacing` 默认 0.3 米、最小 0.01 米；逐边采样不会越过中间角点。
路径/版本/窗口/间距改变才重建局部 ROS Path，周期发布继续使用同一结果。

离线测试 `test_sparse_segments.py` 覆盖边界插值、方向段完整性、属性切换、转弯合段、
续跑、缓存及间距校验；`test_sparse_planner.py` 对照 Python/C++ 后端稀疏/密集输出的
几何、长度、轮次和全线碰撞检查。`test/benchmark_sparse_segments.py --baseline-ref <提交>`
使用同一输入对比旧版切片/投影；本机微基准不能代替板端或控制器实测。

## 5.2 连续手动控制的接收隔离

`sl_linka_adapter.py` 的普通控制业务使用独立有界 FIFO，满时返回失败，不能把已排队的
开关操作静默覆盖。急停解除可等待服务，但不再阻塞 TCP 接收；急停触发仍立即处理。
手动非零最新值队列、独立零速队列保持不变，请求有效期为1秒。
所有异步控制绑定连接有效性，断连或会话替换后，在途业务不能恢复发布旧非零输出。
`test_continuous_manual.py` 用真实本机 TCP/Protobuf 验证普通控制阻塞期间仍持续应用遥控、
松手优先停车及业务队列有界拒绝。不修改超时门限，不以缓存旧速度代替新控制输入。

## 6. 板端日志与轻量指标

`grinder_scheduler` 初始化默认日志等级为 WARN，保留警告及错误，下面的 INFO 抽样和耗时日志默认不输出。
排查时可调用 `/grinder_scheduler/set_logger_level`，将 `rosout` 调回 `info`；重启后恢复 WARN。
`robot_diff_drive.launch` 单独为 move_base 加载 `cfg/rosconsole_navigation.config`，默认 ERROR，
同时适用于 TEB/RPP；其余节点不继承该配置。定位、通信和碰撞保护仍按原逻辑运行。
这两个等级不控制 Python `print`、Livox SDK 自身日志、原始485文件或指标JSON。

`sl_linka_adapter.py` 默认每秒只记录一帧 RX 帧头样本，每 60 秒输出接收量统计。异常仍按原有 WARN/ERROR 日志记录。诊断时可在启动参数中设置 `sl_linka_rx_diagnostic_logging:=true`，结束后恢复为 `false`；该开关只记录帧头，不解析或记录 Protobuf 载荷。

`metrics_registry.py` 在各进程内维护计数器、Gauge、固定毫秒桶直方图和最多 128 条事件。`metrics_exporter.py` 每 10 秒将当前快照原子替换为一个 JSON 文件。协议收发线程和地图构建函数不会直接写指标文件。计数器为进程启动以来的累计值；直方图的 `buckets_ms` 与 `histogram_bucket_limits_ms` 一一对应，`over_max_ms` 表示超过最大桶的样本数。

启动示例：

```bash
roslaunch grinder_scheduler scheduler.launch enable_metrics_node:=true metrics_export_dir:=/tmp/grinder_metrics
```

默认会导出 `grinder_scheduler.json` 和 `super_lio_mode_manager.json`。可选系统采样节点 `grinder_metrics.json` 每秒采样 CPU、内存和进程数量，每 10 秒查询一次 ROS 节点数。文件名固定且只保留最新快照，不会因重启或长期运行无限增长。长期留档可由外部采集程序定期复制快照。`metrics_export_enabled:=false` 可关闭调度器和模式管理器的指标导出；`metrics_export_interval_sec:=30` 可降低写盘频率，需要每秒快照时可设为 `1`。

常用指标：`sl_rx_frames`、`control_queue_wait_ms`、`ordered_queue_wait_ms`、`map_build_ms`、`map_chunks_built`、`map_chunks_sent`、`super_lio_start_mapping_*`、`super_lio_save_map_*`、`super_lio_start_localization_*`、`super_lio_localization_ready` 和 `super_lio_timeout`。其中 `map_chunks_built` 表示已构建，`map_chunks_sent` 只统计发送调用成功的分片，不代表 APP 已确认接收。

地图请求的耗时可分开查看：`map_load_ms`、`map_grid_convert_ms`、`map_colorize_ms`、`map_vertical_flip_ms`、`map_resize_ms`、`map_png_encode_ms`、`map_chunk_serialize_ms`。`map_build_ms` 覆盖整个构建函数。当前没有旋转处理，`map_vertical_flip_ms` 是上下翻转；原尺寸输出不会产生 `map_resize_ms` 样本。原始栅格编码走 `map_grid_encode_ms`，不会产生 PNG 指标。

发送侧的 `map_frame_pack_ms`、`map_socket_send_ms` 是单分片样本；`map_send_total_ms`、`map_socket_send_total_ms`、`map_request_total_ms` 是单次地图请求样本。`map_send_total_ms` 包括帧打包、发送锁等待与 `sendall` 阻塞，`map_socket_send_total_ms` 是所有分片 `sendall` 耗时之和，`map_request_total_ms` 从开始构建算到最后一片发送调用返回。它们都不代表 APP 已收到或重组完成。

`scheduler.launch` 的指标快照默认写到 `/tmp/grinder_metrics/grinder_scheduler.json`；Super-LIO 模式管理和可选系统采样节点分别写同目录中的 `super_lio_mode_manager.json`、`grinder_metrics.json`。`start_grinder_super_lio_base.sh` 的普通控制台日志写到 `catkin_ws/logs/super_lio_base_时间戳/scheduler.log`，ROS 自身日志仍在 `~/.ros/log/`。指标文件只保留最新快照；需要历史曲线时应由外部程序定期采集。

### APP 系统状态遥测

调度器通过既有 DeviceStatusReport 增加左右电机故障码（可选 int32 字段26/27，值保持底盘 int16 原值）及 SystemHealth 消息（字段28）。仅在底盘反馈3秒内且已连接时发送故障码；旧驱动缺字段则不发送，不能将缺失值当作0正常。

`system_health.py`独立线程每秒采集CPU差分占用率、CPU/SoC温度、基于MemAvailable的内存占用、运行工程所在磁盘空间和开机时长。状态发送线程只读缓存；首个CPU差分样本及读取失败项不填字段，超过5秒无成功采样时不填资源消息。该只读链路不修改使能、速度或急停。APP须同步更新协议解析；旧APP忽略新增字段，新APP连接旧板端显示未提供。部署需要一起更新scheduler_node.py、system_health.py、Python生成协议文件并正常重载调度器；不需要修改ROS消息或底盘寄存器布局。

纯Python回归：`python3 catkin_ws/src/grinder_scheduler/test/test_system_health.py`。设备运行期间只读验证资源可用性不能替代更新后的端到端验收。

系统状态页面采用2秒刷新后，资源线程改为2秒采样/5秒缓存过期。SystemHealth字段9～11新增板端蜂窝信号百分比、连接状态、接入制式。ModemManager只读命令每条400ms超时，仅单个明确设备且SignalQuality标记recent时报告信号值；无工具、无设备、模糊多设备、缓存信号或外置路由器无接口时不填百分比。该诊断不会拨号、发AT命令或修改无线配置。数据含义见[官方SignalQuality说明](https://www.freedesktop.org/software/ModemManager/doc/latest/ModemManager/gdbus-org.freedesktop.ModemManager1.Modem.html)。APP链路RTT利用既有会话ACK测量，无新增设备控制请求。

### 绕柱重复磨削

路径压缩和起点处理完成后，调度按最终路径弧长识别孤立柱附近的重复作业。以同区同遍的前序工艺直段为参照，按两条盘心轨迹在作业方向同一位置的横向间距判定。默认磨宽 0.90 m，盘心间距不超过 0.30 m，相应重叠宽度至少 0.60 m。连接到重合直段的斜切绕入和回正也在间距边界截取，独立横穿保持工艺转速。动作表记录 A、B 位置及所需前序区间。导航路径和 APP 协议沿用原有接口。

绕柱识别也使用本次规划中选为「避开」的图纸地基。`aligned_obstacle_max_extent` 默认 4.0 m，图纸地基按外扩前的地图坐标包围框判断尺寸，额外间距用于扩大沿路径查找重叠的范围。图纸矢量只参与这次规划，不写入占据地图或导航代价地图。

在 `scheduler.local.yaml` 的 `pillar_grinding` 下设置以下参数。默认模式为 `off`。`observe` 生成动作表并在 `/diagnostics` 报告候选长度、可降速长度及反馈状态。`active` 还需要以下标定和独立反馈。

| 参数 | 用途 |
| --- | --- |
| `effective_width_m` | 默认 0.90 m。按实际地面、磨料和工艺校验有效磨宽 |
| `max_track_gap_m` | 两条盘心轨迹的最大横向间距，默认 0.30 m，可设得更小 |
| `disc_center_x_m`、`disc_center_y_m` | 相对定位运动中心的盘心偏移，前向和左向为正。零偏移也要显式配置 |
| `low_rpm`、`restore_seconds` | 低速指令默认 100 RPM。带载升回工艺转速的实测上限用于反馈超时检测 |
| `actual_speed_source` | 默认 `joint_state`。仅当本机实际带载测试确认 `0x4012` 的读值跟随盘轴实际 RPM 时，设为 `verified_chassis_status` |
| `actual_speed_topic`、`actual_speed_joint` | 使用独立盘轴反馈时的 `sensor_msgs/JointState` 话题和关节名。使用 ROS 时间戳、实测角速度 rad/s |

前序区间在定位有效、车辆沿作业线连续通过且有新鲜的非零实测盘速时计入完成记录。位姿和盘速各自检查新鲜度。再次通过时，首帧有效位姿越过 A 就一次下发 100 RPM，越过 B 就一次下发当前工艺转速。B 后按带载实测上限和反馈容许时间核对目标与实测 RPM。超时沿用任务安全暂停。若在低速或恢复期间暂停，续跑先恢复并确认工艺转速，再开放导航轮速。同一动作表、区域、遍次及工艺保留完成记录，重规划和工艺变更重新核验。

现场在观察模式核对 A、B 和带载切换时间，并确认 100 RPM 可稳定带盘后再启用控制。规划调试 JSON 在原有调试保存开启时附带 `pillar_grinding` 动作表。离线回归见 `test/test_pillar_grinding.py`。

现场日志中，`pillar_plan` 记录柱数、候选长度、可降速长度及未命中原因，`pillar_state` 记录实际执行条件变化。规划有候选仍须同区同遍的先磨证明，且主动控制已启用。

### 自动磨盘与起转核验

U 型换行按 RPP 上报的两个角点分别调整转速，默认比例 80%，中间横段恢复工艺转速。普通静止保护默认 3 秒。仅当速度命令和匹配的角点消息都新鲜时，保护等待窗口可延长至 `disc_control.corner_idle_limit_sec`（默认 5 秒）。有新鲜轮速里程计时，非零指令还需有运动反馈。事件见 `disc_idle_stop` 和 `disc_motion_resume`。

`disc_control.verify_start` 默认关闭。启用前先校准上文的独立盘轴反馈或核验底盘转速，并评估原地起转对地面的影响。测速配置可独立于绕柱模式使用。进入正转速作业段、恢复作业时，先禁止导航驱动，要求下发后两组时间递增的底盘目标和测速样本符合要求。允许偏差由 `disc_control.rpm_tolerance` 指定（默认 40 RPM）。超过 `start_timeout_sec`（默认 12 秒）仍未通过则暂停关盘，查看 `disc_start_result` 区分缺反馈和未达速。绕柱低速中断后优先执行原有恢复核验。

### 历史浏览与区域工艺参数（2026-11-02）

历史轨迹页只查询记录、实际轨迹、底图和尺寸，不再通过 PathPointPlan 重新规划。没有归档规划路径时明确显示仅有实际轨迹；板端执行活动、RUNNING或PAUSED期间拒绝外部规划，避免改 task_id、切图或把状态改成READY。

每个作业区域独立拥有一套工艺，身份为 `(map_id, region_id)`。工艺类型、磨料、混凝土强度、压力、行走速度和磨盘RPM，保存在地图overlay的 `regions.work_regions[].process_settings`；不再保存/采用地图共用工艺。
工艺编辑页只修改当前工作区草稿；保存工作区时，以确定的region_id提交 SettingsWriteRequest.process/process_map_id/process_region_id，并等待精确ACK及区域回显。保存失败不会标记工作区完成。新地图保存时复制所有区域及各自工艺；复制失败不能报告全部保存成功。区域改名/修改几何保留自己的工艺，删除区域同时删除其工艺。
MapRegionPointResponse.work_regions[].region.process 返回各区域工艺，APP按map_id与region_id恢复各自草稿，不从邻区或地图共用值补齐。

任务启动先校验参与区域工艺并复制为执行快照，从当前实际路径进度对应的区域恢复速度与RPM；缺失工艺的区域明确阻止启动，需在APP重新确认并保存。旧地图/旧区域不会自动继承先前错误的地图共用工艺或手动遥控速度。
运行中按当前路径投影点的region/lap选择工艺，不按前视目标点提前切区。同一区域重复轮次沿用该区域工艺。启用 `disc_travel_spin_enabled` 时，自动连接段在导航使能前下发 `disc_travel_speed_rpm`（默认 300 RPM）并使能磨盘，进入研磨段后切到工艺转速。手动前进、后退和转向只控制轮子，磨盘通过 APP 独立控制。
同一作业区同一遍的相邻反向作业线之间，调度匹配 `/rpp/line_corner_activity` 上报的两个 U 型换行角点。每个角点在 RPP 限速接近、制动停稳、对齐和起步阶段，按 `disc_uturn_speed_ratio` 缩放当前工艺或任务临时设定转速。默认 0.80，可在 `scheduler.yaml` 设置，单机可用 `scheduler.local.yaml` 覆盖，重启调度后生效。有效范围为 (0, 1]，1.0 表示不降速。两角之间的横向磨削按设定转速执行。磨盘静止保护继续生效，绕柱低速和实测转速恢复确认优先。
切区先关闭轮速转发并清零，再应用区域速度与磨盘RPM，成功后恢复；失败暂停，STOP/急停可撤销在途切换。恢复任务前也先核对当前位置区域工艺。切区不重新读地图文件。
TaskRuntimeSettings的显式临时任务参数保持更高优先级；切区更新其恢复基准，结束临时设置后回到当前区域工艺。普通遥控设置不修改区域工艺；运行/暂停期间全局底盘设置及工艺编辑仍拒绝。
APP 导航页的磨盘调节可为本次任务设定掉头角点比例。主动绕柱低速控制启用时，同一弹窗也可调整绕柱重复通行 RPM，各遍次符合条件的区间共用该设定。绕柱低速在经过 A 时锁定，本段按原目标确认并在 B 恢复，新 RPM 从下一次低速动作生效。任务结束后恢复调度默认值。
压力等元数据仅保存/显示，现有底盘执行链实际下发行走速度和磨盘RPM；速度仍受导航安全上限约束。

需配套更新APP与板端。旧区域须逐个确认保存工艺。本次仅源码和离线验证，未部署、未安装、未进行实机作业验收。
回归：scheduler `test_history_process.py`、`test_execution_settings.py`、`test_task_runtime_parameters.py`、急停/续跑回归；APP `core:tcp/MapProcessSettingsTest`、`feature:map/MapProcessSettingsTest`。


## DXF 图纸地基独立障碍层

`drawing_obstacles.py` 管理地图向量 JSON、分片草稿、pending 保存日志和任务版本授权；`drawing_scheduler.py` 接入现有保存、查询、任务门禁及路径检查。协议 `0x053A/0x053B`，必须配套更新生成 SDK。APP 负责 ASCII DXF 解析、配准和地基选择，板端复核控制点残差、多边形和地图绑定；确认页只做几何检查，划分工作区后的原有预览才规划。

图纸保存于 `persist_state_dir/drawing_layers/<map-id-sha256>.json`，仅在全局规划请求的栅格副本上合入，绝不写 MapService、overlay.npy、原始或导航 PGM，不改变局部 costmap、扫描或 RPP。建图预览、任务规划、任务启动和恢复均不追加图纸专用的路径/起步连接/车体包络复检；图纸边界及膨胀仍合入全局规划栅格，规划算法原有碰撞处理保持不变。旧普通禁区和任务障碍仍走原有逻辑。地图几何/原始资产变更使层失效，默认阻止任务；明确跳过仅绑定该地图、任务和图纸版本，停止/结束撤销。

保存地图的图纸绑定直接读取对应保存栅格的几何，不使用启动时尚未就绪或属于其他地图的 MapService。底图未就绪不会持久化为图纸失效；旧版误标为“地图底图或坐标几何发生变化”的图纸，仅在完整几何和非空原始地图版本均匹配、且没有 pending/损坏状态时自动恢复，不改控制点、变换或图纸版本。

上传单片48KiB、总量8MiB，SHA-256校验；半包5分钟、完整草稿24小时。最终地图保存前先持久化pending，保存成功再发布版本；相同request_id可重试，重启后pending也支持原请求重试。中断/pending期间禁止启动，地图几何改变须重新对齐。两个文件保存不是跨文件原子事务。关闭现有persist_state_enabled时图纸不能跨重启保留。

草稿检查保留几何合法性和地图绑定校验，不生成逐地基全图 mask、不做净距检查；
后续路径规划在合入地基障碍的栅格上执行原有碰撞检查。

离线回归逐文件运行：`test/test_drawing_obstacles.py`、`test/test_drawing_integration.py`、`test/test_drawing_planning.py`，另跑 `test_live_map_save.py`、`test_planner_preprocessing.py`。纯编辑环境需NumPy、OpenCV、protobuf及规划器测试依赖；scheduler/chassis源码目录和Python SDK加入PYTHONPATH。真实ROS/运动急停回归需Linux与Catkin，Windows缺少termios，不能代替实机验证。

未部署硬件。现场须用真实二维基础DXF独立校核配准点外的位置、车体转弯/起步连接、窄通道、地图失效、保存中断恢复和原有禁区；核对发布前后PGM/overlay哈希不变。完整APP交互及现场清单见配套APP仓库 `docs/drawing_obstacles.md`。

区域查询超过65000字节时在原0x052F响应上分片回读，单片48KiB、总量16MiB、独立transfer_id及SHA-256；APP校验完整快照后一次发布，断线清理半包。小响应保持原格式。测试覆盖分片顺序/重复/损坏/过期及完整地基回读。


## 固定地图编辑草稿（2026-11-04）

APP 扫描页“下一步”使用 `MapDraftRequest/Response (0x053C/0x053D)`：先在 LIO 帧边界冻结处理，二维 mapper 等待最后发布的扫描并完成当前回环重投影，再保存 PCD、PGM、YAML，确认建图组已停止后才进入编辑。二维投影算法、分辨率和高度范围不由本功能修改。

- `FREEZE` 创建固定 `draft_` 地图 ID；草稿不进入正式目录响应、不上传云端，也不能启动作业。需要 `persist_state_enabled: true`。
- `QUERY` 查询最新未发布草稿，`RESUME` 激活它；正常退出不放弃，重新进入继续使用同一底图。`RESTART` 由扫描页的「重新扫描」触发。板端先停止当前建图再开启新会话。旧草稿资产保留，旧编辑不会套用到新地图。相同请求编号重试时，已完成的重新扫描只执行一次。APP 通过草稿查询响应的 feature_version ≥ 2 确认板端支持重启正在运行的建图。`DISCARD` 放弃草稿但不自动删除资产。
- 编辑、图纸校验、路径预览、区域工艺和保存请求携带固定底图 revision 与编辑版本。旧版本拒绝，重复编辑请求返回已提交结果，不重复增加版本。
- 编辑层保持独立；每次确认的编辑先写不可变状态快照，再原子更新 `.map-edit-drafts.json` 中的指针和幂等回复。每份草稿保留当前及上一份完整编辑快照，避免全栅格快照随操作无限增长。
- 最后 `MapSaveRequest` 发布当前草稿：先确认元信息、编辑层和图纸层已持久化，再提交发布状态，之后才允许目录可见及云端上传。发布与导航加载分开；不自动启动定位、不自动切换导航地图。
- 最终保存使用扫描页返回的固定草稿 ID 和最新编辑绑定。板端收到错指向的保存请求时保留当前草稿，可重新打开后发布。
- 草稿底图直接读取捕获资产包中的 PGM/YAML，避免使用桥接节点最后一次接收的另一帧。新扫描清空桥接缓存并拒绝前一会话的迟到地图。

APP 需要同步升级协议。APP 本地尚未提交的擦除、撤销记录、工作区编辑和地图名按草稿 ID/底图 revision 保存；已确认编辑以设备端状态为准。换平板时只恢复设备已确认的内容。本流程不修改实时避障算法；停止建图组后不会假定 `/scan` 或位姿仍在发布。现有回环三维保存坐标一致性限制仍需按根 README 的说明验证，本改动不改回环后端。

离线回归：`test_map_edit_drafts.py`、`test_live_map_save.py`、`test_super_lio_mode_manager.py`、`test_history_process.py`、`test_drawing_*.py`。Linux 构建 `PROFILE=mapping`；独立 ROS 验证运行 mapping 包 `test/test_mapper_freeze_ros.py`，只启动端口11379的私有 master 和合成点云 mapper，不连接实车。


图纸校验数值精度修复（2026-11-04）：MapChunk/Pose2D的原点、朝向及分辨率以float32传输，APP再写入DrawingMapBinding的double字段。几何比较须识别这种量化往返，不能将-43.6与-43.599998474121094判成底图变化。只容许相同float32编码且有上限的舍入差异（原点不超过1mm、朝向不超过0.001度，分辨率保持原阈值）；尺寸、坐标系和资产版本仍校验，非有限值拒绝。`test_drawing_obstacles.py`覆盖该实测值、草稿提交全链路、真实变更和大坐标量化混叠。修复后运行中的调度进程需要加载新代码，APP可重新检查，无须因该误报重选控制点。

## 平板日志管理

APP「机器人设置 → 软件设置 → 日志管理」按启动时间查询受管归档。SL-LinkA 0x053E/0x053F 通过已配对的数据连接承载列表、ZIP 打包、按偏移读和释放临时包。列表的大小是原始文件大小。每次启动导出一份 ZIP，批量下载按份处理。

- 已结束启动导出全部保留的普通文件和已完成分卷。ZIP 内的 manifest.json 记录归档标识、设备主机名、导出时间和各文件范围。活动启动导出诊断快照，优先包含任务事件，每文件最多取末尾 16 MiB，最多 128 个文件、合计 64 MiB。
- 数据块为 48 KiB，受现有数据通道批量带宽限制。APP 对完成的文件验证总长度与 SHA-256，保存到系统 下载/Grinder/ 后释放板端临时包。
- 板端同时只打包一份。ZIP 和打包中的临时文件共用 8 GiB 导出缓存，保留至少 256 MiB 起始剩余磁盘空间。缓存到期回收，未完成下载可在当前调度进程及缓存有效期内续传。受管日志保留仍按 400 份或 30 GiB 清理，手动清理也保护运行中的受管归档和正在打包的源归档。
- APP 与板端需同步更新以使用下载功能。离线验证见 test_log_archive.py、test_dual_channel.py 和 scripts/test/test_grinder_logs.py。

受管启动会在同一个启动目录下记录 `rs485/` 的原始收发帧和 `indicator_events.log`。灯带节点记录首次判定以及状态、输入、USB 应答或错误变化，包含原因、磨盘使能、手动活动和 USB 序号。运行快照在容量限制内优先保留任务事件、灯态事件、首份 485 原始日志和最近的 485 数据。已结束的归档包含全部保留的分卷。独立底盘启动仍可通过 `rs485_raw_log_file` 指定日志位置。

## S1 地图目录与离线盘点

数据口协商目录 v1 后，可显示本机地图文件状态和本地发布编号。板端使用配置的 `platform_project_id`、`mqtt_dev_code` 与地图 ID 区分索引。未指定项目时保留未绑定身份。旧表中的保留 LIVE_MAP 条目加载时在内存中过滤，下次正常保存再清理。目录读取不回填旧表。上传时单独构造四文件展示副本的清单，不覆盖本地 map_info.json，也不推进云端确认。保留 v2 的 taskBindings 键，仅导出绑定标识、选区、轮次、活动区域和更新时间，不导出 task_result、结果图片和轨迹。上线前核对旧平台对这些字段的依赖。

在仓库根目录对脱敏副本执行以下只读命令，第二个目录应直接包含各地图包，保留原包目录名。工具只按旧路径末级目录查找副本。

```bash
PYTHONPATH=catkin_ws/src/grinder_scheduler/src python3 -B -m grinder_scheduler.map_inventory /copy/state /copy/maps
```

对照恢复前后的资产摘要、缺失项、区域数（null 表示未记录）、CAD、任务绑定、带快照记录、草稿和工时。元数据摘要覆盖工具读取的 JSON，不能替代完整备份校验。盘点需读取点云，请离线执行。

`MapPublicationStore` 只在 Linux 离线显式启用时接受提交。按身份分目录，资产按摘要复用，图层只记录修订引用。写入快照和清单后原子替换 index.json。重试用原操作号和原输入，超时先以 lookup 查询。调度运行时没有开放该写入口，旧地图和任务保存仍走原流程。回退可继续只读旧目录。未完成实机基线、旧 APK 互通和现场备份恢复演练前，不开放新写入。

## S2 显式使用地图

新版 APP 浏览保存地图的栅格、区域和 CAD 摘要时不导入地图。进入作业页后点“使用此地图”，需要初始位姿时使用原重定位窗口。已在同图同版本且状态有效时直接沿用现有选区、参数、预览和启动流程。手动重定位仍可单独进入。切换超时先核对状态，不以窗口是否关闭判定成功。

调度器只在需要切换时调用原模式管理服务。点云与 YAML 检查复用模式管理器的校验函数。实际地图及版本核对成功后刷新导航环境，刷新失败时阻止作业，再次使用此图只重试刷新。运行、暂停、规划或手控期间拒绝冲突写入。旧端空闲时仍可能主动发送导入，无法从旧报文识别预览意图。编辑器无任务 ID 的试算使用独立任务和路径，不发布执行路径。跨图正式规划需先选择目标地图。

离线复核见 test_live_map_save.py、test_map_edit_drafts.py、test_history_process.py、test_dual_channel.py。实机放行还需验证同图三单、任务中跨图浏览、断线恢复、目标板响应延迟与四种新旧端组合。将 scheduler.local.yaml 的 `map_activation_enabled` 设为 false，重启调度并重新连接后只声明掩码 1，回到旧作业入口。

### S3 图纸复核与离线性能对照

图纸编辑继续使用现有草稿提交事务。drawing_layers/revisions 下按地图、图层版本和内容摘要保留快照，当前图层文件仍是读取入口，快照不改变底图版本或云端发布序号。扩图候选仅用于固定坐标系的父子版本验证，未经复核不应用。旧版跳过授权不得跨图层版本复用。

在仓库根目录执行 `PYTHONPATH=catkin_ws/src/grinder_scheduler/src python3 -B catkin_ws/src/grinder_scheduler/test/benchmark_drawing_registration.py`。以下为 WSL Ubuntu 20.04 离线中位数，先逐项核对结果。圆形轮廓比较枚举所有非邻边与包围盒筛选后的相交判断，掩膜比较按地基单独构建再取并集和按半径分组构建。

| 样本 | 次数 | 原耗时 ms | 优化后 ms |
| --- | ---: | ---: | ---: |
| 128 点 | 7 | 14.234 | 0.122 |
| 512 点 | 7 | 248.626 | 0.513 |
| 1,024 点 | 3 | 979.979 | 1.047 |
| 2,048 点 | 3 | 4032.988 | 2.117 |
| 512 × 512，20 个地基，2 种半径 | 7 | 30.485 | 3.426 |

包围盒大量重叠时仍可能退化为二次复杂度。目标板和大图并发负载需独立测量。MQTT 路径上报在未连接时跳过，连接时采集任务和路径快照，由后台线程组包发送，等待队列最多两份，队满丢弃新上报并告警。该队列不负责地图版本上报。

## S4 独立任务快照（默认关闭）

联调前需配置稳定且唯一的 `mqtt_dev_code` 作为本地设备身份，同时启用
`persist_state_enabled`、`map_activation_enabled` 和 `task_snapshots_enabled`。
不要求 MQTT 在线。双端重新连接后，通过数据通道协商能力位 0x04。旧客户端继续走旧任务流程。
零工作区仅可检查，暂不放开发布。不要在运行中切换配置。

1. 激活已发布地图并完成定位。APP 可复制模板或直接绘制临时区，逐区确认扫描方向、起终点、速度、转速和遍数。恢复的临时禁区须复核。过期 CAD 需先配准。
2. 预览使用任务副本。按地图会话、版本、环境、位姿和连接绑定唯一候选。未返回全部区和遍次，或足迹触碰未知栅格、禁区和地图外缘时拒绝。启动前重新核对，位姿偏移超过 3 cm 或 3° 需重做预览。
3. 持久化目录下的 `task_executions/snapshots/<execution_id>.json` 固化本次参数和路径。
   `task_executions/<start_operation_id>.json` 为启动回执。先落盘再使能。查询不会发起运动，进程重启后旧 pending/running 视为 interrupted。finished 表示该次启动已执行并收尾，实际完成情况见作业记录和停止原因。
4. 暂停后可在环境仍匹配时恢复。手动停止仅在本进程、同一地图会话且有可验证作业线时提供断点。
   选择继续会生成新任务和执行编号，复核配置、方向、位姿并重新预览。重启、切图或配置变化后不自动续跑。
5. 离线测试见 `test/test_task_snapshot.py`。放行前仍需在仿真或受控现场检查双端版本组合、断网重连、急停、实际分区换速、绕柱和地图前后文件比对。

## S5 本地地图发布、回放和展示副本

`map_publications_enabled` 默认关闭。试运行时需同时启用持久化并设置唯一且稳定的 `mqtt_dev_code`。切换项目、设备身份或工作目录前先备份完整状态目录与地图包。旧目录查询不会批量发布已有地图，保存成功的地图才建立版本。旧 APP 仍读取原目录字段。

- 正式保存、改名、已发布地图的区域或工艺修改、CAD 保存、删除共用发布索引。草稿、任务临时区和运行调参不发布。底图四文件按资产摘要复用，图层、模板和旋转信息独立保存。重复请求复用回执，内容不变时不递增序号。
- 发布索引位于状态目录的 `map_publications/<身份摘要>/index.json`。只有从 head 沿 parentId 可达的清单才可上传。失败时可能保留未引用文件，不要按文件时间推断当前版本。旧编辑器先写工作目录，再提交发布索引，两者没有跨目录原子性。若返回“本地编辑已保存，版本发布失败”，须核对空间和文件完整性后重新保存，不能把工作目录当作已发布版本。
- APP 地图列表点版本文字查看本地序号、同步阶段和确认状态。轨迹回放从第一页读取执行归档底图，后续页仅取轨迹。缺少归档时明确提示，无需激活当前地图。
- 启用 `file_upload_on_map_save` 和平台鉴权后，后台从各图已提交的清单按序补传。未配置 `platform_project_id` 时保留在本机，不自动改绑。上传路径位于远端根目录的 `map_versions/<身份摘要>/<发布编号>`，旧整目录删除任务留在旧队列。切回旧模式前须单独核对旧队列。展示副本包含定位点云、PGM、重写后的 YAML 和最后上传的清单，不含规划点云、业务图层、任务和 DXF。
- `transfer.json` 保存文件进度、退避时间和确认位置。失败后可点“立即重试”。文件服务成功只显示“文件已上传，版本未确认”。生产环境没有接入平台条件提交或查询接口，删除只在本机生效。模拟查询、条件提交、冲突保护的测试不能替代服务端验收。

### 离线回滚

先停止调度及定位服务，备份两个目录。用与调度器一致的状态目录、项目和设备身份列出版本。未绑定项目时省略 --project。第二条命令仅登记恢复意图，须使用第一条列出的完整目标编号、当前序号以及新的操作编号。

```bash
export PYTHONPATH=catkin_ws/src/grinder_scheduler/src
python3 -B -m grinder_scheduler.map_restore --state /copy/state --project PROJECT --device DEVICE --map MAP
python3 -B -m grinder_scheduler.map_restore --state /copy/state --project PROJECT --device DEVICE --map MAP --restore PUBLICATION_ID --expected-seq 3 --operation restore-001
```

再次启动启用 S5 的调度器时，在加载目录、通信和导航前校验快照并恢复本地地图、图层、模板和名称。恢复产生更高序号，历史记录不变。中断会保留恢复意图，下次启动继续；校验失败需排查后再启动。恢复后须重新激活并确认定位。此工具不用于在线热切换或从云端四文件恢复。未完成多版本现场验收前保持默认关闭。

## S6 固定原图的增量验证

默认关闭。只在受控环境中使用，普通定位、导航和地图发布均不依赖回放工具。当前只采集原图持续 READY 时在重叠区能观测到的新增结构。应先记录同一场景的普通定位基线，再在启动前将 `config/super_lio.yaml` 的 `super_lio_expansion_validation` 设为 true，确认调度与模式管理都加载了该配置。启用后的定位进程禁止写入原图索引。采集进程可独立启停，无需为每次采集重新定位。恢复默认配置后重新启动托管定位并核验原图定位。

在已加载 ROS Noetic、调度 Python 包的 Linux 环境中执行。BUNDLE 指向当前原图四文件目录，MAP_ID 与定位心跳一致。RUN 和 CHECK 是正式地图和状态目录以外两个尚不存在的目录。可用 `--publication-id` 备注父发布号，实际校验以地图 ID 和四文件摘要为准。采集需 message_filters，离线回放另需 SciPy、NumPy、OpenCV 和 PyYAML。建议在工作站回放。

```bash
python3 -B -m grinder_scheduler.expansion_record "$BUNDLE" "$RUN" --map-id "$MAP_ID" --duration 60
python3 -B -m grinder_scheduler.expansion_replay "$BUNDLE" "$RUN" "$CHECK"
```

- 从可辨识区域出发，在原图定位可靠的范围内移动并回访起始区域。采集时限 2～100 秒，最多 600 帧，每帧最多 8192 点。帧与诊断按同一传感器时间配对。缺序、跳时、标定改变、队列溢出、原图失效、剩余空间不足 512 MiB 时终止。仅完整封存且摘要一致的记录可回放。中断目录保留供排查，不跨段拼接。
- 旧定位云始终只读。只求解本段新增位姿的 XY 和航向修正。局部匹配只用前一已接受帧中的非原图点，不允许当前帧自匹配。首尾各三帧检查原图约束和有限范围平移歧义。仅保留跨视点至少三帧支持的新增体素。局部证据不能代替原图定位。上述阈值仅供实验，尚无现场验证的距离和退化边界。
- 输出目录的 `report.json` 记录父版本、耗时、进程峰值内存、队列峰值、分层对应、修正和复测残差。可加 `--controls controls.json` 传入独立测量值，例如 `[{"frame":0,"imu_xyz":[1,2,0],"map_xyz":[3,4,0]}]`。帧号从 0 开始，坐标单位米。控制点只验算，误差按修正前、修正后排列。控制点为空时不能推断现场精度。
- 仅 `review_only` 的 `preview_*` 可供离线检查。只支持 PCL 单行二进制 XYZ 浮点云，原有点云记录逐字节核对。栅格输出为保守的障碍端点预览，使用当前 MID360 高度带，保留所有旧像素，扩展空洞保持未知，不推断可通行空间。向负方向扩展时调整图片存储偏移，原图世界坐标不变。失败或中断目录禁止使用。
- 不注册地图、不写发布索引、不上传、不发布 TF 或控制指令。未接入在线局部独立跟踪、正式栅格重建及发布。未通过现场验证前不得用于驶出原图或自动作业。

## S7 受控续建、草稿与提交

### R1、R2 安全边界

S6 单段回放只供对比。S7 由 R3 独立验收模块检查合并候选。正式提交还需要控制点、定位复测、固定坐标系及多段一致性证据。以下提交步骤仅适用于具备完整证明的候选。

* 向负方向扩图可改变栅格左下角的存储坐标。正式读图后，旧像素加上整数偏移得到的世界坐标必须保持不变。缺少原点、非有限坐标和当前导航不支持的旋转栅格会被拒绝。普通规划、任务快照和导航导出均保留未知区限制。
* 补扫请求速度上限为 0.15 m/s。左右轮目标和反馈都归零，至少三个不同时间戳的有效样本持续 0.3 秒，反馈不超过 0.5 秒，才接受停稳。约 95 秒主动停车，3 秒内无法确认则中断。本段未收到封存信号时，录制到期也不能作为完整段恢复。
* 正式发布开启时，登记版本、底图实测摘要、正式版本及图层必须一致。发布中断留下 unpublished.json，核对后重新保存。restore.json 表示等待装载或中断后待重放。启动时先校验和安装，再更新正式索引。安装前校验失败保留原图和 rejected.json，安装中失败保留恢复意图并阻止混用。installed.json 记录前版和首次通过定位及导航核验的结果。续建版首次定位核验失败时禁止作业，按 R3 自动恢复。云端确认独立于本地装载。

### 操作流程

**默认不开放。** 功能需要显式地图会话、持久化、S5 本地正式版本和 S6 旁路采集。未在代表性设备验证之前保留默认配置。验证环境单独设置 `super_lio_expansion_sessions` 启用会话。只有现场验收合格的部署才可另行设置 `super_lio_expansion_publication`。两项和 `super_lio_expansion_validation` 都在 `config/super_lio.yaml`，APP 根据握手显示入口。未发布过的旧地图仍走原流程，不能直接覆盖。

1. 使用已发布的原图，定位可靠、停车、磨盘停稳后，在 APP 当前地图卡片选择“继续建图”。先查询板端持有的草稿。只有启动和继续会创建新的采集进程。采集期间保留原图定位、原顶栏和手控逻辑，控制包绑定本段，禁止自动任务、切图、普通建图、图层写入和起盘。
2. 在原图定位可靠的重叠范围内移动，回访起点附近后暂停。单段最长 100 秒，最多 8 个完整段。每次继续重新核验原图，禁止跨时间缺口拼接。定位失效、底盘失联、急停、控制断开或续建查询超过 6 秒会撤销补扫控制。断电重启只读取完整封存段。中断的原始文件保留排障，不自动恢复运动。
3. 暂存退出会释放设备，仍可用原版作业。若原发布号、资产摘要或未提交的图层内容发生变化，拒绝继续拼接。冻结后在独立进程逐段重放，新增区之间按体素去重，旧坐标、原点云行及旧栅格保持固定。对比图蓝色是新增障碍。预览采用独立、有界的完整 PNG，掉包后重查，不替换正常作业图。
4. 确认继承时保留原裁剪、禁区、工作区和工艺。仅接受几何可证明一致的 CAD，旧蒙版按存储偏移填充。带真实旋转、无法验证的显示对齐、冲突、无新增障碍的候选不开放发布。现阶段只补障碍，新增未知单元不开放导航。尚不支持脱离原图独立跟踪、扩大作业许可或现场自动判定可通行区域。
5. APP 提交绑定刚查看的候选摘要。成功后状态为 pending，板端保留原 head，锁定写入、遥控和启动。需要在停车条件下安排重启板端服务。复用 S5 启动恢复事务，复查资产与图层，幂等生成带 parentId 的新版本、安装四文件及图层、清旧路径。安装中断时保留恢复意图，重启重放。重新使用地图并通过定位核验后才可作业。云端仍按 S5 单独确认。首次核验通过后，如需人工回退仍沿用离线恢复流程。

草稿、报告和候选位于对应设备项目的地图发布目录，只有经正式索引引用的版本能进入上传链路。放弃操作解除草稿引用，保留采集文件。请跟踪磁盘余量。单段限制、内存和后台回放开销尚需实测。目标设备验收应覆盖旧 APP 写命令、急停、失跟、断电、错版、CAD 与控制点、重复柱列、跨日恢复、重载定位和云端落后。

### R3 现场验收与首次定位

协议沿用 0x0540/0x0541。双方协商 map_capabilities 的位 6（64）表示支持独立复测和自动回退，正式发布还需位 5（32）及原有的会话能力。旧平板不能向新板提交续建版，新平板对旧板隐藏该操作。生产配置默认关闭。

1. 每次补扫停车封存后，选择“采集独立复测段”。沿原图与补扫区交界行驶，再回到重叠区暂停。复测段使用同一遥控限速和停车规则，单独保存在草稿的 tests 映射，不能进入点云合并或位姿优化。依次复测各段，全部完成后再次复测将替换最后一段的关联。
2. 复测封存后，板端在原始补扫段目录生成 survey.template.json。由现场测量人员将模板另存为 survey.json 并填入实测值。再次复测只更新模板，需重新核对测量记录。目录位置见地图发布目录的 expansion.json 中 parts 数组。现场记录来自受信任的板端文件，当前不提供平板代填、测量设备导入或身份签名。不得从拟合轨迹反推控制点。文件字段如下表。
3. 冻结或重新校验。候选必须通过原点云逐行、旧栅格及其世界坐标、图层、CAD 继承和完整文件试读。每对采集段均需有双向共同观测，重叠不足、错位或复测不合格时只供预览。复测使用独立扫描对原图与候选分别进行配准，实机 Super-LIO 定位在下一步核验。
4. 确认预览和继承范围，提交后在停车状态下安排服务重启。首次选择新版本进入定位核验，仍可设置初始位置。板端要求相同地图和资产、质量有效、新鲜 READY 反馈持续至少 2 秒且有 10 次不同的心跳。通过后写入该发布号的 accepted.json 回执，允许进入云端队列和正常任务预检。首次作业仍要通过导航栅格一致性检查。
5. 定位启动出错、定位失败、心跳持续丢失、版本错配或 120 秒超时触发回退。撤销控制代号、关盘、禁用底盘，等待有效轮速和磨盘停稳，停止定位后复用安装事务恢复父版。父版内容获得新的发布号，失败版保留排障并跳过上传。回退完成后重新选图定位，禁止自动续跑。未确认停稳、定位服务不可用或恢复失败时保持锁定。若核验期间服务中断，启动恢复先于地图读取和控制服务启动。已完成首次核验的版本日常失定位按原定位看门狗处理。

| survey.json 字段 | 取值 |
| --- | --- |
| policy | 固定为 fixed-base-r3.1 |
| site_approved | 现场验收确认后填布尔值 true |
| session、recheck | 原始段与复测段各自 session.json 的 checksum |
| calibration | 按顺序将首帧 meta 的 imu_from_lidar 和 imu_from_base 原始字符串组成数组，用 map_publications._digest 计算 |
| controls | 至少三个不共线的独立测量点，来自三个不同帧。每项包含从 0 开始的 frame、三维 imu_xyz 和三维 map_xyz，单位米 |

当前工程门限包括控制点最大误差 5 cm、双向接缝距离第 95 百分位不超过 8 cm、复测相对原图配准平移差不超过 2 cm、偏航差不超过 0.01 rad。它们尚未经过实际设备标定与验收。复测通过不扩大可通行范围，独立复测和测量资料的真实性仍需现场保障。
