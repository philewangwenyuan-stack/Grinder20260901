# Super-LIO source provenance

- Upstream: https://github.com/Liansheng-Wang/Super-LIO.git
- Upstream checkout: `239984eb8cff0ba5efdf999e9b90d02b2c7d5c5e`
- License: GPL-3.0, preserved in `LICENSE`; retain third-party notices in the source.
- Imported into the Grinder root repository on 2026-09-28 as ordinary files.

This snapshot includes the existing Grinder/MID-360S integration changes from
the local checkout, including relocation/map services, ROS diagnostics,
configuration, launch files and RViz settings. It is not an unmodified upstream
checkout. Existing tracked files and newly added source/documentation files were
preserved during import; build trees, caches and local analysis outputs are not
distributed as source.
The import also declares the existing `basic` dependency in the Super-LIO
package/export metadata so Catkin dependency selection includes that package.

There is no submodule initialization step. Use Git from the Grinder root for
future changes and compare upstream updates against the checkout above.
The former nested Git history remains in an ignored `.git.nested-backup-*`
directory on the migration workstation; it is not required to build a fresh clone.

## MID-360S scan-only dust filtering

The MID-360 series [communication protocol, section 1.2.1.3.4](https://livox-wiki-cn.readthedocs.io/zh-cn/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html)
also applies to MID-360S. Tag bits 2..3 describe rain/fog/dust confidence:
0 = good, 1 = medium, 2 = poor, 3 = reserved. The default scan-only filter
rejects 1 and 2 before converting Livox points to PCL. Reserved value 3 is
retained and counted; it is not interpreted as dust. The existing bits 4..5
other-confidence check (accept 0/1) remains in effect, regardless of this switch.
Bits 0..1 and 6..7 add no new rejection criteria.

This changes only `livox2pcl` -> `pub_scan_body` -> `/scan`, used by both RPP
collision detection and the STVL obstacle layer. The separate `livoxHandler`
LIO input loop, downsampling, per-point times and frame end time are unchanged.
Scan conversion traverses immutable raw points sequentially; adjacent duplicate
checks have no concurrent cloud reads or packed-boolean writes. The historical
first-point omission remains. A predecessor excluded by tag cannot erase a
normal point at the same coordinates. Height/range/angle projection and nearest
accepted return per bin are unchanged. If every candidate is filtered, a scan
with the original message stamp and `+inf` empty bins is still published.

Configuration (all defaults are boolean `true`):

- Managed startup: `super_lio_scan_filter_livox_dust` in the scheduler's
  `config/super_lio.yaml`, overridable in `scheduler.local.yaml`.
- Direct/managed launch argument: `scan_filter_livox_dust`; supported by both
  managed launches, `mid360_mapping.launch`, `Livox_mid360.launch`, and
  `relocation.launch`.
- Algorithm parameter: `/lio/scan/filter_livox_dust`, read on startup after
  loading `livox_360.yaml` or `relocation.yaml`.

For A/B comparison, set the managed parameter to `false` and restart the mode,
or pass `scan_filter_livox_dust:=false` to the direct launch. Setting a ROS
parameter on an already running algorithm does not change the active setting.
No collision thresholds, confirmation counts or localization quality gates
are changed. Only dust carrying the corresponding tag can be removed.

Every five wall-clock seconds while clouds arrive, `Livox /scan tag filter`
logs the accumulated `input_points`, `dust_tag_rejected`, and
`reserved_dust_tag_points`. Rejections count candidates after the existing
other-confidence check but before duplicate/range/height checks, excluding the
historically skipped first point; reserved counts cover all input points.
These are prefilter counts, not counts of finite LaserScan bins. No new ROS
topic/message is added. Mapping node output is configured as `log`, so inspect
its ROS log as well as the localization console output.

Offline configuration regression:

```bash
python3 -m unittest discover -s catkin_ws/src/grinder_scheduler/test \
  -p 'test_super_lio_scan_filter_config.py'
```

Standalone C++ tag/conversion regression (all 256 tags, both settings):

```bash
g++ -std=c++17 -O2 -Wall -Wextra -Werror \
  -Icatkin_ws/src/localization/Super-LIO/src/super_lio/include \
  catkin_ws/src/localization/Super-LIO/src/super_lio/test/test_livox_scan_filter.cpp \
  -o /tmp/test_livox_scan_filter
/tmp/test_livox_scan_filter
```

After a Linux `PROFILE=mapping ./build_grinder_platform.sh` build, CTest includes
`super_lio_livox_scan_filter` when `CATKIN_ENABLE_TESTING` is enabled.
For ROS integration, source the workspace and run
`rosrun super_lio test_livox_scan_ros` against a **separate test roscore**, with
no navigation, sensor, chassis or grinder nodes attached. The test publishes
only synthetic Livox/IMU input on `/test/livox_scan/*` and verifies actual scan
publication, normal obstacles behind dust, empty frames, projection boundaries,
and identical LIO points/offsets/frame timing with the filter enabled/disabled.
It sets the test master's `/lio/wheel/enabled` to false and does not require a
saved map.

## Optional internal wheel fusion

The Grinder extension consumes valid-only `geometry_msgs/TwistWithCovarianceStamped`
on `/chassis/wheel_twist`. Existing `/odom_wheel`
remains RPP's velocity feedback; its unavailable pose is never fused. There is
no additional TF broadcaster or external EKF. Mapping and localization share
the same chronological IMU/wheel propagation implementation.

Managed parameters in `grinder_scheduler/config/super_lio.yaml`:

```yaml
super_lio_wheel_fusion_mapping_enabled: false
super_lio_wheel_fusion_localization_enabled: false
super_lio_wheel_fuse_linear_velocity: true
super_lio_wheel_fuse_angular_velocity: false
super_lio_wheel_twist_topic: /chassis/wheel_twist
super_lio_wheel_max_age_sec: 0.25
super_lio_wheel_single_nis_gate: 9.0
super_lio_wheel_joint_nis_gate: 11.83
```

Both mode switches default off. Enable a mode only after calibration and replay;
parameter changes take effect on the next managed mode restart. Direct launch
arguments are `wheel_fusion_enabled`, `wheel_fuse_linear_velocity`,
`wheel_fuse_angular_velocity`, `wheel_twist_topic`, `wheel_max_age_sec`,
`wheel_single_nis_gate` and `wheel_joint_nis_gate`, with matching defaults.
They are supported by `Livox_mid360.launch`, `relocation.launch` and
`mid360_mapping.launch`. Standard `legacy_tf: false` is required. Selecting no
observation while enabling a mode is a configuration error.
Fusion readiness is explicit in both applications and independent of the legacy
IMU-rate debug initialization flag. Reinitialization clears this readiness until
the mapping/localization initialization sequence has completed.

Signed base-frame forward speed supports reverse motion; yaw rate is positive
for left rotation and is not inverted while reversing. The model includes the
existing measured IMU/base rotation and lever arm. No lateral-zero or height
constraint is added. A separate wheel update acts on the 18D ESKF state. Original
gyro samples bracketing the current time are retained as nuisance noise variables
with their conditional means, covariance and state cross-covariance. Consequently,
IMU interval splitting and wheel yaw/lever-arm observations do not treat shared
gyro noise as independent evidence. LiDAR updates also condition this retained
noise. In the enabled path, the LiDAR covariance uses its existing inverse-
information posterior `Qk` for all 18 state dimensions before the attitude reset;
this preserves a consistent joint state/noise covariance. The disabled path
retains its historical covariance calculation. Innovation gating rejects scalar outliers (default NIS 9) and inconsistent
joint updates (default NIS 11.83). An invalid channel does not disable a valid
selected channel. Wheel observations are never re-used by LiDAR iterations.

The first subsequent IMU sample provides interpolation at scan/wheel boundaries;
there is no waiting for wheel data and no state-history rollback. Wheel samples
older than the state, duplicated, stale (>0.25 s), non-finite, in the wrong frame
or with invalid covariance are rejected. Future observations can arrive out of
order and are consumed chronologically. The buffer is limited to
2 s/200 samples and is cleared on initialization/relocalization, state reset,
and time rollback. Missing/rejected wheel data leaves IMU/LiDAR processing active;
it does not relax registration/readiness checks or override task safety.

The chassis publisher uses the midpoint of the successful wheel-read transaction
minus `wheel_feedback_delay_sec`, initially zero. This is an estimated host time,
not a servo sampling timestamp: successful reads may still return an old controller
cache. Default v/yaw variances are each 0.04, with zero cross covariance; calibrate
them and the delay using textured-area runs, including reverse, turns and disc-on
operation. Read/conversion failures do not publish a fusion message; real stopped
feedback does. Source timestamps/sequence counters remain a future firmware improvement.

Inspect `/super_lio/wheel_fusion_diagnostics` (also on `/diagnostics`) for mode,
channel switches, last applied observation age, accepted/rejected/late/expired
counts, residuals, variances and NIS. The angular residual is also available with
yaw fusion disabled, for time alignment/slip investigation. Disable the relevant
mode switch and restart that mode to return to the original propagation path.

Tests `super_lio_wheel_fusion` and `super_lio_wheel_eskf` cover model Jacobians,
signed motion, correlated gyro noise, covariance PSD, channel selection, time
ordering and a synthetic biased-IMU trajectory. Synthetic error reduction is not
a field accuracy claim. With a local test master, run the additional ROS interface
regression using `rosrun super_lio test_wheel_ros`; it exercises message rejection,
reverse motion, single consumption, future buffering and reset without hardware.
Record `/livox/lidar /livox/imu /chassis/wheel_twist
/lio/odom /super_lio/registration_diagnostics /super_lio/wheel_fusion_diagnostics
/tf /tf_static` and compare the same bag with fusion off, linear only and both
channels; use bag clock and measured reference poses for accuracy assessment.
Without a field bag/reference trajectory the feature stays disabled by default.

## Per-frame localization iteration diagnostics

See also the [base pose and mounting calibration](#base-pose-and-mounting-calibration)
section below for the navigation coordinate contract.

`/super_lio/registration_diagnostics` retains its existing registration fields
and adds `kf_*` keys to the `super_lio_registration` status. The array header
timestamp is the same frame timestamp as localization odometry. This is
instrumentation only: iteration limits, convergence criteria, state updates and
localization readiness checks are unchanged.

- `kf_iterations`, `kf_max_iterations`, `kf_quit_eps`: actual iteration count,
  configured limit and convergence threshold.
- `kf_convergence_reason`: `threshold_reached`, `iteration_limit`,
  `non_finite_update`, or `no_iterations`. `kf_iteration_limit_reached` means
  the limit was exhausted without convergence; `kf_updates_finite` covers all
  iterations in this frame.
- `kf_iteration_N_update_inf`, `kf_iteration_N_max_component`,
  `kf_iteration_N_max_component_value`, `kf_iteration_N_update_finite`:
  each iteration's maximum absolute update, component name, signed component
  value and finite-value check. N starts at 1. For a non-finite update, the
  maximum is reported as `inf` and the first non-finite component is identified.
- `kf_final_update_inf`, `kf_final_max_component`, and
  `kf_final_{rotation,position,velocity,gyro_bias,accel_bias,gravity}_update_inf`:
  final iteration summary, captured before the filter clears its update vector.
  These are infinity norms (maximum absolute component), not Euclidean norms;
  the six groups have different physical units and must be interpreted separately.

Unconverged frames also emit a warning summary throttled to once per second.
The diagnostic topic retains every frame, including frames omitted by the log
throttle. Numeric values retain double precision to distinguish updates close
to the configured threshold.

After rebuilding Super-LIO in Linux/ROS Noetic and restarting the localization
process through the normal lifecycle, inspect or record the topic:

```bash
rostopic echo /super_lio/registration_diagnostics
rosbag record -O /tmp/super_lio_iteration_trace.bag \
  /initialpose /super_lio/registration_diagnostics /lio/odom /tf /tf_static /rosout
```

Compare unconverged frames with successful neighboring frames. A decreasing
update that remains above the threshold at the iteration limit suggests an
iteration-budget investigation; oscillating or non-finite updates require
examining registration inputs and numerical behavior rather than loosening the
readiness check.

## Base pose and mounting calibration

In standard mode (`lio/ros/legacy_tf: false`), `/lio/odom`, `/lio/path`, position
outputs and `odom -> base_link` describe the chassis motion center. The ESKF,
deskewing, matching and world/map point clouds still use the original IMU state.
With `T_A_B` mapping coordinates in B into A, the output conversion is:

```text
T_odom_base = T_odom_imu * T_imu_laser * inverse(T_base_laser)
```

`lio/extrinsic/lidar_imu` supplies `T_imu_laser`, including the MID-360 internal
sensor offset. The six `base_to_laser_{x,y,z,roll,pitch,yaw}` launch arguments
provide the measured `T_base_laser`. The launch sets both the fixed
`base_link -> base_laser_link` TF and `/lio/extrinsic/base_to_laser_*` from the
same arguments. Translation uses metres; launch and LIO mounting angles use
radians. Zero mounting means base coincides with the **laser**, not the IMU;
only identity mounting AND identity internal extrinsics give raw IMU output.

Managed mapping and localization obtain these arguments from the mode manager.
The scheduler's existing `base_laser_{x,y,z}` and `base_laser_{roll,pitch,yaw}_deg`
settings remain the calibration source; the scheduler converts degrees to
radians. Changing calibration takes effect on the next normal mode restart;
do not add a second static TF publisher or change only the LIO parameters.
Direct roslaunch users must pass the same measured arguments for both modes.

Standard Odometry twist is expressed in `base_link`. It includes the lever-arm
velocity `omega cross r`, using the prediction-interval gyro mean corrected by
the latest gyro bias. Pose covariance uses world position/world small-angle
rotation errors; twist covariance includes attitude, velocity, bias cross terms
and gyro measurement variance (the existing `imu_ng` variance convention).
Legacy mode retains historical navigation odometry/TF and logs a warning that
mounting compensation is disabled. The existing IMU-rate `/lio/robo/odom`
debug stream remains a historical interface; navigation uses `/lio/odom`.

`/initialpose` and `lio/relocation/init_pose` represent the **base** position and
heading in standard mode. The input Z must be the base height in the map frame,
which need not equal height above the floor for an existing map. Gravity from
the stationary IMU supplies roll/pitch; mounting rotation is accounted for
when aligning the base heading. The complete guess is converted to IMU pose
before NDT/ICP. No sensor height is hardcoded. YAML initial angles remain in
degrees; `/initialpose` carries a quaternion. Initialize after the chassis has
settled following a guide-wheel change.

Mapping gravity alignment and the existing internal mapping-origin logic are
unchanged. Do not rewrite old PCD/occupancy maps to compensate mounting. Check
old-map alignment by replay/relocalization after rebuilding. Both loop backends
derive keyframe coordinates from the same raw base odometry used to place them;
the lightweight backend uses its stored planar pose for both directions so
world height and tilt are preserved. Neither applies mounting again.

Offline regression (ROS-independent C++ math and Windows-compatible launch tests):

```bash
g++ -std=c++17 -O0 -I/usr/include/eigen3 \
  -Icatkin_ws/src/localization/Super-LIO/src/super_lio/include \
  catkin_ws/src/localization/Super-LIO/src/super_lio/test/test_base_kinematics.cpp \
  -o /tmp/test_base_kinematics
/tmp/test_base_kinematics
PYTHONPATH=catkin_ws/src/grinder_scheduler/src python3 -m unittest discover \
  -s catkin_ws/src/grinder_scheduler/test -p 'test_super_lio*.py'
```

The C++ target is also registered with CTest when `CATKIN_ENABLE_TESTING=ON`.
After a Linux/ROS rebuild, replay a bag with the measured calibration and check
the TF closure against IMU/laser world points, map/cloud alignment at 0 and 30
degrees, base-center position during rotation, initial-pose reference, and
loop-cloud reprojection. Reuse prior maps before considering any remapping.

## 重定位时间同步恢复

重定位模式先验证雷达和 IMU 时间戳。单独的乱序或重复时间戳会被丢弃。某路连续三个递增样本仍早于已接收的时间，或 IMU 时间相邻间隔超过 100 ms 时，定位撤销就绪并重新同步。时间回退或间隔过大的日志记录前后原始时间戳。建图的同步入口继续使用原有处理。

定位只处理有前后 IMU 样本覆盖的扫描。首次重定位或时间中断后，滤波器从有效 IMU 样本建立时间基准。发布前检查滤波时间已到达扫描末尾，且相对上次发布递增。恢复仍需通过原有定位质量检查，已暂停任务需要人工继续。

托管定位进程异常退出时，模式管理器上报终止状态和退出码，APP 通过现有重定位状态接口结束等待。测试覆盖 `test_livox_scan_ros.cpp` 的合成时间回退与间断回放，以及 `test_super_lio_mode_manager.py` 的异常退出、旧样本隔离与重新就绪。

## 固定父地图的增量建图

`super_lio` 包负责采集和几何计算。实时定位沿用 `relocation.cpp` 的原图定位与临时局部跟踪，采集复用 `/super_lio/validation/` 下的同步帧及原有租约。离线候选使用单独的只读父地图索引，不写在线 ESKF、原图体素或全局位姿图。

- 采集、单段回放、候选合并、栅格重建和验收位于 `src/expansion/`。三个独立程序为 `super_lio_expansion_record`、`super_lio_expansion_replay` 和 `super_lio_expansion_candidate`。沿用 `base_kinematics` 刚体变换、OctVoxMap 哈希和原定位诊断。求解器仅对新增位姿建立变量。
- 使用 C++17、Eigen、OpenCV、yaml-cpp、OpenSSL、nlohmann_json 和 ROS message_filters。监控程序 `monitor_hud` 在安装 jsk_rviz_plugins 时构建，点云投影工具保留名称 `caculate_pcd`。
- 对含 `geometry-request.json` 的新工作目录执行 `rosrun super_lio super_lio_expansion_candidate JOB`，schema 为 1，job 等于目录名。输出 `geometry.json` 与文件的 SHA-256。原图已确认像素和 PCD 旧行保持不变。负方向扩边仅调整栅格存储偏移。
- 首次定位时 `trial-reference.json` 将运行副本绑定到父图资产、候选资产和操作号。仅在核验期比较同帧在两份不可变索引上的定位差异，核验结束后释放索引。回退、图层、云端和运动门控由调度包管理。
- `test_expansion` 覆盖观测文件、父图字节、坐标变换、未知格和双图核验。候选进程只产生私有文件，无权发布地图或启用运动。
