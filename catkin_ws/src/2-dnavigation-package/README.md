# 2-dnavigation-package

基于 move_base 的差速底盘导航，包含 RPP、TEB 和 DWA。定位由 Super-LIO 提供。

### 编译

按[部署说明](../../PLATFORM_BUILD_RUN.md)准备导航依赖。TEB 依赖 libg2o。
在仓库根目录执行下列命令。

```bash
cd catkin_ws
PROFILE=nav ./build_grinder_platform.sh
```

### 运行
```bash
roslaunch teb_local_planner_tutorials robot_diff_drive.launch
```

默认使用 TEB。使用 RPP（Regulated Pure Pursuit）跟踪器：

```bash
roslaunch teb_local_planner_tutorials robot_diff_drive_rpp.launch
```

使用 Stage 离线仿真 RPP：

```bash
roslaunch teb_local_planner_tutorials robot_diff_drive_rpp_in_stage.launch
```

从整机启动文件选择 RPP：

```bash
roslaunch grinder_scheduler grinder_system.launch navigation_local_planner:=rpp
```

RPP 会根据局部代价地图执行碰撞预测、减速和停车，但不会自行生成绕障路径。
需要绕行时，必须由全局规划器或调度器重新生成可通行路径。


