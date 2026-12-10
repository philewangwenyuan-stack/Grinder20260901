

#ifndef ROSWRAPPER_HPP_
#define ROSWRAPPER_HPP_

#include <map>
#include <tuple>
#include <deque>
#include <vector>
#include <execution>

 #include <pcl/point_types.h>
 #include <pcl/point_cloud.h>

#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <sensor_msgs/Imu.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <ros/subscribe_options.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/LaserScan.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <visualization_msgs/Marker.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/TwistWithCovarianceStamped.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <tf/transform_broadcaster.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/MarkerArray.h>
#include <std_msgs/Float32.h>
#include <std_srvs/Empty.h>
#include <std_srvs/Trigger.h>

#include "params.h"
#include "basic/alias.h"
#include "basic/logs.h"
#include "basic/Manifold.h"
#include <livox_ros_driver2/CustomMsg.h>
#include "common/ds.h"

#include "ESKF.h"
#include "localization_time.h"
#include "OctVoxMap/OctVoxMap.hpp"

#include "super_lio/GetMap.h"
#include "super_lio/SetInitState.h"

// #define SIM_GAZEBO


namespace LI2Sup{

void LoadParamFromRos(ros::NodeHandle& nh);

std::tuple<float, float, float> getColorFromVelocity(float velocity, float max_velocity);

void livox2pcl(const livox_ros_driver2::CustomMsg::ConstPtr& msg, BASIC::CloudPtr& point_cloud);

class ROSWrapper{
public:
  explicit ROSWrapper(bool guard_localization_time = false);
  ~ROSWrapper();
  using Ptr = std::unique_ptr<ROSWrapper>;
  bool sync_measure(MeasureGroup&);
  unsigned long localizationTimeGeneration() const { return localization_time_generation_; }
  void setLocalizationForwardReady(bool ready) { localization_forward_ready_ = ready; }
  bool mappingFrozen() const { return mapping_frozen_; }
  void spinOnce(){
    self_queue_.callAvailable();
  }

  void setESKF(ESKF::Ptr& eskf) {
    eskf_ = eskf;
    eskf_->EnableWheelFusion(wheel_enabled_);
  }

  void setMap(OctVoxMap<BASIC::V3, BASIC::scalar>::Ptr& ivox) {
    ivox_ = ivox;
  }

  void clear(){
    resetWheelFusion();
    lidar_buffer_.clear();
    imu_buffer_.clear();
    lidar_pushed_ = false;
    last_timestamp_imu_ = -1.0;
    last_timestamp_lidar_ = -1.0;
    imu_time_sequence_ = LocalizationTimeSequence();
    lidar_time_sequence_ = LocalizationTimeSequence();
    localization_forward_ready_ = false;
  }

  void pub_odom(const NavState& state, bool re_path);
  bool propagateWheel(MeasureGroup& meas, std::vector<DynamicState>& states);
  void resetWheelFusion();
  void setWheelInitialized(bool initialized) {
    if (eskf_) eskf_->SetWheelInitialized(initialized);
    resetWheelFusion();
  }
  // void pub_cloud_body(const BASIC::CloudPtr& pc, double time);
  void pub_cloud_world(const BASIC::CloudPtr& pc, double time);
  void pub_cloud2planner(const BASIC::CloudPtr& pc, double time);
  void pub_scan_body(const BASIC::CloudPtr& lidar_pc,
                     const ros::Time& stamp);
  void pub_path();
  void pub_cloud_body_pose(const BASIC::CloudPtr& pc, 
                           const NavState& state);
  void pub_cloud_world_pose(const BASIC::CloudPtr& pc, 
                            const NavState& state);
  
  void pub_double_cloud_pose(const BASIC::VV3& pc_world,
                             const BASIC::VV3& pc_body,
                             const NavState& state);

  void pub_cloud_body_pose( const BASIC::VV3& pc_body,
                            const NavState& state);  

  void get3DCloud(BASIC::CloudPtr& pc);
 
private:
  bool acceptLocalizationStamp(LocalizationTimeSequence& sequence, double stamp, const char* source);
  void enqueueLidar(const LidarData& data);
  bool syncLocalizationMeasure(MeasureGroup& meas);
  const bool guard_localization_time_;
  LocalizationTimeSequence imu_time_sequence_;
  LocalizationTimeSequence lidar_time_sequence_;
  unsigned long localization_time_generation_ = 0;
  bool localization_forward_ready_ = false;

  void setupWheelFusion();
  void wheelHandler(const geometry_msgs::TwistWithCovarianceStamped::ConstPtr& msg);
  void wheelDiagnostics(const ros::TimerEvent&);
  bool wheel_enabled_ = false, wheel_linear_ = true, wheel_angular_ = false;
  std::string wheel_mode_;
  double wheel_max_age_ = 0.25, wheel_single_gate_ = 9.0, wheel_joint_gate_ = 11.83;
  double wheel_last_clock_ = -1.0;
  bool wheel_have_left_ = false;
  IMUData wheel_left_;
  wheel_fusion::Buffer wheel_buffer_;
  wheel_fusion::Result wheel_result_;
  unsigned long wheel_rejected_ = 0;
  double wheel_last_time_ = -1.0;
  ros::Subscriber wheel_sub_;
  ros::Publisher wheel_diagnostics_pub_, wheel_system_diagnostics_pub_;
  ros::Timer wheel_diagnostics_timer_;
  void imuHandler(const sensor_msgs::Imu::ConstPtr&);
  void livoxHandler(const livox_ros_driver2::CustomMsg::ConstPtr&);
  void stdMsgHandler(const sensor_msgs::PointCloud2::ConstPtr&);

  bool GetMapCallback(super_lio::GetMap::Request& req,
                      super_lio::GetMap::Response& res);
  
  bool Get3DMapCallback(super_lio::GetMap::Request& req,
                      super_lio::GetMap::Response& res);
  
  bool SetInitStateCallback(super_lio::SetInitState::Request& req,
                          super_lio::SetInitState::Response& res);

  ros::NodeHandle nh_;
  ros::CallbackQueue self_queue_;
  ros::Subscriber subLidar_;
  ros::Subscriber subIMU_;
  ros::ServiceServer srv_get_map_;
  ros::ServiceServer srv_get_3dmap_;
  ros::ServiceServer srv_freeze_mapping_;
  bool mapping_frozen_ = false;
  ros::Time last_world_cloud_stamp_;
  bool FreezeMapping(std_srvs::Trigger::Request&, std_srvs::Trigger::Response&);
  ros::ServiceServer srv_set_init_state_;
  std::deque<IMUData>   imu_buffer_;
  std::deque<LidarData> lidar_buffer_;
  bool lidar_pushed_ = false;
  double last_timestamp_imu_ = -1.0;
  double last_timestamp_lidar_ = -1.0;

  ESKF::Ptr eskf_ = nullptr;
  OctVoxMap<BASIC::V3, BASIC::scalar>::Ptr ivox_ = nullptr;

  /// output
  ros::Publisher pub_odom_;        // imu frame -> lidar frequency
  ros::Publisher pub_path_;        // robo path
  ros::Publisher pub_path_robot_;
  ros::Publisher pub_odom_x_;
  ros::Publisher pub_odom_y_;
  ros::Publisher pub_odom_z_;

  nav_msgs::Path path_;
  sensor_msgs::PointCloud2 msg_path_point_;
  geometry_msgs::PoseStamped msg2uav_;
  BASIC::V3 last_path_point_ = BASIC::V3(0, 0, -100);
  tf::TransformBroadcaster br_;

  BASIC::CloudPtr cloud_map_;

  
};

} // namespace END.

#endif
