#ifndef MvLIO_RE_HPP_
#define MvLIO_RE_HPP_

#include <memory>
namespace expansion { class TrialReference; }

#include <queue>
#include <mutex>
#include <chrono>
#include <std_msgs/Header.h>
#include <vector>
#include <iostream>
#include <cassert>
#include <filesystem>

#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <diagnostic_msgs/DiagnosticArray.h>

#include "basic/alias.h"
#include "common/ds.h"
#include "params.h"
#include "ROSWrapper.h"
#include "ESKF.h"
#include "OctVoxMap/OctVoxMap.hpp"
#include "OctVoxMap/VoxelGridFilter.h"


namespace LI2Sup{

class SuperLIOReLoc{
public:
  SuperLIOReLoc(){
    nh_.setCallbackQueue(&self_queue_);
    pub_map_ = nh_.advertise<sensor_msgs::PointCloud2>(g_map_topic, 10);
    nh_.param("/lio/relocation/expansion_validation", sample_enabled_, false);
    if (sample_enabled_) {
      bool allow_local = false;
      nh_.param("/lio/relocation/expansion_local_tracking", allow_local, false);
      if (allow_local) lease_sub_ = nh_.subscribe("/super_lio/validation/lease", 1,
                                 &SuperLIOReLoc::leaseCallback, this);
      sample_cloud_ = nh_.advertise<sensor_msgs::PointCloud2>("/super_lio/validation/cloud", 2);
      sample_info_ = nh_.advertise<diagnostic_msgs::DiagnosticArray>("/super_lio/validation/frame", 2);
    }
    pub_registration_diag_ = nh_.advertise<diagnostic_msgs::DiagnosticArray>(
        "/super_lio/registration_diagnostics", 20);
    sub_init_pose_ = nh_.subscribe(g_init_pose_topic, 1, &SuperLIOReLoc::initialpose_callback, this);
    re_init_pose_ = BASIC::SE3(BASIC::SO3(BASIC::M3::Identity()), BASIC::V3(0, 0, 0));

    BASIC::V3 init_t = BASIC::V3(g_init_px, g_init_py, g_init_pz);
    Eigen::Matrix3d init_R = (Eigen::AngleAxisd(g_init_yaw / 180 * M_PI, Eigen::Vector3d::UnitZ()) *
                              Eigen::AngleAxisd(g_init_pitch /180 * M_PI, Eigen::Vector3d::UnitY()) *
                              Eigen::AngleAxisd(g_init_roll / 180 * M_PI, Eigen::Vector3d::UnitX())).toRotationMatrix();
                
    BASIC::M3 init_R2 = init_R.cast<BASIC::scalar>();             
      
    re_init_pose_ = BASIC::SE3(BASIC::SO3(init_R2), init_t);

  };
  ~SuperLIOReLoc(){};

  void init();
  void run();

private:
  void process();
  bool handleSensorTimeReset();
  bool time_anchor_pending_ = true;
  unsigned long sensor_time_generation_ = 0;
  double last_output_time_ = 0.0;
  double last_output_ros_time_ = 0.0;
  bool checking_new_epoch_ = false;

  bool kf_init();
  bool map_init();
  bool reloc_initialization();
  void Propagation_Undistort();
  void DownSample();
  void Observe();
  void UpdateMap();
  void Output();
  void caceData();
  void saveMap();
  void ProcessCaceMap();

  using OctVoxMapType = OctVoxMap<BASIC::V3, BASIC::scalar>;
  using KNNHeapType = KNNHeap<5, BASIC::V3>;
  ESKF::Ptr kf_;
  OctVoxMapType::Ptr ivox_;
  // Owned only by the estimator thread. Never merged into the parent IVox.
  OctVoxMapType::Ptr expansion_vox_;
  using Clock = std::chrono::steady_clock;
  ros::Subscriber lease_sub_;
  std::mutex lease_mutex_;
  Clock::time_point lease_until_{};
  std::string lease_id_, tracking_id_;
  bool local_frame_ = false, local_expired_ = false;
  double anchored_at_ = -1., expansion_stamp_ = -1.;
  unsigned anchor_count_ = 0;
  void leaseCallback(const std_msgs::Header::ConstPtr& msg) {
    const double age = (ros::Time::now() - msg->stamp).toSec();
    if (msg->frame_id.size() != 32 || age < 0 || age > .3) return;
    std::lock_guard<std::mutex> guard(lease_mutex_);
    lease_id_ = msg->frame_id;
    lease_until_ = Clock::now() + std::chrono::milliseconds(450);
  }
  void selectExpansionMap(double stamp);
  void updateExpansionMap(double stamp);
  VoxelGridClosest<BASIC::PointType> voxel_grid_fliter_;
  ROSWrapper::Ptr data_wrapper_;
  MeasureGroup measures_;
  
  bool flg_init_ = false;
  bool flg_first_scan_ = true;
  std::vector<DynamicState> propagate_states_;
  BASIC::CloudPtr scan_undistort_full_;
  BASIC::CloudPtr ds_undistort_;
  BASIC::CloudPtr point_map_, loc_map_, world_pc_, ds_world_;
  int frame_num_ = 0;
  BASIC::SE3 sys_init_pose_;
  BASIC::SE3 last_pose_;

  std::size_t effect_knn_num_ = 0;
  BASIC::VV3 points_world_v3_, points_body_v3_;
  alignas(64) bool effect_mask_[20000] = {false};
  alignas(64) bool effect_knn_mask_[20000] = {false};
  std::vector<int> effect_knn_idxs_;
  std::vector<std::pair<BASIC::M6, BASIC::V6>> H_R_;
  std::vector<std::array<double, 4>> abcd_vec_;
  int pcd_index_ = -1;



  /// relocation related
  ros::NodeHandle nh_;
  ros::Publisher pub_map_;
  ros::Publisher pub_registration_diag_;
  ros::Publisher sample_cloud_, sample_info_;
  std::shared_ptr<::expansion::TrialReference> trial_reference_;
  bool sample_enabled_ = false;
  double sample_time_ = -1.0;
  unsigned long long sample_sequence_ = 0;
  ros::Subscriber sub_init_pose_;
  sensor_msgs::PointCloud2 msg_global_map_;
  void initialpose_callback(const geometry_msgs::PoseWithCovarianceStampedConstPtr& msg);
  ros::CallbackQueue self_queue_;
  void Refreshcallback(){
    self_queue_.callAvailable();
  }
  BASIC::CloudPtr init_obs_data_;
  bool flg_init_state_ = false;
  bool flg_init_reset_ = false;
  bool flg_init_get_guess_ = false;
  bool flg_get_init_guess_ = false;
  bool flg_re_init_ = false;  /// 运行中收到新的初始猜测时触发重新重定位, 无需重启节点
  bool flg_re_path_ = false;  /// 运行中收到新的初始猜测时触发重新重定位, 无需重启节点, 用于判断是否需要更新路径
  int  init_frame_count_ = 0;
  double registration_fitness_m2_ = 0.0;
  double registration_inlier_ratio_ = 0.0;
  std::size_t registration_valid_correspondences_ = 0;
  bool registration_converged_ = false;
  BASIC::SE3 re_init_pose_;


};

} // namespace END.

#endif
