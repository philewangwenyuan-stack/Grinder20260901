#include "lio/ESKF.h"
#include <limits>

using namespace BASIC;

namespace LI2Sup{


/// [1] SEfB: P195：（7.37a） P203: (7.76a) (7.77a)  P220: Table 7-2 
/// [2] VSLAM14: P71: (4.26)  P73: (4.32)
/// [3] Proportional Derivative (PD) Control on the Euclidean Group.  A_matrix
/// [1] = [2] <===> [3]
static inline M3d RightJacobianSO3(const V3& ang_vel, const scalar& dt){
  V3d ang_vel_d = ang_vel.template cast<double>();
  scalar ang_vel_norm = ang_vel_d.norm();
  if (ang_vel_norm < 1e-8){   /// noise? too small
    return M3d::Identity();
  }else{
    V3d r_axis = ang_vel_d / ang_vel_norm;
    double r_ang = ang_vel_norm * dt;
    M3d K;
    K << 0.0, -r_axis[2], r_axis[1], r_axis[2], 0.0, -r_axis[0], -r_axis[1], r_axis[0], 0.0;
    double a = (1 - std::cos(r_ang)) / r_ang;
    double b = 1 - std::sin(r_ang) / r_ang;
    return M3d::Identity() - a * K + b * K * K;   // J_r(phi) = J_l(-phi)
  }
}


/// left jacobian
M3d A_matrix(const V3 & v){
  M3d res;
  double squaredNorm = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
	double norm = std::sqrt(squaredNorm);
	if(norm < 1e-6){
		res = M3d::Identity();
	}
	else{
    M3d K;
    K << 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0;
		res = M3d::Identity() + (1 - std::cos(norm)) / squaredNorm * K 
        + (1 - std::sin(norm) / norm) / squaredNorm * K * K;
	}
  return res;
}


void ESKF::SetInitialConditions(Options options, const V3& init_bg, 
                                const V3& init_ba, const float imu_scale,
                                const V3& gravity) 
{
  wheel_initialized_ = false;
  BuildNoise(options);
  options_ = options;
  bg_ = init_bg;
  raw_body_omega_ = init_bg;
  ba_ = init_ba;
  g_ = gravity;
  imu_scale_ = imu_scale;

  P_ = 1e-4 * M18::Identity();
  P_.template block<3, 3>(0, 0) = 0.1 * M_PI / 180.0 * M3::Identity();   // r

}


void ESKF::SetX(const SysState& x) {
  wheel_gyro_.clear();
  last_imu_time_ = x.timestamp;      // TODO: The timestamp update is not strictly consistent.
  current_time_ = last_imu_time_;
  R_ = x.R;
  p_ = x.p;
  v_ = x.v;
  bg_ = x.bg;
  ba_ = x.ba;
  fw_R_ = R_;
  fw_p_ = p_;
  fw_v_ = v_;
}

void ESKF::AnchorLocalizationTime(const IMUData& anchor) {
  // Keep the map pose as the registration guess. Old IMU history and motion
  // estimates are not valid across a sensor clock reset.
  auto state = GetSysState();
  state.timestamp = anchor.secs;
  state.v.setZero();
  SetX(state);
  current_obs_time_ = last_obs_time_ = anchor.secs;
  last_imu_ = forward_last_imu_ = anchor;
  forward_time_ = anchor.secs;
  body_omega_.setZero();
  raw_body_omega_.setZero();
  global_acc_.setZero();
}

void ESKF::BuildNoise(const Options& options) {
  double et = options.gyro_var_;
  double ev = options.acce_var_;
  double eg = options.bias_gyro_var_;
  double ea = options.bias_acce_var_;

  double et2 = et;  // * et;
  double ev2 = ev;  // * ev;
  double eg2 = eg;  // * eg;
  double ea2 = ea;  // * ea;

  // set Q
  Q_.diagonal() << et2, et2, et2,    // ng: r
                   ev2, ev2, ev2,    // na: v  -> p
                   eg2, eg2, eg2,    // nbg: bg -> w -> r
                   ea2, ea2, ea2;    // nba: ba -> a -> v -> p
}

void ESKF::Update() {
  R_ = R_ * SO3::Exp(dx_.template block<3, 1>(0, 0));
  p_ += dx_.template block<3, 1>(3, 0);
  v_ += dx_.template block<3, 1>(6, 0);

  bg_ += dx_.template block<3, 1>(9, 0);
  ba_ += dx_.template block<3, 1>(12, 0);

  g_ += dx_.template block<3, 1>(15, 0);
  g_ = g_gravity_norm * (g_.normalized());

  fw_R_ = R_;
  fw_p_ = p_;
  fw_v_ = v_;
  forward_time_ = current_obs_time_;
}


bool ESKF::Predict(const IMUData& imu, nav_msgs::Odometry& odom, nav_msgs::Odometry& odom1){
  if(!init_) {
    return false;
  }

  if(forward_time_ < 0){
    forward_time_ = imu.secs;
    forward_last_imu_ = imu;
    return false;
  }

  if(imu.secs <= forward_time_){
    return false;
  }

  double dt = imu.secs - forward_time_;
  V3 acc = 0.5 * (imu.acc + forward_last_imu_.acc);
  acc = imu_scale_ * acc;
  acc = acc - ba_;
  
  V3 gyr = 0.5 * (imu.gyr + forward_last_imu_.gyr) - bg_;
  V3 new_p = fw_p_ + fw_v_ * dt + 0.5 * (fw_R_.R() * acc) * dt * dt + 0.5 * g_ * dt * dt;
  V3 new_v = fw_v_ + fw_R_.R() * acc * dt + g_ * dt;
  SO3 new_R = fw_R_ * SO3::Exp(gyr , dt);

  fw_R_ = new_R;
  fw_v_ = new_v;
  fw_p_ = new_p;

  V4 coeffs = fw_R_.coeffs();
  odom.header.frame_id = "map";
  odom.pose.pose.position.x = fw_p_(0);
  odom.pose.pose.position.y = fw_p_(1);
  odom.pose.pose.position.z = fw_p_(2);
  odom.pose.pose.orientation.x = coeffs[0];
  odom.pose.pose.orientation.y = coeffs[1];
  odom.pose.pose.orientation.z = coeffs[2];
  odom.pose.pose.orientation.w = coeffs[3];
  odom.twist.twist.linear.x = fw_v_(0);
  odom.twist.twist.linear.y = fw_v_(1);
  odom.twist.twist.linear.z = fw_v_(2);
  odom.twist.twist.angular.x = imu.gyr(0);
  odom.twist.twist.angular.y = imu.gyr(1);
  odom.twist.twist.angular.z = imu.gyr(2);
  forward_time_ = imu.secs;
  forward_last_imu_ = imu;

  new_R.R_ = fw_R_.R_ * g_odom_robo.R_;
  new_p = fw_R_.R_ * ( - g_odom_robo.R_ * g_odom_robo.t_) + fw_p_;
  coeffs = new_R.coeffs();
  odom1 = odom;
  odom1.pose.pose.position.x = new_p(0);
  odom1.pose.pose.position.y = new_p(1);
  odom1.pose.pose.position.z = new_p(2);
  odom1.pose.pose.orientation.x = coeffs[0];
  odom1.pose.pose.orientation.y = coeffs[1];
  odom1.pose.pose.orientation.z = coeffs[2];
  odom1.pose.pose.orientation.w = coeffs[3];
  return true;
}


bool ESKF::Predict(const IMUData& imu) {

  if(last_imu_time_ < 0){
    last_imu_time_ = imu.secs;
    last_imu_ = imu;
    return false;
  }

  if(imu.secs <= last_obs_time_){
    last_imu_time_ = imu.secs;
    last_imu_ = imu;
    return false;
  }
  
  current_time_ = imu.secs;

  double dt;
  if(last_imu_time_ < last_obs_time_){
    dt = imu.secs - last_obs_time_;
  }else if (imu.secs > current_obs_time_){
    dt = current_obs_time_ - last_imu_time_;
    current_time_ = current_obs_time_;
  }else{
    dt = imu.secs - last_imu_time_;
  }

  V3 acc = 0.5 * (imu.acc + last_imu_.acc);
  acc = imu_scale_ * acc;
  acc = acc - ba_;
  raw_body_omega_ = 0.5 * (imu.gyr + last_imu_.gyr);
  body_omega_ = raw_body_omega_ - bg_;
  M3 Jr_dt = (dt * RightJacobianSO3(body_omega_, dt)).cast<scalar>();   // J_l(-phi) = J_r(phi)

  M3 R_m3 = R_.R_;
  M3 R_dt = R_m3 * dt;

  F_X f_x = F_X::Identity();
  f_x.template block<3, 3>(0, 0) = SO3::Exp(-body_omega_, dt).R_;
  f_x.template block<3, 3>(0, 9) = - Jr_dt;
  f_x.template block<3, 3>(3, 6) = M3::Identity() * dt;
  f_x.template block<3, 3>(6, 0) = - R_m3 * SO3::hat(acc) * dt;
  f_x.template block<3, 3>(6, 12) = - R_dt;
  f_x.template block<3, 3>(6, 15) = M3::Identity() * dt;
  

  F_W f_w = F_W::Zero();
  f_w.template block<3, 3>(0, 0) = - Jr_dt;
  f_w.template block<3, 3>(6, 3) = - R_dt;                 // v -> na
  f_w.template block<3, 3>(9, 6) = M3::Identity() * dt;    // ba
  f_w.template block<3, 3>(12, 9) = M3::Identity() * dt;   // bg

  P_ = f_x * P_ * f_x.transpose() + f_w * Q_ * f_w.transpose();

  global_acc_ = R_.R() * acc + g_;
  p_ = p_ + v_ * dt + 0.5 * global_acc_ * dt * dt;
  v_ = v_ + global_acc_ * dt;
  R_ = R_ * SO3::Exp(body_omega_, dt);

  last_imu_time_ = imu.secs;
  last_imu_ = imu;
  return true;
}


const int STATE_DIM = 18;
bool ESKF::UpdateObserve(ESKF::ObsFunc obs) {
  SO3 R_0 = R_;
  const auto wheel_prior = wheel_gyro_;
  const auto state_prior = GetSysState();
  const auto covariance_prior = P_;
  const V3 gravity_prior = g_;

  M6 HTVH;     // H^T * V^(-1) * H
  V6 HTVr;     // H^T * V^(-1) * residuals
  M18 Pk, Qk;

  need_converge_ = false;
  last_update_converged_ = false;
  last_update_diagnostic_.max_iterations = options_.num_iterations_;
  last_update_diagnostic_.quit_eps = options_.quit_eps_;
  last_update_diagnostic_.updates_finite = true;
  last_update_diagnostic_.iterations.clear();
  for (int iter = 0; iter < options_.num_iterations_; ++iter) {
    if(iter > 2){
      need_converge_ = true;
    }

    obs(GetKFState(), HTVH, HTVr);
    /**
     * J = diag(I_3, I_3, J_theta, I_3, I_3, I_3)
     * J_theta = I - 1/2 * δθ_k ∧
     * δθ_k = Log(R_k^T * R_0)  ?  --> Log(R_0^T * R_k) ?
     */
    Pk = P_;
    M3 J_theta = M3::Identity() - 0.5 * SO3::hat((R_0.inverse() * R_).log_vee());
    // V3 delta_theta = (R_0.inverse() * R_).log_vee();
    // M3 J_theta = A_matrix(delta_theta).transpose().cast<scalar>();
    for(int j = 0; j < STATE_DIM; j+=3){
      Pk.block<3,3>(0, j).noalias() = J_theta * P_.block<3,3>(0, j);
    }
    for(int j = 0; j < STATE_DIM; j+=3){
      Pk.block<3,3>(j, 0) = Pk.block<3,3>(j, 0) * J_theta.transpose();
    }

    /**
     * The normal Kalman filter formula: 
     * K_k = P_k * H_k^T * (H_k * P_k * H_k^T + V)^(-1)
     * δx_k = K_k * (z - h(x_k))
     * 
     * Using SMW identity transformation：
     * (A * B * (D + C * A * B)^(-1)) = ((A^(-1) + B * D^(-1) * C)^(-1) * B * D^(-1))
     * K_k = (P_k^(-1) + H_k^T * V^(-1) * H_k)^(-1) * H_k^T * V^(-1)
     * Q_k = (P_k^(-1) + H_k^T * V^(-1) * H_k)^(-1)
     * HTVr = H_k^T * V^(-1) * residuals
     * residuals = (z - h(x_k))
     */

    M18 Pk_inv = Pk.inverse();
    Pk_inv.block<6,6>(0,0) += HTVH;

    Qk = Pk_inv.inverse();

    V18 error_dx = V18::Zero();
    error_dx.head(6) = HTVr;

    dx_ = Qk * error_dx;

    // Capture before Update() and the final dx_.setZero(); diagnostics do not
    // alter the filter update or its existing convergence decision.
    IterationDiagnostic diagnostic;
    diagnostic.update_finite = dx_.allFinite();
    diagnostic.update_inf = diagnostic.update_finite
        ? static_cast<double>(dx_.lpNorm<Eigen::Infinity>())
        : std::numeric_limits<double>::infinity();
    for (int component = 0; component < STATE_DIM; ++component) {
      const double value = static_cast<double>(dx_[component]);
      if (!std::isfinite(value)) {
        diagnostic.max_component = component;
        diagnostic.max_component_value = value;
        break;
      }
      if (diagnostic.max_component < 0 ||
          std::abs(value) > std::abs(diagnostic.max_component_value)) {
        diagnostic.max_component = component;
        diagnostic.max_component_value = value;
      }
    }
    for (int block = 0; block < 6; ++block) {
      const auto update = dx_.segment<3>(block * 3);
      diagnostic.block_update_inf[block] = update.allFinite()
          ? static_cast<double>(update.lpNorm<Eigen::Infinity>())
          : std::numeric_limits<double>::infinity();
    }
    last_update_diagnostic_.updates_finite =
        last_update_diagnostic_.updates_finite && diagnostic.update_finite;
    last_update_diagnostic_.iterations.push_back(diagnostic);

    // update norm state
    Update();

    if (dx_.lpNorm<Eigen::Infinity>() < options_.quit_eps_ && iter > 0) {
      last_update_converged_ = true;
      break;
    }
  }

  // update P
  M18 temp_cov = M18::Identity();
  temp_cov.block<6,6>(0,0) = HTVH;
  P_ = wheel_enabled_ ? Qk.eval() : ((M18::Identity() - Qk * temp_cov) * Pk).eval();

  Pk = P_;

  // project P
  M3 J_theta = M3::Identity() - 0.5 * SO3::hat(dx_.template block<3, 1>(0, 0));
  // M3 J_theta = A_matrix(dx_.template block<3, 1>(0, 0)).transpose().cast<scalar>();   // J_l^T = J_r
  for(int j = 0; j < STATE_DIM; j+=3){
    Pk.block<3,3>(0, j).noalias() = J_theta * P_.block<3,3>(0, j);
  }
  for(int j = 0; j < STATE_DIM; j+=3){
    Pk.block<3,3>(j, 0) = Pk.block<3,3>(j, 0) * J_theta.transpose();
  }

  P_ = Pk;

  if (wheel_enabled_) {
    // Condition retained gyro samples on the same LiDAR update. Their noise is
    // correlated with the propagated state and must survive into the next interval.
    const wheel_fusion::M18 prior = covariance_prior.cast<double>();
    const auto solver = prior.ldlt();
    if (solver.info() == Eigen::Success && solver.isPositive()) {
      wheel_fusion::V18 delta;
      delta.segment<3>(0) = (state_prior.R.inverse()*R_).log_vee().cast<double>();
      delta.segment<3>(3) = (p_-state_prior.p).cast<double>();
      delta.segment<3>(6) = (v_-state_prior.v).cast<double>();
      delta.segment<3>(9) = (bg_-state_prior.bg).cast<double>();
      delta.segment<3>(12) = (ba_-state_prior.ba).cast<double>();
      // Gravity is normalized by Update(); recover its actual accumulated change.
      delta.segment<3>(15) = (g_-gravity_prior).cast<double>();
      const wheel_fusion::M18x6 regression = solver.solve(wheel_prior.cross);
      wheel_fusion::M18 reset = wheel_fusion::M18::Identity();
      reset.topLeftCorner<3,3>() -= 0.5*base_kinematics::hat(delta.head<3>());
      const wheel_fusion::M18 posterior = P_.cast<double>();
      // Express the posterior in the prior tangent before conditioning nuisance noise.
      const wheel_fusion::M18 inverse_reset = reset.inverse();
      const wheel_fusion::M18 old_tangent = inverse_reset*posterior*inverse_reset.transpose();
      wheel_gyro_.mean = wheel_prior.mean + regression.transpose()*delta;
      wheel_gyro_.covariance = wheel_prior.covariance +
          regression.transpose()*(old_tangent-prior)*regression;
      wheel_gyro_.covariance = (wheel_gyro_.covariance+wheel_gyro_.covariance.transpose()).eval()*0.5;
      wheel_gyro_.cross = posterior*inverse_reset.transpose()*regression;
      raw_body_omega_ = wheel_raw_gyro_ - (wheel_gyro_weights_*wheel_gyro_.mean).cast<scalar>();
      body_omega_ = raw_body_omega_ - bg_;
    }
  }

  dx_.setZero();
  
  last_obs_time_ = current_obs_time_;
  return true;
}

}
