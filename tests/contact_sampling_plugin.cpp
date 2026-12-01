#include <mujoco_ros/plugin_utils.h>
#include <pluginlib/class_list_macros.h>
#include <rm_mujoco/leg_spring.h>

#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <string>

namespace rm_mujoco
{
// Explicitly loaded test observer. Never writes mjData, publishes feedback, or calls mj_forward.
class ContactSamplingPlugin : public mujoco_ros::MujocoPlugin
{
public:
  void controlCallback(const mjModel* m, mjData* d) override
  {
    if (!file_.is_open())
      return;
    if (seq_ > 0 && d->time <= last_written_time_)
    {
      ROS_ERROR("Contact sampling stopped: physical time restarted; retain this file as a failed trial prefix");
      file_.close();
      cached_ = false;
      return;
    }
    row_.fill(std::numeric_limits<double>::quiet_NaN());
    row_[0] = seq_;
    row_[1] = d->time;
    for (int i = 0; i < 6; ++i)
    {
      row_[4 + 4 * i] = d->qpos[m->jnt_qposadr[joints_[i]]];
      row_[5 + 4 * i] = d->qvel[m->jnt_dofadr[joints_[i]]];
      row_[6 + 4 * i] = d->qfrc_applied[m->jnt_dofadr[joints_[i]]];
    }
    for (int i = 0; i < 4; ++i)
      row_[28 + i] = d->sensordata[quat_ + i];
    for (int i = 0; i < 3; ++i)
    {
      row_[32 + i] = d->sensordata[gyro_ + i];
      row_[35 + i] = d->sensordata[acc_ + i];
    }
    for (int side = 0; side < 2; ++side)
    {
      mjtNum radial[3], velocity[6];
      mju_sub3(radial, d->site_xpos + 3 * wheel_sites_[side], d->site_xpos + 3 * hip_sites_[side]);
      row_[50 + side] = mju_norm3(radial);
      row_[52 + side] = spring_.force(row_[50 + side]);
      row_[54 + side] = d->site_xpos[3 * wheel_sites_[side] + 2];
      mj_objectVelocity(m, d, mjOBJ_SITE, wheel_sites_[side], velocity, 0);
      row_[56 + side] = velocity[5];
    }
    double mass = 0., com_z = 0., com_vz = 0., com_vx = 0., com_vy = 0.;
    for (int body = 1; body < m->nbody; ++body)
    {
      mjtNum velocity[6];
      mj_objectVelocity(m, d, mjOBJ_BODY, body, velocity, 0);
      mass += m->body_mass[body];
      com_z += m->body_mass[body] * d->xipos[3 * body + 2];
      com_vz += m->body_mass[body] * velocity[5];
      com_vx += m->body_mass[body] * velocity[3];
      com_vy += m->body_mass[body] * velocity[4];
    }
    row_[58] = com_z / mass;
    row_[59] = com_vz / mass;
    row_[60] = com_vx / mass;
    row_[61] = com_vy / mass;
    cached_ = true;
  }

  void lastStageCallback(const mjModel* m, mjData* d) override
  {
    if (!cached_ || !file_.is_open())
      return;
    cached_ = false;
    row_[2] = d->time;
    row_[3] = row_[2] - row_[1];
    if (std::abs(row_[3] - m->opt.timestep) > 1e-8)
    {
      ROS_ERROR("Contact sampling stopped: callback/physics timestamps do not describe one step");
      file_.close();
      return;
    }
    for (int i = 0; i < 6; ++i)
      row_[7 + 4 * i] = d->qfrc_applied[m->jnt_dofadr[joints_[i]]];
    for (int i = 0; i < 3; ++i)
      row_[38 + i] = d->sensordata[acc_ + i];
    for (int i = 41; i < 50; ++i)
      row_[i] = 0.;
    for (int i = 0; i < d->ncon; ++i)
    {
      const auto& contact = d->contact[i];
      const int b1 = m->geom_bodyid[contact.geom[0]], b2 = m->geom_bodyid[contact.geom[1]];
      if ((b1 == 0) == (b2 == 0))
        continue;
      const int robot_body = b1 == 0 ? b2 : b1;
      mjtNum force[6];
      mj_contactForce(m, d, i, force);
      const double sign = b1 == 0 ? 1. : -1.;
      const double fz = sign * (contact.frame[2] * force[0] + contact.frame[5] * force[1] +
                                contact.frame[8] * force[2]);
      int side = -1;
      for (int j = 0; j < 2; ++j)
        if (robot_body == wheel_bodies_[j])
          side = j;
      if (side >= 0)
      {
        row_[41 + side] += force[0];
        row_[43 + side] += fz;
        row_[45 + side] += 1.;
      }
      else
        row_[47] += fz;
    }
    for (int i = 0; i < d->nefc; ++i)
      if (d->efc_type[i] == mjCNSTR_LIMIT_TENDON)
        for (int side = 0; side < 2; ++side)
          if (d->efc_id[i] == tendons_[side])
            row_[48 + side] = 1.;
    for (std::size_t i = 0; i < row_.size(); ++i)
      file_ << (i ? "," : "") << row_[i];
    file_ << '\n';
    last_written_time_ = row_[1];
    if (++seq_ % 1000 == 0)
      file_.flush();
  }

protected:
  bool load(const mjModel* m, mjData*) override
  {
    if (m->opt.integrator != mjINT_IMPLICITFAST || !rosparam_config_.hasMember("output_path") ||
        !spring_.initialize(m))
    {
      ROS_ERROR("ContactSamplingPlugin requires implicitfast, output_path, and the existing spring definition");
      return false;
    }
    const char* names[] = { "left_hip_joint", "left_knee_joint", "left_wheel_joint",
                             "right_hip_joint", "right_knee_joint", "right_wheel_joint" };
    for (int i = 0; i < 6; ++i)
      if ((joints_[i] = mj_name2id(m, mjOBJ_JOINT, names[i])) < 0)
        return false;
    auto sensor_address = [&](const char* name) {
      const int id = mj_name2id(m, mjOBJ_SENSOR, name);
      return id < 0 ? -1 : m->sensor_adr[id];
    };
    quat_ = sensor_address("base_imu_quat");
    gyro_ = sensor_address("base_imu_gyro");
    acc_ = sensor_address("base_imu_acc");
    if (quat_ < 0 || gyro_ < 0 || acc_ < 0)
      return false;
    for (int side = 0; side < 2; ++side)
    {
      const std::string prefix = side == 0 ? "left" : "right";
      wheel_bodies_[side] = mj_name2id(m, mjOBJ_BODY, (prefix + "_wheel").c_str());
      hip_sites_[side] = mj_name2id(m, mjOBJ_SITE, (prefix + "_spring_hip").c_str());
      wheel_sites_[side] = mj_name2id(m, mjOBJ_SITE, (prefix + "_spring_wheel").c_str());
      tendons_[side] = mj_name2id(m, mjOBJ_TENDON, (prefix + "_leg_length_limit").c_str());
      if (wheel_bodies_[side] < 0 || hip_sites_[side] < 0 || wheel_sites_[side] < 0 || tendons_[side] < 0)
        return false;
    }
    file_.open(static_cast<std::string>(rosparam_config_["output_path"]));
    if (!file_)
      return false;
    file_ << std::setprecision(17)
          << "seq,t_state,t_after,dt,q_lh,dq_lh,tau_held_lh,tau_applied_lh,q_lk,dq_lk,tau_held_lk,tau_applied_lk,"
             "q_lw,dq_lw,tau_held_lw,tau_applied_lw,q_rh,dq_rh,tau_held_rh,tau_applied_rh,"
             "q_rk,dq_rk,tau_held_rk,tau_applied_rk,q_rw,dq_rw,tau_held_rw,tau_applied_rw,"
             "imu_qw,imu_qx,imu_qy,imu_qz,gyro_ix,gyro_iy,gyro_iz,acc_held_ix,acc_held_iy,acc_held_iz,"
             "acc_current_ix,acc_current_iy,acc_current_iz,normal_l,normal_r,force_z_l,force_z_r,"
             "ncontact_l,ncontact_r,other_ground_fz,limit_l,limit_r,spring_length_l,spring_length_r,"
             "spring_force_l,spring_force_r,wheel_z_l,wheel_z_r,wheel_vz_l,wheel_vz_r,com_z,com_vz,com_vx,com_vy\n";
    ROS_INFO("Test-only contact sampling loaded; no feedback or physics writes");
    file_.flush();
    return true;
  }

  void reset() override
  {
    // One file per unbroken physical timeline. The runner creates a new launch for each cold start.
    file_.close();
    cached_ = false;
  }

private:
  std::ofstream file_;
  std::array<double, 62> row_{};
  std::array<int, 6> joints_{};
  std::array<int, 2> wheel_bodies_{}, hip_sites_{}, wheel_sites_{}, tendons_{};
  int quat_{ -1 }, gyro_{ -1 }, acc_{ -1 };
  unsigned long long seq_{ 0 };
  double last_written_time_{ -1. };
  bool cached_{ false };
  LegSpring spring_;
};
}  // namespace rm_mujoco

PLUGINLIB_EXPORT_CLASS(rm_mujoco::ContactSamplingPlugin, mujoco_ros::MujocoPlugin)
