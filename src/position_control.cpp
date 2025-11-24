#include <iostream>
#include <float.h>

#include "position_control.hpp"
#include "math.hpp"

void PositionControl::set_position_gains(const Eigen::Vector3f &kp)
{
   gain_pos_p_ = kp;
}

void PositionControl::set_velocity_gains(const Eigen::Vector3f &kp, const Eigen::Vector3f &ki, const Eigen::Vector3f &kd)
{
   gain_vel_p_ = kp;
   gain_vel_i_ = ki;
   gain_vel_d_ = kd;
}

void PositionControl::set_velocity_limits(const float vel_horizontal, const float vel_up, float vel_down)
{
   lim_vel_horizontal_ = vel_horizontal;
   lim_vel_up_ = vel_up;
   lim_vel_down_ = vel_down;
}

void PositionControl::set_thrust_limits(const float min, const float max)
{
   lim_thr_min_ = std::max(min, 10e-4f);
   lim_thr_max_ = max;
}

void PositionControl::set_horizontal_thrust_margin(const float margin)
{
   lim_thr_yz_margin_ = margin;
}

void PositionControl::set_tilt_limit(const float tilt)
{
   lim_tilt_ = tilt;
}

void PositionControl::set_hover_thrust(const float hover_thrust)
{
   hover_thrust_ = math::constrain(hover_thrust, HOVER_THRUST_MIN, HOVER_THRUST_MAX);
}

void PositionControl::update_hover_thrust(const float hover_thrust_new)
{
   const float previous_hover_thrust = hover_thrust_;

   set_hover_thrust(hover_thrust_new);

   vel_int_[0] += (accel_sp_.x() - math::CONSTANTS_ONE_G) * previous_hover_thrust / hover_thrust_ + math::CONSTANTS_ONE_G - accel_sp_.x();
}

void PositionControl::set_state(const Eigen::Vector3f &position, const Eigen::Vector3f &velocity, const Eigen::Vector3f &accel)
{
   pos_ = position;
   vel_ = velocity;
   vel_dot_ = accel;
}

void PositionControl::set_input_setpoint(const Eigen::Vector3f &position, const Eigen::Vector3f &velocity, const Eigen::Vector3f &accel)
{
   pos_sp_ = position;
   vel_sp_ = velocity;
   accel_sp_ = accel;
}

bool PositionControl::update(const float dt)
{
   //bool valid = input_valid();

   //if (valid) {
      position_control();
      velocity_control(dt);
   //}

	//return valid && math::is_all_finite(accel_sp_) && math::is_all_finite(thrust_sp_);
   return true;
}

void PositionControl::position_control()
{
   Eigen::Vector3f vel_sp_position = (pos_sp_ - pos_).cwiseProduct(gain_pos_p_);

   math::add_nn_v(vel_sp_, vel_sp_position);
   math::set_nan_zero_v(vel_sp_position);

   Eigen::Vector3f diff_v = vel_sp_ - vel_sp_position;
   Eigen::Vector2f vel_sp_yz = constrain_horizontal_velocity({vel_sp_position.y(), vel_sp_position.z()}, {diff_v.y(), diff_v.z()}, lim_vel_horizontal_);
   vel_sp_[1] = vel_sp_yz[0];
   vel_sp_[2] = vel_sp_yz[1];
   vel_sp_[0] = math::constrain(static_cast<float>(vel_sp_.x()), -lim_vel_down_, lim_vel_up_); // upward velocity is positive.
}

void PositionControl::velocity_control(const float dt)
{
   vel_int_[0] = math::constrain(static_cast<float>(vel_int_.x()), -math::CONSTANTS_ONE_G, math::CONSTANTS_ONE_G);

   Eigen::Vector3f vel_error = vel_sp_ - vel_;
   Eigen::Vector3f acc_sp_velocity = vel_error.cwiseProduct(gain_vel_p_) + vel_int_ - vel_dot_.cwiseProduct(gain_vel_d_);

	math::add_nn_v(accel_sp_, acc_sp_velocity);

   acceleration_control();

   if ((thrust_sp_.x() < lim_thr_min_ && vel_error.x() <= 0.f) ||
      (thrust_sp_.x() > lim_thr_max_ && vel_error.x() > 0.f)) {
      vel_error[0] = 0.f;
   }

   Eigen::Vector2f thrust_sp_yz{thrust_sp_.y(), thrust_sp_.z()};

   float thrust_sp_yz_norm = thrust_sp_yz.norm();
   float thrust_max_squared = lim_thr_max_ * lim_thr_max_;

   float allocated_horizontal_thrust = std::min(thrust_sp_yz_norm, lim_thr_yz_margin_);
   float thrust_x_max_squared = thrust_max_squared - allocated_horizontal_thrust * allocated_horizontal_thrust;

   thrust_sp_.x() = std::min(static_cast<float>(thrust_sp_.x()), sqrtf(thrust_x_max_squared)); 

   float thrust_max_yz_squared = thrust_max_squared - thrust_sp_.x() * thrust_sp_.x();
   float thrust_max_yz = 0.f;

   if (thrust_max_yz_squared > 0.f) {
      thrust_max_yz = sqrtf(thrust_max_yz_squared);
   }

   if (thrust_sp_yz_norm > thrust_max_yz) {
      thrust_sp_yz = thrust_sp_yz / thrust_sp_yz_norm * thrust_max_yz;
      thrust_sp_.y() = thrust_sp_yz[0];
      thrust_sp_.z() = thrust_sp_yz[1];
   }

   Eigen::Vector2f acc_sp_yz_produced = thrust_sp_yz * (math::CONSTANTS_ONE_G / hover_thrust_);

   Eigen::Vector2f accel_sp_yz{accel_sp_.y(), accel_sp_.z()};

   if (accel_sp_yz.squaredNorm() > acc_sp_yz_produced.squaredNorm()) {
      float arw_gain = 2.f / gain_vel_p_.y();

      Eigen::Vector2f vel_error_yz{vel_error.y(), vel_error.z()};

      vel_error_yz = vel_error_yz - arw_gain * (accel_sp_yz - acc_sp_yz_produced);

      vel_error.y() = vel_error_yz[0];
      vel_error.z() = vel_error_yz[1];
   }

   math::set_nan_zero_v(vel_error);
   vel_int_ += vel_error.cwiseProduct(gain_vel_i_) * dt;
}

void PositionControl::acceleration_control()
{
	float z_specific_force = math::CONSTANTS_ONE_G;

   if (!decouple_accel_) {
      z_specific_force += accel_sp_.x();
   }

	Eigen::Vector3f body_z = Eigen::Vector3f(z_specific_force, accel_sp_.y(), accel_sp_.z()).normalized();
	limit_tilt(body_z, {1.0, 0.0, 0.0}, lim_tilt_);

	float thrust_enu_z = accel_sp_.x() * (hover_thrust_ / math::CONSTANTS_ONE_G) + hover_thrust_;
	float cos_enu_body = Eigen::Vector3f{1.0, 0.0, 0.0}.dot(body_z);
	float collective_thrust = std::max(thrust_enu_z / cos_enu_body, lim_thr_min_);
	thrust_sp_ = body_z * collective_thrust;
}

bool PositionControl::input_valid()
{
   bool valid = true;

   // Every axis x, y, z needs to have some setpoint
   for (int i = 0; i < 3; i++) {
      valid = valid && (math::is_finite(pos_sp_[i]) || math::is_finite(vel_sp_[i]) || math::is_finite(accel_sp_[i]));
   }

   // x and y input setpoints always have to come in pairs
   valid = valid && (math::is_finite(pos_sp_[0]) == math::is_finite(pos_sp_[1]));
   valid = valid && (math::is_finite(vel_sp_[0]) == math::is_finite(vel_sp_[1]));
   valid = valid && (math::is_finite(accel_sp_[0]) == math::is_finite(accel_sp_[1]));

   // For each controlled state the estimate has to be valid
   for (int i = 0; i < 3; i++) {
      if (math::is_finite(pos_sp_[i])) {
         valid = valid && math::is_finite(pos_[i]);
      }

      if (math::is_finite(vel_sp_[i])) {
         valid = valid && math::is_finite(vel_[i]) && math::is_finite(vel_dot_[i]);
      }
   }

   return valid;
}

Eigen::Vector2f PositionControl::constrain_horizontal_velocity(const Eigen::Vector2f &v0, const Eigen::Vector2f &v1, const float &max)
{
   if ((v0 + v1).norm() <= max) {
      return v0 + v1;
	} else if (v0.norm() >= max) {
      return v0.normalized() * max;
   } else if (fabsf((v1 - v0).norm()) < 0.001f) {
      return v0.normalized() * max;
   } else if (v0.norm() < 0.001f) {
      return v1.normalized() * max;
   } else {
      Eigen::Vector2f u1 = v1.normalized();
      float m = u1.dot(v0);
      float c = v0.dot(v0) - max * max;
      float s = -m + sqrtf(m * m - c);
      return v0 + u1 * s;
	}
}

void PositionControl::limit_tilt(Eigen::Vector3f &body_unit, const Eigen::Vector3f &world_unit, const float max_angle)
{
   // determine tilt
   const float dot_product_unit = body_unit.dot(world_unit);
   float angle = acosf(dot_product_unit);

   // limit tilt
   angle = std::min(angle, max_angle);
   Eigen::Vector3f rejection = body_unit - (dot_product_unit * world_unit);

   // corner case exactly parallel vectors
   if (rejection.squaredNorm() < FLT_EPSILON) {
      rejection[0] = 1.f;
   }

   body_unit = cosf(angle) * world_unit + sinf(angle) * rejection.normalized();
}

void PositionControl::reset_integral()
{
   vel_int_ = {0.f, 0.f, 0.f};
}

void PositionControl::reset_integral_yz()
{
   vel_int_.y() = 0.f;
   vel_int_.z() = 0.f;
}

void PositionControl::decouple_hori_vert_accel(bool val)
{
   decouple_accel_ = val; 
}

Eigen::Vector3f PositionControl::get_thrust_setpoint()
{
   return thrust_sp_;
}

Eigen::Vector3f PositionControl::get_velocity_setpoint()
{
   return vel_sp_;
}