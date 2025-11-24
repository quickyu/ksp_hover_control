#pragma once

#include <Eigen/Dense>

class PositionControl { 
public:  
   PositionControl() = default;  
   ~PositionControl() = default;

   void set_position_gains(const Eigen::Vector3f &kp);

   void set_velocity_gains(const Eigen::Vector3f &kp, const Eigen::Vector3f &ki, const Eigen::Vector3f &kd);

   void set_velocity_limits(const float vel_horizontal, const float vel_up, float vel_down);

   void set_thrust_limits(const float min, const float max);

   void set_horizontal_thrust_margin(const float margin);

   void set_tilt_limit(const float tilt);

   void set_hover_thrust(const float hover_thrust);

   void update_hover_thrust(const float hover_thrust_new);

   void set_state(const Eigen::Vector3f &position, const Eigen::Vector3f &velocity, const Eigen::Vector3f &accel);

   void set_input_setpoint(const Eigen::Vector3f &position, const Eigen::Vector3f &velocity, const Eigen::Vector3f &accel);

   bool update(const float dt);

   void reset_integral();

   void reset_integral_yz();

   void decouple_hori_vert_accel(bool val);

   Eigen::Vector3f get_thrust_setpoint();

   Eigen::Vector3f get_velocity_setpoint();

private:
   static constexpr float HOVER_THRUST_MIN = 0.4f;
   static constexpr float HOVER_THRUST_MAX = 0.9f;

   bool input_valid();

   void position_control(); 

   void velocity_control(const float dt); 

   void acceleration_control(); 

   Eigen::Vector2f constrain_horizontal_velocity(const Eigen::Vector2f &v0, const Eigen::Vector2f &v1, const float &max);

   void limit_tilt(Eigen::Vector3f &body_unit, const Eigen::Vector3f &world_unit, const float max_angle);

	// Gains
   Eigen::Vector3f gain_pos_p_;
   Eigen::Vector3f gain_vel_p_;
   Eigen::Vector3f gain_vel_i_;
   Eigen::Vector3f gain_vel_d_;

	// Limits
   float lim_vel_horizontal_{}; 
   float lim_vel_up_{}; 
   float lim_vel_down_{}; 
   float lim_thr_min_{}; 
   float lim_thr_max_{}; 
   float lim_thr_yz_margin_{}; 
   float lim_tilt_{}; 

   float hover_thrust_{}; 
   bool decouple_accel_{true}; 

   // States
   Eigen::Vector3f pos_; 
   Eigen::Vector3f vel_; 
   Eigen::Vector3f vel_dot_; 
   Eigen::Vector3f vel_int_; 

   // Setpoints
   Eigen::Vector3f pos_sp_;
   Eigen::Vector3f vel_sp_;
   Eigen::Vector3f accel_sp_;
   Eigen::Vector3f thrust_sp_;
};