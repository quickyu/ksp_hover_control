#include <vector>

#include "hover_control_node.hpp"
#include "math.hpp"

HoverControlNode::HoverControlNode() : Node("ksp_hover_control")
{
   declare_parameter("ksp_host", "127.0.0.1");
   declare_parameter("ksp_rpc_port", 50000);
   declare_parameter("ksp_stream_port", 50001);
   declare_parameter("thrust_min", 0.4);
   declare_parameter("thrust_max", 1.0);
   declare_parameter("vel_limit_hori", 1.0);
   declare_parameter("vel_limit_up", 10.0);
   declare_parameter("vel_limit_down", 10.0);
   declare_parameter("horizontal_thrust_margin", 0.2);
   declare_parameter("tilt_limit", 2.0);
   declare_parameter("position_gains", std::vector<float>{1.0, 1.0, 1.0});
   declare_parameter("velocity_gains_p", std::vector<float>{0.3, 0.2, 0.2});
   declare_parameter("velocity_gains_i", std::vector<float>{0.03, 0.0, 0.0});
   declare_parameter("velocity_gains_d", std::vector<float>{0.0, 0.0, 0.0});
   declare_parameter("position_setpoint", std::vector<float>{500.0, 0.0, 0.0});

   clock_pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
   control_status_pub_ = create_publisher<control_status_msgs::msg::ControlStatus>("/control_status", 10);

   std::string ksp_host = get_parameter("ksp_host").as_string();
   int64_t rpc_port = get_parameter("ksp_rpc_port").as_int();
   int64_t stream_port = get_parameter("ksp_stream_port").as_int();

   {
      Client clinet("Hover", ksp_host, rpc_port, stream_port);
      SpaceCenter sc(&clinet);
      auto v = sc.active_vessel();
      v.auto_pilot().engage();
   }    

   client_ = new Client("Hover", ksp_host, rpc_port, stream_port);

   space_center_ = new SpaceCenter(client_);
   vessel_ = space_center_->active_vessel();
   RCLCPP_INFO(get_logger(), "Vessel name: %s", vessel_.name().c_str());

   auto ecef_reference_frame = vessel_.orbit().body().reference_frame();
   auto pos_ecef = vessel_.position(ecef_reference_frame);

   auto relative_frame = SpaceCenter::ReferenceFrame::create_relative(*client_, ecef_reference_frame, pos_ecef);
   local_reference_frame_ = SpaceCenter::ReferenceFrame::create_hybrid(*client_, relative_frame, vessel_.surface_reference_frame()); //ENU coordinate system, x: up, y: north, z: east

   position_stream_ = vessel_.position_stream(local_reference_frame_);

   velocity_stream_ = vessel_.velocity_stream(local_reference_frame_);

   mass_stream_ = vessel_.mass_stream();

   available_thrust_stream_ = vessel_.available_thrust_stream();

   ut_stream_ = space_center_->ut_stream();  
   ut_stream_.add_callback(std::bind(&HoverControlNode::universal_time_callback, this, std::placeholders::_1));

   float thrust_min = get_parameter("thrust_min").as_double();
   float thrust_max = get_parameter("thrust_max").as_double();
   RCLCPP_INFO(get_logger(), "thrust_min: %f, thrust_max: %f", thrust_min, thrust_max);
   position_control_.set_thrust_limits(thrust_min, thrust_max);

   float hori = get_parameter("vel_limit_hori").as_double();
   float up = get_parameter("vel_limit_up").as_double();
   float down = get_parameter("vel_limit_down").as_double();
   RCLCPP_INFO(get_logger(), "vel_limit_hori: %f, vel_limit_up: %f, vel_limit_down: %f", hori, up, down);
   position_control_.set_velocity_limits(hori, up, down);

   float hori_thrust_margin = get_parameter("horizontal_thrust_margin").as_double();
   RCLCPP_INFO(get_logger(), "horizontal_thrust_margin: %f", hori_thrust_margin);
   position_control_.set_horizontal_thrust_margin(hori_thrust_margin);

   float tilt_limit = get_parameter("tilt_limit").as_double();
   RCLCPP_INFO(get_logger(), "tilt_limit: %f", tilt_limit);
   position_control_.set_tilt_limit(math::deg_to_rad(tilt_limit));

   std::vector<double> pos_gains = get_parameter("position_gains").as_double_array();
   RCLCPP_INFO(get_logger(), "position gains: %f, %f, %f", pos_gains[0], pos_gains[1], pos_gains[2]);
   position_control_.set_position_gains({static_cast<float>(pos_gains[0]), static_cast<float>(pos_gains[1]), static_cast<float>(pos_gains[2])});

   std::vector<double> vel_gains_p = get_parameter("velocity_gains_p").as_double_array();
   std::vector<double> vel_gains_i = get_parameter("velocity_gains_i").as_double_array();
   std::vector<double> vel_gains_d = get_parameter("velocity_gains_d").as_double_array();
   RCLCPP_INFO(get_logger(), "vel_gains_p: %f, %f, %f", vel_gains_p[0], vel_gains_p[1], vel_gains_p[2]);  
   RCLCPP_INFO(get_logger(), "vel_gains_i: %f, %f, %f", vel_gains_i[0], vel_gains_i[1], vel_gains_i[2]);    
   RCLCPP_INFO(get_logger(), "vel_gains_d: %f, %f, %f", vel_gains_d[0], vel_gains_d[1], vel_gains_d[2]);  
   position_control_.set_velocity_gains({static_cast<float>(vel_gains_p[0]), static_cast<float>(vel_gains_p[1]), static_cast<float>(vel_gains_p[2])}, 
                                       {static_cast<float>(vel_gains_i[0]), static_cast<float>(vel_gains_i[1]), static_cast<float>(vel_gains_i[2])}, 
                                       {static_cast<float>(vel_gains_d[0]), static_cast<float>(vel_gains_d[1]), static_cast<float>(vel_gains_d[2])});

   std::vector<double> pos_sp = get_parameter("position_setpoint").as_double_array();
   RCLCPP_INFO(get_logger(), "position_setpoint: %f, %f, %f", pos_sp[0], pos_sp[1], pos_sp[2]);
   position_sp_ = {static_cast<float>(pos_sp[0]), static_cast<float>(pos_sp[1]), static_cast<float>(pos_sp[2])};

   position_control_.reset_integral();
}

void HoverControlNode::universal_time_callback(double seconds)
{
   double sec, nano_sec;
   nano_sec = modf(seconds, &sec);

   rosgraph_msgs::msg::Clock clock;
   clock.clock.sec = static_cast<int32_t>(sec);
   clock.clock.nanosec = static_cast<uint32_t>(nano_sec*1e9);
   clock_pub_->publish(clock);

   std::unique_lock<std::mutex> lock(mutex_);
   current_timestamp_ = seconds;
   time_tick_ = true;
   cv_.notify_one(); 
}

double HoverControlNode::wait()
{
   std::unique_lock<std::mutex> lock(mutex_);
   cv_.wait(lock, [this] { return time_tick_; });
   time_tick_ = false;
   return current_timestamp_;
}

void HoverControlNode::start()
{
   vessel_.auto_pilot().set_reference_frame(local_reference_frame_);
   vessel_.auto_pilot().engage();
   vessel_.auto_pilot().target_pitch_and_heading(90.f, 0.f);
   vessel_.control().set_throttle(0.0);
   vessel_.control().activate_next_stage();

   last_timestamp_ = ut_stream_();
   ut_stream_.start();

   std::this_thread::sleep_for(std::chrono::seconds(1));

   vessel_.control().set_throttle(1.0); 

   Drawing drawing{client_};
   drawing.clear();

   auto line = drawing.add_line({0.f, 0.f, 0.f}, {20.f, 0.f, 0.f}, local_reference_frame_);
   line.set_color({1, 0, 0});
   line.set_thickness(0.7);

   line = drawing.add_line({0.f, 0.f, 0.f}, {0.f, 20.f, 0.f}, local_reference_frame_);
   line.set_color({0, 1, 0});
   line.set_thickness(0.7);

   line = drawing.add_line({0.f, 0.f, 0.f}, {0.f, 0.f, 20.f}, local_reference_frame_);
   line.set_color({0, 0, 1});
   line.set_thickness(0.7);
}

void HoverControlNode::run_loop()
{
   start();
  
   while (true) {
      double timestamp = wait();

      delta_t_ = timestamp - last_timestamp_;
      last_timestamp_ = timestamp;

      std::tuple<double, double, double> vel = velocity_stream_();
      velocity_ = Eigen::Vector3f(std::get<0>(vel), std::get<1>(vel), std::get<2>(vel));

      acceleration_ = (velocity_ - last_velocity_) / delta_t_;
      last_velocity_ = velocity_;

      std::tuple<double, double, double> pos = position_stream_();
      position_ = Eigen::Vector3f(std::get<0>(pos), std::get<1>(pos), std::get<2>(pos));

      mass_ = mass_stream_();
      available_thrust_ = available_thrust_stream_();
      hover_thrust_ = mass_ * math::CONSTANTS_ONE_G / available_thrust_;       
 
      switch (flight_state_) {
      case FlightState::land:
         takeoff_counter_++;
         if (takeoff_counter_ == 300) {
            flight_state_ = FlightState::in_flight;
            position_control_.set_hover_thrust(hover_thrust_);

            auto landing_legs = vessel_.parts().legs();
            for (auto &leg : landing_legs) {
               leg.set_deployed(false);
            }
         }
         break;

      case FlightState::in_flight:
         {
            position_control_.set_state(position_, velocity_, acceleration_);
            position_control_.set_input_setpoint(position_sp_, {0., 0., 0.}, {0., 0., 0.});
            position_control_.update_hover_thrust(hover_thrust_);  
            position_control_.update(delta_t_); 

            thrust_setpoint_ = position_control_.get_thrust_setpoint();

            float thrust_norm = thrust_setpoint_.norm();
            throttle_ = (thrust_norm - 0.39) / (1.0 - 0.39);
            if (throttle_ < 0.01) {
               throttle_ = 0.01;
            }

            Eigen::Vector3f direction_vector = thrust_setpoint_.normalized();

            vessel_.auto_pilot().set_target_direction({direction_vector.x(), direction_vector.y(), direction_vector.z()});
            vessel_.control().set_throttle(throttle_);
         }   
         break;

      default: 
         throw std::runtime_error("Invalid flight state.");         
      }

      publish_control_status();
   }   
}

void HoverControlNode::publish_control_status()
{
   control_status_msgs::msg::ControlStatus control_status;

   control_status.header.stamp = get_clock()->now();

   control_status.position.x = position_.x();
   control_status.position.y = position_.y();
   control_status.position.z = position_.z();

   control_status.velocity.x = velocity_.x();
   control_status.velocity.y = velocity_.y();
   control_status.velocity.z = velocity_.z();

   control_status.acceleration.x = acceleration_.x();
   control_status.acceleration.y = acceleration_.y();
   control_status.acceleration.z = acceleration_.z();

   control_status.position_setpoint.x = position_sp_.x();
   control_status.position_setpoint.y = position_sp_.y();
   control_status.position_setpoint.z = position_sp_.z();

   Eigen::Vector3f vel_sp = position_control_.get_velocity_setpoint();
   control_status.velocity_setpoint.x = vel_sp.x();
   control_status.velocity_setpoint.y = vel_sp.y();
   control_status.velocity_setpoint.z = vel_sp.z();
    
   control_status.thrust.x = thrust_setpoint_.x();
   control_status.thrust.y = thrust_setpoint_.y();
   control_status.thrust.z = thrust_setpoint_.z(); 

   control_status.current_mass = mass_;
   control_status.throttle = throttle_;
   control_status.available_thrust = available_thrust_;
   control_status.hover_thrust = hover_thrust_;

   control_status_pub_->publish(control_status);
}