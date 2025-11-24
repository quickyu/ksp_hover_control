#pragma once

#include <stdint.h>
#include <condition_variable>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <control_status_msgs/msg/control_status.hpp>

#include <krpc.hpp>
#include <krpc/services/krpc.hpp>
#include <krpc/services/space_center.hpp>
#include <krpc/services/ui.hpp>
#include <krpc/services/drawing.hpp>

#include "position_control.hpp"

using namespace krpc;
using namespace krpc::services;

class HoverControlNode : public rclcpp::Node
{
public:
   HoverControlNode();
   ~HoverControlNode() = default;

   void run_loop();

private:
   enum class FlightState {
      land = 0,
      in_flight = 1
   } flight_state_{FlightState::land};

   void universal_time_callback(double seconds);

   void start();

   double wait();

   void publish_control_status();

   rclcpp::Publisher<control_status_msgs::msg::ControlStatus>::SharedPtr control_status_pub_;
   rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;

   Client *client_;

   SpaceCenter *space_center_;
   SpaceCenter::Vessel vessel_;

   SpaceCenter::ReferenceFrame local_reference_frame_;

   krpc::Stream<std::tuple<double, double, double>> position_stream_;
   krpc::Stream<std::tuple<double, double, double>> velocity_stream_;
   krpc::Stream<float> mass_stream_;
   krpc::Stream<float> available_thrust_stream_;
   krpc::Stream<double> ut_stream_;

   PositionControl position_control_;

   Eigen::Vector3f position_sp_{0.f, 0.f, 0.f};

   Eigen::Vector3f velocity_;
   Eigen::Vector3f last_velocity_{0.f, 0.f, 0.f};
   Eigen::Vector3f position_;
   Eigen::Vector3f acceleration_;

   float mass_;
   float available_thrust_;
   float hover_thrust_;

   Eigen::Vector3f thrust_setpoint_;
   float throttle_;

   int takeoff_counter_{0};

   float delta_t_{0.0};
   double current_timestamp_{0.0};
   double last_timestamp_{0.0};

   std::mutex mutex_;
   std::condition_variable cv_;
   bool time_tick_{false};
};