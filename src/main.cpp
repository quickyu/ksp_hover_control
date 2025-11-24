#include "hover_control_node.hpp"

int main(int argc, char ** argv)
{
   rclcpp::init(argc, argv);

   HoverControlNode node;

   node.run_loop();

   rclcpp::shutdown();
   
   return 0;
}
