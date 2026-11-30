#include <rclcpp/rclcpp.hpp>
#include <ros2top/ros2top.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <iostream>

#include <ego_planner/ego_replan_fsm.h>

using namespace ego_planner;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ego_planner_node");

  EGOReplanFSM rebo_replan;

  rebo_replan.init(node);

  // ros2top: register for CPU/RAM/GPU monitoring; heartbeat every 3 s, unregister on exit.
  const std::string top_name = node->get_fully_qualified_name();
  const bool top_registered = ros2top::register_node(
    top_name, {{"description", "EGO-Planner local trajectory replanning"}, {"node_type", "local_planner"}});
  const auto top_heartbeat = node->create_wall_timer(
    std::chrono::seconds(3), [top_name]() { ros2top::heartbeat(top_name); });
  rclcpp::spin(node);
  if (top_registered) {
    ros2top::unregister_node(top_name);
  }
  rclcpp::shutdown();

  return 0;
}

// #include <ros/ros.h>
// #include <csignal>
// #include <visualization_msgs/Marker.h>

// #include <plan_manage/ego_replan_fsm.h>

// using namespace ego_planner;

// void SignalHandler(int signal) {
//   if(ros::isInitialized() && ros::isStarted() && ros::ok() && !ros::isShuttingDown()){
//     ros::shutdown();
//   }
// }

// int main(int argc, char **argv) {

//   signal(SIGINT, SignalHandler);
//   signal(SIGTERM,SignalHandler);

//   ros::init(argc, argv, "ego_planner_node", ros::init_options::NoSigintHandler);
//   ros::NodeHandle nh("~");

//   EGOReplanFSM rebo_replan;

//   rebo_replan.init(nh);

//   // ros::Duration(1.0).sleep();
//   ros::AsyncSpinner async_spinner(4);
//   async_spinner.start();
//   ros::waitForShutdown();

//   return 0;
// }