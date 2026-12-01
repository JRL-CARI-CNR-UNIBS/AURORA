/**
 * @file node.cpp
 * @brief Main file for the IK collision checker node.
 */

// ROS includes
#include <rclcpp/rclcpp.hpp>
#include <malloc.h>

// Local includes
#include <apple_ik_collision_server/apple_ik_collision.hpp>
#include <chrono>

using namespace std::chrono_literals;

/**
 * @brief Main function for the IK collision checker node.
 *
 * This node provides a service (`/apple_ik_collision_check`) f
 */
int main(int argc, char **argv)
{
  // Initialize ROS node
  rclcpp::init(argc, argv);
  auto nh = std::make_shared<rclcpp::Node>("apple_ik_collision_checker");

  // Initialize the collision checker
  apple_processing::AppleIKCollisionChecker aicc(nh);
  aicc.init();

  // Use a MultiThreadedExecutor to handle callbacks from the node and service client concurrently.
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(nh);
  std::thread spinner_thread([&executor]
                             { executor.spin(); });
  while (rclcpp::ok())
  {
    std::this_thread::sleep_for(1s);
    malloc_trim(0);
  }
  RCLCPP_INFO(nh->get_logger(), "Shutting down.");
  rclcpp::shutdown();
  return 0;
}