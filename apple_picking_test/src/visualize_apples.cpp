/**
 * @file visualize_apples.cpp
 * @brief Standalone ROS 2 node to load orchard apple targets from CSV into MoveIt's
 *        PlanningScene (with optional clearing) for RViz inspection alongside the canopy OctoMap.
 */

#include "apple_scene_loader.hpp"

#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("visualize_apples");
  const auto log = node->get_logger();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });
  auto stop_spinner = [&]()
  {
    executor.cancel();
    if (spin_thread.joinable())
    {
      spin_thread.join();
    }
    rclcpp::shutdown();
  };

  const std::string default_csv =
      apple_scene_loader::getDefaultPointCloudResultsDir() + "/results_table.csv";
  node->declare_parameter<std::string>("apple_csv_path", default_csv);
  node->declare_parameter<std::string>("translation_yaml_path", "");
  node->declare_parameter<std::string>("base_frame_id", "world");
  node->declare_parameter<std::string>("apply_planning_scene_service", "/apply_planning_scene");
  node->declare_parameter<double>("apple_radius", 0.0);
  node->declare_parameter<double>("max_apple_radius", 0.064);
  node->declare_parameter<bool>("set_colors", true);
  node->declare_parameter<bool>("clear_apples", false);
  node->declare_parameter<bool>("keep_alive", false);

  const std::string apple_csv = node->get_parameter("apple_csv_path").as_string();
  const std::string trans_yaml = node->get_parameter("translation_yaml_path").as_string();
  const std::string base_frame = node->get_parameter("base_frame_id").as_string();
  const std::string apply_ps_service = node->get_parameter("apply_planning_scene_service").as_string();
  const double apple_radius_override = node->get_parameter("apple_radius").as_double();
  const double max_apple_radius = node->get_parameter("max_apple_radius").as_double();
  const bool set_colors = node->get_parameter("set_colors").as_bool();
  const bool clear_apples = node->get_parameter("clear_apples").as_bool();
  const bool keep_alive = node->get_parameter("keep_alive").as_bool();

  RCLCPP_INFO(log, "Apple CSV Path:   %s", apple_csv.c_str());
  RCLCPP_INFO(log, "Base Frame ID:    %s", base_frame.c_str());
  RCLCPP_INFO(log, "Apply PS Service: %s", apply_ps_service.c_str());

  auto ps_client = node->create_client<moveit_msgs::srv::ApplyPlanningScene>(apply_ps_service);
  if (!ps_client->wait_for_service(std::chrono::seconds(10)))
  {
    RCLCPP_ERROR(log, "Service '%s' is not available. Ensure MoveIt is running.", apply_ps_service.c_str());
    stop_spinner();
    return 1;
  }

  const auto translations = apple_scene_loader::loadTranslations(log, trans_yaml);
  const auto apples = apple_scene_loader::loadApplesFromCsv(
      apple_csv, translations, base_frame, log, Eigen::Vector3d(0.0, 0.0, 0.8), max_apple_radius);
  if (apples.empty())
  {
    RCLCPP_ERROR(log, "No valid apples loaded from '%s'.", apple_csv.c_str());
    stop_spinner();
    return 1;
  }

  if (clear_apples)
  {
    std::vector<std::string> ids;
    ids.reserve(apples.size());
    for (const auto &a : apples)
    {
      ids.push_back(a.id);
    }
    RCLCPP_INFO(log, "Clearing %zu apples from MoveIt Planning Scene...", ids.size());
    if (!apple_scene_loader::removeApplesFromPlanningScene(ps_client, ids, log))
    {
      RCLCPP_ERROR(log, "Failed to clear apples from Planning Scene.");
      stop_spinner();
      return 1;
    }
    RCLCPP_INFO(log, "Successfully cleared %zu apples from Planning Scene.", ids.size());
  }
  else
  {
    RCLCPP_INFO(log, "Applying %zu apple collision objects to Planning Scene...", apples.size());
    if (!apple_scene_loader::applyApplesToPlanningScene(
            ps_client, apples, base_frame, set_colors, log, apple_radius_override))
    {
      RCLCPP_ERROR(log, "Failed to apply apples to Planning Scene.");
      stop_spinner();
      return 1;
    }
    RCLCPP_INFO(log, "SUCCESS: %zu apples loaded into MoveIt Planning Scene.", apples.size());
  }

  if (keep_alive)
  {
    RCLCPP_INFO(log, "keep_alive is true; spinning until shutdown (Ctrl+C)...");
    if (spin_thread.joinable())
    {
      spin_thread.join();
    }
    rclcpp::shutdown();
    return 0;
  }

  stop_spinner();
  return 0;
}
