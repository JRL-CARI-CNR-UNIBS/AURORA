/**
 * @file apple_ik_collision.hpp
 * @brief Two-stage collision-free IK service for fruit harvesting targets.
 */

#pragma once

#include <apple_msgs/srv/ik_collision_request.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <ik_solver_msgs/msg/configuration.hpp>
#include <ik_solver_msgs/srv/collision_checking.hpp>
#include <ik_solver_msgs/srv/get_ik_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace apple_processing
{

  /// Candidate joint configuration together with its apple ID, cost, and collision status.
  struct IkCollisionResult
  {
    std::string apple_idx;
    std::vector<double> joint_values;
    double apple_cost{};
    bool collision_free{false};
  };

  /**
   * @brief Orchestrates IK generation and MoveIt collision checking via ROS 2 services.
   */
  class AppleIKCollisionChecker
  {
  public:
    explicit AppleIKCollisionChecker(const rclcpp::Node::SharedPtr &nh);
    ~AppleIKCollisionChecker() = default;

    /**
     * @brief Service callback returning collision-free joint configurations for requested apples.
     */
    void ikCollisionCheck(const std::shared_ptr<apple_msgs::srv::IkCollisionRequest::Request> req,
                          std::shared_ptr<apple_msgs::srv::IkCollisionRequest::Response> res);

    /**
     * @brief Advertises `/apple_ik_collision_check` and waits for backend IK/collision services.
     */
    void init();

  protected:
    rclcpp::Node::SharedPtr nh_;
    rclcpp::CallbackGroup::SharedPtr callback_group_;
    rclcpp::Service<apple_msgs::srv::IkCollisionRequest>::SharedPtr server_;

    std::string base_frame_;
    bool detailed_request_ = false;

    std::vector<std::string> unreachable_apple_ids_;
    std::vector<std::string> joint_names_;
    std::unordered_map<std::string, std::vector<ik_solver_msgs::msg::Configuration>> cached_ik_solutions_;

    rclcpp::Client<ik_solver_msgs::srv::GetIkArray>::SharedPtr ik_client_;
    rclcpp::Client<ik_solver_msgs::srv::CollisionChecking>::SharedPtr cc_client_;

    std::pair<
        std::vector<IkCollisionResult>,
        ik_solver_msgs::srv::CollisionChecking::Request::SharedPtr>
    requestIkSolutions(const geometry_msgs::msg::PoseArray &apple_poses,
                       const std::vector<double> &apple_costs,
                       const std::vector<std::string> &apple_ids);

    ik_solver_msgs::srv::GetIkArray::Request::SharedPtr
    buildIkRequest(const geometry_msgs::msg::PoseArray &apple_poses);

    std::pair<
        std::vector<IkCollisionResult>,
        ik_solver_msgs::srv::CollisionChecking::Request::SharedPtr>
    buildIkCollisionResults(
        const ik_solver_msgs::srv::GetIkArray::Response::SharedPtr &ik_resp,
        const std::vector<double> &apple_costs,
        const std::vector<std::string> &apple_ids);

    std::pair<
        std::vector<IkCollisionResult>,
        ik_solver_msgs::srv::CollisionChecking::Request::SharedPtr>
    buildFromCachedIkSolutions(
        const std::vector<double> &apple_costs,
        const std::vector<std::string> &apple_ids);

    bool runCollisionCheck(
        const ik_solver_msgs::srv::CollisionChecking::Request::SharedPtr &req,
        std::vector<IkCollisionResult> &results);

    bool waitForServices();
  };

} // namespace apple_processing
