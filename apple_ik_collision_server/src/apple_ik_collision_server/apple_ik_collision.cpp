#include <apple_ik_collision_server/apple_ik_collision.hpp>

#include <algorithm>
#include <chrono>

namespace apple_processing
{

  AppleIKCollisionChecker::AppleIKCollisionChecker(const rclcpp::Node::SharedPtr &nh)
      : nh_(nh)
  {
    callback_group_ = nh_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    nh_->declare_parameter<std::string>("base_frame_id", "world");
    nh_->declare_parameter<std::string>("ik_service_name", "/ur_ik_solver/get_task_redundant_ik_array");
    nh_->declare_parameter<std::string>("collision_check_service_name", "/collision_check");
    nh_->declare_parameter<bool>("detailed_request", false);

    base_frame_ = nh_->get_parameter("base_frame_id").as_string();
    detailed_request_ = nh_->get_parameter("detailed_request").as_bool();

    ik_client_ = nh_->create_client<ik_solver_msgs::srv::GetIkArray>(
        nh_->get_parameter("ik_service_name").as_string(),
        rmw_qos_profile_services_default,
        callback_group_);

    cc_client_ = nh_->create_client<ik_solver_msgs::srv::CollisionChecking>(
        nh_->get_parameter("collision_check_service_name").as_string(),
        rmw_qos_profile_services_default,
        callback_group_);
  }

  void AppleIKCollisionChecker::init()
  {
    server_ = nh_->create_service<apple_msgs::srv::IkCollisionRequest>(
        "/apple_ik_collision_check",
        std::bind(&AppleIKCollisionChecker::ikCollisionCheck, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default,
        callback_group_);

    waitForServices();
  }

  void AppleIKCollisionChecker::ikCollisionCheck(
      const std::shared_ptr<apple_msgs::srv::IkCollisionRequest::Request> req,
      std::shared_ptr<apple_msgs::srv::IkCollisionRequest::Response> res)
  {
    res->new_configurations_added = false;
    res->valid_apple_ids.clear();
    res->valid_apple_costs.clear();
    res->valid_configurations.clear();

    const bool is_scene_new = req->is_scene_new;
    if (is_scene_new)
    {
      unreachable_apple_ids_.clear();
      cached_ik_solutions_.clear();
    }

    const auto &apple_poses = req->apple_poses;
    const auto &apple_costs = req->apple_costs;
    std::vector<std::string> apple_ids = req->apple_ids;

    if (apple_poses.poses.empty())
    {
      RCLCPP_WARN(nh_->get_logger(), "Received empty apple poses array.");
      return;
    }
    if (apple_costs.size() != apple_poses.poses.size())
    {
      RCLCPP_WARN(nh_->get_logger(), "Mismatch between apple poses and costs sizes.");
      return;
    }
    if (apple_ids.empty())
    {
      for (size_t i = 0; i < apple_poses.poses.size(); ++i)
      {
        apple_ids.push_back("apple_" + std::to_string(i));
      }
    }
    if (apple_ids.size() != apple_poses.poses.size())
    {
      RCLCPP_WARN(nh_->get_logger(), "Mismatch between apple poses and IDs sizes.");
      return;
    }

    geometry_msgs::msg::PoseArray reachable_poses;
    reachable_poses.header = apple_poses.header;
    std::vector<double> reachable_costs;
    std::vector<std::string> reachable_ids;

    for (size_t i = 0; i < apple_poses.poses.size(); ++i)
    {
      if (std::find(unreachable_apple_ids_.begin(), unreachable_apple_ids_.end(), apple_ids[i]) ==
          unreachable_apple_ids_.end())
      {
        reachable_poses.poses.push_back(apple_poses.poses[i]);
        reachable_costs.push_back(apple_costs[i]);
        reachable_ids.push_back(apple_ids[i]);
      }
    }

    std::vector<IkCollisionResult> ik_results;
    ik_solver_msgs::srv::CollisionChecking::Request::SharedPtr cc_request;

    if (is_scene_new || cached_ik_solutions_.empty())
    {
      std::tie(ik_results, cc_request) = requestIkSolutions(reachable_poses, reachable_costs, reachable_ids);
    }
    else
    {
      std::tie(ik_results, cc_request) = buildFromCachedIkSolutions(reachable_costs, reachable_ids);
    }

    if (ik_results.empty() || !cc_request)
    {
      RCLCPP_WARN(nh_->get_logger(), "No IK solutions available for the requested apples.");
      return;
    }

    if (!runCollisionCheck(cc_request, ik_results))
    {
      return;
    }

    for (const auto &r : ik_results)
    {
      if (!r.collision_free)
      {
        continue;
      }
      res->valid_apple_ids.push_back(r.apple_idx);
      res->valid_apple_costs.push_back(r.apple_cost);
      sensor_msgs::msg::JointState js;
      js.name = cc_request->joint_names;
      js.position = r.joint_values;
      res->valid_configurations.push_back(std::move(js));
    }

    res->new_configurations_added = !res->valid_configurations.empty();
  }

  std::pair<
      std::vector<IkCollisionResult>,
      ik_solver_msgs::srv::CollisionChecking::Request::SharedPtr>
  AppleIKCollisionChecker::requestIkSolutions(const geometry_msgs::msg::PoseArray &apple_poses,
                                              const std::vector<double> &apple_costs,
                                              const std::vector<std::string> &apple_ids)
  {
    auto ik_req = buildIkRequest(apple_poses);
    auto future = ik_client_->async_send_request(ik_req);

    RCLCPP_INFO(nh_->get_logger(), "Requesting IK for %zu apple poses.", apple_poses.poses.size());

    if (future.wait_for(std::chrono::seconds(600)) != std::future_status::ready)
    {
      RCLCPP_ERROR(nh_->get_logger(), "IK service timed out.");
      return {{}, nullptr};
    }

    return buildIkCollisionResults(future.get(), apple_costs, apple_ids);
  }

  ik_solver_msgs::srv::GetIkArray::Request::SharedPtr
  AppleIKCollisionChecker::buildIkRequest(const geometry_msgs::msg::PoseArray &apple_poses)
  {
    auto req = std::make_shared<ik_solver_msgs::srv::GetIkArray::Request>();
    req->max_number_of_solutions = 0;
    req->stall_iterations = 0;
    for (const auto &pose : apple_poses.poses)
    {
      ik_solver_msgs::msg::IkTarget target;
      target.pose.header.frame_id = base_frame_;
      target.pose.pose = pose;
      req->targets.push_back(target);
    }
    return req;
  }

  std::pair<
      std::vector<IkCollisionResult>,
      ik_solver_msgs::srv::CollisionChecking::Request::SharedPtr>
  AppleIKCollisionChecker::buildIkCollisionResults(
      const ik_solver_msgs::srv::GetIkArray::Response::SharedPtr &ik_resp,
      const std::vector<double> &apple_costs,
      const std::vector<std::string> &apple_ids)
  {
    joint_names_ = ik_resp->joint_names;

    auto cc_req = std::make_shared<ik_solver_msgs::srv::CollisionChecking::Request>();
    cc_req->planning_scene.is_diff = true;
    cc_req->planning_scene.robot_state.is_diff = true;
    cc_req->joint_names = ik_resp->joint_names;
    cc_req->detailed = detailed_request_;

    std::vector<IkCollisionResult> results;
    for (size_t ai = 0; ai < ik_resp->solutions.size(); ++ai)
    {
      const auto &configs = ik_resp->solutions[ai].configurations;
      if (configs.empty())
      {
        unreachable_apple_ids_.push_back(apple_ids[ai]);
        continue;
      }

      cached_ik_solutions_[apple_ids[ai]] = configs;
      const double cost = (ai < apple_costs.size()) ? apple_costs[ai] : 0.0;

      for (const auto &cfg : configs)
      {
        IkCollisionResult r;
        r.apple_idx = apple_ids[ai];
        r.joint_values = cfg.configuration;
        r.apple_cost = cost;
        r.collision_free = false;
        results.push_back(std::move(r));
        cc_req->solutions.push_back(cfg);
      }
    }

    RCLCPP_INFO(nh_->get_logger(), "Generated %zu IK configurations across %zu apples.",
                results.size(), apple_ids.size());
    return {results, cc_req};
  }

  std::pair<
      std::vector<IkCollisionResult>,
      ik_solver_msgs::srv::CollisionChecking::Request::SharedPtr>
  AppleIKCollisionChecker::buildFromCachedIkSolutions(
      const std::vector<double> &apple_costs,
      const std::vector<std::string> &apple_ids)
  {
    auto cc_req = std::make_shared<ik_solver_msgs::srv::CollisionChecking::Request>();
    cc_req->planning_scene.is_diff = true;
    cc_req->planning_scene.robot_state.is_diff = true;
    cc_req->joint_names = joint_names_;
    cc_req->detailed = detailed_request_;

    std::vector<IkCollisionResult> results;
    for (size_t ai = 0; ai < apple_ids.size(); ++ai)
    {
      const auto it = cached_ik_solutions_.find(apple_ids[ai]);
      if (it == cached_ik_solutions_.end() || it->second.empty())
      {
        continue;
      }

      const double cost = (ai < apple_costs.size()) ? apple_costs[ai] : 0.0;
      for (const auto &cfg : it->second)
      {
        IkCollisionResult r;
        r.apple_idx = apple_ids[ai];
        r.joint_values = cfg.configuration;
        r.apple_cost = cost;
        r.collision_free = false;
        results.push_back(std::move(r));
        cc_req->solutions.push_back(cfg);
      }
    }

    return {results, cc_req};
  }

  bool AppleIKCollisionChecker::runCollisionCheck(
      const ik_solver_msgs::srv::CollisionChecking::Request::SharedPtr &req,
      std::vector<IkCollisionResult> &results)
  {
    auto future = cc_client_->async_send_request(req);
    if (future.wait_for(std::chrono::seconds(600)) != std::future_status::ready)
    {
      RCLCPP_ERROR(nh_->get_logger(), "Collision-check service timed out.");
      return false;
    }

    const auto resp = future.get();
    size_t valid_count = 0;
    const size_t n = std::min(resp->result.size(), results.size());
    for (size_t i = 0; i < n; ++i)
    {
      const bool free = (resp->result[i].feasibility == 1.0) && !resp->result[i].out_of_bound;
      results[i].collision_free = free;
      if (free)
      {
        ++valid_count;
      }
    }

    RCLCPP_INFO(nh_->get_logger(), "Collision check complete: %zu / %zu configurations free.",
                valid_count, results.size());
    return true;
  }

  bool AppleIKCollisionChecker::waitForServices()
  {
    auto wait = [&](auto &client) -> bool
    {
      const auto start = std::chrono::steady_clock::now();
      while (rclcpp::ok() && (std::chrono::steady_clock::now() - start) < std::chrono::seconds(60))
      {
        if (client->wait_for_service(std::chrono::seconds(2)))
        {
          return true;
        }
        RCLCPP_INFO(nh_->get_logger(), "Waiting for service '%s'...", client->get_service_name());
      }
      RCLCPP_ERROR(nh_->get_logger(), "Service '%s' not available after 60s.", client->get_service_name());
      return false;
    };
    return wait(ik_client_) && wait(cc_client_);
  }

} // namespace apple_processing
