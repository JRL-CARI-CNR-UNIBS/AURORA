/**
 * @file fruit_aware_harvesting_example.cpp
 * @brief Minimal ROS 2 / MoveIt 2 example of Fruit-Aware Multi-Goal Harvesting (Algorithms 1 & 2).
 *
 * Reads fruit targets from either a 40-column PointCloud_results table (applying translation.yaml
 * offsets and normalizing MergedMetrics) or a 6-column CSV (id,x,y,z,radius,quality_cost), adds
 * spheres to MoveIt's PlanningScene, queries /apple_ik_collision_check for collision-free IK goals,
 * registers them stochastically (Algorithm 1), plans with MIRRT* (Algorithm 2), publishes
 * trajectories for RViz visualization, and removes harvested fruits until all reachable targets are
 * picked.
 */

#include "apple_scene_loader.hpp"
#include "fruit_aware_mirrt.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <apple_msgs/srv/ik_collision_request.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit_collision_checker/collision_checkers/moveit_collision_checker.h>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <graph_core/metrics/euclidean_metrics.h>
#include <graph_core/metrics/goal_cost_function_base.h>
#include <graph_core/samplers/uniform_sampler.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace
{

  Eigen::Vector3d resolveRobotBasePosition(const planning_scene::PlanningScenePtr &planning_scene,
                                           const std::string &robot_base_link,
                                           const rclcpp::Logger &log)
  {
    const Eigen::Vector3d fallback(0.0, 0.0, 0.8);
    if (planning_scene && !robot_base_link.empty())
    {
      const auto &state = planning_scene->getCurrentState();
      if (state.knowsFrameTransform(robot_base_link))
      {
        return state.getFrameTransform(robot_base_link).translation();
      }
      RCLCPP_WARN(log,
                  "Robot base link '%s' not found in planning scene; using fallback (%.3f, %.3f, %.3f).",
                  robot_base_link.c_str(), fallback.x(), fallback.y(), fallback.z());
    }
    return fallback;
  }

  planning_scene::PlanningScenePtr fetchPlanningScene(
      const rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr &client,
      const moveit::core::RobotModelPtr &robot_model)
  {
    auto req = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    req->components.components =
        moveit_msgs::msg::PlanningSceneComponents::SCENE_SETTINGS |
        moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE |
        moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE_ATTACHED_OBJECTS |
        moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES |
        moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY |
        moveit_msgs::msg::PlanningSceneComponents::OCTOMAP |
        moveit_msgs::msg::PlanningSceneComponents::TRANSFORMS |
        moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;

    auto fut = client->async_send_request(req);
    if (fut.wait_for(std::chrono::seconds(10)) != std::future_status::ready)
    {
      return nullptr;
    }
    auto scene = std::make_shared<planning_scene::PlanningScene>(robot_model);
    scene->usePlanningSceneMsg(fut.get()->scene);
    return scene;
  }

  std::vector<fruit_aware_mirrt::GoalCandidate> requestCollisionFreeGoals(
      const rclcpp::Client<apple_msgs::srv::IkCollisionRequest>::SharedPtr &client,
      const std::vector<apple_scene_loader::AppleTarget> &apples,
      const std::string &frame_id,
      bool is_scene_new)
  {
    auto req = std::make_shared<apple_msgs::srv::IkCollisionRequest::Request>();
    req->is_scene_new = is_scene_new;
    req->apple_poses.header.frame_id = frame_id;

    for (const auto &a : apples)
    {
      req->apple_poses.poses.push_back(a.pose);
      req->apple_costs.push_back(a.quality_cost);
      req->apple_ids.push_back(a.id);
    }

    auto fut = client->async_send_request(req);
    if (fut.wait_for(std::chrono::seconds(600)) != std::future_status::ready)
    {
      return {};
    }

    const auto resp = fut.get();
    std::vector<fruit_aware_mirrt::GoalCandidate> out;
    const std::size_t n = std::min({resp->valid_apple_ids.size(),
                                    resp->valid_apple_costs.size(),
                                    resp->valid_configurations.size()});
    out.reserve(n);
    for (std::size_t i = 0; i < n; ++i)
    {
      const auto &pos = resp->valid_configurations[i].position;
      Eigen::VectorXd q(pos.size());
      for (std::size_t j = 0; j < pos.size(); ++j)
      {
        q[static_cast<Eigen::Index>(j)] = pos[j];
      }
      out.push_back({resp->valid_apple_ids[i], std::move(q), resp->valid_apple_costs[i]});
    }
    return out;
  }

  void extractJointBounds(const moveit::core::JointModelGroup *jmg, Eigen::VectorXd &lb, Eigen::VectorXd &ub)
  {
    const auto &joints = jmg->getActiveJointModels();
    lb.resize(joints.size());
    ub.resize(joints.size());
    for (std::size_t i = 0; i < joints.size(); ++i)
    {
      const auto &bounds = joints[i]->getVariableBounds();
      if (!bounds.empty() && bounds[0].position_bounded_)
      {
        lb[i] = bounds[0].min_position_;
        ub[i] = bounds[0].max_position_;
      }
      else
      {
        lb[i] = -2.0 * M_PI;
        ub[i] = 2.0 * M_PI;
      }
    }
  }

  using ExecuteTrajectory = moveit_msgs::action::ExecuteTrajectory;

  Eigen::VectorXd readCurrentGroupConfig(const planning_scene::PlanningScenePtr &scene,
                                         const moveit::core::JointModelGroup *jmg)
  {
    std::vector<double> current;
    scene->getCurrentState().copyJointGroupPositions(jmg, current);
    Eigen::VectorXd q(static_cast<Eigen::Index>(current.size()));
    for (std::size_t j = 0; j < current.size(); ++j)
    {
      q[static_cast<Eigen::Index>(j)] = current[j];
    }
    return q;
  }

  planning_scene::PlanningScenePtr fetchSettledPlanningScene(
      const rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr &client,
      const moveit::core::RobotModelPtr &robot_model,
      const moveit::core::JointModelGroup *jmg,
      const Eigen::VectorXd &expected_conf)
  {
    planning_scene::PlanningScenePtr scene = fetchPlanningScene(client, robot_model);
    if (!scene || expected_conf.size() == 0)
    {
      return scene;
    }

    constexpr int kMaxAttempts = 10;
    for (int attempt = 0; attempt < kMaxAttempts; ++attempt)
    {
      const Eigen::VectorXd current = readCurrentGroupConfig(scene, jmg);
      if (current.size() == expected_conf.size() &&
          (current - expected_conf).cwiseAbs().maxCoeff() <= 0.02)
      {
        return scene;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      auto next_scene = fetchPlanningScene(client, robot_model);
      if (!next_scene)
      {
        return scene;
      }
      scene = std::move(next_scene);
    }
    return scene;
  }

  bool buildTimedTrajectory(const std::vector<Eigen::VectorXd> &waypoints,
                            const planning_scene::PlanningScenePtr &scene,
                            const std::string &group_name,
                            double vel_scale,
                            double acc_scale,
                            moveit_msgs::msg::RobotTrajectory &traj_msg)
  {
    const auto *jmg = scene->getRobotModel()->getJointModelGroup(group_name);
    if (!jmg || waypoints.size() < 2)
    {
      return false;
    }

    auto rt = std::make_shared<robot_trajectory::RobotTrajectory>(scene->getRobotModel(), jmg);
    Eigen::VectorXd prev_q;
    bool has_prev = false;
    for (const auto &q : waypoints)
    {
      if (has_prev && (q - prev_q).norm() < 1e-6)
      {
        continue;
      }
      moveit::core::RobotState state(scene->getCurrentState());
      state.setJointGroupPositions(jmg, q);
      state.update();
      rt->addSuffixWayPoint(state, 0.0);
      prev_q = q;
      has_prev = true;
    }

    if (rt->getWayPointCount() < 2)
    {
      return false;
    }

    std::unordered_map<std::string, double> max_vel, max_acc;
    for (const auto *jm : jmg->getActiveJointModels())
    {
      const auto &b = jm->getVariableBounds();
      if (b.empty() || !b[0].velocity_bounded_)
      {
        max_vel[jm->getName()] = M_PI;
      }
      if (b.empty() || !b[0].acceleration_bounded_)
      {
        max_acc[jm->getName()] = 10.0;
      }
    }

    trajectory_processing::TimeOptimalTrajectoryGeneration totg;
    if (!totg.computeTimeStamps(*rt, max_vel, max_acc, vel_scale, acc_scale))
    {
      return false;
    }

    rt->getRobotTrajectoryMsg(traj_msg);
    return true;
  }

  void publishTrajectory(const rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr &pub,
                         const std::vector<Eigen::VectorXd> &waypoints,
                         const planning_scene::PlanningScenePtr &scene,
                         const std::string &group_name,
                         double vel_scale,
                         double acc_scale)
  {
    moveit_msgs::msg::RobotTrajectory traj_msg;
    if (!buildTimedTrajectory(waypoints, scene, group_name, vel_scale, acc_scale, traj_msg))
    {
      return;
    }

    moveit_msgs::msg::DisplayTrajectory msg;
    msg.model_id = scene->getRobotModel()->getName();
    moveit::core::robotStateToRobotStateMsg(scene->getCurrentState(), msg.trajectory_start);
    msg.trajectory.push_back(std::move(traj_msg));
    pub->publish(msg);
  }

  bool executeTrajectory(const rclcpp_action::Client<ExecuteTrajectory>::SharedPtr &action_client,
                         const std::vector<Eigen::VectorXd> &waypoints,
                         const planning_scene::PlanningScenePtr &scene,
                         const std::string &group_name,
                         double vel_scale,
                         double acc_scale,
                         const rclcpp::Logger &log)
  {
    moveit_msgs::msg::RobotTrajectory traj_msg;
    if (!buildTimedTrajectory(waypoints, scene, group_name, vel_scale, acc_scale, traj_msg))
    {
      RCLCPP_ERROR(log, "Failed to compute time-parameterized trajectory for execution.");
      return false;
    }

    double duration_s = 0.0;
    if (!traj_msg.joint_trajectory.points.empty())
    {
      const auto &t = traj_msg.joint_trajectory.points.back().time_from_start;
      duration_s = static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
    }
    const auto exec_timeout = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(std::max(30.0, duration_s + 30.0)));

    ExecuteTrajectory::Goal goal;
    goal.trajectory = std::move(traj_msg);

    auto goal_handle_future = action_client->async_send_goal(goal);
    if (goal_handle_future.wait_for(std::chrono::seconds(10)) != std::future_status::ready)
    {
      RCLCPP_ERROR(log, "Timed out waiting for ExecuteTrajectory goal response.");
      return false;
    }

    auto goal_handle = goal_handle_future.get();
    if (!goal_handle)
    {
      RCLCPP_ERROR(log, "ExecuteTrajectory goal was rejected by move_group.");
      return false;
    }

    auto result_future = action_client->async_get_result(goal_handle);
    if (result_future.wait_for(exec_timeout) != std::future_status::ready)
    {
      RCLCPP_ERROR(log, "Timed out waiting for ExecuteTrajectory result.");
      return false;
    }

    const auto res = result_future.get();
    if (res.code == rclcpp_action::ResultCode::SUCCEEDED && res.result &&
        res.result->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
      return true;
    }

    const int err_code = res.result ? res.result->error_code.val : 0;
    RCLCPP_ERROR(log, "ExecuteTrajectory failed (result_code=%d, moveit_error_code=%d).",
                 static_cast<int>(res.code), err_code);
    return false;
  }

  bool moveToStartConfiguration(
      const rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr &get_ps_client,
      const rclcpp_action::Client<ExecuteTrajectory>::SharedPtr &action_client,
      const moveit::core::RobotModelPtr &robot_model,
      const std::string &group_name,
      const Eigen::VectorXd &target_start,
      const graph::core::ParamMap &solver_params,
      const graph::core::LoggerPtr &mirrt_logger,
      double max_solver_time,
      double good_solution_utopia_factor,
      double good_solution_timeout_portion,
      double vel_scale,
      double acc_scale,
      const rclcpp::Logger &log)
  {
    const planning_scene::PlanningScenePtr scene = fetchPlanningScene(get_ps_client, robot_model);
    if (!scene)
    {
      RCLCPP_ERROR(log, "Failed to fetch PlanningScene before moving to start_configuration.");
      return false;
    }

    const auto *jmg = robot_model->getJointModelGroup(group_name);
    const Eigen::VectorXd current_conf = readCurrentGroupConfig(scene, jmg);
    if (current_conf.size() == target_start.size() &&
        (current_conf - target_start).cwiseAbs().maxCoeff() <= 1e-2)
    {
      return true;
    }

    auto checker = std::make_shared<graph::collision_check::MoveitCollisionChecker>(scene, group_name, mirrt_logger, 0.01);
    std::vector<Eigen::VectorXd> waypoints;
    if (checker->checkConnection(current_conf, target_start))
    {
      waypoints = {current_conf, target_start};
    }
    else
    {
      Eigen::VectorXd lb, ub;
      extractJointBounds(jmg, lb, ub);
      auto metrics = std::make_shared<graph::core::EuclideanMetrics>(mirrt_logger);
      auto sampler = std::make_shared<graph::core::UniformSampler>(lb, ub, mirrt_logger);
      auto goal_cost_fn = std::make_shared<graph::core::GoalCostFunctionBase>();

      auto solver = std::make_shared<graph::mirrt_star::MultigoalSolver>(metrics, checker, sampler, goal_cost_fn, mirrt_logger);
      solver->config(solver_params);
      solver->addStart(std::make_shared<graph::core::Node>(current_conf, mirrt_logger));
      solver->addGoal(std::make_shared<graph::core::Node>(target_start, mirrt_logger), max_solver_time, 0.0);

      const auto cycle_start = std::chrono::steady_clock::now();
      const graph::core::PathPtr solution = fruit_aware_mirrt::solveWithEarlyStopping(
          solver, max_solver_time, cycle_start, good_solution_utopia_factor, good_solution_timeout_portion);
      if (!solution)
      {
        RCLCPP_WARN(log, "Could not plan collision-free move to start_configuration; starting from current robot state.");
        return true;
      }

      const auto &conns = solution->getConnections();
      if (!conns.empty())
      {
        waypoints.reserve(conns.size() + 1);
        waypoints.push_back(conns.front()->getParent()->getConfiguration());
        for (const auto &conn : conns)
        {
          waypoints.push_back(conn->getChild()->getConfiguration());
        }
      }
    }

    RCLCPP_INFO(log, "Moving robot to configured start_configuration...");
    return executeTrajectory(action_client, waypoints, scene, group_name, vel_scale, acc_scale, log);
  }

} // namespace

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("fruit_aware_harvesting_example");

  const std::string share_dir = ament_index_cpp::get_package_share_directory("apple_picking_test");
  const std::string results_table_csv =
      apple_scene_loader::getDefaultPointCloudResultsDir() + "/results_table.csv";
  const std::string default_apples_csv = std::filesystem::exists(results_table_csv)
                                             ? results_table_csv
                                             : (share_dir + "/config/sample_apples.csv");

  node->declare_parameter<std::string>("group_name", "arm");
  node->declare_parameter<std::string>("base_frame_id", "world");
  node->declare_parameter<std::string>("robot_base_link", "ur10e_base_link");
  node->declare_parameter<std::vector<double>>("start_configuration", std::vector<double>{});
  node->declare_parameter<std::string>("apples_csv_path", default_apples_csv);
  node->declare_parameter<std::string>("translation_yaml_path", "");
  node->declare_parameter<double>("max_apple_radius", 0.064);
  node->declare_parameter<bool>("set_apple_colors", true);
  node->declare_parameter<std::string>("mirrt_params_file", share_dir + "/config/mirrt_params.yaml");
  node->declare_parameter<std::string>("apple_service_name", "/apple_ik_collision_check");
  node->declare_parameter<double>("apple_weight", 10.0);
  node->declare_parameter<double>("max_solver_time", 13.5);
  node->declare_parameter<double>("goal_registration_alpha", 0.05);
  node->declare_parameter<double>("goal_search_time_portion", 0.4);
  node->declare_parameter<double>("good_solution_timeout_portion", 0.1);
  node->declare_parameter<double>("good_solution_utopia_factor", 3.0);
  node->declare_parameter<int>("max_consecutive_failures", 10);
  node->declare_parameter<bool>("execute_trajectory", false);
  node->declare_parameter<bool>("retract_to_start", true);
  node->declare_parameter<std::string>("execute_action_name", "/execute_trajectory");
  node->declare_parameter<bool>("publish_trajectory", true);
  node->declare_parameter<double>("max_velocity_scaling_factor", 0.3);
  node->declare_parameter<double>("max_acceleration_scaling_factor", 0.3);

  const std::string group_name = node->get_parameter("group_name").as_string();
  const std::string base_frame_id = node->get_parameter("base_frame_id").as_string();
  const std::string robot_base_link = node->get_parameter("robot_base_link").as_string();
  const auto start_param = node->get_parameter("start_configuration").as_double_array();
  const std::string apples_csv = node->get_parameter("apples_csv_path").as_string();
  const std::string translation_yaml = node->get_parameter("translation_yaml_path").as_string();
  const double max_apple_radius = node->get_parameter("max_apple_radius").as_double();
  const bool set_apple_colors = node->get_parameter("set_apple_colors").as_bool();
  const std::string mirrt_params_file = node->get_parameter("mirrt_params_file").as_string();
  const std::string apple_service = node->get_parameter("apple_service_name").as_string();
  const double apple_weight = node->get_parameter("apple_weight").as_double();
  const double max_solver_time = node->get_parameter("max_solver_time").as_double();
  const double alpha = node->get_parameter("goal_registration_alpha").as_double();
  const double goal_portion = node->get_parameter("goal_search_time_portion").as_double();
  const double stop_portion = node->get_parameter("good_solution_timeout_portion").as_double();
  const double stop_factor = node->get_parameter("good_solution_utopia_factor").as_double();
  const int max_failures = node->get_parameter("max_consecutive_failures").as_int();
  const bool exec_traj = node->get_parameter("execute_trajectory").as_bool();
  const bool retract_to_start = node->get_parameter("retract_to_start").as_bool();
  const std::string execute_action_name = node->get_parameter("execute_action_name").as_string();
  const bool pub_traj = node->get_parameter("publish_trajectory").as_bool();
  const double vel_scale = node->get_parameter("max_velocity_scaling_factor").as_double();
  const double acc_scale = node->get_parameter("max_acceleration_scaling_factor").as_double();

  // Spin executor in a background thread so synchronous waits on service futures succeed.
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });
  auto stop_executor = [&]()
  {
    executor.cancel();
    if (spin_thread.joinable())
    {
      spin_thread.join();
    }
    rclcpp::shutdown();
  };

  auto get_ps_client = node->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  auto apply_ps_client = node->create_client<moveit_msgs::srv::ApplyPlanningScene>("/apply_planning_scene");
  auto ik_client = node->create_client<apple_msgs::srv::IkCollisionRequest>(apple_service);
  auto display_pub = node->create_publisher<moveit_msgs::msg::DisplayTrajectory>("/display_planned_path", 10);
  rclcpp_action::Client<ExecuteTrajectory>::SharedPtr exec_client;

  if (!get_ps_client->wait_for_service(std::chrono::seconds(10)) ||
      !apply_ps_client->wait_for_service(std::chrono::seconds(10)) ||
      !ik_client->wait_for_service(std::chrono::seconds(10)))
  {
    RCLCPP_ERROR(node->get_logger(), "Required MoveIt or IK services are unavailable.");
    stop_executor();
    return 1;
  }

  if (exec_traj)
  {
    exec_client = rclcpp_action::create_client<ExecuteTrajectory>(node, execute_action_name);
    if (!exec_client->wait_for_action_server(std::chrono::seconds(10)))
    {
      RCLCPP_ERROR(node->get_logger(),
                   "ExecuteTrajectory action server '%s' is unavailable (set execute_trajectory:=false for preview-only mode).",
                   execute_action_name.c_str());
      stop_executor();
      return 1;
    }
  }

  robot_model_loader::RobotModelLoader rml(node, "robot_description");
  const moveit::core::RobotModelPtr robot_model = rml.getModel();
  if (!robot_model || !robot_model->getJointModelGroup(group_name))
  {
    RCLCPP_ERROR(node->get_logger(), "Failed to load RobotModel or group '%s'.", group_name.c_str());
    stop_executor();
    return 1;
  }

  const planning_scene::PlanningScenePtr initial_scene = fetchPlanningScene(get_ps_client, robot_model);
  const Eigen::Vector3d robot_base_pos = resolveRobotBasePosition(initial_scene, robot_base_link, node->get_logger());

  const apple_scene_loader::Translations translations =
      apple_scene_loader::loadTranslations(node->get_logger(), translation_yaml);
  std::vector<apple_scene_loader::AppleTarget> remaining = apple_scene_loader::loadApplesFromCsv(
      apples_csv, translations, base_frame_id, node->get_logger(), robot_base_pos, max_apple_radius);
  if (remaining.empty())
  {
    RCLCPP_ERROR(node->get_logger(), "No targets loaded from '%s'.", apples_csv.c_str());
    stop_executor();
    return 1;
  }
  const std::size_t total_apples = remaining.size();
  if (!apple_scene_loader::applyApplesToPlanningScene(
          apply_ps_client, remaining, base_frame_id, set_apple_colors, node->get_logger()))
  {
    RCLCPP_ERROR(node->get_logger(), "Failed to add apple targets to PlanningScene.");
    stop_executor();
    return 1;
  }

  const graph::core::ParamMap solver_params = fruit_aware_mirrt::loadSolverParamsFromYAML(mirrt_params_file, "mirrt_star");
  const auto mirrt_logger = std::make_shared<graph::core::ConsoleLogger>("mirrt_star", graph::core::LogLevel::Error);

  const auto *jmg = robot_model->getJointModelGroup(group_name);
  const std::size_t dof = jmg->getActiveJointModels().size();

  Eigen::VectorXd expected_conf;
  if (exec_traj && start_param.size() == dof)
  {
    Eigen::VectorXd target_start(dof);
    for (std::size_t j = 0; j < dof; ++j)
    {
      target_start[static_cast<Eigen::Index>(j)] = start_param[j];
    }
    if (!moveToStartConfiguration(get_ps_client, exec_client, robot_model, group_name, target_start,
                                  solver_params, mirrt_logger, max_solver_time, stop_factor, stop_portion,
                                  vel_scale, acc_scale, node->get_logger()))
    {
      RCLCPP_ERROR(node->get_logger(), "Failed to execute move to start_configuration.");
      stop_executor();
      return 1;
    }
    expected_conf = target_start;
  }

  // Algorithm 2: Multi-Goal Harvesting Loop
  std::size_t harvested = 0;
  int cycle = 0;
  int consecutive_failures = 0;

  while (!remaining.empty() && consecutive_failures < max_failures && rclcpp::ok())
  {
    const auto cycle_start = std::chrono::steady_clock::now();

    const auto candidates = requestCollisionFreeGoals(ik_client, remaining, base_frame_id, cycle == 0);
    ++cycle;
    if (candidates.empty())
    {
      RCLCPP_WARN(node->get_logger(), "No reachable collision-free apples remain.");
      break;
    }

    const planning_scene::PlanningScenePtr scene =
        exec_traj ? fetchSettledPlanningScene(get_ps_client, robot_model, jmg, expected_conf)
                  : fetchPlanningScene(get_ps_client, robot_model);
    if (!scene)
    {
      RCLCPP_ERROR(node->get_logger(), "Failed to fetch PlanningScene.");
      break;
    }

    Eigen::VectorXd lb, ub;
    extractJointBounds(jmg, lb, ub);

    Eigen::VectorXd start_conf(dof);
    if (!exec_traj && start_param.size() == dof)
    {
      for (std::size_t j = 0; j < dof; ++j)
      {
        start_conf[static_cast<Eigen::Index>(j)] = start_param[j];
      }
    }
    else
    {
      start_conf = readCurrentGroupConfig(scene, jmg);
    }

    auto metrics = std::make_shared<graph::core::EuclideanMetrics>(mirrt_logger);
    auto checker = std::make_shared<graph::collision_check::MoveitCollisionChecker>(scene, group_name, mirrt_logger, 0.01);
    auto sampler = std::make_shared<graph::core::UniformSampler>(lb, ub, mirrt_logger);
    auto goal_cost_fn = std::make_shared<graph::core::GoalCostFunctionBase>();

    auto solver = std::make_shared<graph::mirrt_star::MultigoalSolver>(metrics, checker, sampler, goal_cost_fn, mirrt_logger);
    solver->config(solver_params);
    solver->addStart(std::make_shared<graph::core::Node>(start_conf, mirrt_logger));

    if (fruit_aware_mirrt::registerGoalsStochastically(
            solver, candidates, start_conf, apple_weight, alpha, goal_portion * max_solver_time, mirrt_logger) == 0)
    {
      ++consecutive_failures;
      RCLCPP_WARN(node->get_logger(), "[Cycle %d] No goals passed registration.", cycle);
      continue;
    }

    const graph::core::PathPtr solution = fruit_aware_mirrt::solveWithEarlyStopping(
        solver, max_solver_time, cycle_start, stop_factor, stop_portion);
    const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - cycle_start).count();

    if (!solution)
    {
      ++consecutive_failures;
      RCLCPP_WARN(node->get_logger(), "[Cycle %d] Planning failed after %.2fs.", cycle, elapsed_s);
      continue;
    }

    const auto &conns = solution->getConnections();
    std::vector<Eigen::VectorXd> waypoints;
    if (!conns.empty())
    {
      waypoints.reserve(conns.size() + 1);
      waypoints.push_back(conns.front()->getParent()->getConfiguration());
      for (const auto &conn : conns)
      {
        waypoints.push_back(conn->getChild()->getConfiguration());
      }
    }

    const Eigen::VectorXd final_conf = waypoints.empty() ? start_conf : waypoints.back();
    std::string target_id;
    double best_dist = 1e-3;
    for (const auto &c : candidates)
    {
      const double d = (c.configuration - final_conf).norm();
      if (d < best_dist)
      {
        best_dist = d;
        target_id = c.apple_id;
      }
    }

    if (target_id.empty())
    {
      ++consecutive_failures;
      RCLCPP_WARN(node->get_logger(), "[Cycle %d] Solved path end state did not match a candidate goal.", cycle);
      continue;
    }

    if (exec_traj)
    {
      if (!executeTrajectory(exec_client, waypoints, scene, group_name, vel_scale, acc_scale, node->get_logger()))
      {
        ++consecutive_failures;
        expected_conf.resize(0);
        RCLCPP_WARN(node->get_logger(), "[Cycle %d] Trajectory execution failed for %s.", cycle, target_id.c_str());
        continue;
      }

      apple_scene_loader::removeApplesFromPlanningScene(apply_ps_client, {target_id}, node->get_logger());
      remaining.erase(std::remove_if(remaining.begin(), remaining.end(),
                                     [&](const apple_scene_loader::AppleTarget &a) { return a.id == target_id; }),
                      remaining.end());

      if (retract_to_start && !waypoints.empty())
      {
        const std::vector<Eigen::VectorXd> retract_waypoints(waypoints.rbegin(), waypoints.rend());
        const planning_scene::PlanningScenePtr retract_scene =
            fetchSettledPlanningScene(get_ps_client, robot_model, jmg, waypoints.back());
        if (retract_scene &&
            executeTrajectory(exec_client, retract_waypoints, retract_scene, group_name, vel_scale, acc_scale, node->get_logger()))
        {
          expected_conf = waypoints.front();
        }
        else
        {
          RCLCPP_WARN(node->get_logger(), "[Cycle %d] Retract execution failed after harvesting %s.", cycle, target_id.c_str());
          expected_conf.resize(0);
        }
      }
      else if (!waypoints.empty())
      {
        expected_conf = waypoints.back();
      }
    }
    else
    {
      if (pub_traj && !waypoints.empty())
      {
        publishTrajectory(display_pub, waypoints, scene, group_name, vel_scale, acc_scale);
      }

      apple_scene_loader::removeApplesFromPlanningScene(apply_ps_client, {target_id}, node->get_logger());
      remaining.erase(std::remove_if(remaining.begin(), remaining.end(),
                                     [&](const apple_scene_loader::AppleTarget &a) { return a.id == target_id; }),
                      remaining.end());
    }

    ++harvested;
    consecutive_failures = 0;
    RCLCPP_INFO(node->get_logger(),
                "[Cycle %d] Harvested %s | path_cost=%.3f | goal_cost=%.3f | total_cost=%.3f | time=%.2fs",
                cycle, target_id.c_str(), solver->getPathCost(), solver->getGoalCost(), solver->getCost(), elapsed_s);
  }

  RCLCPP_INFO(node->get_logger(), "Harvested %zu / %zu apples.", harvested, total_apples);
  stop_executor();
  return 0;
}
