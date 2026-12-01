/**
 * @file offline_mirrt_example.cpp
 * @brief Minimal standalone example of Fruit-Aware MIRRT* (Algorithm 1 + anytime planning)
 *        running offline on a synthetic 6-DOF space with no MoveIt or ROS service dependencies.
 */

#include "fruit_aware_mirrt.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <graph_core/collision_checkers/collision_checker_base.h>
#include <graph_core/metrics/euclidean_metrics.h>
#include <graph_core/metrics/goal_cost_function_base.h>
#include <graph_core/samplers/uniform_sampler.h>

#include <chrono>
#include <iostream>
#include <memory>
#include <vector>

namespace
{

  /// Minimal analytical checker treating a C-space sphere as an obstacle.
  class SphericalObstacleChecker : public graph::core::CollisionCheckerBase
  {
  public:
    SphericalObstacleChecker(Eigen::VectorXd center,
                             double radius,
                             const graph::core::LoggerPtr &logger,
                             double min_distance = 0.02)
        : CollisionCheckerBase(logger, min_distance),
          center_(std::move(center)),
          radius_(radius) {}

    bool check(const Eigen::VectorXd &configuration) override
    {
      return (configuration - center_).norm() > radius_;
    }

    graph::core::CollisionCheckerPtr clone() override
    {
      return std::make_shared<SphericalObstacleChecker>(center_, radius_, logger_, min_distance_);
    }

  private:
    Eigen::VectorXd center_;
    double radius_;
  };

  Eigen::VectorXd makeConfig6(double j0, double j1, double j2, double j3, double j4, double j5)
  {
    Eigen::VectorXd q(6);
    q << j0, j1, j2, j3, j4, j5;
    return q;
  }

} // namespace

int main()
{
  const auto logger = std::make_shared<graph::core::ConsoleLogger>("offline_mirrt", graph::core::LogLevel::Error);
  const std::string params_path =
      ament_index_cpp::get_package_share_directory("apple_picking_test") + "/config/mirrt_params.yaml";
  const graph::core::ParamMap solver_params = fruit_aware_mirrt::loadSolverParamsFromYAML(params_path, "mirrt_star");

  // 6-DOF joint space bounds [-pi, pi]
  const Eigen::VectorXd lb = Eigen::VectorXd::Constant(6, -3.14159);
  const Eigen::VectorXd ub = Eigen::VectorXd::Constant(6, 3.14159);
  const Eigen::VectorXd start_conf = Eigen::VectorXd::Zero(6);

  // Synthetic canopy branch blocking the straight line towards (1.0, 0, 0, 0, 0, 0)
  const Eigen::VectorXd obstacle_center = makeConfig6(0.55, 0.0, 0.0, 0.0, 0.0, 0.0);
  const double obstacle_radius = 0.35;

  // Candidate goals across 5 apples (3 redundant IK variants each, varying quality cost R~_i)
  const std::vector<fruit_aware_mirrt::GoalCandidate> candidates = {
      {"apple_0", makeConfig6(1.00,  0.00, 0.00, 0.0, 0.0, 0.0), 0.85},
      {"apple_0", makeConfig6(1.05,  0.15, 0.05, 0.0, 0.0, 0.0), 0.85},
      {"apple_0", makeConfig6(1.05, -0.15, 0.05, 0.0, 0.0, 0.0), 0.85},

      {"apple_1", makeConfig6(1.30,  0.25, 0.10, 0.0, 0.0, 0.0), 0.35},
      {"apple_1", makeConfig6(1.35,  0.40, 0.15, 0.0, 0.0, 0.0), 0.35},
      {"apple_1", makeConfig6(1.25, -0.25, 0.10, 0.0, 0.0, 0.0), 0.35},

      {"apple_2", makeConfig6(1.40,  0.30, 0.20, 0.0, 0.0, 0.0), 0.05},
      {"apple_2", makeConfig6(1.45,  0.45, 0.10, 0.0, 0.0, 0.0), 0.05},
      {"apple_2", makeConfig6(1.35, -0.30, 0.20, 0.0, 0.0, 0.0), 0.05},

      {"apple_3", makeConfig6(1.80, -0.40, 0.20, 0.0, 0.0, 0.0), 0.20},
      {"apple_3", makeConfig6(1.85, -0.25, 0.30, 0.0, 0.0, 0.0), 0.20},
      {"apple_3", makeConfig6(1.75,  0.35, 0.25, 0.0, 0.0, 0.0), 0.20},

      {"apple_4", makeConfig6(2.10,  0.50, -0.30, 0.0, 0.0, 0.0), 0.60},
      {"apple_4", makeConfig6(2.15,  0.35, -0.20, 0.0, 0.0, 0.0), 0.60},
      {"apple_4", makeConfig6(2.05, -0.45, -0.25, 0.0, 0.0, 0.0), 0.60},
  };

  auto metrics = std::make_shared<graph::core::EuclideanMetrics>(logger);
  auto checker = std::make_shared<SphericalObstacleChecker>(obstacle_center, obstacle_radius, logger, 0.02);
  auto sampler = std::make_shared<graph::core::UniformSampler>(lb, ub, logger);
  auto goal_cost_fn = std::make_shared<graph::core::GoalCostFunctionBase>();

  auto solver = std::make_shared<graph::mirrt_star::MultigoalSolver>(metrics, checker, sampler, goal_cost_fn, logger);
  if (!solver->config(solver_params))
  {
    std::cerr << "Failed to configure MultigoalSolver from " << params_path << "\n";
    return 1;
  }

  const auto cycle_start = std::chrono::steady_clock::now();
  solver->addStart(std::make_shared<graph::core::Node>(start_conf, logger));

  const double apple_weight = 10.0;
  const double alpha = 0.05;
  const double max_solver_time = 2.0;

  const std::size_t n_goals = fruit_aware_mirrt::registerGoalsStochastically(
      solver, candidates, start_conf, apple_weight, alpha, 0.4 * max_solver_time, logger);
  std::cout << "Registered " << n_goals << " goals via Algorithm 1.\n";

  const graph::core::PathPtr solution = fruit_aware_mirrt::solveWithEarlyStopping(
      solver, max_solver_time, cycle_start, /*good_solution_utopia_factor=*/3.0, /*good_solution_timeout_portion=*/0.1);

  const double elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - cycle_start).count();
  if (!solution)
  {
    std::cerr << "No solution found within " << elapsed_s << " s.\n";
    return 1;
  }

  const auto &conns = solution->getConnections();
  const Eigen::VectorXd final_conf = conns.empty() ? start_conf : conns.back()->getChild()->getConfiguration();
  std::string selected_apple = "unknown";
  for (const auto &c : candidates)
  {
    if ((c.configuration - final_conf).norm() < 1e-4)
    {
      selected_apple = c.apple_id;
      break;
    }
  }

  std::cout << "Solved in " << elapsed_s << " s\n"
            << "  Selected apple : " << selected_apple << "\n"
            << "  Waypoints      : " << (conns.size() + 1) << "\n"
            << "  Path cost      : " << solver->getPathCost() << "\n"
            << "  Goal cost      : " << solver->getGoalCost() << "\n"
            << "  Total cost     : " << solver->getCost() << "\n";
  return 0;
}
