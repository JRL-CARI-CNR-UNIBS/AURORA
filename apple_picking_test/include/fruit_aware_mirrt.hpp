#pragma once

/**
 * @file fruit_aware_mirrt.hpp
 * @brief Minimal implementation of Fruit-Aware Multi-Goal MIRRT* (Algorithms 1 & 2, Eqs. 1-8).
 */

#include <Eigen/Core>
#include <graph_core/graph/node.h>
#include <graph_core/graph/path.h>
#include <graph_core/logger.h>
#include <graph_core/params.h>
#include <mirrt_star/solvers/mirrt_star.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

namespace fruit_aware_mirrt
{

  /// Candidate goal configuration associated with a fruit target and its intrinsic quality cost R~_i.
  struct GoalCandidate
  {
    std::string apple_id;
    Eigen::VectorXd configuration;
    double quality_cost{0.0};
  };

  /// Loads MIRRT* parameters from @p yaml_path under optional @p ns (e.g. "mirrt_star").
  inline graph::core::ParamMap loadSolverParamsFromYAML(const std::string &yaml_path,
                                                        const std::string &ns = "mirrt_star")
  {
    YAML::Node root = YAML::LoadFile(yaml_path);
    graph::core::ParamMap all = graph::core::paramsFromYAML(root);

    std::string clean_ns = ns;
    while (!clean_ns.empty() && clean_ns.front() == '/')
    {
      clean_ns.erase(clean_ns.begin());
    }
    if (!clean_ns.empty())
    {
      graph::core::ParamMap sub = graph::core::subParams(all, clean_ns);
      if (!sub.empty())
      {
        return sub;
      }
    }
    return all;
  }

  /**
   * @brief Algorithm 1: Stochastic Goal Registration (Eqs. 2-5).
   *
   * Sorts candidates by Utopia bound C_utopia(q) = ||q - q_start||_2 + w_a * R~_i,
   * reorders into Stratified Utopia Waves across apples so low-Utopia IKs from every
   * fruit are sampled before deeper waves, prunes candidates worse than the current
   * incumbent C(sigma*), and registers goals probabilistically with p(q, t) = f(q) * g(t).
   */
  inline std::size_t registerGoalsStochastically(
      const std::shared_ptr<graph::mirrt_star::MultigoalSolver> &solver,
      std::vector<GoalCandidate> candidates,
      const Eigen::VectorXd &start_conf,
      double apple_weight,
      double alpha,
      double max_time,
      const graph::core::LoggerPtr &logger)
  {
    if (candidates.empty())
    {
      return 0;
    }

    auto utopiaOf = [&](const GoalCandidate &c)
    {
      return (c.configuration - start_conf).norm() + apple_weight * c.quality_cost;
    };

    // Sort globally by ascending Utopia bound C_utopia(q) (Eq. 2).
    std::sort(candidates.begin(), candidates.end(),
              [&](const GoalCandidate &a, const GoalCandidate &b)
              { return utopiaOf(a) < utopiaOf(b); });

    // Stratified Utopia Waves: 1st-best IK of each apple in wave 0, 2nd-best in wave 1, ...
    std::unordered_map<std::string, std::size_t> rank_per_apple;
    std::vector<std::size_t> wave_rank(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i)
    {
      wave_rank[i] = rank_per_apple[candidates[i].apple_id]++;
    }
    std::vector<std::size_t> order(candidates.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(),
                     [&](std::size_t a, std::size_t b)
                     { return wave_rank[a] < wave_rank[b]; });

    std::vector<GoalCandidate> ordered;
    ordered.reserve(candidates.size());
    std::vector<double> utopias;
    utopias.reserve(candidates.size());
    for (std::size_t idx : order)
    {
      utopias.push_back(utopiaOf(candidates[idx]));
      ordered.push_back(std::move(candidates[idx]));
    }

    std::vector<bool> removed(ordered.size(), false);
    std::size_t remaining = ordered.size();
    std::size_t registered = 0;

    std::mt19937 rng(std::random_device{}());
    std::uniform_real_distribution<double> uniform(0.0, 1.0);

    const auto t_start = std::chrono::steady_clock::now();
    const double alpha_clamped = std::clamp(alpha, 0.0, 1.0);
    const double g_norm = 1.0 - std::exp(-1.0);

    while (remaining > 0)
    {
      const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
      if (t >= max_time)
      {
        break;
      }

      // Incumbent pruning and Utopia normalization window [c_min, c_max].
      const double incumbent_cost = solver->getCost();
      double c_min = std::numeric_limits<double>::infinity();
      double c_max = -std::numeric_limits<double>::infinity();
      for (std::size_t i = 0; i < ordered.size(); ++i)
      {
        if (removed[i])
        {
          continue;
        }
        if (utopias[i] > incumbent_cost)
        {
          removed[i] = true;
          --remaining;
          continue;
        }
        c_min = std::min(c_min, utopias[i]);
        c_max = std::max(c_max, utopias[i]);
      }

      if (remaining == 0 || !std::isfinite(c_min))
      {
        break;
      }

      const double tau = std::max(1.0, c_max - c_min);

      for (std::size_t i = 0; i < ordered.size(); ++i)
      {
        if (removed[i])
        {
          continue;
        }
        const double t_now = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
        if (t_now >= max_time)
        {
          break;
        }
        if (utopias[i] > solver->getCost())
        {
          removed[i] = true;
          --remaining;
          continue;
        }

        // Acceptance probability p(q, t) = f(q) * g(t) (Eqs. 3-5).
        const double f_q = std::exp((c_min - utopias[i]) / tau);
        const double ratio = (max_time > 1e-9) ? std::clamp(t_now / max_time, 0.0, 1.0) : 1.0;
        const double g_t = std::clamp(alpha_clamped + (1.0 - alpha_clamped) * (1.0 - std::exp(-ratio)) / g_norm, 0.0, 1.0);
        const double p_qt = f_q * g_t;

        if (alpha_clamped >= 1.0 || p_qt > uniform(rng))
        {
          removed[i] = true;
          --remaining;

          auto goal_node = std::make_shared<graph::core::Node>(ordered[i].configuration, logger);
          const double rem_budget = std::max(1e-3, max_time - t_now);
          if (solver->addGoal(goal_node, rem_budget, apple_weight * ordered[i].quality_cost))
          {
            ++registered;
          }
        }
      }
    }

    return registered;
  }

  /**
   * @brief Finalizes and refines MIRRT* until @p max_solver_time or Eq. (8) early stopping.
   */
  inline graph::core::PathPtr solveWithEarlyStopping(
      const std::shared_ptr<graph::mirrt_star::MultigoalSolver> &solver,
      double max_solver_time,
      std::chrono::steady_clock::time_point cycle_start,
      double good_solution_utopia_factor,
      double good_solution_timeout_portion)
  {
    solver->finalizeProblem();

    graph::core::PathPtr solution;
    double best_cost = std::numeric_limits<double>::infinity();
    auto last_improvement = std::chrono::steady_clock::now();

    if (solver->solved())
    {
      solution = solver->getSolution();
      best_cost = solver->getCost();
    }

    const double stagnation_timeout = max_solver_time * good_solution_timeout_portion;
    const double best_utopia = solver->getBestUtopia();
    const double utopia_tol = solver->getUtopiaTolerance();
    const double good_cost_threshold = (std::isfinite(best_utopia) && best_utopia > 0.0)
                                           ? (good_solution_utopia_factor * utopia_tol * best_utopia)
                                           : std::numeric_limits<double>::infinity();

    while (solver->canImprove())
    {
      const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - cycle_start).count();
      if (elapsed >= max_solver_time)
      {
        break;
      }

      if (solver->update(solution) || (solver->solved() && solver->getCost() < best_cost - 1e-6))
      {
        best_cost = solver->getCost();
        last_improvement = std::chrono::steady_clock::now();
      }

      if (solver->solved())
      {
        const double stagnant_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - last_improvement).count();
        if (best_cost <= good_cost_threshold && stagnant_s >= stagnation_timeout)
        {
          break;
        }
      }
    }

    return (solver->solved() && solution) ? solution : nullptr;
  }

} // namespace fruit_aware_mirrt
