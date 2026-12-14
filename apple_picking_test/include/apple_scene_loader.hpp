#pragma once

/**
 * @file apple_scene_loader.hpp
 * @brief Shared helpers for loading orchard apple CSV targets, transforming coordinates
 *        from the scanner frame to the MoveIt planning frame, computing nominal approach
 *        orientations, and applying/removing apple collision spheres in MoveIt.
 */

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/object_color.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace apple_scene_loader
{

  /// Resolves the default directory containing PointCloud_results datasets.
  /// Honors AURORA_DATA_DIR if non-empty; otherwise uses the CMake-recorded path.
  inline std::string getDefaultPointCloudResultsDir()
  {
    if (const char *env = std::getenv("AURORA_DATA_DIR"))
    {
      if (*env != '\0')
      {
        return std::string(env);
      }
    }
#ifdef AURORA_POINTCLOUD_RESULTS_DIR
    return std::string(AURORA_POINTCLOUD_RESULTS_DIR);
#else
    return ".";
#endif
  }

  /// Coordinate frame offsets matching ply_publisher/config/translation.yaml.
  struct Translations
  {
    double ply_to_octomap_x{8.003};
    double ply_to_octomap_y{-85.372};
    double ply_to_octomap_z{-305.8818};
    double ply_to_octomap_roll{0.0};
    double ply_to_octomap_pitch{0.0};
    double ply_to_octomap_yaw{0.0};
    double octomap_to_ps_x{1.20};
    double octomap_to_ps_y{0.20};
    double octomap_to_ps_z{0.0};
  };

  /// Parsed apple target in the MoveIt planning frame.
  struct AppleTarget
  {
    std::string id;
    geometry_msgs::msg::Pose pose;
    double radius{0.04};
    double raw_cost{0.0};
    double quality_cost{0.0};
  };

  namespace detail
  {
    inline std::string trim(std::string s)
    {
      const auto first = s.find_first_not_of(" \t\r\n");
      if (first == std::string::npos)
      {
        return "";
      }
      const auto last = s.find_last_not_of(" \t\r\n");
      return s.substr(first, last - first + 1);
    }

    inline std::vector<std::string> splitCsvLine(const std::string &line)
    {
      std::vector<std::string> cols;
      std::stringstream ss(line);
      std::string cell;
      while (std::getline(ss, cell, ','))
      {
        cols.push_back(trim(cell));
      }
      return cols;
    }

    inline std::string toLower(std::string s)
    {
      std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
      return s;
    }
  } // namespace detail

  /// Loads canopy-to-world translation and RPY offsets from YAML (defaults to ply_publisher_pkg/config/translation.yaml).
  inline Translations loadTranslations(const rclcpp::Logger &log,
                                       const std::string &custom_yaml_path = "")
  {
    Translations t;
    std::string yaml_path = custom_yaml_path;
    if (yaml_path.empty())
    {
      try
      {
        std::string pkg_share = ament_index_cpp::get_package_share_directory("ply_publisher_pkg");
        yaml_path = pkg_share + "/config/translation.yaml";
      }
      catch (const std::exception &e)
      {
        RCLCPP_WARN(log, "Could not find share directory for ply_publisher_pkg: %s. Using default translations.",
                    e.what());
        return t;
      }
    }

    try
    {
      YAML::Node cfg = YAML::LoadFile(yaml_path);
      if (cfg["ply_to_octomap"])
      {
        if (cfg["ply_to_octomap"]["x"])
          t.ply_to_octomap_x = cfg["ply_to_octomap"]["x"].as<double>();
        if (cfg["ply_to_octomap"]["y"])
          t.ply_to_octomap_y = cfg["ply_to_octomap"]["y"].as<double>();
        if (cfg["ply_to_octomap"]["z"])
          t.ply_to_octomap_z = cfg["ply_to_octomap"]["z"].as<double>();
        if (cfg["ply_to_octomap"]["roll"])
          t.ply_to_octomap_roll = cfg["ply_to_octomap"]["roll"].as<double>();
        if (cfg["ply_to_octomap"]["pitch"])
          t.ply_to_octomap_pitch = cfg["ply_to_octomap"]["pitch"].as<double>();
        if (cfg["ply_to_octomap"]["yaw"])
          t.ply_to_octomap_yaw = cfg["ply_to_octomap"]["yaw"].as<double>();
      }
      if (cfg["octomap_to_planning_scene"])
      {
        if (cfg["octomap_to_planning_scene"]["x"])
          t.octomap_to_ps_x = cfg["octomap_to_planning_scene"]["x"].as<double>();
        if (cfg["octomap_to_planning_scene"]["y"])
          t.octomap_to_ps_y = cfg["octomap_to_planning_scene"]["y"].as<double>();
        if (cfg["octomap_to_planning_scene"]["z"])
          t.octomap_to_ps_z = cfg["octomap_to_planning_scene"]["z"].as<double>();
        if ((!cfg["ply_to_octomap"] || !cfg["ply_to_octomap"]["roll"]) && cfg["octomap_to_planning_scene"]["roll"])
          t.ply_to_octomap_roll = cfg["octomap_to_planning_scene"]["roll"].as<double>();
        if ((!cfg["ply_to_octomap"] || !cfg["ply_to_octomap"]["pitch"]) && cfg["octomap_to_planning_scene"]["pitch"])
          t.ply_to_octomap_pitch = cfg["octomap_to_planning_scene"]["pitch"].as<double>();
        if ((!cfg["ply_to_octomap"] || !cfg["ply_to_octomap"]["yaw"]) && cfg["octomap_to_planning_scene"]["yaw"])
          t.ply_to_octomap_yaw = cfg["octomap_to_planning_scene"]["yaw"].as<double>();
      }
      RCLCPP_INFO(log,
                  "Loaded translations from '%s': ply_to_octomap=(%.4f, %.4f, %.4f), "
                  "octomap_to_ps=(%.3f, %.3f, %.3f), RPY deg=(%.2f, %.2f, %.2f)",
                  yaml_path.c_str(),
                  t.ply_to_octomap_x, t.ply_to_octomap_y, t.ply_to_octomap_z,
                  t.octomap_to_ps_x, t.octomap_to_ps_y, t.octomap_to_ps_z,
                  t.ply_to_octomap_roll, t.ply_to_octomap_pitch, t.ply_to_octomap_yaw);
    }
    catch (const std::exception &e)
    {
      RCLCPP_WARN(log, "Failed to load translation YAML '%s': %s. Using default translations.",
                  yaml_path.c_str(), e.what());
    }
    return t;
  }

  /// Aligns the tool's +Z axis with the direction from robot_base_pos to apple_position.
  inline geometry_msgs::msg::Quaternion computeNominalApproachOrientation(
      const geometry_msgs::msg::Point &apple_position,
      const Eigen::Vector3d &robot_base_pos)
  {
    const Eigen::Vector3d apple_pos(apple_position.x, apple_position.y, apple_position.z);
    Eigen::Vector3d approach_dir = apple_pos - robot_base_pos;

    geometry_msgs::msg::Quaternion q_msg;
    const double norm = approach_dir.norm();
    if (norm < 1e-6)
    {
      q_msg.w = 1.0;
      return q_msg;
    }
    approach_dir /= norm;

    Eigen::Quaterniond q = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), approach_dir);
    q.normalize();
    q_msg.x = q.x();
    q_msg.y = q.y();
    q_msg.z = q.z();
    q_msg.w = q.w();
    return q_msg;
  }

  /// Normalizes a vector of costs to [0, 1] and inverts so higher MergedMetrics -> lower quality_cost.
  inline void normaliseAndInvertCosts(std::vector<double> &costs)
  {
    if (costs.empty())
    {
      return;
    }
    const double min_c = *std::min_element(costs.begin(), costs.end());
    const double max_c = *std::max_element(costs.begin(), costs.end());
    const double range = (max_c - min_c > 1e-12) ? (max_c - min_c) : 1.0;
    for (double &c : costs)
    {
      c = 1.0 - (c - min_c) / range;
    }
  }

  /**
   * @brief Loads apple targets from either:
   *   1) 40-column orchard results table (`IDMela,Centro_1,Centro_2,Centro_3,...,Diametro,...,MergedMetrics,Rank`):
   *      applies `translations`, filters `0 < radius <= max_apple_radius`, computes nominal approach orientation,
   *      and normalizes+inverts `MergedMetrics` into [0, 1].
   *   2) 6-column simple CSV (`id,x,y,z,radius,quality_cost`):
   *      uses coordinates directly in `base_frame`, keeps `radius` and `quality_cost`, and computes
   *      nominal approach orientation.
   */
  inline std::vector<AppleTarget> loadApplesFromCsv(
      const std::string &csv_path,
      const Translations &translations,
      const std::string &base_frame,
      const rclcpp::Logger &log,
      const Eigen::Vector3d &robot_base_pos = Eigen::Vector3d(0.0, 0.0, 0.8),
      double max_apple_radius = 0.064)
  {
    (void)base_frame;
    std::vector<AppleTarget> apples;
    std::ifstream file(csv_path);
    if (!file.is_open())
    {
      RCLCPP_ERROR(log, "Could not open apple CSV file: %s", csv_path.c_str());
      return apples;
    }

    std::vector<std::string> lines;
    std::string line;
    while (std::getline(file, line))
    {
      const std::string trimmed = detail::trim(line);
      if (trimmed.empty() || trimmed[0] == '#')
      {
        continue;
      }
      lines.push_back(trimmed);
    }
    if (lines.size() < 2)
    {
      RCLCPP_ERROR(log, "Apple CSV '%s' contains no data rows.", csv_path.c_str());
      return apples;
    }

    const auto header_cols = detail::splitCsvLine(lines[0]);
    const bool is_results_table =
        (!header_cols.empty() && detail::toLower(header_cols[0]) == "idmela") ||
        header_cols.size() >= 39;

    const double deg_to_rad = M_PI / 180.0;
    const double roll_rad = translations.ply_to_octomap_roll * deg_to_rad;
    const double pitch_rad = translations.ply_to_octomap_pitch * deg_to_rad;
    const double yaw_rad = translations.ply_to_octomap_yaw * deg_to_rad;

    const double cr = std::cos(roll_rad), sr = std::sin(roll_rad);
    const double cp = std::cos(pitch_rad), sp = std::sin(pitch_rad);
    const double cy = std::cos(yaw_rad), sy = std::sin(yaw_rad);

    const double r00 = cy * cp;
    const double r01 = cy * sp * sr - sy * cr;
    const double r02 = cy * sp * cr + sy * sr;
    const double r10 = sy * cp;
    const double r11 = sy * sp * sr + cy * cr;
    const double r12 = sy * sp * cr - cy * sr;
    const double r20 = -sp;
    const double r21 = cp * sr;
    const double r22 = cp * cr;

    std::size_t skipped = 0;
    std::vector<double> raw_costs;

    for (std::size_t i = 1; i < lines.size(); ++i)
    {
      const auto cols = detail::splitCsvLine(lines[i]);
      try
      {
        if (is_results_table)
        {
          if (cols.size() < 39)
          {
            ++skipped;
            continue;
          }

          const double raw_x = std::stod(cols[1]);
          const double raw_y = std::stod(cols[2]);
          const double raw_z = std::stod(cols[3]);

          const double xc = raw_x + translations.ply_to_octomap_x;
          const double yc = raw_y + translations.ply_to_octomap_y;
          const double zc = raw_z + translations.ply_to_octomap_z;

          const double x = r00 * xc + r01 * yc + r02 * zc + translations.octomap_to_ps_x;
          const double y = r10 * xc + r11 * yc + r12 * zc + translations.octomap_to_ps_y;
          const double z = r20 * xc + r21 * yc + r22 * zc + translations.octomap_to_ps_z;

          const double radius = std::stod(cols[28]) / 2.0;
          if (radius <= 0.0 || (max_apple_radius > 0.0 && radius > max_apple_radius))
          {
            ++skipped;
            continue;
          }

          const std::string id_suffix = cols[0].empty() ? std::to_string(i) : cols[0];
          AppleTarget target;
          target.id = "apple_" + id_suffix;
          target.pose.position.x = x;
          target.pose.position.y = y;
          target.pose.position.z = z;
          target.pose.orientation = computeNominalApproachOrientation(target.pose.position, robot_base_pos);
          target.radius = radius;
          target.raw_cost = std::stod(cols[38]);

          raw_costs.push_back(target.raw_cost);
          apples.push_back(std::move(target));
        }
        else
        {
          if (cols.size() < 6)
          {
            ++skipped;
            continue;
          }

          AppleTarget target;
          target.id = cols[0];
          target.pose.position.x = std::stod(cols[1]);
          target.pose.position.y = std::stod(cols[2]);
          target.pose.position.z = std::stod(cols[3]);
          target.pose.orientation = computeNominalApproachOrientation(target.pose.position, robot_base_pos);
          target.radius = std::stod(cols[4]);
          target.raw_cost = std::stod(cols[5]);
          target.quality_cost = target.raw_cost;
          apples.push_back(std::move(target));
        }
      }
      catch (const std::exception &e)
      {
        RCLCPP_WARN(log, "Skipping malformed CSV row %zu in '%s': %s", i, csv_path.c_str(), e.what());
        ++skipped;
      }
    }

    if (is_results_table && !apples.empty())
    {
      normaliseAndInvertCosts(raw_costs);
      for (std::size_t idx = 0; idx < apples.size(); ++idx)
      {
        apples[idx].quality_cost = raw_costs[idx];
      }
    }

    RCLCPP_INFO(log, "Loaded %zu apples (%s format, skipped %zu) from '%s'.",
                apples.size(), is_results_table ? "results_table" : "simple", skipped, csv_path.c_str());
    return apples;
  }

  /// Builds MoveIt CollisionObject spheres from a list of AppleTarget entries.
  inline std::vector<moveit_msgs::msg::CollisionObject> buildAppleCollisionObjects(
      const std::vector<AppleTarget> &apples,
      const std::string &frame_id,
      double radius_override = 0.0)
  {
    std::vector<moveit_msgs::msg::CollisionObject> objs;
    objs.reserve(apples.size());
    for (const auto &a : apples)
    {
      moveit_msgs::msg::CollisionObject obj;
      obj.header.frame_id = frame_id;
      obj.id = a.id;
      obj.operation = moveit_msgs::msg::CollisionObject::ADD;

      shape_msgs::msg::SolidPrimitive sphere;
      sphere.type = shape_msgs::msg::SolidPrimitive::SPHERE;
      sphere.dimensions = {radius_override > 0.0 ? radius_override : a.radius};
      obj.primitives.push_back(sphere);
      obj.primitive_poses.push_back(a.pose);
      objs.push_back(std::move(obj));
    }
    return objs;
  }

  /// Adds apple collision spheres (and optional green colors) to MoveIt's Planning Scene.
  inline bool applyApplesToPlanningScene(
      const rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr &client,
      const std::vector<AppleTarget> &apples,
      const std::string &frame_id,
      bool set_colors,
      const rclcpp::Logger &log,
      double radius_override = 0.0)
  {
    auto req = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    req->scene.is_diff = true;
    req->scene.world.collision_objects = buildAppleCollisionObjects(apples, frame_id, radius_override);

    if (set_colors)
    {
      req->scene.object_colors.reserve(apples.size());
      for (const auto &a : apples)
      {
        moveit_msgs::msg::ObjectColor color;
        color.id = a.id;
        color.color.r = 0.15f;
        color.color.g = 0.90f;
        color.color.b = 0.15f;
        color.color.a = 1.0f;
        req->scene.object_colors.push_back(std::move(color));
      }
    }

    auto fut = client->async_send_request(req);
    if (fut.wait_for(std::chrono::seconds(15)) != std::future_status::ready)
    {
      RCLCPP_ERROR(log, "Timeout waiting for ApplyPlanningScene response.");
      return false;
    }
    const bool ok = fut.get()->success;
    if (ok)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    else
    {
      RCLCPP_ERROR(log, "MoveIt rejected ApplyPlanningScene request.");
    }
    return ok;
  }

  /// Removes apple collision objects by ID from MoveIt's Planning Scene.
  inline bool removeApplesFromPlanningScene(
      const rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr &client,
      const std::vector<std::string> &apple_ids,
      const rclcpp::Logger &log)
  {
    if (apple_ids.empty())
    {
      return true;
    }
    auto req = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    req->scene.is_diff = true;
    req->scene.world.collision_objects.reserve(apple_ids.size());
    for (const auto &id : apple_ids)
    {
      moveit_msgs::msg::CollisionObject obj;
      obj.id = id;
      obj.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      req->scene.world.collision_objects.push_back(std::move(obj));
    }

    auto fut = client->async_send_request(req);
    if (fut.wait_for(std::chrono::seconds(15)) != std::future_status::ready)
    {
      RCLCPP_ERROR(log, "Timeout waiting for ApplyPlanningScene removal response.");
      return false;
    }
    return fut.get()->success;
  }

} // namespace apple_scene_loader
