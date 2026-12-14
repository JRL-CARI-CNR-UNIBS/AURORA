#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "octomap_msgs/msg/octomap.hpp"
#include "octomap_msgs/msg/octomap_with_pose.hpp"
#include "moveit_msgs/msg/planning_scene.hpp"
#include "moveit_msgs/msg/planning_scene_world.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "yaml-cpp/yaml.h"

class OctomapOneShotClient : public rclcpp::Node
{
public:
    OctomapOneShotClient()
        : Node("octomap_oneshot_client"), request_sent_(false)
    {
        this->declare_parameter<std::string>("octomap_topic", "/octomap_full");
        this->declare_parameter<std::string>("service_name", "/apply_planning_scene");
        this->declare_parameter<std::string>("base_frame_id", "world");
        this->declare_parameter<std::string>("translation_yaml_path", "");

        std::string octomap_topic = this->get_parameter("octomap_topic").as_string();
        std::string service_name = this->get_parameter("service_name").as_string();
        base_frame_ = this->get_parameter("base_frame_id").as_string();

        load_yaml_params();
        // 1. MoveIt /apply_planning_scene service client
        client_ = this->create_client<moveit_msgs::srv::ApplyPlanningScene>(service_name);

        // 2. One-shot subscriber for the OctoMap
        octomap_sub_ = this->create_subscription<octomap_msgs::msg::Octomap>(
            octomap_topic, rclcpp::QoS(1).transient_local(),
            std::bind(&OctomapOneShotClient::octomapCallback, this, std::placeholders::_1));

        RCLCPP_INFO(
            this->get_logger(),
            "Waiting for first OctoMap on '%s' for one-shot upload to '%s'...",
            octomap_topic.c_str(), service_name.c_str());
    }

private:
    double translation_x_{0.0};
    double translation_y_{0.0};
    double translation_z_{0.0};
    double rotation_roll_{0.0};
    double rotation_pitch_{0.0};
    double rotation_yaw_{0.0};

    void load_yaml_params()
    {
        std::string yaml_path = this->get_parameter("translation_yaml_path").as_string();
        if (yaml_path.empty())
        {
            std::string package_share_directory =
                ament_index_cpp::get_package_share_directory("ply_publisher_pkg");
            yaml_path = package_share_directory + "/config/translation.yaml";
        }

        try
        {
            YAML::Node config = YAML::LoadFile(yaml_path);
            if (config["octomap_to_planning_scene"])
            {
                if (config["octomap_to_planning_scene"]["x"])
                    translation_x_ = config["octomap_to_planning_scene"]["x"].as<double>();
                if (config["octomap_to_planning_scene"]["y"])
                    translation_y_ = config["octomap_to_planning_scene"]["y"].as<double>();
                if (config["octomap_to_planning_scene"]["z"])
                    translation_z_ = config["octomap_to_planning_scene"]["z"].as<double>();
                if (config["octomap_to_planning_scene"]["roll"])
                    rotation_roll_ = config["octomap_to_planning_scene"]["roll"].as<double>();
                if (config["octomap_to_planning_scene"]["pitch"])
                    rotation_pitch_ = config["octomap_to_planning_scene"]["pitch"].as<double>();
                if (config["octomap_to_planning_scene"]["yaw"])
                    rotation_yaw_ = config["octomap_to_planning_scene"]["yaw"].as<double>();
            }

            if (config["ply_to_octomap"])
            {
                if (config["ply_to_octomap"]["roll"])
                    rotation_roll_ = config["ply_to_octomap"]["roll"].as<double>();
                if (config["ply_to_octomap"]["pitch"])
                    rotation_pitch_ = config["ply_to_octomap"]["pitch"].as<double>();
                if (config["ply_to_octomap"]["yaw"])
                    rotation_yaw_ = config["ply_to_octomap"]["yaw"].as<double>();
            }

            RCLCPP_INFO(
                this->get_logger(),
                "Loaded offsets from '%s': translation=(%.3f, %.3f, %.3f), rotation RPY deg=(%.2f, %.2f, %.2f)",
                yaml_path.c_str(), translation_x_, translation_y_, translation_z_,
                rotation_roll_, rotation_pitch_, rotation_yaw_);
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to load translation YAML ('%s'): %s", yaml_path.c_str(), e.what());
        }
    }

    void octomapCallback(const octomap_msgs::msg::Octomap::SharedPtr msg)
    {
        // Ensure the request is sent at most once
        if (request_sent_)
        {
            return;
        }
        request_sent_ = true;

        // Reset subscriber immediately to ignore any subsequent messages
        octomap_sub_.reset();

        // Wait for MoveIt /apply_planning_scene service availability
        if (!client_->wait_for_service(std::chrono::seconds(5)))
        {
            RCLCPP_ERROR(this->get_logger(), "Service /apply_planning_scene is not responding. Exiting.");
            rclcpp::shutdown();
            return;
        }

        // A. Prepare OctomapWithPose message
        octomap_msgs::msg::OctomapWithPose octomap_with_pose;
        octomap_with_pose.header = msg->header;
        if (octomap_with_pose.header.frame_id.empty())
        {
            octomap_with_pose.header.frame_id = base_frame_;
        }
        octomap_with_pose.octomap = *msg;

        geometry_msgs::msg::Pose origin_pose;
        origin_pose.position.x = translation_x_;
        origin_pose.position.y = translation_y_;
        origin_pose.position.z = translation_z_;

        // Convert roll, pitch, yaw from degrees to radians
        const double deg_to_rad = M_PI / 180.0;
        const double roll_rad = rotation_roll_ * deg_to_rad;
        const double pitch_rad = rotation_pitch_ * deg_to_rad;
        const double yaw_rad = rotation_yaw_ * deg_to_rad;

        // Compute quaternion using ZYX convention (Roll on X, Pitch on Y, Yaw on Z)
        const double cr = std::cos(roll_rad * 0.5);
        const double sr = std::sin(roll_rad * 0.5);
        const double cp = std::cos(pitch_rad * 0.5);
        const double sp = std::sin(pitch_rad * 0.5);
        const double cy = std::cos(yaw_rad * 0.5);
        const double sy = std::sin(yaw_rad * 0.5);

        origin_pose.orientation.w = cr * cp * cy + sr * sp * sy;
        origin_pose.orientation.x = sr * cp * cy - cr * sp * sy;
        origin_pose.orientation.y = cr * sp * cy + sr * cp * sy;
        origin_pose.orientation.z = cr * cp * sy - sr * sp * cy;

        octomap_with_pose.origin = origin_pose;

        // B. Prepare service request
        auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
        request->scene.is_diff = true;
        request->scene.world.octomap = octomap_with_pose;

        RCLCPP_INFO(this->get_logger(), "OctoMap received. Sending to MoveIt planning scene service...");

        // C. Async service call with completion callback
        client_->async_send_request(
            request,
            [this](rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedFuture future)
            {
                try
                {
                    auto response = future.get();
                    if (response->success)
                    {
                        RCLCPP_INFO(this->get_logger(), "SUCCESS: OctoMap applied to Planning Scene. Shutting down.");
                    }
                    else
                    {
                        RCLCPP_ERROR(this->get_logger(), "MoveIt rejected the Planning Scene update.");
                    }
                }
                catch (const std::exception &e)
                {
                    RCLCPP_ERROR(this->get_logger(), "Service call failed: %s", e.what());
                }
                // Shut down once the one-shot update finishes
                rclcpp::shutdown();
            });
    }

    bool request_sent_;
    std::string base_frame_;
    rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr client_;
    rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr octomap_sub_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<OctomapOneShotClient>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}