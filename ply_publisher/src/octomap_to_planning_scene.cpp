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
        // 1. Client per il servizio di MoveIt /apply_planning_scene
        client_ = this->create_client<moveit_msgs::srv::ApplyPlanningScene>(service_name);

        // 2. Subscriber per leggere una singola volta la OctoMap
        octomap_sub_ = this->create_subscription<octomap_msgs::msg::Octomap>(
            octomap_topic, rclcpp::QoS(1).transient_local(),
            std::bind(&OctomapOneShotClient::octomapCallback, this, std::placeholders::_1));

        RCLCPP_INFO(
            this->get_logger(),
            "In attesa della prima OctoMap su '%s' per il caricamento one-shot su '%s'...",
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
        // Garantisce che il blocco venga eseguito una sola volta
        if (request_sent_)
        {
            return;
        }
        request_sent_ = true;

        // Spegniamo il subscriber immediatamente per non ricevere altri messaggi
        octomap_sub_.reset();

        // Verifichiamo che il server di MoveIt sia disponibile
        if (!client_->wait_for_service(std::chrono::seconds(5)))
        {
            RCLCPP_ERROR(this->get_logger(), "Il servizio /apply_planning_scene non risponde. Uscita.");
            rclcpp::shutdown();
            return;
        }

        // A. Prepariamo l'oggetto OctomapWithPose
        octomap_msgs::msg::OctomapWithPose octomap_with_pose;
        octomap_with_pose.header = msg->header;
        if (octomap_with_pose.header.frame_id.empty())
        {
            octomap_with_pose.header.frame_id = base_frame_;
        }
        octomap_with_pose.octomap = *msg;

        geometry_msgs::msg::Pose origin_pose;
        origin_pose.position.x = translation_x_; // Traslazione lungo l'asse x
        origin_pose.position.y = translation_y_; // Traslazione lungo l'asse y
        origin_pose.position.z = translation_z_; // Traslazione lungo l'asse z

        // Conversione roll, pitch, yaw da gradi a radianti
        const double deg_to_rad = M_PI / 180.0;
        const double roll_rad = rotation_roll_ * deg_to_rad;
        const double pitch_rad = rotation_pitch_ * deg_to_rad;
        const double yaw_rad = rotation_yaw_ * deg_to_rad;

        // Calcolo del quaternione secondo la convenzione ZYX (Roll su X, Pitch su Y, Yaw su Z)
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

        // B. Prepariamo la richiesta per il servizio
        auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
        request->scene.is_diff = true;
        request->scene.world.octomap = octomap_with_pose;

        RCLCPP_INFO(this->get_logger(), "OctoMap ricevuta! Invio al servizio di MoveIt in corso...");

        // C. Chiamata asincrona al servizio con callback di completamento
        client_->async_send_request(
            request,
            [this](rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedFuture future)
            {
                try
                {
                    auto response = future.get();
                    if (response->success)
                    {
                        RCLCPP_INFO(this->get_logger(), "SUCCESSO: OctoMap applicata alla Planning Scene! Il nodo termina.");
                    }
                    else
                    {
                        RCLCPP_ERROR(this->get_logger(), "MoveIt ha rifiutato l'aggiornamento della Planning Scene.");
                    }
                }
                catch (const std::exception &e)
                {
                    RCLCPP_ERROR(this->get_logger(), "Errore durante la chiamata al servizio: %s", e.what());
                }
                // Chiudiamo il nodo una volta completata l'operazione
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