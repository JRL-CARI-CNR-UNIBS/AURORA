#include <cstdlib>
#include <memory>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

// PCL Includes
#include <pcl/io/ply_io.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/centroid.h>
#include <pcl/common/transforms.h>
#include <pcl/common/common.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

namespace
{
/**
 * @brief Resolves the default directory holding the orchard PLY and CSV datasets.
 *
 * Honors the AURORA_DATA_DIR environment variable when non-empty; otherwise falls back to
 * the CMake-recorded AURORA/PointCloud_results directory.
 */
std::string getDefaultDataDir()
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
} // namespace

struct AppleFilterData
{
    float x;
    float y;
    float z;
    float radius;
};

class PlyPublisher : public rclcpp::Node
{
public:
    PlyPublisher()
        : Node("ply_publisher")
    {
        // 1. Declare parameters
        const std::string data_dir = getDefaultDataDir();
        this->declare_parameter<std::string>("ply_file_path", data_dir + "/pointcloud_corrected.ply");
        std::string file_path = this->get_parameter("ply_file_path").as_string();

        this->declare_parameter<double>("leaf_size", 0.05);
        double leaf_size = this->get_parameter("leaf_size").as_double();

        this->declare_parameter<std::string>("apple_csv_path", data_dir + "/results_table.csv");
        std::string apple_csv_path = this->get_parameter("apple_csv_path").as_string();

        this->declare_parameter<std::string>("translation_yaml_path", "");

        this->declare_parameter<bool>("filter_apples", true);
        bool filter_apples = this->get_parameter("filter_apples").as_bool();

        this->declare_parameter<double>("apple_margin", 0.02);
        double apple_margin = this->get_parameter("apple_margin").as_double();

        this->declare_parameter<double>("max_apple_radius", 0.08);
        double max_apple_radius = this->get_parameter("max_apple_radius").as_double();

        // Removes isolated noise clusters ("micro cubes" attached to nothing) from the raw
        // scan before any downstream filtering/downsampling/octomap building.
        this->declare_parameter<bool>("remove_outliers", true);
        bool remove_outliers = this->get_parameter("remove_outliers").as_bool();

        this->declare_parameter<double>("outlier_radius", 0.03);
        double outlier_radius = this->get_parameter("outlier_radius").as_double();

        this->declare_parameter<int>("outlier_min_neighbors", 5);
        int outlier_min_neighbors = this->get_parameter("outlier_min_neighbors").as_int();

        // Radius outlier removal only strips points that are isolated relative to EVERYTHING;
        // a small cluster of noise points that are close to *each other* (e.g. a stray
        // reflection) can pass that test and still survive as a "micro cube" in the octomap.
        // This second pass groups points into connected clusters and drops any cluster smaller
        // than min_cluster_size, which catches that case regardless of local density.
        this->declare_parameter<bool>("remove_isolated_clusters", true);
        bool remove_isolated_clusters = this->get_parameter("remove_isolated_clusters").as_bool();

        this->declare_parameter<double>("cluster_tolerance", 0.02);
        double cluster_tolerance = this->get_parameter("cluster_tolerance").as_double();

        this->declare_parameter<int>("min_cluster_size", 15);
        int min_cluster_size = this->get_parameter("min_cluster_size").as_int();

        // 2. Configure Transient Local QoS for late joiners (like OctoMap Server)
        rclcpp::QoS qos_profile(rclcpp::KeepLast(1));
        qos_profile.transient_local();
        qos_profile.reliable();

        // 3. Initialize Publisher
        // 3. Initialize Publishers (filtered and unfiltered)
        publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("pc_trees", qos_profile);
        publisher_unfiltered_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("pc_trees_unfiltered", qos_profile);
        load_yaml_params();

        // 4. Load the PLY file, filter points around apples, and publish
        load_center_and_publish_pointcloud(file_path, leaf_size, apple_csv_path, filter_apples, apple_margin, max_apple_radius,
                                            remove_outliers, outlier_radius, outlier_min_neighbors,
                                            remove_isolated_clusters, cluster_tolerance, min_cluster_size);
    }

private:
    rclcpp::TimerBase::SharedPtr timer_;
    sensor_msgs::msg::PointCloud2 pc_msg_;
    sensor_msgs::msg::PointCloud2 pc_msg_unfiltered_;
    double translation_x_{0.0};
    double translation_y_{0.0};
    double translation_z_{0.0};
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_unfiltered_;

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
            if (config["ply_to_octomap"])
            {
                if (config["ply_to_octomap"]["x"])
                    translation_x_ = config["ply_to_octomap"]["x"].as<double>();
                if (config["ply_to_octomap"]["y"])
                    translation_y_ = config["ply_to_octomap"]["y"].as<double>();
                if (config["ply_to_octomap"]["z"])
                    translation_z_ = config["ply_to_octomap"]["z"].as<double>();
            }
            RCLCPP_INFO(this->get_logger(), "Loaded translation offsets from '%s': x: %f, y: %f, z: %f",
                        yaml_path.c_str(), translation_x_, translation_y_, translation_z_);
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to load translation YAML ('%s'): %s", yaml_path.c_str(), e.what());
        }
    }

    std::vector<AppleFilterData> load_apples_from_csv(const std::string &csv_path, double max_radius)
    {
        std::vector<AppleFilterData> apples;
        std::ifstream file(csv_path);
        if (!file.is_open())
        {
            RCLCPP_WARN(this->get_logger(), "Could not open apple CSV '%s'. Skipping apple filtering.", csv_path.c_str());
            return apples;
        }

        std::string line;
        if (!std::getline(file, line))
        {
            RCLCPP_WARN(this->get_logger(), "Apple CSV '%s' is empty.", csv_path.c_str());
            return apples;
        }

        int skipped = 0;
        while (std::getline(file, line))
        {
            if (line.empty())
                continue;

            std::stringstream ss(line);
            std::string cell;
            std::vector<std::string> cols;
            while (std::getline(ss, cell, ','))
            {
                cols.push_back(cell);
            }

            if (cols.size() < 29)
            {
                continue;
            }

            try
            {
                // cols[1], cols[2], cols[3] are Centro_1, Centro_2, Centro_3 in PLY frame.
                // Shift to centered_cloud frame by adding translation offsets.
                float x = std::stof(cols[1]) + static_cast<float>(translation_x_);
                float y = std::stof(cols[2]) + static_cast<float>(translation_y_);
                float z = std::stof(cols[3]) + static_cast<float>(translation_z_);
                float radius = std::stof(cols[28]) / 2.0f; // cols[28] is Diametro

                if (radius <= 0.0f || radius > max_radius)
                {
                    ++skipped;
                    continue;
                }

                apples.push_back({x, y, z, radius});
            }
            catch (const std::exception &e)
            {
                RCLCPP_WARN(this->get_logger(), "Failed to parse CSV row: %s", e.what());
            }
        }

        RCLCPP_INFO(this->get_logger(), "Loaded %zu apples from CSV for filtering (skipped %d with radius > %.3fm).",
                    apples.size(), skipped, max_radius);
        return apples;
    }

    void filter_cloud_around_apples(
        pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud,
        const std::vector<AppleFilterData> &apples,
        double apple_margin)
    {
        if (apples.empty() || cloud->empty())
        {
            return;
        }

        auto start_time = std::chrono::steady_clock::now();
        size_t initial_pts = cloud->size();

        pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
        kdtree.setInputCloud(cloud);

        std::vector<bool> remove_mask(cloud->size(), false);
        size_t removed_count = 0;

        for (const auto &apple : apples)
        {
            pcl::PointXYZ search_point(apple.x, apple.y, apple.z);
            float search_radius = apple.radius + static_cast<float>(apple_margin);

            std::vector<int> point_idx_radius_search;
            std::vector<float> point_radius_squared_distance;

            if (kdtree.radiusSearch(search_point, search_radius, point_idx_radius_search, point_radius_squared_distance) > 0)
            {
                for (int idx : point_idx_radius_search)
                {
                    if (!remove_mask[idx])
                    {
                        remove_mask[idx] = true;
                        removed_count++;
                    }
                }
            }
        }

        pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        filtered_cloud->reserve(cloud->size() - removed_count);

        for (size_t i = 0; i < cloud->size(); ++i)
        {
            if (!remove_mask[i])
            {
                filtered_cloud->push_back((*cloud)[i]);
            }
        }

        cloud = filtered_cloud;

        auto end_time = std::chrono::steady_clock::now();
        auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
        RCLCPP_INFO(this->get_logger(), "Apple filter: removed %zu / %zu points within %.3fm margin in %ld ms (remaining: %zu).",
                    removed_count, initial_pts, apple_margin, elapsed_ms, cloud->size());
    }

    // Groups points into spatially-connected clusters (within cluster_tolerance of each other)
    // and drops any cluster smaller than min_cluster_size. Unlike radius outlier removal, this
    // catches small noise blobs that are locally dense (so they'd otherwise pass a per-point
    // neighbor-count test) but globally disconnected from the main structure -- run this on the
    // already-downsampled cloud so the connectivity it sees matches what octomap_server will
    // actually build from.
    void removeIsolatedClusters(
        pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud,
        double cluster_tolerance,
        int min_cluster_size,
        const std::string &label)
    {
        if (cloud->empty())
        {
            return;
        }

        auto start_time = std::chrono::steady_clock::now();
        size_t initial_pts = cloud->size();

        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(cloud);

        std::vector<pcl::PointIndices> cluster_indices;
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        ec.setClusterTolerance(cluster_tolerance);
        ec.setMinClusterSize(min_cluster_size);
        ec.setMaxClusterSize(static_cast<int>(cloud->size()));
        ec.setSearchMethod(tree);
        ec.setInputCloud(cloud);
        ec.extract(cluster_indices);

        pcl::PointCloud<pcl::PointXYZ>::Ptr kept_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        kept_cloud->reserve(cloud->size());
        for (const auto &indices : cluster_indices)
        {
            for (int idx : indices.indices)
            {
                kept_cloud->push_back((*cloud)[idx]);
            }
        }
        cloud = kept_cloud;

        auto end_time = std::chrono::steady_clock::now();
        auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
        RCLCPP_INFO(this->get_logger(),
                    "[%s] Cluster-based denoising: kept %zu clusters of >= %d points each (tolerance=%.3fm), "
                    "removed %zu / %zu points in %ld ms (remaining: %zu).",
                    label.c_str(), cluster_indices.size(), min_cluster_size,
                    cluster_tolerance, initial_pts - cloud->size(), initial_pts, elapsed_ms, cloud->size());
    }

    void load_center_and_publish_pointcloud(
        const std::string &file_path,
        const float leaf_size,
        const std::string &apple_csv_path,
        bool filter_apples,
        double apple_margin,
        double max_apple_radius,
        bool remove_outliers,
        double outlier_radius,
        int outlier_min_neighbors,
        bool remove_isolated_clusters,
        double cluster_tolerance,
        int min_cluster_size)
    {
        // 1. Load the original PointCloud
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointCloud<pcl::PointXYZ>::Ptr centered_cloud(new pcl::PointCloud<pcl::PointXYZ>);

        RCLCPP_INFO(this->get_logger(), "Loading PLY file: %s", file_path.c_str());
        if (pcl::io::loadPLYFile<pcl::PointXYZ>(file_path, *cloud) == -1)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to read PLY file. Check the file path.");
            return;
        }

        // 2. Compute the 3D centroid
        Eigen::Vector4d centroid;
        pcl::compute3DCentroid(*cloud, centroid);
        RCLCPP_INFO(this->get_logger(), "Original Centroid: X: %.3f, Y: %.3f, Z: %.3f",
                    centroid[0], centroid[1], centroid[2]);

        pcl::PointXYZ min_pt, max_pt;
        pcl::getMinMax3D(*cloud, min_pt, max_pt);

        // 3. Create a translation matrix to move the point cloud
        Eigen::Affine3f transform = Eigen::Affine3f::Identity();
        transform.translation() << translation_x_, translation_y_, translation_z_;

        // 4. Apply the transformation
        pcl::transformPointCloud(*cloud, *centered_cloud, transform);
        pcl::compute3DCentroid(*centered_cloud, centroid);
        RCLCPP_INFO(this->get_logger(), "Point cloud centered. New Centroid: X: %.3f, Y: %.3f, Z: %.3f, min_pt: (%.3f, %.3f, %.3f), max_pt: (%.3f, %.3f, %.3f)",
                    centroid[0], centroid[1], centroid[2], min_pt.x, min_pt.y, min_pt.z, max_pt.x, max_pt.y, max_pt.z);

        // 5. Remove isolated noise clusters ("micro cubes" attached to nothing) before any
        // downstream filtering/downsampling, so both the apple-filtered and unfiltered
        // streams below (and the octomap built from them) inherit the cleaned cloud.
        if (remove_outliers && !centered_cloud->empty())
        {
            auto start_time = std::chrono::steady_clock::now();
            size_t before = centered_cloud->size();

            pcl::PointCloud<pcl::PointXYZ>::Ptr denoised_cloud(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::RadiusOutlierRemoval<pcl::PointXYZ> ror;
            ror.setInputCloud(centered_cloud);
            ror.setRadiusSearch(outlier_radius);
            ror.setMinNeighborsInRadius(outlier_min_neighbors);
            ror.filter(*denoised_cloud);
            centered_cloud = denoised_cloud;

            auto end_time = std::chrono::steady_clock::now();
            auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
            RCLCPP_INFO(this->get_logger(),
                        "Outlier removal: removed %zu / %zu isolated points (radius=%.3fm, min_neighbors=%d) in %ld ms (remaining: %zu).",
                        before - centered_cloud->size(), before, outlier_radius, outlier_min_neighbors, elapsed_ms, centered_cloud->size());
        }

        // 6. Filter out points around apples prior to voxel downsampling
        // Keep a copy of the (now denoised) centered cloud for the unfiltered stream
        pcl::PointCloud<pcl::PointXYZ>::Ptr unfiltered_cloud(new pcl::PointCloud<pcl::PointXYZ>(*centered_cloud));

        // 5. Filter out points around apples prior to voxel downsampling (filtered stream)
        if (filter_apples && !apple_csv_path.empty())
        {
            auto apples = load_apples_from_csv(apple_csv_path, max_apple_radius);
            if (!apples.empty())
            {
                filter_cloud_around_apples(centered_cloud, apples, apple_margin);
            }
        }

        // 6. Voxel Grid Downsampling
        // 6. Voxel Grid Downsampling (filtered cloud)
        pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::VoxelGrid<pcl::PointXYZ> sor;
        sor.setInputCloud(centered_cloud);
        sor.setLeafSize(leaf_size, leaf_size, leaf_size);
        sor.filter(*downsampled_cloud);

        RCLCPP_INFO(this->get_logger(), "[Filtered] Original points: %zu | Downsampled points: %zu",
                    centered_cloud->size(), downsampled_cloud->size());

        // Strip small disconnected clusters left over after downsampling -- this is what
        // octomap_server actually builds from, so removing them here matches what shows up
        // (or doesn't) as isolated voxels in the octomap.
        if (remove_isolated_clusters)
        {
            removeIsolatedClusters(downsampled_cloud, cluster_tolerance, min_cluster_size, "Filtered");
        }

        // 7. Convert centered PCL PointCloud to ROS 2 message
        // 7. Voxel Grid Downsampling (unfiltered cloud)
        pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled_unfiltered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::VoxelGrid<pcl::PointXYZ> sor_unfiltered;
        sor_unfiltered.setInputCloud(unfiltered_cloud);
        sor_unfiltered.setLeafSize(leaf_size, leaf_size, leaf_size);
        sor_unfiltered.filter(*downsampled_unfiltered_cloud);

        RCLCPP_INFO(this->get_logger(), "[Unfiltered] Original points: %zu | Downsampled points: %zu",
                    unfiltered_cloud->size(), downsampled_unfiltered_cloud->size());

        if (remove_isolated_clusters)
        {
            removeIsolatedClusters(downsampled_unfiltered_cloud, cluster_tolerance, min_cluster_size, "Unfiltered");
        }

        // 8. Convert PCL PointClouds to ROS 2 messages
        pcl::toROSMsg(*downsampled_cloud, this->pc_msg_);
        this->pc_msg_.header.frame_id = "sensor_link";

        RCLCPP_INFO(this->get_logger(), "Point cloud processed. Starting publisher timer...");
        pcl::toROSMsg(*downsampled_unfiltered_cloud, this->pc_msg_unfiltered_);
        this->pc_msg_unfiltered_.header.frame_id = "sensor_link";

        // 8. Create a timer to publish the cloud every 2 seconds
        RCLCPP_INFO(this->get_logger(), "Point clouds processed (filtered on 'pc_trees', unfiltered on 'pc_trees_unfiltered'). Starting publisher timer...");

        // 9. Create a timer to publish both clouds periodically
        timer_ = this->create_wall_timer(
            std::chrono::seconds(2),
            [this]()
            {
                auto now_stamp = this->now();

                this->pc_msg_.header.stamp = now_stamp;
                this->publisher_->publish(this->pc_msg_);

                this->pc_msg_unfiltered_.header.stamp = now_stamp;
                this->publisher_unfiltered_->publish(this->pc_msg_unfiltered_);
            });
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PlyPublisher>());
    rclcpp::shutdown();
    return 0;
}