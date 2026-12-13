// Copyright 2026 Intelligent Robotics Lab

#include "drainy_maps_manager/DrainyMapsManager.hpp"

namespace easynav
{
    DrainyMapsManager::DrainyMapsManager(){};

    DrainyMapsManager::~DrainyMapsManager(){};

    void DrainyMapsManager::on_initialize()
    {
        auto node = get_node();
        const auto & plugin_name = get_plugin_name();

        std::string package_name;

        node->declare_parameter(plugin_name + ".map_path", map_path_);
        node->declare_parameter(plugin_name + ".map_topic", map_topic_);
        node->declare_parameter(plugin_name + ".slice_below", slice_below_);
        node->declare_parameter(plugin_name + ".slice_above", slice_above_);
        node->declare_parameter(plugin_name + ".max_lenght", max_lenght_);
        node->declare_parameter(plugin_name + ".resolution", resolution_);
        node->declare_parameter(plugin_name + ".confidence_lenght", confidence_lenght_);

        node->get_parameter(plugin_name + ".map_path", map_path_);
        node->get_parameter(plugin_name + ".map_topic", map_topic_);
        node->get_parameter(plugin_name + ".slice_below", slice_below_);
        node->get_parameter(plugin_name + ".slice_above", slice_above_);
        node->get_parameter(plugin_name + ".max_lenght", max_lenght_);
        node->get_parameter(plugin_name + ".resolution", resolution_);
        node->get_parameter(plugin_name + ".confidence_lenght", confidence_lenght_);

        drainy_map_.initialize(max_lenght_,max_lenght_,resolution_, origin_x_, origin_y_);

        occ_map_pub_ = node->create_publisher<nav_msgs::msg::OccupancyGrid>(
            node->get_name() + std::string("/") + plugin_name + "/map",
            rclcpp::QoS(1).transient_local().reliable());

        cloud_pub_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(
            node->get_name() + std::string("/") + plugin_name + "/cloud_filtered", 
            rclcpp::QoS(1).transient_local().reliable());

        incoming_pc2_map_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
            map_topic_,
            // Each message is the whole map: only the last one is needed
            rclcpp::QoS(1),
            [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr raw_msg) {

                pc2_map_msg_ = *raw_msg;

                auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
                const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();
                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>());
                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
                pcl::fromROSMsg(pc2_map_msg_, *cloud);

                // The cloud comes in the frame of the odometry that builds it: take it to the map
                const std::string & cloud_frame = pc2_map_msg_.header.frame_id;
                if (!cloud_frame.empty() && cloud_frame != tf_info.map_frame) {
                    geometry_msgs::msg::TransformStamped cloud_tf;
                    try {
                        cloud_tf = RTTFBuffer::getInstance()->lookupTransform(
                            tf_info.map_frame, cloud_frame, tf2::TimePointZero);
                    } catch (const tf2::TransformException & ex) {
                        RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                            "No transform from %s to %s: %s", cloud_frame.c_str(),
                            tf_info.map_frame.c_str(), ex.what());
                        return;
                    }
                    Eigen::Affine3f to_map = Eigen::Affine3f::Identity();
                    to_map.translate(Eigen::Vector3f(
                        cloud_tf.transform.translation.x, cloud_tf.transform.translation.y,
                        cloud_tf.transform.translation.z));
                    to_map.rotate(Eigen::Quaternionf(
                        cloud_tf.transform.rotation.w, cloud_tf.transform.rotation.x,
                        cloud_tf.transform.rotation.y, cloud_tf.transform.rotation.z));
                    pcl::transformPointCloud(*cloud, *cloud, to_map);
                }

                pcl::PassThrough<pcl::PointXYZ> pass;
                pass.setInputCloud(cloud);
                pass.setFilterFieldName("z");
                double drone_altitude = pose_.position.z;
                // Band around the flight altitude. It is not a factor of the altitude: that band
                // has no thickness when the altitude is close to zero and is empty below zero.
                pass.setFilterLimits(
                    static_cast<float>(drone_altitude - slice_below_),
                    static_cast<float>(drone_altitude + slice_above_));
                pass.filter(*cloud_filtered);
                pcl::toROSMsg(*cloud_filtered, *msg);
                msg->header.frame_id = tf_info.map_frame;
                msg->header.stamp = pc2_map_msg_.header.stamp;
                cloud_pub_->publish(*msg);

                drainy_map_.from_pc2(*msg, pose_, confidence_lenght_);
                drainy_map_.to_occupancy_grid(occ_map_msg_);

                occ_map_msg_.header.frame_id = tf_info.map_frame;
                occ_map_msg_.header.stamp = get_node()->now();
                occ_map_pub_->publish(occ_map_msg_);
            });

        savemap_srv_ = node->create_service<std_srvs::srv::Trigger>(
            node->get_name() + std::string("/") + plugin_name + "/savemap",
            [this](
                const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                std::shared_ptr<std_srvs::srv::Trigger::Response> response)
                {
                (void)request;
                rclcpp::Time now = get_node()->now();
                std::string now_str = std::to_string(static_cast<int>(now.seconds()));
                std::string tmp_pc2_map = map_path_ + "map_" + now_str + ".pcd";

                pcl::PointCloud<pcl::PointXYZ> cloud;
                pcl::fromROSMsg(pc2_map_msg_, cloud);
                pcl::io::savePCDFileASCII(tmp_pc2_map, cloud);

                response->success = true;
                response->message = " [Drainy Maps Mapanager] : Map successfully saved to: " + tmp_pc2_map;
            });

    }

    void DrainyMapsManager::update(NavState & nav_state)
    {
        if (nav_state.has("robot_pose")) {
            const auto & robot_pose = nav_state.get<nav_msgs::msg::Odometry>("robot_pose");
            //drone_altitude_ = robot_pose.pose.pose.position.z;
            pose_ = robot_pose.pose.pose;
        }

        if (!nav_state.has("robot_pose") && map_set_) {
            RCLCPP_INFO(get_node()->get_logger(), "No Robot Pose. No Map Saved");
            return;
        }

        // TODO Set free space in map from drone

        nav_state.set("map", drainy_map_);
    }


} // namespace easynav
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::DrainyMapsManager, easynav::MapsManagerBase)