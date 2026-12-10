//
// Created by Рафкат Галеев on 07/12/2026.
//
#include <chrono>
#include <memory>
#include <cmath>
#include <string>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exception.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "robot_scene_mapping/occupancy_mapper.hpp"

using namespace std::chrono_literals;

namespace robot_scene_mapping {
    class OccupancyMapperNode : public rclcpp::Node {
    public:
        OccupancyMapperNode()
        : rclcpp::Node("occupancy_mapper_node"),
        mapper_(200, 200, 0.05, -5.0, -5.0) {
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());

            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
                "/map", rclcpp::QoS(1).transient_local().reliable());

            scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
                "/scan",
                rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {
                    scan_callback(msg);
                });

            timer_ = create_wall_timer(1s, [this](){publish_map();});
        }
    private:
        void scan_callback(sensor_msgs::msg::LaserScan::SharedPtr scan) {
            geometry_msgs::msg::TransformStamped transform;

            try {
                transform = tf_buffer_->lookupTransform(
                    "odom",
                    scan->header.frame_id,
                    rclcpp::Time(scan->header.stamp),
                    100ms);
            } catch (const tf2::TransformException& ex) {
                RCLCPP_WARN_THROTTLE(
                    get_logger(),
                    *get_clock(),
                    2000,
                    "TF unavailable: %s", ex.what());
                return;
            }

            geometry_msgs::msg::PointStamped local;
            geometry_msgs::msg::PointStamped world;

            local.point.x = 0.0;
            local.point.y = 0.0;
            local.point.z = 0.0;

            tf2::doTransform(local, world, transform);

            const double origin_x = world.point.x;
            const double origin_y = world.point.y;

            const auto & grid = mapper_.grid();
            const auto start = grid.world_to_grid(origin_x, origin_y);

            if (!start) {
                return;
            }

            for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
                const double range = scan->ranges[i];

                if (std::isnan(range) ||
                    range < scan->range_min ||
                    scan->range_max <= scan->range_min) {
                    continue;
                }

                const bool hit = std::isfinite(range) && range < scan->range_max;

                const double distance = hit ? range : scan->range_max;

                const double angle = scan->angle_min +
                    static_cast<double>(i) * scan->angle_increment;

                local.point.x = distance * cos(angle);
                local.point.y = distance * sin(angle);
                local.point.z = 0.0;

                tf2::doTransform(local, world, transform);

                const double end_x = world.point.x;
                const double end_y = world.point.y;

                auto end = grid.world_to_grid(end_x, end_y);
                bool endpoint_is_hit = hit;

                if (!end) {
                    double low = 0.0;
                    double high = 1.0;

                    for (int step = 0; step < 40; ++step) {
                        const double mid = (high + low) / 2.0;
                        const double x = origin_x + mid * (end_x - origin_x);
                        const double y = origin_y + mid * (end_y - origin_y);

                        if (grid.world_to_grid(x, y)) {
                            low = mid;
                        } else {
                            high = mid;
                        }
                    }

                    const double clipped_x = origin_x + low * (end_x - origin_x);
                    const double clipped_y = origin_y + low * (end_y - origin_y);

                    end = grid.world_to_grid(clipped_x, clipped_y);
                    endpoint_is_hit = false;
                }

                if (end) {
                    mapper_.update_ray(*start, *end, endpoint_is_hit);
                }

            }
        }

        void publish_map() {
            nav_msgs::msg::OccupancyGrid msg;

            msg.header.stamp = now();
            msg.header.frame_id = "odom";

            msg.info.resolution = 0.05f;
            msg.info.width = 200;
            msg.info.height = 200;

            msg.info.origin.position.x = -5.0;
            msg.info.origin.position.y = -5.0;
            msg.info.origin.orientation.w = 1.0;

            msg.data = mapper_.grid().data();

            map_pub_->publish(msg);
        }

        OccupancyMapper mapper_;
        rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
        rclcpp::TimerBase::SharedPtr timer_;

        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    };
}


int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    rclcpp::spin(std::make_shared<robot_scene_mapping::OccupancyMapperNode>());

    rclcpp::shutdown();
    return 0;
}