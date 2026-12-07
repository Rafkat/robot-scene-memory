//
// Created by Рафкат Галеев on 07/12/2026.
//
#include <chrono>
#include <memory>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

#include "robot_scene_mapping/occupancy_mapper.hpp"

using namespace std::chrono_literals;

namespace robot_scene_mapping {
    class OccupancyMappedNode : public rclcpp::Node {
    public:
        OccupancyMapperNode()
        : rclcpp::Node("occupancy_mapper_node"),
        mapper_(200, 200, 0.05, -5.0, -5.0) {
            map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
                "/map", rclcpp::QoS(1).transient_local().reliable());

            timer_ = create_wall_timer(1s, [this](){publish_map();});
        }
    private:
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

    };

    int main(int argc, char** argv) {
        rclcpp::init(argc, argv);

        rclcpp::spin(std::make_shared<robot_scene_mapping::OccupancyMapperNode>());

        rclcpp::shutdown();
        return 0;
    }
}