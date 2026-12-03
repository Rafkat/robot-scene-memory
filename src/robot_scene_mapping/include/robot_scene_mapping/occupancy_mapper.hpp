#pragma once

#include <cstddef>
#include <vector>

#include "robot_scene_mapping/occupancy_grid.hpp"


namespace robot_scene_mapping {
    class OccupancyMapper {
    public:
        OccupancyMapper(
            std::size_t width,
            std::size_t height,
            double resolution,
            double origin_x,
            double origin_y);

        void update_ray(
            GridIndex start,
            GridIndex end,
            bool hit_obstacle);

        const OccupancyGrid & grid() const;
    private:
        void update_cell(
            GridIndex cell,
            double evidence);

        OccupancyGrid grid_;

        std::vector<double> log_odds_;

        static constexpr double kFreeUpdate = -0.4;
        static constexpr double kOccupiedUpdate = 0.85;
        static constexpr double kMinLogOdds = -0.4;
        static constexpr double kMaxLogOdds = 0.4;
    };
}