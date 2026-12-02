#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace robot_scene_mapping {

    struct GridIndex {
        std::size_t x;
        std::size_t y;
    };

    struct WorldPoint {
        double x;
        double y;
    };

    class OccupancyGrid {
    public:
        OccupancyGrid(
          std::size_t x,
          std::size_t y,
          double resolution,
          double origin_x,
          double origin_y
        );

        std::optional<GridIndex> world_to_grid(
            double x, double y) const;

        WorldPoint grid_to_world(
            std::size_t x, std::size_t y) const;

        std::int8_t at(
            std::size_t x, std::size_t y) const;

        void set(
            std::size_t x,
            std::size_t y,
            std::int8_t value);

        std::size_t width() const;
        std::size_t height() const;
        double resolution() const;

        const std::vector<std::int8_t>& data() const;
    private:
        std::size_t flat_index(
            std::size_t x, std::size_t y) const;

        std::size_t width_;
        std::size_t height_;

        double resolution_;
        double origin_x_;
        double origin_y_;

        std::vector<std::int8_t> data_;
    };

}