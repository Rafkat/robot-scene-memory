//
// Created by Рафкат Галеев on 02/12/2026.
//
#include "robot_scene_mapping/occupancy_grid.hpp"

#include <cmath>
#include <stdexcept>

namespace robot_scene_mapping {
    OccupancyGrid::OccupancyGrid(
        std::size_t width,
        std::size_t height,
        double resolution,
        double origin_x,
        double origin_y)
            : width_(width),
    height_(height),
    resolution_(resolution),
    origin_x_(origin_x),
    origin_y_(origin_y) {
        if (width == 0 || height == 0 ||
            !std::isfinite(resolution) || resolution <= 0.0 ||
            !std::isfinite(origin_x) || !std::isfinite(origin_y)) {
            throw std::invalid_argument("Invalid grid parameters");
        }

        if (width > data_.max_size() / height) {
            throw std::invalid_argument("Grid dimensions too large");
        }

        data_.assign(width * height, -1);
    }

    std::optional<GridIndex> OccupancyGrid::world_to_grid(
        double x, double y) const {
        if (!std::isfinite(x) || !std::isfinite(y)) {
            return std::nullopt;
        }

        const double gx = (x - origin_x_) / resolution_;
        const double gy = (y - origin_y_) / resolution_;

        if (gx < 0.0 || gy < 0.0 ||
            gx >= static_cast<double>(width_) || gy >= static_cast<double>(height_)) {
            return std::nullopt;
        }

        return GridIndex(
            static_cast<std::size_t>(std::floor(gx)),
            static_cast<std::size_t>(std::floor(gy))
        );
    }

    WorldPoint OccupancyGrid::grid_to_world(
        std::size_t x, std::size_t y) const {
        flat_index(x, y);

        return WorldPoint(
            origin_x_ + (static_cast<double>(x) + 0.5) * resolution_,
            origin_y_ + (static_cast<double>(y) + 0.5) * resolution_
        );
    }

    std::size_t OccupancyGrid::flat_index(
        std::size_t x, std::size_t y) const {
        if (x >= width_ || y >= height_) {
            throw std::out_of_range("Grid index out of bounds");
        }

        return y * width_ + x;
    }

    std::int8_t OccupancyGrid::at(
        std::size_t x, std::size_t y) const {
        return data_[flat_index(x, y)];
    }

    void OccupancyGrid::set(
        std::size_t x,
        std::size_t y,
        std::int8_t value) {
        if (value < -1 || value > 100) {
            throw std::invalid_argument("Invalid occupancy value");
        }

        data_[flat_index(x, y)] = value;
    }

    std::size_t OccupancyGrid::width() const {
        return width_;
    }

    std::size_t OccupancyGrid::height() const {
        return height_;
    }

    std::size_t OccupancyGrid::resolution() const {
        return resolution_;
    }

    const std::vector<std::int8_t>& OccupancyGrid::data() const {
        return data_;
    }
}