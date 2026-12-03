//
// Created by Рафкат Галеев on 03/12/2026.
//
#include "robot_scene_mapping/occupancy_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>


namespace robot_scene_mapping
{
OccupancyMapper::OccupancyMapper(
  std::size_t width,
  std::size_t height,
  double resolution,
  double origin_x,
  double origin_y)
: grid_(width, height, resolution, origin_x, origin_y),
  log_odds_(grid_.data().size(), 0.0) {}

void OccupancyMapper::update_cell(
  GridIndex cell,
  double evidence)
{
  const std::size_t index = cell.y * grid_.width() + cell.x;

  double & value = log_odds_[index];

  value = std::clamp(
            value + evidence,
            kMinLogOdds,
            kMaxLogOdds);

  std::cout << "Cell (" << cell.x << ", "
            << cell.y << ")"
            << " old L=" << value
            << " evidence=" << evidence;

  const double probability = 1.0 / (1.0 + std::exp(-value));

  const auto occupancy = static_cast<std::int8_t>(std::lround(probability * 100.0));

  std::cout << " new L=" << value
            << " occupancy="
            << static_cast<int>(occupancy)
            << '\n';

  grid_.set(cell.x, cell.y, occupancy);
}

void OccupancyMapper::update_ray(
  GridIndex start,
  GridIndex end,
  bool hit_obstacle)
{

  const auto cells = grid_.trace_ray(start, end);

  if (cells.empty()) {
    return;
  }

  const std::size_t free_count =
    hit_obstacle ? cells.size() - 1 : cells.size();

  for (std::size_t i = 0; i < free_count; ++i) {
    update_cell(cells[i], kFreeUpdate);
  }

  if (hit_obstacle) {
    update_cell(cells.back(), kOccupiedUpdate);
  }
}

const OccupancyGrid & OccupancyMapper::grid() const
{
  return grid_;
}
}
