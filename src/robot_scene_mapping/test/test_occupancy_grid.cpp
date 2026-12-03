//
// Created by Рафкат Галеев on 02/12/2026.
//

#include <gtest/gtest.h>

#include "robot_scene_mapping/occupancy_grid.hpp"

using robot_scene_mapping::OccupancyGrid;

TEST(OccupancyGridTest, InitializesUnknownCells)
{
    OccupancyGrid grid(200, 200, 0.05, -5.0, -5.0);

    EXPECT_EQ(grid.width(), 200u);
    EXPECT_EQ(grid.height(), 200u);
    EXPECT_EQ(grid.data().size(), 40000u);

    EXPECT_EQ(grid.at(0, 0), -1);
    EXPECT_EQ(grid.at(199, 199), -1);
}

TEST(OccupancyGridTest, WorldToGrid)
{
    OccupancyGrid grid(200, 200, 0.05, -5.0, -5.0);

    const auto index = grid.world_to_grid(2.5, 1.0);

    ASSERT_TRUE(index.has_value());

    EXPECT_EQ(index->x, 150u);
    EXPECT_EQ(index->y, 120u);
}

TEST(OccupancyGridTest, GridToWorld)
{
    OccupancyGrid grid(200, 200, 0.05, -5.0, -5.0);

    const auto point = grid.grid_to_world(150, 120);

    EXPECT_NEAR(point.x, 2.525, 1e-6);
    EXPECT_NEAR(point.y, 1.025, 1e-6);
}

TEST(OccupancyGridTest, RejectsPointsOutsideMap)
{
    OccupancyGrid grid(200, 200, 0.05, -5.0, -5.0);

    EXPECT_FALSE(grid.world_to_grid(-5.01, 0.0));
    EXPECT_FALSE(grid.world_to_grid(5.0, 0.0));
    EXPECT_FALSE(grid.world_to_grid(0.0, 5.0));
}

TEST(OccupancyGridTest, StoresOccupancyValues)
{
    OccupancyGrid grid(200, 200, 0.05, -5.0, -5.0);

    grid.set(150, 120, 100);

    EXPECT_EQ(grid.at(150, 120), 100);
    EXPECT_EQ(grid.at(149, 120), -1);

    EXPECT_THROW(grid.set(200, 120, 100),
                 std::out_of_range);
}

TEST(OccupancyGridTest, TraceHorizontalRay)
{
    OccupancyGrid grid(10, 10, 1.0, 0.0, 0.0);

    const auto cells = grid.trace_ray({1, 2}, {5, 2});

    ASSERT_EQ(cells.size(), 5u);

    for (std::size_t i = 0; i < cells.size(); ++i) {
        EXPECT_EQ(cells[i].x, i + 1);
        EXPECT_EQ(cells[i].y, 2u);
    }
}

TEST(OccupancyGridTest, TraceDiagonalRay)
{
    OccupancyGrid grid(10, 10, 1.0, 0.0, 0.0);

    const auto cells = grid.trace_ray({1, 1}, {4, 4});

    ASSERT_EQ(cells.size(), 4u);

    for (std::size_t i = 0; i < cells.size(); ++i) {
        EXPECT_EQ(cells[i].x, i + 1);
        EXPECT_EQ(cells[i].y, i + 1);
    }
}

TEST(OccupancyGridTest, TraceReverseRay)
{
    OccupancyGrid grid(10, 10, 1.0, 0.0, 0.0);

    const auto cells = grid.trace_ray({5, 2}, {1, 2});

    ASSERT_EQ(cells.size(), 5u);

    EXPECT_EQ(cells.front().x, 5u);
    EXPECT_EQ(cells.back().x, 1u);
}

TEST(OccupancyGridTest, TraceSingleCell)
{
    OccupancyGrid grid(10, 10, 1.0, 0.0, 0.0);

    const auto cells = grid.trace_ray({3, 3}, {3, 3});

    ASSERT_EQ(cells.size(), 1u);
    EXPECT_EQ(cells[0].x, 3u);
    EXPECT_EQ(cells[0].y, 3u);
}

TEST(OccupancyGridTest, RejectsRayOutsideMap)
{
    OccupancyGrid grid(10, 10, 1.0, 0.0, 0.0);

    EXPECT_THROW(
      grid.trace_ray({0, 0}, {10, 5}),
      std::out_of_range);
}
