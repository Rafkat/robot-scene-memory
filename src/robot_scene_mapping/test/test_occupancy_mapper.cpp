//
// Created by Рафкат Галеев on 03/12/2026.
//

#include <gtest/gtest.h>

#include "robot_scene_mapping/occupancy_mapper.hpp"

using robot_scene_mapping::OccupancyMapper;

TEST(OccupancyMapperTest, InitializesUnknownMap)
{
    OccupancyMapper mapper(10, 10, 1.0, 0.0, 0.0);

    EXPECT_EQ(mapper.grid().at(2, 2), -1);
}

TEST(OccupancyMapperTest, MarksFreeAndOccupied)
{
    OccupancyMapper mapper(10, 10, 1.0, 0.0, 0.0);

    mapper.update_ray({1, 2}, {5, 2}, true);

    for (std::size_t x = 1; x < 5; ++x) {
        EXPECT_LT(mapper.grid().at(x, 2), 50);
    }

    EXPECT_GT(mapper.grid().at(5, 2), 50);
    EXPECT_EQ(mapper.grid().at(6, 2), -1);
}

TEST(OccupancyMapperTest, RepeatedHitsIncreaseConfidence)
{
    OccupancyMapper mapper(10, 10, 1.0, 0.0, 0.0);

    mapper.update_ray({1, 2}, {5, 2}, true);
    const auto first = mapper.grid().at(5, 2);

    mapper.update_ray({1, 2}, {5, 2}, true);
    const auto second = mapper.grid().at(5, 2);

    EXPECT_GT(second, first);
}

TEST(OccupancyMapperTest, NoHitMarksOnlyFreeCells)
{
    OccupancyMapper mapper(10, 10, 1.0, 0.0, 0.0);

    mapper.update_ray({1, 2}, {5, 2}, false);

    for (std::size_t x = 1; x <= 5; ++x) {
        EXPECT_LT(mapper.grid().at(x, 2), 50);
    }

    EXPECT_EQ(mapper.grid().at(6, 2), -1);
}

TEST(OccupancyMapperTest, EvidenceCanReverse)
{
    OccupancyMapper mapper(10, 10, 1.0, 0.0, 0.0);

    mapper.update_ray({1, 2}, {5, 2}, true);
    EXPECT_GT(mapper.grid().at(5, 2), 50);

    // Later rays pass through the previously occupied cell.
    for (int i = 0; i < 5; ++i) {
        mapper.update_ray({1, 2}, {7, 2}, false);
    }

    EXPECT_LT(mapper.grid().at(5, 2), 50);
}