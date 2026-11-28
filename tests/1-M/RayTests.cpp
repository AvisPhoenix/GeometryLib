/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/1-M/Ray.hpp>
#include <GeometryLib/Vector.hpp>

using namespace GeometryLib;

TEST(RayTest, BasicProperties) {
    Vector<double, 2> start({0.0, 1.0});
    Vector<double, 2> end({6.0, 4.0});
    Ray<double, 2> ray(start, end);

    // Point on the ray in the positive direction
    Vector<double, 2> p_on({12.0, 7.0});
    Vector<double, 2> proj = ray.getProjection(p_on);
    EXPECT_DOUBLE_EQ(proj[0], 12.0);
    EXPECT_DOUBLE_EQ(proj[1], 7.0);
    EXPECT_TRUE(ray.isInside(p_on));
    EXPECT_DOUBLE_EQ(ray.getDistance(p_on), 0.0);

    // Point on the line but "behind" the start point
    Vector<double, 2> p_behind({-2.0, 0.0});
    EXPECT_THROW(ray.getProjection(p_behind), std::out_of_range);
    EXPECT_FALSE(ray.isInside(p_behind));
    EXPECT_DOUBLE_EQ(ray.getClosestPoint(p_behind)[0], 0.0);
    EXPECT_DOUBLE_EQ(ray.getClosestPoint(p_behind)[1], 1.0);
    EXPECT_DOUBLE_EQ(ray.getDistance(p_behind), std::sqrt(5.0));
}

TEST(RayTest, ParallelismAndEquality) {
    Ray<double, 2> R1({0, 0}, {1, 0});
    Ray<double, 2> R2({0, 1}, {1, 1}); // Parallel
    Ray<double, 2> R3({0.5, 0}, {1.5, 0}); // Same line
    Ray<double, 2> R4({-1, 0}, {0, 0}); // Same line, but R1.isInside(-1, 0) is false

    EXPECT_TRUE(R1.isParallel(R2));
    EXPECT_TRUE(R1.isParallel(R3));

    EXPECT_TRUE(R1 == R3);
    EXPECT_FALSE(R1 == R4);
    EXPECT_FALSE(R1 == R2);
}
