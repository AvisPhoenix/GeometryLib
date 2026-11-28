/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/Vector.hpp>

using namespace GeometryLib;

TEST(LineTest, BasicProperties) {
    Vector<double, 2> start({0.0, 1.0});
    Vector<double, 2> end({6.0, 4.0});
    Line<double, 2> line(start, end);

    // Non trivial projection
    Vector<double, 2> p_non_trivial({-3.0, 2.0});
    Vector<double, 2> proj_non_trivial = line.getProjection(p_non_trivial);
    EXPECT_DOUBLE_EQ(proj_non_trivial[0], -2.0);
    EXPECT_DOUBLE_EQ(proj_non_trivial[1], 0.0);
    EXPECT_FALSE(line.isInside(p_non_trivial));
    EXPECT_DOUBLE_EQ(line.getDistance(p_non_trivial), 2.23606797749979);

    // Point far from the line
    Vector<double, 2> p_far({0.0, 6.0});
    Vector<double, 2> proj_far = line.getProjection(p_far);
    EXPECT_DOUBLE_EQ(proj_far[0], 2.0); 
    EXPECT_DOUBLE_EQ(proj_far[1], 2.0);
    EXPECT_FALSE(line.isInside(p_far));
    EXPECT_DOUBLE_EQ(line.getDistance(p_far), 4.47213595499958);

    // Point inside the line outside segment
    Vector<double, 2> p_outside({-2.0, 0.0});
    Vector<double, 2> proj_outside = line.getProjection(p_outside);
    EXPECT_DOUBLE_EQ(proj_outside[0], -2.0);
    EXPECT_DOUBLE_EQ(proj_outside[1], 0.0);
    EXPECT_TRUE(line.isInside(p_outside));
    EXPECT_DOUBLE_EQ(line.getDistance(p_outside), 0.0);
}

TEST(LineTest, ParallelismAndEquality) {
    Line<double, 2> L1({0, 0}, {1, 0});
    Line<double, 2> L2({0, 1}, {1, 1}); // Parallel
    Line<double, 2> L3({0, 0}, {0, 1}); // Not parallel
    Line<double, 2> L4({1, 0}, {2, 0}); // Same line

    EXPECT_TRUE(L1.isParallel(L2));
    EXPECT_FALSE(L1.isParallel(L3));
    EXPECT_TRUE(L1.isParallel(L4));

    EXPECT_FALSE(L1 == L2);
    EXPECT_TRUE(L1 == L4);
    EXPECT_TRUE(L1 != L2);
    EXPECT_FALSE(L1 != L4);
}
