/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include "GeometryLib/builders/Point.hpp"
#include "GeometryLib/builders/Linear.hpp"

using namespace GeometryLib;

TEST(PointBuilderTest, PointAtDistance) {
    Vector<double, 3> start = {1.0, 2.0, 3.0};
    Vector<double, 3> direction = {0.0, 4.0, 0.0}; // Length = 4
    auto line = lineFromPointDirection(start, direction);
    
    // Test at different distances
    auto p0 = pointAtDistance(line, 0.0);
    EXPECT_EQ(p0, start);
    
    auto p4 = pointAtDistance(line, 4.0);
    EXPECT_EQ(p4, start + direction);
    
    auto p2 = pointAtDistance(line, 2.0);
    Vector<double, 3> expected_p2 = {1.0, 4.0, 3.0};
    EXPECT_EQ(p2, expected_p2);
    
    auto p_neg = pointAtDistance(line, -2.0);
    Vector<double, 3> expected_p_neg = {1.0, 0.0, 3.0};
    EXPECT_EQ(p_neg, expected_p_neg);
}

TEST(PointBuilderTest, ZeroLengthObject) {
    Vector<double, 3> start = {1.0, 2.0, 3.0};
    Vector<double, 3> direction = {0.0, 0.0, 0.0};
    auto line = lineFromPointDirection(start, direction);
    
    auto p = pointAtDistance(line, 10.0);
    EXPECT_EQ(p, start);
}

TEST(PointBuilderTest, PointReflection) {
    // Horizontal line: y = 2
    Vector<double, 2> start = {0.0, 2.0};
    Vector<double, 2> end = {10.0, 2.0};
    Line<double, 2> l1(start, end);
    
    // Point above the line
    Vector<double, 2> a = {5.0, 5.0};
    
    // Projection is (5, 2). Reflection should be (5, 2) + (5, 2) - (5, 5) = (5, -1)
    Vector<double, 2> expected_reflection = {5.0, -1.0};
    
    auto r = pointReflection(l1, a);
    EXPECT_EQ(r, expected_reflection);
}
