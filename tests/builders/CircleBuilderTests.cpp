/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/builders/Circle.hpp>

using namespace GeometryLib;

TEST(CircleBuilderTest, CircleFromThreePoints) {
    Vector<double, 2> a{1, 0}, b{0, 1}, c{-1, 0};
    auto circle = circleFromThreePoints(a, b, c);
    
    EXPECT_NEAR(circle.getCenter()[0], 0.0, 1e-9);
    EXPECT_NEAR(circle.getCenter()[1], 0.0, 1e-9);
    EXPECT_NEAR(circle.getRadius(), 1.0, 1e-9);
}

TEST(CircleBuilderTest, CircleFromCenterRadiusBasis) {
    Vector<double, 2> center{5, 5};
    double radius = 10.0;
    Vector<double, 2> v1{2, 0}; // Non-normalized
    Vector<double, 2> v2{0, 3}; // Non-normalized
    
    auto circle = circleFromCenterRadiusBasis(center, radius, v1, v2);
    
    EXPECT_NEAR(circle.getCenter()[0], 5.0, 1e-9);
    EXPECT_NEAR(circle.getCenter()[1], 5.0, 1e-9);
    EXPECT_NEAR(circle.getRadius(), 10.0, 1e-9);
    
    // Test a point on the perimeter using the basis
    // a point at center + e1 * radius should be on perimeter
    // Since v1 was (2,0), e1 should be (1,0)
    // Since v2 was (0,3), e2 should be (0,1)
    Vector<double, 2> p = center + Vector<double, 2>{1, 0} * radius;
    EXPECT_TRUE(circle.isOnPerimeter(p));
}

TEST(CircleBuilderTest, CollinearPointsException) {
    Vector<double, 2> a{0, 0}, b{1, 1}, c{2, 2};
    EXPECT_THROW(circleFromThreePoints(a, b, c), ItIsALineException);
}

TEST(CircleBuilderTest, CollinearBasisException) {
    Vector<double, 2> center{0, 0};
    double radius = 1.0;
    Vector<double, 2> v1{1, 0}, v2{2, 0};
    EXPECT_THROW(circleFromCenterRadiusBasis(center, radius, v1, v2), std::invalid_argument);
}
