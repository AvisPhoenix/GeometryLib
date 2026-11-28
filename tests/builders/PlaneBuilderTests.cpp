/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/builders/Plane.hpp>

using namespace GeometryLib;

TEST(PlaneBuilderTest, planeFromThreePoints) {
    Vector<double, 3> p1{0, 0, 0};
    Vector<double, 3> p2{1, 0, 0};
    Vector<double, 3> p3{0, 1, 0};
    
    Plane<double, 3> plane = planeFromThreePoints(p1, p2, p3);
    
    EXPECT_EQ(plane.getOrigin(), p1);
    EXPECT_TRUE(plane.isInside(p1));
    EXPECT_TRUE(plane.isInside(p2));
    EXPECT_TRUE(plane.isInside(p3));
}

TEST(PlaneBuilderTest, CollinearPointsThrows) {
    Vector<double, 3> p1{0, 0, 0};
    Vector<double, 3> p2{1, 0, 0};
    Vector<double, 3> p3{2, 0, 0};
    
    EXPECT_THROW((planeFromThreePoints(p1, p2, p3)), std::invalid_argument);
}
