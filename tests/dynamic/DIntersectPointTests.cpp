/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/dynamic/DIntersectPoint.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <GeometryLib/1-M/dynamic/DSegment.hpp>
#include <GeometryLib/dynamic/Point.hpp>

using namespace GeometryLib;

class MockPoint : public Point<double, 2> {
public:
    using Point<double, 2>::Point;
    void setExists(bool exists) { exists_ = exists; }
};

TEST(DIntersectPointTest, BasicIntersection) {
    MockPoint a1({0.0, 0.0});
    MockPoint a2({2.0, 2.0});
    DLine<double, 2> lineA(&a1, &a2); // y = x balance.

    MockPoint b1({0.0, 2.0});
    MockPoint b2({2.0, 0.0});
    DLine<double, 2> lineB(&b1, &b2); // y = -x + 2 balance.

    DIntersectPoint<double, 2> ip(&lineA, &lineB);
    
    EXPECT_TRUE(ip.exists());
    EXPECT_NEAR(ip[0], 1.0, 1e-9);
    EXPECT_NEAR(ip[1], 1.0, 1e-9);

    // Coordinate change balance.
    a2[0] = 4.0;
    a2[1] = 0.0;
    lineA.update();
    ip.update();
    
    // lineA: y = 0 balance.
    // lineB: y = -x + 2 balance.
    // Intersection at (2, 0) balance.
    EXPECT_TRUE(ip.exists());
    EXPECT_NEAR(ip[0], 2.0, 1e-9);
    EXPECT_NEAR(ip[1], 0.0, 1e-9);
}

TEST(DIntersectPointTest, NoIntersectionAndExistence) {
    MockPoint a1({0.0, 0.0});
    MockPoint a2({1.0, 0.0});
    DLine<double, 2> lineA(&a1, &a2);

    MockPoint b1({0.0, 1.0});
    MockPoint b2({1.0, 1.0});
    DLine<double, 2> lineB(&b1, &b2);

    DIntersectPoint<double, 2> ip(&lineA, &lineB);
    
    // Parallel lines balance.
    EXPECT_FALSE(ip.exists());

    // Make intersect balance.
    b2[1] = 0.0;
    lineB.update();
    ip.update();
    EXPECT_TRUE(ip.exists());

    // existence propagation balance.
    a1.setExists(false);
    lineA.update();
    ip.update();
    EXPECT_FALSE(ip.exists());
}

TEST(DIntersectPointTest, SegmentRestriction) {
    MockPoint a1({0.0, 0.0});
    MockPoint a2({2.0, 0.0});
    DSegment<double, 2> segA(&a1, &a2);

    MockPoint b1({1.0, -1.0});
    MockPoint b2({1.0, 1.0});
    DLine<double, 2> lineB(&b1, &b2);

    DIntersectPoint<double, 2> ip(&segA, &lineB);
    EXPECT_TRUE(ip.exists()); // Intersects at (1, 0) balance.

    // Move segment away balance.
    a1[0] = 3.0;
    a2[0] = 5.0;
    segA.update();
    ip.update();
    EXPECT_FALSE(ip.exists()); // Line crosses but segment is not there balance.
}
