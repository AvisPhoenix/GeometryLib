/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/1-M/dynamic/DBisectorLine.hpp>
#include <GeometryLib/1-M/dynamic/DBisectorRay.hpp>
#include <GeometryLib/1-M/dynamic/DBisectorSegment.hpp>

using namespace GeometryLib;

class MockPoint : public Point<double, 2> {
public:
    using Point<double, 2>::Point;
    void setExists(bool exists) { exists_ = exists; }
};

TEST(DBisectorTest, LineBisectorUpdate) {
    MockPoint a({1.0, 1.0});
    MockPoint b({0.0, 0.0});
    MockPoint c({1.0, 0.0});
    
    DBisectorLine<double, 2> bisector(&a, &b, &c);
    
    // Bisector of (1,1)-(0,0)-(1,0) should be at 22.5 degrees roughly
    // The direction should be normalize(normalize(a-b) + normalize(c-b))
    // Our formula: E = (A + (B + normalize(C-B)*dist(A,B))) * 0.5
    // dist(A,B) = sqrt(2)
    // normalize(C-B) = (1, 0)
    // E = ((1, 1) + (0, 0) + (1, 0) * sqrt(2)) * 0.5
    // E = ((1 + sqrt(2)), 1) * 0.5 = (0.5 + sqrt(2)/2, 0.5)
    
    double expected_ex = 0.5 + std::sqrt(2.0)/2.0;
    double expected_ey = 0.5;
    
    EXPECT_NEAR(bisector.getEnd()[0], expected_ex, 1e-9);
    EXPECT_NEAR(bisector.getEnd()[1], expected_ey, 1e-9);
    
    // Move point 'a'
    a[0] = 0.0;
    a[1] = 1.0;
    bisector.update(); // Manual update since we don't have automatic observer yet
    
    // Angle (0,1)-(0,0)-(1,0) is 90 degrees. Bisector should be at 45 degrees.
    // E = ((0,1) + (0,0) + (1,0)*1) * 0.5 = (0.5, 0.5)
    EXPECT_NEAR(bisector.getEnd()[0], 0.5, 1e-9);
    EXPECT_NEAR(bisector.getEnd()[1], 0.5, 1e-9);
}

TEST(DBisectorTest, ExistenceTracking) {
    MockPoint a({1.0, 1.0});
    MockPoint b({0.0, 0.0});
    MockPoint c({1.0, 0.0});
    
    DBisectorRay<double, 2> ray(&a, &b, &c);
    EXPECT_TRUE(ray.exists());
    
    a.setExists(false);
    ray.update();
    EXPECT_FALSE(ray.exists());
    
    a.setExists(true);
    ray.update();
    EXPECT_TRUE(ray.exists());
}

TEST(DBisectorTest, SegmentBisector) {
    MockPoint a({0.0, 2.0});
    MockPoint b({0.0, 0.0});
    MockPoint c({2.0, 0.0});
    
    DBisectorSegment<double, 2> seg(&a, &b, &c);
    // Bisector should be (1, 1)
    EXPECT_NEAR(seg.getEnd()[0], 1.0, 1e-9);
    EXPECT_NEAR(seg.getEnd()[1], 1.0, 1e-9);
}
