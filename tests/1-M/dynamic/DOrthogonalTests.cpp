/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/1-M/dynamic/DOrthogonalLine.hpp>
#include <GeometryLib/1-M/dynamic/DOrthogonalRay.hpp>
#include <GeometryLib/1-M/dynamic/DOrthogonalSegment.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>

using namespace GeometryLib;

class MockPoint : public Point<double, 2> {
public:
    using Point<double, 2>::Point;
    void setExists(bool exists) { exists_ = exists; }
};

TEST(DOrthogonalTest, LineOrthogonalUpdate) {
    MockPoint s1({0.0, 0.0});
    MockPoint e1({2.0, 0.0});
    DLine<double, 2> refLine(&s1, &e1);
    
    MockPoint p({1.0, 1.0});
    DOrthogonalLine<double, 2> orthLine(&p, &refLine);
    
    // refLine is on X axis.
    // Projection of (1, 1) should be (1, 0).
    // Orthogonal line should be from (1, 1) to (1, 0).
    
    EXPECT_NEAR(orthLine.getStart()[0], 1.0, 1e-9);
    EXPECT_NEAR(orthLine.getStart()[1], 1.0, 1e-9);
    EXPECT_NEAR(orthLine.getEnd()[0], 1.0, 1e-9);
    EXPECT_NEAR(orthLine.getEnd()[1], 0.0, 1e-9);
    
    // Move refLine - rotate it to Y=X
    e1[1] = 2.0;
    refLine.update();
    orthLine.update();
    
    // refLine is Y=X.
    // Projection of (1, 1) is (1, 1).
    // Orthogonal line should be from (1, 1) to (1, 1).
    EXPECT_NEAR(orthLine.getEnd()[0], 1.0, 1e-9);
    EXPECT_NEAR(orthLine.getEnd()[1], 1.0, 1e-9);
    
    p[0] = 0.0;
    p[1] = 2.0;
    orthLine.update();
    
    // Projection of (0, 2) on Y=X is (1, 1).
    EXPECT_NEAR(orthLine.getEnd()[0], 1.0, 1e-9);
    EXPECT_NEAR(orthLine.getEnd()[1], 1.0, 1e-9);
}

TEST(DOrthogonalTest, ExistenceTracking) {
    MockPoint s1({0.0, 0.0});
    MockPoint e1({1.0, 1.0});
    DLine<double, 2> refLine(&s1, &e1);
    
    MockPoint p({1.0, 0.0});
    DOrthogonalRay<double, 2> orthRay(&p, &refLine);
    EXPECT_TRUE(orthRay.exists());
    
    s1.setExists(false);
    refLine.update();
    orthRay.update();
    EXPECT_FALSE(orthRay.exists());
    
    s1.setExists(true);
    refLine.update();
    orthRay.update();
    EXPECT_TRUE(orthRay.exists());
}
