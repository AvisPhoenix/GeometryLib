/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/1-M/dynamic/DSegment.hpp>

using namespace GeometryLib;

class MockPoint : public Point<double, 2> {
public:
    using Point<double, 2>::Point;
    void setExists(bool exists) { exists_ = exists; }
};

TEST(DSegmentTest, ConstructorAndInitialState) {
    MockPoint p1({0.0, 0.0});
    MockPoint p2({1.0, 0.0});
    
    DSegment<double, 2> segment(&p1, &p2);
    
    EXPECT_TRUE(segment.exists());
    EXPECT_EQ(segment.getStart(), p1);
    EXPECT_EQ(segment.getEnd(), p2);
}

TEST(DSegmentTest, UpdatePosition) {
    MockPoint p1({0.0, 0.0});
    MockPoint p2({1.0, 0.0});
    
    DSegment<double, 2> segment(&p1, &p2);
    
    // Change point position
    p1[1] = 2.0;
    segment.update();
    
    Vector<double, 2> expected_start({0.0, 2.0});
    EXPECT_EQ(segment.getStart(), expected_start);
}

TEST(DSegmentTest, ExistenceTracking) {
    MockPoint p1({0.0, 0.0});
    MockPoint p2({1.0, 0.0});
    
    DSegment<double, 2> segment(&p1, &p2);
    
    EXPECT_TRUE(segment.exists());
    
    // Mark one point as non-existent
    p1.setExists(false);
    segment.update();
    
    EXPECT_FALSE(segment.exists());
}
