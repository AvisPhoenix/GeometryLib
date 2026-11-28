/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/1-M/Segment.hpp>
#include <GeometryLib/Vector.hpp>

using namespace GeometryLib;

TEST(SegmentTest, BasicProperties) {
    Vector<double, 3> start({0.0, 0.0, 0.0});
    Vector<double, 3> end({2.0, 0.0, 0.0});
    Segment<double, 3> seg(start, end);

    EXPECT_EQ(seg.getStart(), start);
    EXPECT_EQ(seg.getEnd(), end);
    
    Vector<double, 3> middle = seg.getMiddle();
    EXPECT_DOUBLE_EQ(middle[0], 1.0);
    EXPECT_DOUBLE_EQ(middle[1], 0.0);
    EXPECT_DOUBLE_EQ(middle[2], 0.0);

    Vector<double, 3> direction = seg.getDirection();
    EXPECT_DOUBLE_EQ(direction[0], 2.0);
    EXPECT_DOUBLE_EQ(direction[1], 0.0);
    EXPECT_DOUBLE_EQ(direction[2], 0.0);

    EXPECT_DOUBLE_EQ(seg.getLength(), 2.0);
}

TEST(SegmentTest, ProjectionAndDistance) {
    Vector<double, 2> start({0.0, 1.0});
    Vector<double, 2> end({6.0, 4.0});
    Segment<double, 2> seg(start, end);

    // Point exactly on the segment
    Vector<double, 2> p1({4.0, 3.0});
    Vector<double, 2> proj1 = seg.getProjection(p1);
    EXPECT_DOUBLE_EQ(proj1[0], 4.0);
    EXPECT_DOUBLE_EQ(proj1[1], 3.0);
    EXPECT_DOUBLE_EQ(seg.getDistance(p1), 0.0);

    // Point above the segment (projection should be on segment)
    Vector<double, 2> p2({0.0, 6.0});
    Vector<double, 2> proj2 = seg.getProjection(p2);
    EXPECT_DOUBLE_EQ(proj2[0], 2.0);
    EXPECT_DOUBLE_EQ(proj2[1], 2.0);
    EXPECT_DOUBLE_EQ(seg.getDistance(p2), 4.47213595499958);

    // Point outside the segment range (start side)
    Vector<double, 2> p3({-3.0, 2.0});
    EXPECT_THROW(seg.getProjection(p3), std::out_of_range);
    EXPECT_DOUBLE_EQ(seg.getDistance(p3), 3.1622776601683795);

    // Point outside the segment range (end side)
    Vector<double, 2> p4({6.0, 9.0});
    EXPECT_THROW(seg.getProjection(p4), std::out_of_range);
    EXPECT_DOUBLE_EQ(seg.getDistance(p4), 5.0);

    // isInside tests
    EXPECT_TRUE(seg.isInside(Vector<double, 2>({3.0, 2.5}))); // On segment
    EXPECT_TRUE(seg.isInside(start)); // Start point
    EXPECT_TRUE(seg.isInside(end)); // End point
    EXPECT_FALSE(seg.isInside(Vector<double, 2>({3.0, 3.0}))); // Offset from segment
    EXPECT_FALSE(seg.isInside(p3)); // Outside range (start side)
    EXPECT_FALSE(seg.isInside(p4)); // Outside range (end side)
}

TEST(SegmentTest, ParallelismAndEquality) {
    Segment<double, 2> S1({0, 0}, {1, 0});
    Segment<double, 2> S2({0, 1}, {1, 1}); // Parallel
    Segment<double, 2> S3({0.5, 0}, {1.5, 0}); // Overlapping/Same line
    Segment<double, 2> S4({0, 0}, {1, 0}); // Exactly same

    EXPECT_TRUE(S1.isParallel(S2));
    EXPECT_TRUE(S1.isParallel(S3));
    
    EXPECT_TRUE(S1 == S4);
    EXPECT_FALSE(S1 == S2);
    EXPECT_TRUE(S1 == S3); 
    EXPECT_TRUE(S1 != S2);
}
