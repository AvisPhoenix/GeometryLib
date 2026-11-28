/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include "GeometryLib/1-M/Line.hpp"
#include "GeometryLib/1-M/Segment.hpp"
#include "GeometryLib/1-M/Ray.hpp"
#include "GeometryLib/2-M/Circle.hpp"
#include "GeometryLib/builders/Intersection.hpp"
#include "GeometryLib/Vector.hpp"
#include "GeometryLib/Exceptions.hpp"

using namespace GeometryLib;

TEST(IntersectionTest, LineLineIntersection) {
    Line<double, 2> l1(Vector<double, 2>({0.0, 0.0}), Vector<double, 2>({1.0, 1.0}));
    Line<double, 2> l2(Vector<double, 2>({0.0, 1.0}), Vector<double, 2>({1.0, 0.0}));
    
    auto pts = intersect(l1, l2);
    EXPECT_NEAR(pts[0], 0.5, 1e-9);
    EXPECT_NEAR(pts[1], 0.5, 1e-9);
}

TEST(IntersectionTest, LineSegmentIntersection) {
    Line<double, 2> l1(Vector<double, 2>({0.0, 0.0}), Vector<double, 2>({1.0, 0.0}));
    Segment<double, 2> s1(Vector<double, 2>({0.5, -1.0}), Vector<double, 2>({0.5, 1.0}));
    
    auto pts = intersect(l1, s1);
    EXPECT_NEAR(pts[0], 0.5, 1e-9);
    EXPECT_NEAR(pts[1], 0.0, 1e-9);
}

TEST(IntersectionTest, RayRayIntersection) {
    Ray<double, 2> r1(Vector<double, 2>({0.0, 0.0}), Vector<double, 2>({1.0, 0.0}));
    Ray<double, 2> r2(Vector<double, 2>({0.0, 0.0}), Vector<double, 2>({0.0, 1.0}));
    
    auto pts = intersect(r1, r2);
    EXPECT_NEAR(pts[0], 0.0, 1e-9);
    EXPECT_NEAR(pts[1], 0.0, 1e-9);
}

TEST(IntersectionTest, ParallelLinesNoIntersection) {
    Line<double, 2> l1(Vector<double, 2>({0.0, 0.0}), Vector<double, 2>({1.0, 0.0}));
    Line<double, 2> l2(Vector<double, 2>({0.0, 1.0}), Vector<double, 2>({1.0, 1.0}));
    
    EXPECT_THROW(intersect(l1, l2), NoIntersectionException);
}

TEST(IntersectionTest, SegmentSegmentNoIntersection) {
    Segment<double, 2> s1(Vector<double, 2>({0.0, 0.0}), Vector<double, 2>({1.0, 0.0}));
    Segment<double, 2> s2(Vector<double, 2>({2.0, 0.0}), Vector<double, 2>({3.0, 0.0}));
    
    EXPECT_THROW(intersect(s1, s2), NoIntersectionException);
}

TEST(IntersectionTest, LineLineIntersection3D) {
    Line<double, 3> l1(Vector<double, 3>({0.0, 0.0, 0.0}), Vector<double, 3>({1.0, 1.0, 1.0}));
    Line<double, 3> l2(Vector<double, 3>({0.0, 0.0, 2.0}), Vector<double, 3>({2.0, 2.0, 0.0}));
    
    auto pts = intersect(l1, l2);
    EXPECT_NEAR(pts[0], 1.0, 1e-9);
    EXPECT_NEAR(pts[1], 1.0, 1e-9);
    EXPECT_NEAR(pts[2], 1.0, 1e-9);
}

TEST(IntersectionTest, LineLineSkew3D) {
    Line<double, 3> l1(Vector<double, 3>({0.0, 0.0, 0.0}), Vector<double, 3>({1.0, 0.0, 0.0}));
    Line<double, 3> l2(Vector<double, 3>({0.0, 0.0, 1.0}), Vector<double, 3>({0.0, 1.0, 1.0}));
    
    EXPECT_THROW(intersect(l1, l2), NoIntersectionException);
}

TEST(IntersectionTest, LineCircleIntersection) {
    Line<double, 2> l(Vector<double, 2>({-2.0, 0.0}), Vector<double, 2>({2.0, 0.0}));
    Circle<double, 2> c(Vector<double, 2>({0.0, 0.0}), 1.0, Vector<double, 2>({1.0, 0.0}), Vector<double, 2>({0.0, 1.0}));
    
    auto pts = intersect(l, c);
    EXPECT_EQ(pts.size(), 2);
    
    bool found_neg1 = false, found_pos1 = false;
    for (auto const& p : pts) {
        if (std::abs(p[0] + 1.0) < 1e-9 && std::abs(p[1]) < 1e-9) found_neg1 = true;
        if (std::abs(p[0] - 1.0) < 1e-9 && std::abs(p[1]) < 1e-9) found_pos1 = true;
    }
    EXPECT_TRUE(found_neg1);
    EXPECT_TRUE(found_pos1);
}

TEST(IntersectionTest, LineCircleTangent) {
    Line<double, 2> l(Vector<double, 2>({-2.0, 1.0}), Vector<double, 2>({2.0, 1.0}));
    Circle<double, 2> c(Vector<double, 2>({0.0, 0.0}), 1.0, Vector<double, 2>({1.0, 0.0}), Vector<double, 2>({0.0, 1.0}));
    
    auto pts = intersect(l, c);
    EXPECT_EQ(pts.size(), 1);
    EXPECT_NEAR(pts[0][0], 0.0, 1e-9);
    EXPECT_NEAR(pts[0][1], 1.0, 1e-9);
}

TEST(IntersectionTest, PolymorphicLinearIntersection) {
    Line<double, 2> line(Vector<double, 2>({0.0, 0.0}), Vector<double, 2>({1.0, 1.0}));
    Segment<double, 2> seg(Vector<double, 2>({0.0, 1.0}), Vector<double, 2>({1.0, 0.0}));
    
    const LinearObj<double, 2>& l1 = line;
    const LinearObj<double, 2>& l2 = seg;
    
    // This should call the polymorphic intersect which casts down and calls intersect(Line, Segment)
    auto pts = intersect(l1, l2);
    EXPECT_NEAR(pts[0], 0.5, 1e-9);
    EXPECT_NEAR(pts[1], 0.5, 1e-9);
}

TEST(IntersectionTest, AreOnSamePlaneWithoutExceptions) {
    // 3D Intersecting lines
    Line<double, 3> l1(Vector<double, 3>({0.0, 0.0, 0.0}), Vector<double, 3>({1.0, 0.0, 0.0}));
    Line<double, 3> l2(Vector<double, 3>({0.0, 0.0, 0.0}), Vector<double, 3>({0.0, 1.0, 0.0}));
    EXPECT_TRUE(areOnSamePlane(l1, l2));

    // 3D Parallel lines (coplanar)
    Line<double, 3> l3(Vector<double, 3>({0.0, 1.0, 0.0}), Vector<double, 3>({1.0, 0.0, 0.0}));
    EXPECT_TRUE(areOnSamePlane(l1, l3));

    // 3D Skew lines (non-coplanar)
    Line<double, 3> l4(Vector<double, 3>({0.0, 0.0, 1.0}), Vector<double, 3>({0.0, 1.0, 0.0}));
    EXPECT_FALSE(areOnSamePlane(l1, l4));
}
