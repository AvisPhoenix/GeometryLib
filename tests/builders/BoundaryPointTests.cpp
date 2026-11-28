/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/builders/BoundaryPointBuilder.hpp>
#include <GeometryLib/builders/Point.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/1-M/Ray.hpp>
#include <GeometryLib/1-M/Segment.hpp>
#include <GeometryLib/2-M/Triangle.hpp>
#include <GeometryLib/2-M/Circle.hpp>
#include <vector>

using namespace GeometryLib;

template <Real T, std::size_t N>
class TestPoly : public PolygonObj<T, N> {
public:
    explicit TestPoly(const std::vector<Vector<T, N>>& verts) : PolygonObj<T, N>(verts) {}
    T getArea() const override { return T{0}; }
    bool isInsideFigure(const Vector<T, N>&, T = T{1e-9}) const override { return false; }
    bool containsFigure(const Vector<T, N>&, T = T{1e-9}) const override { return false; }
};

TEST(BoundaryPointTests, ClosestPointOnSegment) {
    Segment<double, 2> seg({0.0, 0.0}, {4.0, 0.0});

    // Query above middle
    Vector<double, 2> q1{2.0, 3.0};
    auto p1 = closestPointOnBoundary(seg, q1);
    EXPECT_NEAR(p1[0], 2.0, 1e-9);
    EXPECT_NEAR(p1[1], 0.0, 1e-9);

    // Query beyond right endpoint
    Vector<double, 2> q2{6.0, 3.0};
    auto p2 = closestPointOnBoundary(seg, q2);
    EXPECT_NEAR(p2[0], 4.0, 1e-9);
    EXPECT_NEAR(p2[1], 0.0, 1e-9);

    // Query before left endpoint
    Vector<double, 2> q3{-2.0, 1.0};
    auto p3 = closestPointOnBoundary(seg, q3);
    EXPECT_NEAR(p3[0], 0.0, 1e-9);
    EXPECT_NEAR(p3[1], 0.0, 1e-9);
}

TEST(BoundaryPointTests, ClosestPointOnRay) {
    Ray<double, 2> ray({1.0, 1.0}, {3.0, 1.0}); // Direction +x

    Vector<double, 2> q1{4.0, 5.0};
    auto p1 = closestPointOnBoundary(ray, q1);
    EXPECT_NEAR(p1[0], 4.0, 1e-9);
    EXPECT_NEAR(p1[1], 1.0, 1e-9);

    Vector<double, 2> q2{-2.0, 5.0}; // Behind start
    auto p2 = closestPointOnBoundary(ray, q2);
    EXPECT_NEAR(p2[0], 1.0, 1e-9);
    EXPECT_NEAR(p2[1], 1.0, 1e-9);
}

TEST(BoundaryPointTests, ClosestPointOnLine) {
    Line<double, 2> line({0.0, 0.0}, {1.0, 1.0}); // y = x

    Vector<double, 2> q{0.0, 2.0};
    auto p = closestPointOnBoundary(line, q);
    EXPECT_NEAR(p[0], 1.0, 1e-9);
    EXPECT_NEAR(p[1], 1.0, 1e-9);
}

TEST(BoundaryPointTests, ClosestPointOnPolygon) {
    // Square (0,0)-(2,0)-(2,2)-(0,2)
    TestPoly<double, 2> sq({{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}});

    // Query point outside right edge
    Vector<double, 2> q1{3.0, 1.0};
    auto res1 = projectToBoundary(sq, q1);
    EXPECT_NEAR(res1.point[0], 2.0, 1e-9);
    EXPECT_NEAR(res1.point[1], 1.0, 1e-9);
    EXPECT_EQ(res1.segmentIndex, 1u);
    EXPECT_NEAR(res1.distance, 1.0, 1e-9);

    // Query point inside
    Vector<double, 2> q2{0.5, 1.0};
    auto res2 = projectToBoundary(sq, q2);
    EXPECT_NEAR(res2.point[0], 0.0, 1e-9); // Closest to left edge (index 3)
    EXPECT_NEAR(res2.point[1], 1.0, 1e-9);
    EXPECT_EQ(res2.segmentIndex, 3u);
}

TEST(BoundaryPointTests, ClosestPointOnTriangle) {
    Triangle<double, 2> tri({0.0, 0.0}, {4.0, 0.0}, {0.0, 4.0});

    Vector<double, 2> q{2.0, 3.0};
    // Closest to hypotenuse x + y = 4 -> midpoint (2.5, 1.5)? Let's check:
    // Projection of (2,3) on line x+y=4: midpoint is ((2-3+4)/2, (-2+3+4)/2) = (1.5, 2.5)
    auto p = closestPointOnBoundary(tri, q);
    EXPECT_NEAR(p[0], 1.5, 1e-9);
    EXPECT_NEAR(p[1], 2.5, 1e-9);
}

TEST(BoundaryPointTests, ClosestPointOnCircle) {
    Circle<double, 2> circle({0.0, 0.0}, 5.0, {1.0, 0.0}, {0.0, 1.0});

    Vector<double, 2> q{10.0, 0.0};
    auto res = projectToBoundary(circle, q);
    EXPECT_NEAR(res.point[0], 5.0, 1e-9);
    EXPECT_NEAR(res.point[1], 0.0, 1e-9);
    EXPECT_NEAR(res.distance, 5.0, 1e-9);
    EXPECT_NEAR(res.parameter, 0.0, 1e-9);

    Vector<double, 2> q2{0.0, 10.0};
    auto res2 = projectToBoundary(circle, q2);
    EXPECT_NEAR(res2.point[0], 0.0, 1e-9);
    EXPECT_NEAR(res2.point[1], 5.0, 1e-9);
    EXPECT_NEAR(res2.parameter, 0.25, 1e-9);
}
