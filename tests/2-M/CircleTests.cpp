/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/2-M/Circle.hpp>
#include <GeometryLib/2-M/Arc.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/builders/intersections/CircleCircle.hpp>
#include <GeometryLib/Exceptions.hpp>

using namespace GeometryLib;

TEST(CircleTest, Construction2D) {
    Vector<double, 2> a{1, 0};
    Vector<double, 2> b{0, 1};
    Vector<double, 2> c{-1, 0};

    Circle<double, 2> circle(a, b, c);

    EXPECT_NEAR(circle.getCenter()[0], 0.0, 1e-9);
    EXPECT_NEAR(circle.getCenter()[1], 0.0, 1e-9);
    EXPECT_NEAR(circle.getRadius(), 1.0, 1e-9);
}

TEST(CircleTest, Construction3D) {
    Vector<double, 3> a{1, 0, 0};
    Vector<double, 3> b{0, 1, 0};
    Vector<double, 3> c{-1, 0, 0};

    Circle<double, 3> circle(a, b, c);

    EXPECT_NEAR(circle.getCenter()[0], 0.0, 1e-9);
    EXPECT_NEAR(circle.getCenter()[1], 0.0, 1e-9);
    EXPECT_NEAR(circle.getCenter()[2], 0.0, 1e-9);
    EXPECT_NEAR(circle.getRadius(), 1.0, 1e-9);
}

TEST(CircleTest, InsideAndPerimeter) {
    Vector<double, 2> a{1, 0};
    Vector<double, 2> b{0, 1};
    Vector<double, 2> c{-1, 0};
    Circle<double, 2> circle(a, b, c);

    EXPECT_TRUE(circle.isInside(Vector<double, 2>{0, 0}));
    EXPECT_TRUE(circle.isInside(Vector<double, 2>{0.5, 0.5}));
    // Point on perimeter should NOT be inside (strict interior)
    EXPECT_FALSE(circle.isInside(Vector<double, 2>{1, 0}));
    EXPECT_FALSE(circle.isInside(Vector<double, 2>{1.1, 0}));

    EXPECT_TRUE(circle.isOnPerimeter(Vector<double, 2>{1, 0}));
    EXPECT_TRUE(circle.isOnPerimeter(Vector<double, 2>{0, 1}));
    EXPECT_FALSE(circle.isOnPerimeter(Vector<double, 2>{0, 0}));

    // contains should be true on perimeter
    EXPECT_TRUE(circle.contains(Vector<double, 2>{1, 0}));
}

TEST(CircleTest, Tangent) {
    Vector<double, 2> a{1, 0}, b{0, 1}, c{-1, 0};
    Circle<double, 2> circle(a, b, c);

    Vector<double, 2> p{1, 0};
    Vector<double, 2> t = circle.getTangentDirection(p);
    // Tangent at (1,0) for circle at (0,0) should be vertical (0, 1) or (0, -1)
    EXPECT_NEAR(t[0], 0.0, 1e-9);
    EXPECT_NEAR(std::abs(t[1]), 1.0, 1e-9);

    Vector<double, 2> p2{0, 0};
    EXPECT_THROW(circle.getTangentDirection(p2), PointNotOnPerimeterException);
}

TEST(ArcTest, Construction2D) {
    Vector<double, 2> a{1, 0};
    Vector<double, 2> b{0, 1};
    Vector<double, 2> c{-1, 0};

    Arc<double, 2> arc(a, b, c);

    EXPECT_NEAR(arc.getCenter()[0], 0.0, 1e-9);
    EXPECT_NEAR(arc.getCenter()[1], 0.0, 1e-9);
    EXPECT_NEAR(arc.getRadius(), 1.0, 1e-9);

    // Middle point should be part
    EXPECT_TRUE(arc.contains(b));
    // Start and end should be part
    EXPECT_TRUE(arc.contains(a));
    EXPECT_TRUE(arc.contains(c));
    
    // Points on perimeter but outside arc range should not be part
    EXPECT_FALSE(arc.contains(Vector<double, 2>{0, -1}));

    // isInside should be strict
    EXPECT_TRUE(arc.isInside(Vector<double, 2>{0, 0.5}));
    EXPECT_FALSE(arc.isInside(b)); // On boundary
}

TEST(CircleTest, Intersection) {
    Vector<double, 2> a1{1, 0}, b1{0, 1}, c1{-1, 0}; // Circle at (0,0) R=1
    Vector<double, 2> a2{2, 0}, b2{1, 1}, c2{0, 0}; // Circle at (1,0) R=1

    Circle<double, 2> c_a(a1, b1, c1);
    Circle<double, 2> c_b(a2, b2, c2);

    auto pts = intersect(c_a, c_b);
    EXPECT_EQ(pts.size(), 2);

    // Intersection of x^2+y^2=1 and (x-1)^2+y^2=1
    // x^2 + y^2 = (x-1)^2 + y^2 => x^2 = x^2 - 2x + 1 => 2x = 1 => x = 0.5
    // 0.25 + y^2 = 1 => y^2 = 0.75 => y = +/- sqrt(0.75)

    bool found_pos = false, found_neg = false;
    for (auto const& p : pts) {
        if (std::abs(p[0] - 0.5) < 1e-9) {
            if (std::abs(p[1] - std::sqrt(0.75)) < 1e-9) found_pos = true;
            if (std::abs(p[1] + std::sqrt(0.75)) < 1e-9) found_neg = true;
        }
    }
    EXPECT_TRUE(found_pos);
    EXPECT_TRUE(found_neg);
}

TEST(CircleTest, Intersection5D) {
    Vector<double, 5> p1({1, 1, 1, 4, 1});
    Vector<double, 5> p2({-1, 1, 1, 0, -1});
    Circle<double, 5> c_a(p1, p2, {1, 1, 3, 8, 7});
    Circle<double, 5> c_b(p1, p2, {1, 3, 1, 8, 7});

    auto pts = intersect(c_a, c_b);
    EXPECT_EQ(pts.size(), 2);

    EXPECT_TRUE((pts[0]-p1).square() < 1e-9 || (pts[0]-p2).square() < 1e-9);
    EXPECT_TRUE((pts[1]-p1).square() < 1e-9 || (pts[1]-p2).square() < 1e-9);

    auto pts2 = intersect(c_b, c_a);
    EXPECT_EQ(pts2.size(), 2);

    EXPECT_TRUE((pts2[0]-p1).square() < 1e-9 || (pts2[0]-p2).square() < 1e-9);
    EXPECT_TRUE((pts2[1]-p1).square() < 1e-9 || (pts2[1]-p2).square() < 1e-9);
}

TEST(CircleTest, TangentIntersection3D) {
    Circle<double, 3> c_a({0, 1, 1}, 1, {0,0,1}, {0,1,0});
    Circle<double, 3> c_b({1, 0, 1}, 1, {0,0,1}, {1,0,0});

    auto pts = intersect(c_a, c_b);
    EXPECT_EQ(pts.size(), 1);

    Vector<double, 3> p1({0,0,1});
    EXPECT_TRUE((pts[0]-p1).square() < 1e-9);

    auto pts2 = intersect(c_b, c_a);
    EXPECT_EQ(pts2.size(), 1);

    EXPECT_TRUE((pts2[0]-p1).square() < 1e-9);
}

TEST(CircleTest, InnerTangentIntersection4DSamePlane) {
    Circle<double, 4> c_a({1, 1, 1, 2}, 1, {1,0,0,0}, {0,0,0,1});
    Circle<double, 4> c_b({1.5, 1,  1,  2}, 0.5, {1,0,0,0}, {0,0,0,1});

    auto pts = intersect(c_a, c_b);
    EXPECT_EQ(pts.size(), 1);

    Vector<double, 4> p1({2, 1, 1, 2});
    EXPECT_TRUE((pts[0]-p1).square() < 1e-9);

    auto pts2 = intersect(c_b, c_a);
    EXPECT_EQ(pts2.size(), 1);

    EXPECT_TRUE((pts2[0]-p1).square() < 1e-9);
}

TEST(CircleTest, OuterTangentIntersection4DSamePlane) {
    Circle<double, 4> c_a({1, 1, 1, 2}, 1, {1,0,0,0}, {0,0,0,1});
    Circle<double, 4> c_b({2.5, 1,  1,  2}, 0.5, {1,0,0,0}, {0,0,0,1});

    auto pts = intersect(c_a, c_b);
    EXPECT_EQ(pts.size(), 1);

    Vector<double, 4> p1({2, 1, 1, 2});
    EXPECT_TRUE((pts[0]-p1).square() < 1e-9);

    auto pts2 = intersect(c_b, c_a);
    EXPECT_EQ(pts2.size(), 1);

    EXPECT_TRUE((pts2[0]-p1).square() < 1e-9);
}

TEST(CircleTest, Intersection4DSamePlane) {
    Circle<double, 4> c_a({1, 1, 1, 2}, 1, {1,0,0,0}, {0,0,0,1});
    Circle<double, 4> c_b({2, 1,  1,  2}, 1, {1,0,0,0}, {0,0,0,1});

    auto pts = intersect(c_a, c_b);
    EXPECT_EQ(pts.size(), 2);

    auto pts2 = intersect(c_b, c_a);
    EXPECT_EQ(pts2.size(), 2);
}

TEST(ArcTest, Intersection) {
    // Two half-circles that intersect at 2 points
    Vector<double, 2> a1{1, 0}, b1{0, 1}, c1{-1, 0}; // Upper semi-circle at (0,0)
    Vector<double, 2> a2{2, 0}, b2{1, -1}, c2{0, 0}; // Lower semi-circle at (1,0)

    Arc<double, 2> arc_u(a1, b1, c1);
    Arc<double, 2> arc_l(a2, b2, c2);

    auto pts = intersect(arc_u, arc_l);
    // Intersection of x^2+y^2=1 (y>0) and (x-1)^2+y^2=1 (y<0)
    // They only intersect at y=0 which is not inside the semi-circles?
    // Wait, y=sqrt(0.75) is positive, so it's in arc_u.
    // y=-sqrt(0.75) is negative, so it's in arc_l.
    // So for arc_u and arc_l, they should each have ONE intersection point if the full circles have two?
    // No, if the circles have 2 points, p1 and p2.
    // p1=(0.5, sqrt(0.75)) is in arc_u but NOT in arc_l (which is y<0).
    // p2=(0.5, -sqrt(0.75)) is in arc_l but NOT in arc_u (which is y>0).
    // So there are NO intersection points for these two arcs.
    EXPECT_EQ(pts.size(), 0);

    // Now make them intersect
    Vector<double, 2> a3{2, 1}, b3{1, 2}, c3{0, 1}; // Upper semi-circle at (1,1) R=1
    Arc<double, 2> arc_u2(a3, b3, c3);
    // arc_u is x^2+y^2=1, y>0
    // arc_u2 is (x-1)^2+(y-1)^2=1, y>1
    // (x-1)^2 + (y-1)^2 = 1 => x^2-2x+1 + y^2-2y+1 = 1 => 1-2x+1-2y+1=1 => 2-2x-2y=0 => x+y=1 => y=1-x
    // x^2 + (1-x)^2 = 1 => x^2 + 1 - 2x + x^2 = 1 => 2x^2 - 2x = 0 => x=0 or x=1
    // If x=0, y=1. Point (0,1).
    // If x=1, y=0. Point (1,0).
    // Point (0,1) is in arc_u (y=1 > 0) and arc_u2 (y=1, but arc_u2 is y>1? wait)
    // Actually arc_u2 is upper semi-circle at (1,1), so points are y >= 1.
    // (0,1) is on arc_u2. (1,0) is NOT on arc_u2 (y=0 < 1).
    // So there should be 1 intersection point (0,1).

    auto pts2 = intersect(arc_u, arc_u2);
    EXPECT_EQ(pts2.size(), 1);
    if (pts2.size() > 0) {
        EXPECT_NEAR(pts2[0][0], 0.0, 1e-9);
        EXPECT_NEAR(pts2[0][1], 1.0, 1e-9);
    }
}

TEST(ArcTest, LengthAndArea) {
    Vector<double, 2> a{1, 0};
    Vector<double, 2> b{0, 1};
    Vector<double, 2> c{-1, 0};
    Arc<double, 2> arc(a, b, c);

    // This is a semi-circle
    EXPECT_NEAR(arc.getLength(), M_PI, 1e-9);
    EXPECT_NEAR(arc.getArea(), M_PI * 0.5, 1e-9);
}
