/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "GeometryLib/dynamic/DSimpleNumber.hpp"
#include <gtest/gtest.h>
#include <GeometryLib/2-M/dynamic/DCircle.hpp>
#include <GeometryLib/2-M/dynamic/DCirclePlane.hpp>
#include <GeometryLib/2-M/dynamic/DCircleOnPlane.hpp>
#include <GeometryLib/dynamic/Point2D.hpp>
#include <GeometryLib/2-M/dynamic/DArc.hpp>
#include <GeometryLib/2-M/dynamic/DPlane.hpp>
#include <GeometryLib/2-M/dynamic/DPlane3Points.hpp>
#include <GeometryLib/dynamic/DIntersectPoint.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>
#include <GeometryLib/dynamic/DVector.hpp>
#include <GeometryLib/Vector.hpp>

using namespace GeometryLib;

TEST(DynamicCircleTest, DPlaneUpdate) {
    Point<double, 3> p1{0, 0, 0};
    Point<double, 3> p2{1, 0, 0};
    Point<double, 3> p3{0, 1, 0};
    DPlane3Points<double, 3> dplane(&p1, &p2, &p3);

    EXPECT_TRUE(dplane.exists());
    EXPECT_NEAR(dplane.getBasisE1()[0], 1.0, 1e-9);

    p2[0] = 2.0;
    dplane.update();
    EXPECT_NEAR(dplane.getBasisE1()[0], 2.0, 1e-9);

    p2 = p1; // make e1 zero
    dplane.update();
    EXPECT_FALSE(dplane.exists());
}

TEST(DynamicCircleTest, DCircleThreePoints) {
    Point<double, 2> a{1, 0}, b{0, 1}, c{-1, 0};
    DCircle<double, 2> dcircle(&a, &b, &c);

    EXPECT_TRUE(dcircle.exists());
    EXPECT_NEAR(dcircle.getRadius(), 1.0, 1e-9);

    // Dynamic update
    a[0] = 2.0; // Circle defined by (2,0), (0,1), (-1,0)
    // x^2 + y^2 + Dx + Ey + F = 0
    // (2,0) -> 4 + 2D + F = 0
    // (0,1) -> 1 + E + F = 0
    // (-1,0) -> 1 - D + F = 0
    // (2,0) and (-1,0): 4 + 2D + F = 0 and 1 - D + F = 0
    // Subtract: 3 + 3D = 0 => D = -1
    // 1 - (-1) + F = 0 => 2 + F = 0 => F = -2
    // 1 + E - 2 = 0 => E = 1
    // x^2 + y^2 - x + y - 2 = 0
    // (x - 0.5)^2 + (y + 0.5)^2 = 2 + 0.25 + 0.25 = 2.5
    // Center (0.5, -0.5), R = sqrt(2.5)

    dcircle.update();
    EXPECT_NEAR(dcircle.getCenter()[0], 0.5, 1e-9);
    EXPECT_NEAR(dcircle.getCenter()[1], -0.5, 1e-9);
    EXPECT_NEAR(dcircle.getRadius(), std::sqrt(2.5), 1e-9);
}

TEST(DynamicCircleTest, DCirclePlane) {
    Point<double, 3> center{0, 0, 0};
    DSimpleNumber<double> radius;
    radius.setValue(1.0);
    DVector<double, 3> e1({1, 0, 0});
    DVector<double, 3> e2({0, 1, 0});

    DCirclePlane<double, 3> dcircle(&center, &radius, &e1, &e2);
    EXPECT_TRUE(dcircle.exists());

    center[2] = 1.0;
    dcircle.update();
    EXPECT_NEAR(dcircle.getCenter()[2], 1.0, 1e-9);

    radius.setValue(2.0);
    dcircle.update();
    EXPECT_NEAR(dcircle.getRadius(), 2.0, 1e-9);
}

TEST(DynamicCircleTest, DCircleOnPlane) {
    Point2D<double> center2D(1, 2);
    DSimpleNumber<double> radius;
    radius.setValue(3.0);
    Plane<double, 3> plane({0,0,0}, {1,0,0}, {0,1,0});

    DCircleOnPlane<double, 3> dcircle(&center2D, &radius, plane);
    EXPECT_TRUE(dcircle.exists());
    EXPECT_NEAR(dcircle.getCenter()[0], 1.0, 1e-9);
    EXPECT_NEAR(dcircle.getCenter()[1], 2.0, 1e-9);
    EXPECT_NEAR(dcircle.getCenter()[2], 0.0, 1e-9);

    center2D.x() = 5.0;
    dcircle.update();
    EXPECT_NEAR(dcircle.getCenter()[0], 5.0, 1e-9);
}

TEST(DynamicCircleTest, CircleCircleIntersectionContinuity) {
    // Circle 1 at (0,0) R=1
    Point<double, 2> c1_a{1, 0}, c1_b{0, 1}, c1_c{-1, 0};
    DCircle<double, 2> d1(&c1_a, &c1_b, &c1_c);

    // Circle 2 at (2.5, 0) R=1
    Point<double, 2> c2_a{3.5, 0}, c2_b{2.5, 1}, c2_c{1.5, 0};
    DCircle<double, 2> d2(&c2_a, &c2_b, &c2_c);

    DIntersectPoint<double, 2> p0(&d1, &d2, 0);
    DIntersectPoint<double, 2> p1(&d1, &d2, 1);

    // No intersection initially (dist = 2.5, R1=1, R2=1)
    EXPECT_FALSE(p0.exists());
    EXPECT_FALSE(p1.exists());

    // Move circles to intersect (dist = 1.5)
    c2_a[0] -= 1.0; c2_b[0] -= 1.0; c2_c[0] -= 1.0;
    d2.update();
    p0.update();
    p1.update();

    EXPECT_TRUE(p0.exists());
    EXPECT_TRUE(p1.exists());
    EXPECT_NE((static_cast<Vector<double, 2>&>(p0) - static_cast<Vector<double, 2>&>(p1)).norm2(), 0.0);

    // Move circles to be tangent (dist = 2.0)
    c2_a[0] = 3.0; c2_b[0] = 2.0; c2_c[0] = 1.0;
    d2.update();
    p0.update();
    p1.update();

    EXPECT_TRUE(p0.exists());
    EXPECT_TRUE(p1.exists());
    // Continuity: both points should be the same
    EXPECT_NEAR((static_cast<Vector<double, 2>&>(p0) - static_cast<Vector<double, 2>&>(p1)).norm2(), 0.0, 1e-9);
    EXPECT_NEAR(p0[0], 1.0, 1e-9);
    EXPECT_NEAR(p0[1], 0.0, 1e-9);
}

TEST(DynamicCircleTest, DArcUpdate) {
    Point<double, 2> a{1, 0}, b{0, 1}, c{-1, 0};
    DArc<double, 2> darc(&a, &b, &c);

    EXPECT_TRUE(darc.exists());
    EXPECT_NEAR(darc.getRadius(), 1.0, 1e-9);

    // Dynamic update
    b[1] = 2.0; // Arc defined by (1,0), (0,2), (-1,0)
    // For this arc: Center is on y-axis (symmetry).
    // x^2 + (y-k)^2 = R^2
    // (1,0) -> 1 + k^2 = R^2
    // (0,2) -> (2-k)^2 = R^2
    // 1 + k^2 = 4 - 4k + k^2 => 1 = 4 - 4k => 4k = 3 => k = 0.75
    // R^2 = 1 + 0.5625 = 1.5625 => R = 1.25

    darc.update();
    EXPECT_NEAR(darc.getCenter()[1], 0.75, 1e-9);
    EXPECT_NEAR(darc.getRadius(), 1.25, 1e-9);
}
