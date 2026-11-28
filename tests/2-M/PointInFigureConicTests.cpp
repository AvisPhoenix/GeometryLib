/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/2-M/Circle.hpp>
#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/2-M/Conic.hpp>
#include <GeometryLib/builders/PointInFigure.hpp>

using namespace GeometryLib;

TEST(PointInFigureConicTests, CircleContainment2DAnd3D) {
    // 2D Circle: center (0,0), radius 2
    Circle<double, 2> circle2D({0.0, 0.0}, 2.0, {1.0, 0.0}, {0.0, 1.0});

    EXPECT_TRUE(isInsideFigure(circle2D, Vector<double, 2>{0.0, 0.0}));
    EXPECT_TRUE(containsFigure(circle2D, Vector<double, 2>{0.0, 0.0}));

    // Boundary
    EXPECT_FALSE(isInsideFigure(circle2D, Vector<double, 2>{2.0, 0.0}));
    EXPECT_TRUE(containsFigure(circle2D, Vector<double, 2>{2.0, 0.0}));

    // Outside
    EXPECT_FALSE(isInsideFigure(circle2D, Vector<double, 2>{2.1, 0.0}));
    EXPECT_FALSE(containsFigure(circle2D, Vector<double, 2>{2.1, 0.0}));

    // 3D Circle in z = 1 plane
    Circle<double, 3> circle3D({0.0, 0.0, 1.0}, 2.0, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0});

    // In plane inside
    EXPECT_TRUE(isInsideFigure(circle3D, Vector<double, 3>{0.0, 0.0, 1.0}));
    EXPECT_TRUE(containsFigure(circle3D, Vector<double, 3>{0.0, 0.0, 1.0}));

    // Off plane
    EXPECT_FALSE(isInsideFigure(circle3D, Vector<double, 3>{0.0, 0.0, 1.5}));
    EXPECT_FALSE(containsFigure(circle3D, Vector<double, 3>{0.0, 0.0, 1.5}));
}

TEST(PointInFigureConicTests, EllipseContainment2DAnd3D) {
    // Ellipse with foci at (-3, 0) and (3, 0), sumDistance = 10 (a = 5, b = 4)
    Ellipse<double, 2> el({-3.0, 0.0}, {3.0, 0.0}, 10.0, {1.0, 0.0}, {0.0, 1.0});

    // Center
    EXPECT_TRUE(isInsideFigure(el, Vector<double, 2>{0.0, 0.0}));
    EXPECT_TRUE(containsFigure(el, Vector<double, 2>{0.0, 0.0}));

    // (2.5, 2.0) is inside: (2.5/5)^2 + (2/4)^2 = 0.25 + 0.25 = 0.5 < 1
    EXPECT_TRUE(isInsideFigure(el, Vector<double, 2>{2.5, 2.0}));

    // Boundary: (5, 0)
    EXPECT_FALSE(isInsideFigure(el, Vector<double, 2>{5.0, 0.0}));
    EXPECT_TRUE(containsFigure(el, Vector<double, 2>{5.0, 0.0}));

    // Outside: (6, 0)
    EXPECT_FALSE(isInsideFigure(el, Vector<double, 2>{6.0, 0.0}));
    EXPECT_FALSE(containsFigure(el, Vector<double, 2>{6.0, 0.0}));

    // 3D Ellipse
    Ellipse<double, 3> el3D({-3.0, 0.0, 2.0}, {3.0, 0.0, 2.0}, 10.0, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0});
    EXPECT_TRUE(isInsideFigure(el3D, Vector<double, 3>{0.0, 0.0, 2.0}));
    // Off plane
    EXPECT_FALSE(isInsideFigure(el3D, Vector<double, 3>{0.0, 0.0, 2.5}));
    EXPECT_FALSE(containsFigure(el3D, Vector<double, 3>{0.0, 0.0, 2.5}));
}

TEST(PointInFigureConicTests, HyperbolaContainment) {
    // Foci at (-5, 0) and (5, 0), diff = 6 (a = 3, c = 5, b = 4)
    Hyperbola<double, 2> hyp({-5.0, 0.0}, {5.0, 0.0}, 6.0, {1.0, 0.0}, {0.0, 1.0});

    // Point in the interior region between branches: |d1 - d2| > 2a (e.g. near foci, say (4.5, 0))
    // d1 = 9.5, d2 = 0.5 => |9.5 - 0.5| = 9.0 > 6.0 => isInside == true
    EXPECT_TRUE(isInsideFigure(hyp, Vector<double, 2>{4.5, 0.0}));

    // Point at center (0, 0): d1 = 5, d2 = 5 => diff = 0 < 6 => isInside == false
    EXPECT_FALSE(isInsideFigure(hyp, Vector<double, 2>{0.0, 0.0}));

    // Boundary vertex: (3, 0) => d1 = 8, d2 = 2 => diff = 6
    EXPECT_FALSE(isInsideFigure(hyp, Vector<double, 2>{3.0, 0.0}));
    EXPECT_TRUE(containsFigure(hyp, Vector<double, 2>{3.0, 0.0}));
}

TEST(PointInFigureConicTests, ParabolaContainment) {
    // Focus at (1, 0), directrix x = -1 (line through (-1, 0) along (0, 1))
    // Vertex at (0, 0), p = 2
    Line<double, 2> directrix({-1.0, 0.0}, {-1.0, 1.0});
    Parabola<double, 2> par({1.0, 0.0}, directrix);

    // Focus (1, 0): distToFocus = 0, distToDirectrix = 2 => inside
    EXPECT_TRUE(isInsideFigure(par, Vector<double, 2>{1.0, 0.0}));

    // Point on parabola: (2, 2*sqrt(1)) => for x=0.5, y^2 = 4*x => (1, 2)
    // At (1, 2): distToFocus = 2, distToDirectrix = 1 - (-1) = 2 => boundary
    EXPECT_FALSE(isInsideFigure(par, Vector<double, 2>{1.0, 2.0}));
    EXPECT_TRUE(containsFigure(par, Vector<double, 2>{1.0, 2.0}));

    // Point behind directrix: (-2, 0) => outside
    EXPECT_FALSE(isInsideFigure(par, Vector<double, 2>{-2.0, 0.0}));
    EXPECT_FALSE(containsFigure(par, Vector<double, 2>{-2.0, 0.0}));
}

TEST(PointInFigureConicTests, GeneralConicRayIntersection) {
    // Circle of radius 2 centered at (0, 0): x^2 + y^2 - 4 = 0
    // A=1, B=0, C=1, D=0, E=0, F=-4
    Conic<double, 2> conicCircle(1.0, 0.0, 1.0, 0.0, 0.0, -4.0, {0.0, 0.0}, {1.0, 0.0}, {0.0, 1.0});

    // Center (0, 0): ray along +x at y=0 crosses at x=2 (1 crossing, odd -> inside)
    EXPECT_TRUE(isInsideFigure(conicCircle, Vector<double, 2>{0.0, 0.0}));
    EXPECT_TRUE(containsFigure(conicCircle, Vector<double, 2>{0.0, 0.0}));

    // Point (-3, 0): ray along +x crosses at x=-2 and x=2 (2 crossings, even -> outside)
    EXPECT_FALSE(isInsideFigure(conicCircle, Vector<double, 2>{-3.0, 0.0}));
    EXPECT_FALSE(containsFigure(conicCircle, Vector<double, 2>{-3.0, 0.0}));

    // Point (3, 0): ray along +x crosses at 0 points (0 crossings, even -> outside)
    EXPECT_FALSE(isInsideFigure(conicCircle, Vector<double, 2>{3.0, 0.0}));
    EXPECT_FALSE(containsFigure(conicCircle, Vector<double, 2>{3.0, 0.0}));

    // Point on boundary (2, 0)
    EXPECT_FALSE(isInsideFigure(conicCircle, Vector<double, 2>{2.0, 0.0}));
    EXPECT_TRUE(containsFigure(conicCircle, Vector<double, 2>{2.0, 0.0}));
}
