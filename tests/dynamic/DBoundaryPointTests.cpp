/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/dynamic/DPolygonBoundaryPoint.hpp>
#include <GeometryLib/dynamic/DCurveBoundaryPoint.hpp>
#include <GeometryLib/dynamic/DLinearBoundaryPoint.hpp>
#include <GeometryLib/dynamic/DIntersectPoint.hpp>
#include <GeometryLib/2-M/dynamic/DTriangle.hpp>
#include <GeometryLib/2-M/dynamic/DCircle.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <GeometryLib/1-M/dynamic/DSegment.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DependencyGraph.hpp>

using namespace GeometryLib;

class MockPoint : public Point<double, 2> {
public:
    using Point<double, 2>::Point;
    void setExists(bool exists) { exists_ = exists; }
};

TEST(DBoundaryPointTests, DynamicPolygonBoundaryPointPositionGuided) {
    MockPoint p1({0.0, 0.0});
    MockPoint p2({4.0, 0.0});
    MockPoint p3({0.0, 4.0});
    DTriangle<double, 2> tri(&p1, &p2, &p3);

    MockPoint guide({2.0, 3.0});
    DPolygonBoundaryPoint<double, 2> bp(&tri, &guide);

    EXPECT_TRUE(bp.exists());
    EXPECT_NEAR(bp[0], 1.5, 1e-9);
    EXPECT_NEAR(bp[1], 2.5, 1e-9);

    // Move guide point
    guide[0] = 2.0;
    guide[1] = -1.0;
    guide.notifyChanged();

    EXPECT_TRUE(bp.exists());
    EXPECT_NEAR(bp[0], 2.0, 1e-9);
    EXPECT_NEAR(bp[1], 0.0, 1e-9);

    // Invalidate guide point
    guide.setExists(false);
    guide.notifyChanged();
    EXPECT_FALSE(bp.exists());
}

TEST(DBoundaryPointTests, DynamicPolygonBoundaryPointParametricAnchor) {
    MockPoint p1({0.0, 0.0});
    MockPoint p2({4.0, 0.0});
    MockPoint p3({0.0, 4.0});
    DTriangle<double, 2> tri(&p1, &p2, &p3);

    // Midpoint of bottom edge: parameter a = 0.5 / 3.0 = 1.0/6.0
    double param = 0.5 / 3.0;
    DPolygonBoundaryPoint<double, 2> bp(&tri, param);

    EXPECT_TRUE(bp.exists());
    EXPECT_NEAR(bp[0], 2.0, 1e-9);
    EXPECT_NEAR(bp[1], 0.0, 1e-9);

    // Stretch bottom edge: p2 becomes (8, 0)
    p2[0] = 8.0;
    p2.notifyChanged();

    EXPECT_TRUE(bp.exists());
    // Point preserves fraction 0.5 along first edge -> (4, 0)
    EXPECT_NEAR(bp[0], 4.0, 1e-9);
    EXPECT_NEAR(bp[1], 0.0, 1e-9);
}

TEST(DBoundaryPointTests, DynamicCurveBoundaryPoint) {
    MockPoint p1({5.0, 0.0});
    MockPoint p2({0.0, 5.0});
    MockPoint p3({-5.0, 0.0});
    DCircle<double, 2> circle(&p1, &p2, &p3);

    MockPoint guide({0.0, 10.0});
    DCurveBoundaryPoint<double, 2> bp(&circle, &guide);

    EXPECT_TRUE(bp.exists());
    EXPECT_NEAR(bp[0], 0.0, 1e-9);
    EXPECT_NEAR(bp[1], 5.0, 1e-9);

    // Move circle center to (2, 2)
    p1[0] = 7.0;
    p1[1] = 2.0;
    p2[0] = 2.0;
    p2[1] = 7.0;
    p3[0] = -3.0;
    p3[1] = 2.0;
    p1.notifyChanged();

    EXPECT_TRUE(bp.exists());
    // Circle centered at (2,2) with radius 5, guide is (0,10).
    // Vector from center to guide: (-2, 8). Angle theta = atan2(8, -2).
    // Unit vector: (-2, 8) / sqrt(68).
    double dirX = -2.0 / std::sqrt(68.0);
    double dirY = 8.0 / std::sqrt(68.0);
    EXPECT_NEAR(bp[0], 2.0 + 5.0 * dirX, 1e-9);
    EXPECT_NEAR(bp[1], 2.0 + 5.0 * dirY, 1e-9);
}

TEST(DBoundaryPointTests, DynamicLinearBoundaryPoint) {
    MockPoint start({0.0, 0.0});
    MockPoint end({4.0, 0.0});
    DSegment<double, 2> seg(&start, &end);

    MockPoint guide({2.0, 5.0});
    DLinearBoundaryPoint<double, 2> bp(&seg, &guide);

    EXPECT_TRUE(bp.exists());
    EXPECT_NEAR(bp[0], 2.0, 1e-9);
    EXPECT_NEAR(bp[1], 0.0, 1e-9);

    // Move segment
    start[1] = 2.0;
    end[1] = 2.0;
    start.notifyChanged();

    EXPECT_TRUE(bp.exists());
    EXPECT_NEAR(bp[0], 2.0, 1e-9);
    EXPECT_NEAR(bp[1], 2.0, 1e-9);
}

TEST(DBoundaryPointTests, DynamicIntersectionLinearPolygon) {
    MockPoint p1({0.0, 0.0});
    MockPoint p2({4.0, 0.0});
    MockPoint p3({0.0, 4.0});
    DTriangle<double, 2> tri(&p1, &p2, &p3);

    MockPoint l1({-1.0, 2.0});
    MockPoint l2({5.0, 2.0});
    DLine<double, 2> line(&l1, &l2);

    DIntersectPoint<double, 2> ip1(&line, &tri, 0);
    DIntersectPoint<double, 2> ip2(&line, &tri, 1);

    EXPECT_TRUE(ip1.exists());
    EXPECT_TRUE(ip2.exists());
    EXPECT_NEAR(ip1[0], 0.0, 1e-9);
    EXPECT_NEAR(ip1[1], 2.0, 1e-9);
    EXPECT_NEAR(ip2[0], 2.0, 1e-9);
    EXPECT_NEAR(ip2[1], 2.0, 1e-9);

    // Shift line up to y = 3
    l1[1] = 3.0;
    l2[1] = 3.0;
    l1.notifyChanged();

    EXPECT_TRUE(ip1.exists());
    EXPECT_TRUE(ip2.exists());
    EXPECT_NEAR(ip1[0], 0.0, 1e-9);
    EXPECT_NEAR(ip1[1], 3.0, 1e-9);
    EXPECT_NEAR(ip2[0], 1.0, 1e-9);
    EXPECT_NEAR(ip2[1], 3.0, 1e-9);
}
