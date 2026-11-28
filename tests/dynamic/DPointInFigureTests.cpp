/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/2-M/dynamic/DTriangle.hpp>
#include <GeometryLib/2-M/dynamic/DCircle.hpp>
#include <GeometryLib/2-M/dynamic/DPointInFigure.hpp>
#include <GeometryLib/dynamic/DependencyGraph.hpp>

using namespace GeometryLib;

class MockDynamicFigure : public DynamicObj {
public:
    void update() override {}
    void setExists(bool val) {
        exists_ = val;
        notifyChanged();
    }
};

TEST(DPointInFigureTests, ReactiveUpdateWithMovingQueryPoint) {
    DependencyGraph::instance().clear();

    Point<double, 2> p1{0.0, 0.0};
    Point<double, 2> p2{4.0, 0.0};
    Point<double, 2> p3{0.0, 4.0};

    DTriangle<double, 2> tri(&p1, &p2, &p3);

    Point<double, 2> queryPoint{1.0, 1.0}; // Inside

    DPointInFigure<double, 2> indicator(&queryPoint, &tri, &tri);

    EXPECT_TRUE(indicator.isInside());
    EXPECT_TRUE(indicator.contains());

    // Move query point outside
    queryPoint.setPosition({5.0, 5.0});
    EXPECT_FALSE(indicator.isInside());
    EXPECT_FALSE(indicator.contains());

    // Move query point onto boundary
    queryPoint.setPosition({2.0, 2.0});
    EXPECT_FALSE(indicator.isInside());
    EXPECT_TRUE(indicator.contains());
}

TEST(DPointInFigureTests, FigureVertexDeformationUpdatesContainment) {
    DependencyGraph::instance().clear();

    Point<double, 2> p1{0.0, 0.0};
    Point<double, 2> p2{2.0, 0.0};
    Point<double, 2> p3{0.0, 2.0};

    DTriangle<double, 2> tri(&p1, &p2, &p3);

    Point<double, 2> queryPoint{2.5, 0.5}; // Initially outside
    DPointInFigure<double, 2> indicator(&queryPoint, &tri, &tri);

    EXPECT_FALSE(indicator.isInside());

    // Extend triangle vertex p2 from (2, 0) to (5, 0) so queryPoint is now inside
    p2.setPosition({5.0, 0.0});
    EXPECT_TRUE(indicator.isInside());
}

TEST(DPointInFigureTests, DependencyInvalidation) {
    DependencyGraph::instance().clear();

    Point<double, 2> p1{0.0, 0.0};
    Point<double, 2> p2{4.0, 0.0};
    Point<double, 2> p3{0.0, 4.0};

    DTriangle<double, 2> tri(&p1, &p2, &p3);
    Point<double, 2> queryPoint{1.0, 1.0};

    MockDynamicFigure mockFigure;
    Triangle<double, 2> staticTri({0.0, 0.0}, {4.0, 0.0}, {0.0, 4.0});

    DPointInFigure<double, 2> indicator(&queryPoint, &mockFigure, &staticTri);
    EXPECT_TRUE(indicator.isInside());

    // Set figure to not exist
    mockFigure.setExists(false);
    EXPECT_FALSE(indicator.isInside());
    EXPECT_FALSE(indicator.contains());

    // Restore existence
    mockFigure.setExists(true);
    EXPECT_TRUE(indicator.isInside());
    EXPECT_TRUE(indicator.contains());
}

TEST(DPointInFigureTests, CircleAnd3DSupport) {
    DependencyGraph::instance().clear();

    Point<double, 3> center{0.0, 0.0, 1.0};
    Point<double, 3> pCirc{2.0, 0.0, 1.0};
    Point<double, 3> planePt{0.0, 2.0, 1.0};

    DCircle<double, 3> circle(&center, &pCirc, &planePt);

    Point<double, 3> queryPt{0.5, 0.5, 1.0}; // Inside coplanar
    DPointInFigure<double, 3> indicator(&queryPt, &circle, &circle);

    EXPECT_TRUE(indicator.isInside());

    // Move off plane
    queryPt.setPosition({0.5, 0.5, 2.0});
    EXPECT_FALSE(indicator.isInside());
    EXPECT_FALSE(indicator.contains());
}
