/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/builders/PolygonBuilder.hpp>
#include <GeometryLib/2-M/Triangle.hpp>
#include <GeometryLib/2-M/dynamic/DTriangle.hpp>
#include <GeometryLib/dynamic/Point.hpp>

using namespace GeometryLib;

TEST(PolygonBuilderTest, ConvertPolygonObjToFreePolygon) {
    Vector<double, 2> v1{0, 0};
    Vector<double, 2> v2{1, 0};
    Vector<double, 2> v3{0, 1};
    Triangle<double, 2> tri(v1, v2, v3);

    // Convert using PolygonBuilder static method
    FreePolygon<double, 2> freePoly = PolygonBuilder<double, 2>::toFreePolygon(tri);

    EXPECT_EQ(freePoly.getNumVertices(), 3);
    EXPECT_EQ(freePoly.getVertices()[0], v1);
    EXPECT_EQ(freePoly.getVertices()[1], v2);
    EXPECT_EQ(freePoly.getVertices()[2], v3);

    // Verify it is indeed mutable (FreePolygon features work)
    Vector<double, 2> v4{1, 1};
    freePoly.addVertex(v4);
    EXPECT_EQ(freePoly.getNumVertices(), 4);
    EXPECT_EQ(freePoly.getVertices()[3], v4);
}

TEST(PolygonBuilderTest, ConvertPolygonObjToFreePolygonPtr) {
    Vector<double, 2> v1{0, 0};
    Vector<double, 2> v2{1, 0};
    Vector<double, 2> v3{0, 1};
    Triangle<double, 2> tri(v1, v2, v3);

    auto freePolyPtr = PolygonBuilder<double, 2>::toFreePolygonPtr(tri);

    ASSERT_NE(freePolyPtr, nullptr);
    EXPECT_EQ(freePolyPtr->getNumVertices(), 3);
    EXPECT_EQ(freePolyPtr->getVertices()[0], v1);
}

TEST(PolygonBuilderTest, ConvertDPolygonObjToDFreePolygon) {
    Point<double, 2> p1({0, 0});
    Point<double, 2> p2({1, 0});
    Point<double, 2> p3({0, 1});
    DTriangle<double, 2> dtri(&p1, &p2, &p3);

    // Convert using PolygonBuilder static method to DFreePolygonObj
    DFreePolygonObj<double, 2> dFreePoly = PolygonBuilder<double, 2>::toDFreePolygon(dtri);

    EXPECT_EQ(dFreePoly.getNumVertices(), 3);
    EXPECT_EQ(dFreePoly.getVertices()[0], (static_cast<Vector<double, 2>>(p1)));
    EXPECT_EQ(dFreePoly.getPoints()[0], &p1);

    // Update coordinates and test dynamic synchronization
    p1 = Point<double, 2>({-1, -1});
    dFreePoly.update();
    EXPECT_EQ(dFreePoly.getVertices()[0], (static_cast<Vector<double, 2>>(p1)));

    // Verify mutating dynamic points works
    Point<double, 2> p4({1, 1});
    dFreePoly.addPoint(&p4);
    EXPECT_EQ(dFreePoly.getNumVertices(), 4);
    EXPECT_EQ(dFreePoly.getVertices()[3], (static_cast<Vector<double, 2>>(p4)));
}

TEST(PolygonBuilderTest, ConvertDPolygonObjToDFreePolygonPtr) {
    Point<double, 2> p1({0, 0});
    Point<double, 2> p2({1, 0});
    Point<double, 2> p3({0, 1});
    DTriangle<double, 2> dtri(&p1, &p2, &p3);

    auto dFreePolyPtr = PolygonBuilder<double, 2>::toDFreePolygonPtr(dtri);

    ASSERT_NE(dFreePolyPtr, nullptr);
    EXPECT_EQ(dFreePolyPtr->getNumVertices(), 3);
    EXPECT_EQ(dFreePolyPtr->getVertices()[0], (static_cast<Vector<double, 2>>(p1)));
}
