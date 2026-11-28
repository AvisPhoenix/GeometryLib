/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/2-M/Triangle.hpp>
#include <GeometryLib/2-M/plane/RegularPolygon.hpp>
#include <GeometryLib/2-M/2D/RegularPolygon2D.hpp>
#include <GeometryLib/2-M/dynamic/DTriangle.hpp>
#include <GeometryLib/2-M/dynamic/DRegularPolygon.hpp>
#include <GeometryLib/2-M/2D/DRegularPolygon2D.hpp>
#include <GeometryLib/2-M/FreePolygon.hpp>
#include <GeometryLib/2-M/dynamic/DFreePolygon.hpp>
#include <GeometryLib/2-M/TriangulatedPolygon.hpp>
#include <GeometryLib/2-M/dynamic/DTriangulatedPolygon.hpp>
#include <GeometryLib/dynamic/Point.hpp>

using namespace GeometryLib;

TEST(TriangleTest, AreaAndCentroid) {
    Vector<double, 2> v1{0, 0};
    Vector<double, 2> v2{1, 0};
    Vector<double, 2> v3{0, 1};
    Triangle<double, 2> tri(v1, v2, v3);

    EXPECT_NEAR(tri.getArea(), 0.5, 1e-9);
    EXPECT_NEAR(tri.getPerimeter(), 2.0 + std::sqrt(2.0), 1e-9);

    Vector<double, 2> centroid = tri.getCentroid();
    EXPECT_NEAR(centroid[0], 1.0/3.0, 1e-9);
    EXPECT_NEAR(centroid[1], 1.0/3.0, 1e-9);
}

TEST(RegularPolygonTest, Square3D) {
    Vector<double, 3> p1{0, 0, 0};
    Vector<double, 3> p2{1, 0, 0};
    Vector<double, 3> p3{0, 1, 0}; // Defines XY plane
    RegularPolygon<double, 3> square(p1, p2, p3, 4);

    EXPECT_EQ(square.getNumVertices(), 4);
    EXPECT_NEAR(square.getArea(), 1.0, 1e-9);
    EXPECT_NEAR(square.getPerimeter(), 4.0, 1e-9);

    auto vertices = square.getVertices();
    // P1=(0,0,0), P2=(1,0,0)
    // Midpoint (0.5, 0, 0)
    // Center at (0.5, 0.5, 0)
    // Vertices should be (0,0,0), (1,0,0), (1,1,0), (0,1,0)
    EXPECT_NEAR(vertices[2][0], 1.0, 1e-9);
    EXPECT_NEAR(vertices[2][1], 1.0, 1e-9);
    EXPECT_NEAR(vertices[2][2], 0.0, 1e-9);

    EXPECT_NEAR(vertices[3][0], 0.0, 1e-9);
    EXPECT_NEAR(vertices[3][1], 1.0, 1e-9);
    EXPECT_NEAR(vertices[3][2], 0.0, 1e-9);
}

TEST(RegularPolygon2DTest, Hexagon) {
    Vector<double, 2> p1{0, 0};
    Vector<double, 2> p2{1, 0};
    RegularPolygon2D<double> hex(p1, p2, 6);

    EXPECT_EQ(hex.getNumVertices(), 6);
    // Area of regular hexagon with side s: (3*sqrt(3)/2) * s^2
    double expectedArea = (3.0 * std::sqrt(3.0) / 2.0);
    EXPECT_NEAR(hex.getArea(), expectedArea, 1e-9);
}

TEST(DynamicPolygonTest, DTriangleUpdate) {
    Point<double, 2> p1({0, 0});
    Point<double, 2> p2({1, 0});
    Point<double, 2> p3({0, 1});

    DTriangle<double, 2> dtri(&p1, &p2, &p3);
    EXPECT_NEAR((dtri.Triangle<double, 2>::getArea()), 0.5, 1e-9);

    p2 = Point<double, 2>({2, 0});
    dtri.update();
    EXPECT_NEAR((dtri.Triangle<double, 2>::getArea()), 1.0, 1e-9);
}

TEST(DynamicPolygonTest, DRegularPolygon2DUpdate) {
    Point<double, 2> p1({0, 0});
    Point<double, 2> p2({1, 0});

    DRegularPolygon2D<double> dhex(&p1, &p2, 6);
    double area1 = (dhex.RegularPolygon<double, 2>::getArea());

    p2 = Point<double, 2>({2, 0});
    dhex.update();
    double area2 = (dhex.RegularPolygon<double, 2>::getArea());
    EXPECT_NEAR(area2, area1 * 4.0, 1e-9); // Area scales by square of side length
}

TEST(FreePolygonTest, VertexModification) {
    FreePolygon<double, 2> poly;
    poly.addVertex({0, 0});
    poly.addVertex({1, 0});
    poly.insertVertex(1, {0.5, 1});

    EXPECT_EQ(poly.getNumVertices(), 3);
    auto v = poly.getVertices();
    EXPECT_NEAR(v[1][0], 0.5, 1e-9);
    EXPECT_NEAR(v[1][1], 1.0, 1e-9);
}

TEST(FreePolygonTest, AddPointClosestEdge) {
    // Square: (0,0), (2,0), (2,2), (0,2)
    FreePolygon<double, 2> poly({{0, 0}, {2, 0}, {2, 2}, {0, 2}});

    // Default epsilon should be 1e-9
    EXPECT_NEAR((FreePolygon<double, 2>::epsilon), 1e-9, 1e-12);

    // Add point close to edge E0 [(0,0), (2,0)] -> closest point is (1,0)
    poly.addPointClosestEdge({1.0, -0.5});
    EXPECT_EQ(poly.getNumVertices(), 5);
    auto v = poly.getVertices();
    EXPECT_NEAR(v[0][0], 0.0, 1e-9); EXPECT_NEAR(v[0][1], 0.0, 1e-9);
    EXPECT_NEAR(v[1][0], 1.0, 1e-9); EXPECT_NEAR(v[1][1], 0.0, 1e-9);
    EXPECT_NEAR(v[2][0], 2.0, 1e-9); EXPECT_NEAR(v[2][1], 0.0, 1e-9);

    // Try to add a point close to existing vertex (2,2)
    // Closest point on edge E2 [(2,2), (0,2)] is (2,2) itself
    poly.addPointClosestEdge({2.0, 2.0});
    EXPECT_EQ(poly.getNumVertices(), 5); // Should not add anything

    // Test custom epsilon
    double original_epsilon = FreePolygon<double, 2>::epsilon;
    FreePolygon<double, 2>::epsilon = 0.5;

    // Closest point on edge E2 is (1.8, 2.0). Since distance to (2,2) is 0.2 <= epsilon (0.5), it shouldn't be added.
    poly.addPointClosestEdge({1.8, 2.1});
    EXPECT_EQ(poly.getNumVertices(), 5); // No new vertex should be added

    // Closest point on edge E2 is (1.0, 2.0). Since distance to (2,2) and (0,2) is 1.0 > epsilon (0.5), it should be added.
    poly.addPointClosestEdge({1.0, 2.1});
    EXPECT_EQ(poly.getNumVertices(), 6);

    // Restore epsilon
    FreePolygon<double, 2>::epsilon = original_epsilon;
}

TEST(FreePolygonTest, AddPointMiddleClosestEdge) {
    // Square: (0,0), (2,0), (2,2), (0,2)
    FreePolygon<double, 2> poly({{0, 0}, {2, 0}, {2, 2}, {0, 2}});

    // Add point close to edge E1 [(2,0), (2,2)] -> should insert the given point itself at index 2
    Vector<double, 2> p{2.5, 1.0};
    poly.addPointFreeClosestEdge(p);

    EXPECT_EQ(poly.getNumVertices(), 5);
    auto v = poly.getVertices();
    EXPECT_NEAR(v[0][0], 0.0, 1e-9); EXPECT_NEAR(v[0][1], 0.0, 1e-9);
    EXPECT_NEAR(v[1][0], 2.0, 1e-9); EXPECT_NEAR(v[1][1], 0.0, 1e-9);
    EXPECT_NEAR(v[2][0], 2.5, 1e-9); EXPECT_NEAR(v[2][1], 1.0, 1e-9);
    EXPECT_NEAR(v[3][0], 2.0, 1e-9); EXPECT_NEAR(v[3][1], 2.0, 1e-9);
    EXPECT_NEAR(v[4][0], 0.0, 1e-9); EXPECT_NEAR(v[4][1], 2.0, 1e-9);
}

TEST(TriangulatedPolygonTest, AreaCalculation) {
    // Square (0,0), (1,0), (1,1), (0,1)
    std::vector<Vector<double, 2>> v = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
    TriangulatedPolygon<double, 2> poly(v);

    // Fan triangulation: (0,1,2) and (0,2,3)
    // Area(0,1,2) = 0.5 * 1 * 1 = 0.5
    // Area(0,2,3) = 0.5 * 1 * 1 = 0.5
    // Total = 1.0
    EXPECT_NEAR(poly.getArea(), 1.0, 1e-9);
}

TEST(DynamicPolygonTest, DFreePolygonUpdate) {
    Point<double, 2> p1({0, 0});
    Point<double, 2> p2({1, 0});

    DFreePolygon<double, 2> dfp;
    dfp.addPoint(&p1);
    dfp.addPoint(&p2);

    EXPECT_EQ(dfp.getNumVertices(), 2);

    Point<double, 2> p3({0, 1});
    dfp.insertPoint(1, &p3);
    EXPECT_EQ(dfp.getNumVertices(), 3);
    EXPECT_NEAR(dfp.getVertices()[1][1], 1.0, 1e-9);
}

TEST(DynamicPolygonTest, DTriangulatedPolygonUpdate) {
    Point<double, 2> p1({0, 0});
    Point<double, 2> p2({1, 0});
    Point<double, 2> p3({1, 1});
    Point<double, 2> p4({0, 1});

    DTriangulatedPolygon<double, 2> dtp({&p1, &p2, &p3, &p4});
    EXPECT_NEAR((dtp.TriangulatedPolygon<double, 2>::getArea()), 1.0, 1e-9);

    p2 = Point<double, 2>({2, 0});
    p3 = Point<double, 2>({2, 1});
    dtp.update();
    // Area should now be 2.0
    EXPECT_NEAR((dtp.TriangulatedPolygon<double, 2>::getArea()), 2.0, 1e-9);
}

TEST(PolygonObjTest, AccessorsAndInterpolation) {
    // Square (0,0), (1,0), (1,1), (0,1)
    std::vector<Vector<double, 2>> v = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
    FreePolygon<double, 2> poly(v);

    // Test getSegment
    auto seg0 = poly.getSegment(0);
    EXPECT_NEAR(seg0.getStart()[0], 0.0, 1e-9);
    EXPECT_NEAR(seg0.getEnd()[0], 1.0, 1e-9);

    auto seg3 = poly.getSegment(3);
    EXPECT_NEAR(seg3.getStart()[1], 1.0, 1e-9);
    EXPECT_NEAR(seg3.getEnd()[1], 0.0, 1e-9);

    // Test getPoint(a)
    // a=0 -> (0,0)
    auto p0 = poly.getPoint(0.0);
    EXPECT_NEAR(p0[0], 0.0, 1e-9);
    EXPECT_NEAR(p0[1], 0.0, 1e-9);

    // a=0.125 -> Midpoint of first segment -> (0.5, 0)
    auto p1 = poly.getPoint(0.125);
    EXPECT_NEAR(p1[0], 0.5, 1e-9);
    EXPECT_NEAR(p1[1], 0.0, 1e-9);

    // a=0.25 -> Second vertex -> (1,0)
    auto p2 = poly.getPoint(0.25);
    EXPECT_NEAR(p2[0], 1.0, 1e-9);
    EXPECT_NEAR(p2[1], 0.0, 1e-9);

    // a=0.5 -> Third vertex -> (1,1)
    auto p3 = poly.getPoint(0.5);
    EXPECT_NEAR(p3[0], 1.0, 1e-9);
    EXPECT_NEAR(p3[1], 1.0, 1e-9);

    // a=1.0 -> Back to first vertex -> (0,0)
    auto p4 = poly.getPoint(1.0);
    EXPECT_NEAR(p4[0], 0.0, 1e-9);
    EXPECT_NEAR(p4[1], 0.0, 1e-9);

    // Test wrapping
    // a=1.25 -> a=0.25 -> (1,0)
    auto p5 = poly.getPoint(1.25);
    EXPECT_NEAR(p5[0], 1.0, 1e-9);

    // a=-0.75 -> a=0.25 -> (1,0)
    auto p6 = poly.getPoint(-0.75);
    EXPECT_NEAR(p6[0], 1.0, 1e-9);
}

TEST(PolygonObjTest, EmptyPolygonException) {
    FreePolygon<double, 2> emptyPoly;
    EXPECT_THROW(emptyPoly.getPoint(0.5), EmptyPolygonException);
}

// ---------------------------------------------------------------------------
// Barycentric coordinates — static tests (5.1 – 5.9)
// ---------------------------------------------------------------------------

#include <GeometryLib/2-M/dynamic/DBarycentricCoordinates.hpp>

namespace {
    // 2-D unit triangle: v0=(0,0), v1=(1,0), v2=(0,1)
    Triangle<double, 2> makeUnitTri2D() {
        return Triangle<double, 2>({0, 0}, {1, 0}, {0, 1});
    }

    // Helper: a Point that always reports exists() == false.
    template <typename T, std::size_t N>
    struct NonExistentPoint : Point<T, N> {
        using Point<T, N>::Point;
        void update() override { this->exists_ = false; }
        NonExistentPoint(std::initializer_list<T> il) : Point<T, N>(il) { this->exists_ = false; }
    };

    // Helper: a DTriangle that always reports exists() == false.
    template <typename T, std::size_t N>
    struct NonExistentDTriangle : DTriangle<T, N> {
        NonExistentDTriangle(Point<T, N>* p1, Point<T, N>* p2, Point<T, N>* p3)
            : DTriangle<T, N>(p1, p2, p3) { this->exists_ = false; }
        void update() override { this->exists_ = false; }
    };
} // anonymous namespace

// 5.1 Vertex v0 → (1, 0, 0)
TEST(BarycentricTest, Vertex0) {
    auto tri = makeUnitTri2D();
    auto bc = tri.getBarycentricCoordinates(Vector<double, 2>{0, 0});
    EXPECT_NEAR(bc[0], 1.0, 1e-9);
    EXPECT_NEAR(bc[1], 0.0, 1e-9);
    EXPECT_NEAR(bc[2], 0.0, 1e-9);
}

// 5.2 Vertex v1 → (0, 1, 0)
TEST(BarycentricTest, Vertex1) {
    auto tri = makeUnitTri2D();
    auto bc = tri.getBarycentricCoordinates(Vector<double, 2>{1, 0});
    EXPECT_NEAR(bc[0], 0.0, 1e-9);
    EXPECT_NEAR(bc[1], 1.0, 1e-9);
    EXPECT_NEAR(bc[2], 0.0, 1e-9);
}

// 5.3 Vertex v2 → (0, 0, 1)
TEST(BarycentricTest, Vertex2) {
    auto tri = makeUnitTri2D();
    auto bc = tri.getBarycentricCoordinates(Vector<double, 2>{0, 1});
    EXPECT_NEAR(bc[0], 0.0, 1e-9);
    EXPECT_NEAR(bc[1], 0.0, 1e-9);
    EXPECT_NEAR(bc[2], 1.0, 1e-9);
}

// 5.4 Edge midpoint (v0+v1)/2 → (0.5, 0.5, 0.0)
TEST(BarycentricTest, EdgeMidpoint) {
    auto tri = makeUnitTri2D();
    auto bc = tri.getBarycentricCoordinates(Vector<double, 2>{0.5, 0});
    EXPECT_NEAR(bc[0], 0.5, 1e-9);
    EXPECT_NEAR(bc[1], 0.5, 1e-9);
    EXPECT_NEAR(bc[2], 0.0, 1e-9);
}

// 5.5 Centroid (v0+v1+v2)/3 → (1/3, 1/3, 1/3)
TEST(BarycentricTest, Centroid) {
    auto tri = makeUnitTri2D();
    auto bc = tri.getBarycentricCoordinates(Vector<double, 2>{1.0/3.0, 1.0/3.0});
    EXPECT_NEAR(bc[0], 1.0/3.0, 1e-9);
    EXPECT_NEAR(bc[1], 1.0/3.0, 1e-9);
    EXPECT_NEAR(bc[2], 1.0/3.0, 1e-9);
}

// 5.6 Exterior point: at least one coord negative, sum still equals 1
TEST(BarycentricTest, ExteriorPoint) {
    auto tri = makeUnitTri2D();
    // Point (2, 0) is outside the triangle along the v1 edge extended
    auto bc = tri.getBarycentricCoordinates(Vector<double, 2>{2.0, 0.0});
    const double sum = bc[0] + bc[1] + bc[2];
    EXPECT_NEAR(sum, 1.0, 1e-9);
    // At least one coordinate should be negative (point is exterior)
    bool hasNegative = (bc[0] < 0.0) || (bc[1] < 0.0) || (bc[2] < 0.0);
    EXPECT_TRUE(hasNegative);
}

// 5.7 Point not on plane — 3D triangle with Z-offset point
TEST(BarycentricTest, PointNotOnPlane3D) {
    Triangle<double, 3> tri({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    Vector<double, 3> offPlane{0.25, 0.25, 1.0};
    EXPECT_THROW(tri.getBarycentricCoordinates(offPlane), PointNotOnThePlaneException);
}

// 5.8 Point not on plane — 4D triangle with extra-dimension offset
TEST(BarycentricTest, PointNotOnPlane4D) {
    Triangle<double, 4> tri({0, 0, 0, 0}, {1, 0, 0, 0}, {0, 1, 0, 0});
    Vector<double, 4> offPlane{0.25, 0.25, 0.0, 1.0};
    EXPECT_THROW(tri.getBarycentricCoordinates(offPlane), PointNotOnThePlaneException);
}

// 5.9 Degenerate triangle (collinear vertices) → exception
TEST(BarycentricTest, DegenerateTriangle) {
    Triangle<double, 2> tri({0, 0}, {1, 0}, {2, 0}); // all on x-axis
    EXPECT_THROW(tri.getBarycentricCoordinates(Vector<double, 2>{0.5, 0.0}), DegenerateTriangleException);
}

// ---------------------------------------------------------------------------
// Barycentric coordinates — dynamic tests (5.10 – 5.15)
// ---------------------------------------------------------------------------

// 5.10 DBarycentricCoordinates initial values match static computation
TEST(DynamicBarycentricTest, InitialValues) {
    Point<double, 2> p0({0, 0}), p1({1, 0}), p2({0, 1});
    DTriangle<double, 2> dtri(&p0, &p1, &p2);

    Point<double, 2> q({1.0/3.0, 1.0/3.0});
    DBarycentricCoordinates<double, 2> dbc(&dtri, &q);

    EXPECT_TRUE(dbc.exists());
    EXPECT_NEAR(dbc[0], 1.0/3.0, 1e-9);
    EXPECT_NEAR(dbc[1], 1.0/3.0, 1e-9);
    EXPECT_NEAR(dbc[2], 1.0/3.0, 1e-9);
}

// 5.11 Moving query point to vertex → coords update to (1, 0, 0)
TEST(DynamicBarycentricTest, MovePointToVertex) {
    Point<double, 2> p0({0, 0}), p1({1, 0}), p2({0, 1});
    DTriangle<double, 2> dtri(&p0, &p1, &p2);

    Point<double, 2> q({0.25, 0.25});
    DBarycentricCoordinates<double, 2> dbc(&dtri, &q);
    EXPECT_TRUE(dbc.exists());

    // Move q to v0
    q = Point<double, 2>({0, 0});
    dbc.update();
    EXPECT_TRUE(dbc.exists());
    EXPECT_NEAR(dbc[0], 1.0, 1e-9);
    EXPECT_NEAR(dbc[1], 0.0, 1e-9);
    EXPECT_NEAR(dbc[2], 0.0, 1e-9);
}

// 5.12 exists() is false when query Point does not exist
TEST(DynamicBarycentricTest, QueryPointNotExists) {
    Point<double, 2> p0({0, 0}), p1({1, 0}), p2({0, 1});
    DTriangle<double, 2> dtri(&p0, &p1, &p2);

    NonExistentPoint<double, 2> q({0.25, 0.25});  // always exists() == false
    DBarycentricCoordinates<double, 2> dbc(&dtri, &q);

    EXPECT_FALSE(dbc.exists());
}

// 5.13 exists() is false when DTriangle does not exist
TEST(DynamicBarycentricTest, TriangleNotExists) {
    Point<double, 2> p0({0, 0}), p1({1, 0}), p2({0, 1});
    NonExistentDTriangle<double, 2> dtri(&p0, &p1, &p2);  // always exists() == false

    Point<double, 2> q({0.25, 0.25});
    DBarycentricCoordinates<double, 2> dbc(&dtri, &q);

    EXPECT_FALSE(dbc.exists());
}

// 5.14 Moving query point off the plane → exists() becomes false (3D)
TEST(DynamicBarycentricTest, PointMovesOffPlane) {
    Point<double, 3> p0({0, 0, 0}), p1({1, 0, 0}), p2({0, 1, 0});
    DTriangle<double, 3> dtri(&p0, &p1, &p2);

    Point<double, 3> q({0.25, 0.25, 0.0});
    DBarycentricCoordinates<double, 3> dbc(&dtri, &q);
    EXPECT_TRUE(dbc.exists());

    // Move q off the plane
    q = Point<double, 3>({0.25, 0.25, 1.0});
    dbc.update();
    EXPECT_FALSE(dbc.exists());
}

// 5.15 Triangle becomes collinear → exists() becomes false
TEST(DynamicBarycentricTest, TriangleBecomesCollinear) {
    Point<double, 2> p0({0, 0}), p1({1, 0}), p2({0, 1});
    DTriangle<double, 2> dtri(&p0, &p1, &p2);

    Point<double, 2> q({0.25, 0.25});
    DBarycentricCoordinates<double, 2> dbc(&dtri, &q);
    EXPECT_TRUE(dbc.exists());

    // Make triangle degenerate (p2 moves onto the line through p0 and p1)
    p2 = Point<double, 2>({2, 0});
    dtri.update();
    dbc.update();
    EXPECT_FALSE(dbc.exists());
}
