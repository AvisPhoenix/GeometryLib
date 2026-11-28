/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/builders/Intersection.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/1-M/Ray.hpp>
#include <GeometryLib/1-M/Segment.hpp>
#include <GeometryLib/2-M/Triangle.hpp>
#include <GeometryLib/2-M/PolygonObj.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <vector>

using namespace GeometryLib;

// Helper concrete polygon for testing
template <Real T, std::size_t N>
class TestPolygon : public PolygonObj<T, N> {
public:
    explicit TestPolygon(const std::vector<Vector<T, N>>& verts) : PolygonObj<T, N>(verts) {}
    T getArea() const override { return T{0}; }
    bool isInsideFigure(const Vector<T, N>&, T = T{1e-9}) const override { return false; }
    bool containsFigure(const Vector<T, N>&, T = T{1e-9}) const override { return false; }
};

TEST(LinearPolygonTests, LineTriangleIntersection2D) {
    Triangle<double, 2> tri({0.0, 0.0}, {4.0, 0.0}, {0.0, 4.0});
    Line<double, 2> line({-1.0, 2.0}, {5.0, 2.0}); // y = 2

    auto pts = intersect(line, tri);
    ASSERT_EQ(pts.size(), 2u);
    EXPECT_NEAR(pts[0][0], 0.0, 1e-9);
    EXPECT_NEAR(pts[0][1], 2.0, 1e-9);
    EXPECT_NEAR(pts[1][0], 2.0, 1e-9);
    EXPECT_NEAR(pts[1][1], 2.0, 1e-9);

    // Commutative test
    auto ptsComm = intersect(tri, line);
    ASSERT_EQ(ptsComm.size(), 2u);
}

TEST(LinearPolygonTests, SegmentPolygonIntersection2D) {
    // Unit square: (0,0), (2,0), (2,2), (0,2)
    TestPolygon<double, 2> square({{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}});
    
    // Segment cutting through square
    Segment<double, 2> seg({-1.0, 1.0}, {3.0, 1.0});
    auto pts = intersect(seg, square);
    ASSERT_EQ(pts.size(), 2u);
    EXPECT_NEAR(pts[0][0], 0.0, 1e-9);
    EXPECT_NEAR(pts[0][1], 1.0, 1e-9);
    EXPECT_NEAR(pts[1][0], 2.0, 1e-9);
    EXPECT_NEAR(pts[1][1], 1.0, 1e-9);

    // Short segment only touching one edge
    Segment<double, 2> segShort({-1.0, 1.0}, {1.0, 1.0});
    auto ptsShort = intersect(segShort, square);
    ASSERT_EQ(ptsShort.size(), 1u);
    EXPECT_NEAR(ptsShort[0][0], 0.0, 1e-9);
    EXPECT_NEAR(ptsShort[0][1], 1.0, 1e-9);
}

TEST(LinearPolygonTests, RayPolygonIntersection2D) {
    TestPolygon<double, 2> square({{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}});

    // Ray starting inside square
    Ray<double, 2> ray({1.0, 1.0}, {3.0, 1.0});
    auto pts = intersect(ray, square);
    ASSERT_EQ(pts.size(), 1u);
    EXPECT_NEAR(pts[0][0], 2.0, 1e-9);
    EXPECT_NEAR(pts[0][1], 1.0, 1e-9);
}

TEST(LinearPolygonTests, LineThroughVertexDeduplication) {
    // Triangle: (0,0), (4,0), (2,4)
    Triangle<double, 2> tri({0.0, 0.0}, {4.0, 0.0}, {2.0, 4.0});
    // Line passing through top vertex (2,4) and (2,0)
    Line<double, 2> line({2.0, -1.0}, {2.0, 5.0});

    auto pts = intersect(line, tri);
    ASSERT_EQ(pts.size(), 2u);
    // Base intersection at (2,0) and vertex at (2,4)
    EXPECT_NEAR(pts[0][0], 2.0, 1e-9);
    EXPECT_NEAR(pts[0][1], 0.0, 1e-9);
    EXPECT_NEAR(pts[1][0], 2.0, 1e-9);
    EXPECT_NEAR(pts[1][1], 4.0, 1e-9);
}

TEST(LinearPolygonTests, CollinearOverlapEdge) {
    TestPolygon<double, 2> square({{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}});

    // Line along bottom edge y = 0
    Line<double, 2> line({-1.0, 0.0}, {3.0, 0.0});
    auto pts = intersect(line, square);
    ASSERT_GE(pts.size(), 2u);
    EXPECT_NEAR(pts[0][0], 0.0, 1e-9);
    EXPECT_NEAR(pts[0][1], 0.0, 1e-9);
    EXPECT_NEAR(pts[1][0], 2.0, 1e-9);
    EXPECT_NEAR(pts[1][1], 0.0, 1e-9);
}

TEST(LinearPolygonTests, DisjointLineThrowsNoIntersection) {
    Triangle<double, 2> tri({0.0, 0.0}, {4.0, 0.0}, {2.0, 4.0});
    Line<double, 2> line({0.0, 10.0}, {5.0, 10.0});

    EXPECT_THROW(intersect(line, tri), NoIntersectionException);
}

TEST(LinearPolygonTests, NonCoplanar3DTrianglePiercing) {
    // Triangle in z = 0 plane: (0,0,0), (4,0,0), (0,4,0)
    Triangle<double, 3> tri({0.0, 0.0, 0.0}, {4.0, 0.0, 0.0}, {0.0, 4.0, 0.0});

    // Line piercing edge at (2,0,0) from z-axis direction
    Line<double, 3> line({2.0, 0.0, -1.0}, {2.0, 0.0, 1.0});
    auto pts = intersect(line, tri);
    ASSERT_EQ(pts.size(), 1u);
    EXPECT_NEAR(pts[0][0], 2.0, 1e-9);
    EXPECT_NEAR(pts[0][1], 0.0, 1e-9);
    EXPECT_NEAR(pts[0][2], 0.0, 1e-9);

    // Line piercing interior (not boundary) should throw NoIntersectionException
    Line<double, 3> lineInterior({1.0, 1.0, -1.0}, {1.0, 1.0, 1.0});
    EXPECT_THROW(intersect(lineInterior, tri), NoIntersectionException);
}
