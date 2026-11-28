/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/2-M/Triangle.hpp>
#include <GeometryLib/2-M/plane/RegularPolygon.hpp>
#include <GeometryLib/2-M/TriangulatedPolygon.hpp>
#include <GeometryLib/2-M/FreePolygon.hpp>
#include <GeometryLib/builders/PointInFigure.hpp>

using namespace GeometryLib;

TEST(PointInFigurePolygonTests, Triangle2DContainment) {
    Triangle<double, 2> tri({0.0, 0.0}, {4.0, 0.0}, {0.0, 4.0});

    // Centroid
    Vector<double, 2> centroid{4.0 / 3.0, 4.0 / 3.0};
    EXPECT_TRUE(tri.isInsideFigure(centroid));
    EXPECT_TRUE(tri.containsFigure(centroid));
    EXPECT_TRUE(isInsideFigure(tri, centroid));
    EXPECT_TRUE(containsFigure(tri, centroid));

    // Interior point
    Vector<double, 2> insidePt{1.0, 1.0};
    EXPECT_TRUE(tri.isInsideFigure(insidePt));
    EXPECT_TRUE(tri.containsFigure(insidePt));

    // Midpoint of hypotenuse
    Vector<double, 2> edgeMid{2.0, 2.0};
    EXPECT_FALSE(tri.isInsideFigure(edgeMid));
    EXPECT_TRUE(tri.containsFigure(edgeMid));

    // Vertex
    Vector<double, 2> vertex{0.0, 0.0};
    EXPECT_FALSE(tri.isInsideFigure(vertex));
    EXPECT_TRUE(tri.containsFigure(vertex));

    // Exterior points
    Vector<double, 2> outsidePt1{3.0, 3.0};
    EXPECT_FALSE(tri.isInsideFigure(outsidePt1));
    EXPECT_FALSE(tri.containsFigure(outsidePt1));

    Vector<double, 2> outsidePt2{-1.0, 1.0};
    EXPECT_FALSE(tri.isInsideFigure(outsidePt2));
    EXPECT_FALSE(tri.containsFigure(outsidePt2));
}

TEST(PointInFigurePolygonTests, Triangle3DContainmentAndOffPlane) {
    // Triangle in z = 1 plane
    Triangle<double, 3> tri({0.0, 0.0, 1.0}, {3.0, 0.0, 1.0}, {0.0, 3.0, 1.0});

    // Coplanar interior point
    Vector<double, 3> inPlaneInside{1.0, 1.0, 1.0};
    EXPECT_TRUE(tri.isInsideFigure(inPlaneInside));
    EXPECT_TRUE(tri.containsFigure(inPlaneInside));

    // Off-plane point (directly above centroid)
    Vector<double, 3> offPlane{1.0, 1.0, 1.5};
    EXPECT_FALSE(tri.isInsideFigure(offPlane));
    EXPECT_FALSE(tri.containsFigure(offPlane));

    // Collinear / degenerate triangle check
    Triangle<double, 3> degen({0.0, 0.0, 0.0}, {1.0, 1.0, 1.0}, {2.0, 2.0, 2.0});
    Vector<double, 3> anyPt{0.5, 0.5, 0.5};
    EXPECT_THROW(degen.getBarycentricCoordinates(anyPt), DegenerateTriangleException);
    EXPECT_FALSE(degen.isInsideFigure(anyPt));
    EXPECT_FALSE(degen.containsFigure(anyPt));
}

TEST(PointInFigurePolygonTests, RegularPolygon2DContainment) {
    // Square centered at (1, 1) with side length 2
    RegularPolygon<double, 2> square({0.0, 0.0}, {2.0, 0.0}, {0.0, 2.0}, 4);

    // Center point
    Vector<double, 2> center{1.0, 1.0};
    EXPECT_TRUE(square.isInsideFigure(center));
    EXPECT_TRUE(square.containsFigure(center));

    // Point on edge
    Vector<double, 2> onEdge{1.0, 0.0};
    EXPECT_FALSE(square.isInsideFigure(onEdge));
    EXPECT_TRUE(square.containsFigure(onEdge));

    // Point outside
    Vector<double, 2> outside{3.0, 1.0};
    EXPECT_FALSE(square.isInsideFigure(outside));
    EXPECT_FALSE(square.containsFigure(outside));
}

TEST(PointInFigurePolygonTests, RegularPolygon3DContainmentAndOffPlane) {
    // Regular hexagon in z = 0 plane
    RegularPolygon<double, 3> hex({1.0, 0.0, 0.0}, {0.5, std::sqrt(3.0) / 2.0, 0.0}, {0.0, 0.0, 0.0}, 6);

    Vector<double, 3> centroid = hex.getCentroid();
    EXPECT_TRUE(hex.isInsideFigure(centroid));
    EXPECT_TRUE(hex.containsFigure(centroid));

    // Off plane
    Vector<double, 3> offPlane = centroid + Vector<double, 3>{0.0, 0.0, 0.1};
    EXPECT_FALSE(hex.isInsideFigure(offPlane));
    EXPECT_FALSE(hex.containsFigure(offPlane));
}

TEST(PointInFigurePolygonTests, TriangulatedPolygonInternalDiagonalVsOuterEdge) {
    // Convex quad (0,0) -> (2,0) -> (2,2) -> (0,2)
    // Fan triangulation produces:
    // Triangle 0: (0,0), (2,0), (2,2)
    // Triangle 1: (0,0), (2,2), (0,2)
    // The diagonal is (0,0) - (2,2)
    TriangulatedPolygon<double, 2> quad({{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}});

    // Point inside triangle 0
    Vector<double, 2> p0{1.5, 0.5};
    EXPECT_TRUE(quad.isInsideFigure(p0));
    EXPECT_TRUE(quad.containsFigure(p0));

    // Point inside triangle 1
    Vector<double, 2> p1{0.5, 1.5};
    EXPECT_TRUE(quad.isInsideFigure(p1));
    EXPECT_TRUE(quad.containsFigure(p1));

    // Point on the shared diagonal (1.0, 1.0)
    // In the polygon, this is strictly inside the figure!
    Vector<double, 2> diagPt{1.0, 1.0};
    EXPECT_TRUE(quad.isInsideFigure(diagPt));
    EXPECT_TRUE(quad.containsFigure(diagPt));

    // Point on outer edge (1.0, 0.0)
    Vector<double, 2> outerEdgePt{1.0, 0.0};
    EXPECT_FALSE(quad.isInsideFigure(outerEdgePt));
    EXPECT_TRUE(quad.containsFigure(outerEdgePt));

    // Point outside
    Vector<double, 2> outsidePt{3.0, 3.0};
    EXPECT_FALSE(quad.isInsideFigure(outsidePt));
    EXPECT_FALSE(quad.containsFigure(outsidePt));
}

TEST(PointInFigurePolygonTests, TriangulatedPolygonNonConvexAndEmpty) {
    // Empty triangulation
    TriangulatedPolygon<double, 2> empty;
    EXPECT_FALSE(empty.isInsideFigure(Vector<double, 2>{0.0, 0.0}));
    EXPECT_FALSE(empty.containsFigure(Vector<double, 2>{0.0, 0.0}));

    // Non-convex L-shape polygon with custom triangulation
    // Vertices:
    // 0: (0,0), 1: (2,0), 2: (2,1), 3: (1,1), 4: (1,2), 5: (0,2)
    TriangulatedPolygon<double, 2> lShape({{0.0, 0.0}, {2.0, 0.0}, {2.0, 1.0}, {1.0, 1.0}, {1.0, 2.0}, {0.0, 2.0}});
    // Triangulate into 4 triangles:
    // T0: (0, 1, 3) -> (0,0)-(2,0)-(1,1)
    // T1: (1, 2, 3) -> (2,0)-(2,1)-(1,1)
    // T2: (0, 3, 5) -> (0,0)-(1,1)-(0,2)
    // T3: (3, 4, 5) -> (1,1)-(1,2)-(0,2)
    lShape.setTriangulationIndices({
        {0, 1, 3},
        {1, 2, 3},
        {0, 3, 5},
        {3, 4, 5}
    });

    // Point in body: (0.5, 0.5) inside
    EXPECT_TRUE(lShape.isInsideFigure(Vector<double, 2>{0.5, 0.5}));
    // Point in body: (0.5, 1.5) inside
    EXPECT_TRUE(lShape.isInsideFigure(Vector<double, 2>{0.5, 1.5}));
    // Point in notch: (1.5, 1.5) outside
    EXPECT_FALSE(lShape.isInsideFigure(Vector<double, 2>{1.5, 1.5}));
    EXPECT_FALSE(lShape.containsFigure(Vector<double, 2>{1.5, 1.5}));
}

TEST(PointInFigurePolygonTests, FreePolygon2DAnd3D) {
    // 2D Non-convex L-shape
    FreePolygon<double, 2> lPoly({{0.0, 0.0}, {2.0, 0.0}, {2.0, 1.0}, {1.0, 1.0}, {1.0, 2.0}, {0.0, 2.0}});

    // Point inside
    EXPECT_TRUE(lPoly.isInsideFigure(Vector<double, 2>{0.5, 0.5}));
    EXPECT_TRUE(lPoly.containsFigure(Vector<double, 2>{0.5, 0.5}));

    // Point in notch (outside)
    EXPECT_FALSE(lPoly.isInsideFigure(Vector<double, 2>{1.5, 1.5}));
    EXPECT_FALSE(lPoly.containsFigure(Vector<double, 2>{1.5, 1.5}));

    // Point on edge
    EXPECT_FALSE(lPoly.isInsideFigure(Vector<double, 2>{1.0, 0.0}));
    EXPECT_TRUE(lPoly.containsFigure(Vector<double, 2>{1.0, 0.0}));

    // Fewer than 3 vertices
    FreePolygon<double, 2> degeneratePoly({{0.0, 0.0}, {1.0, 1.0}});
    EXPECT_FALSE(degeneratePoly.isInsideFigure(Vector<double, 2>{0.5, 0.5}));
    EXPECT_FALSE(degeneratePoly.containsFigure(Vector<double, 2>{0.5, 0.5}));

    // 3D FreePolygon: unconditionally unsupported (returns false)
    FreePolygon<double, 3> poly3D({{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 2.0, 0.0}, {0.0, 2.0, 0.0}});
    EXPECT_FALSE(poly3D.isInsideFigure(Vector<double, 3>{1.0, 1.0, 0.0}));
    EXPECT_FALSE(poly3D.containsFigure(Vector<double, 3>{1.0, 1.0, 0.0}));
}
