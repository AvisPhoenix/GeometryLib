#include <gtest/gtest.h>
#include <GeometryLib/2-M/Triangle.hpp>
#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/builders/Intersection.hpp>
#include <GeometryLib/Exceptions.hpp>

using namespace GeometryLib;

TEST(PolygonConicTests, TriangleEllipseIntersection) {
    Vector<double, 2> f1{-3.0, 0.0};
    Vector<double, 2> f2{3.0, 0.0};
    Vector<double, 2> e1{1.0, 0.0};
    Vector<double, 2> e2{0.0, 1.0};
    // Ellipse: a=5, b=4. x^2/25 + y^2/16 = 1
    Ellipse<double, 2> el(f1, f2, 10.0, e1, e2);

    // Triangle spanning across the ellipse: (-10, 0), (10, 0), (0, 10)
    Triangle<double, 2> tri(Vector<double, 2>{-10.0, 0.0}, Vector<double, 2>{10.0, 0.0}, Vector<double, 2>{0.0, 10.0});
    auto pts = intersect(tri, el);
    // Base segment (-10,0)->(10,0) intersects at (-5,0) and (5,0).
    // Other two edges intersect at positive y points. Total >= 2.
    ASSERT_GE(pts.size(), 2u);
    for (const auto& p : pts) {
        EXPECT_TRUE(el.isOnPerimeter(p, 1e-4));
    }
}
