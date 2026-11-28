#include <gtest/gtest.h>
#include <GeometryLib/2-M/2D/Circle2D.hpp>
#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/builders/Intersection.hpp>
#include <GeometryLib/Exceptions.hpp>

using namespace GeometryLib;

TEST(CircleConicTests, CircleEllipseIntersection) {
    Vector<double, 2> f1{-3.0, 0.0};
    Vector<double, 2> f2{3.0, 0.0};
    Vector<double, 2> e1{1.0, 0.0};
    Vector<double, 2> e2{0.0, 1.0};
    // Ellipse: x^2/25 + y^2/16 = 1 (a=5, b=4)
    Ellipse<double, 2> el(f1, f2, 10.0, e1, e2);

    // Circle radius 4.5 at origin -> crosses ellipse at 4 points
    Circle2D<double> c(Vector<double, 2>{0.0, 0.0}, 4.5);
    auto pts = intersect(c, el);
    ASSERT_EQ(pts.size(), 4u);
    for (const auto& p : pts) {
        EXPECT_NEAR((p - c.getCenter()).norm2(), c.getRadius(), 1e-4);
        EXPECT_TRUE(el.isOnPerimeter(p, 1e-4));
    }
}

TEST(CircleConicTests, CircleParabolaIntersection) {
    // Parabola y^2 = 4x
    Vector<double, 2> focus{1.0, 0.0};
    Line<double, 2> dir(Vector<double, 2>{-1.0, 0.0}, Vector<double, 2>{-1.0, 1.0});
    Parabola<double, 2> par(focus, dir);

    Circle2D<double> c(Vector<double, 2>{0.0, 0.0}, 2.0);
    auto pts = intersect(c, par);
    ASSERT_FALSE(pts.empty());
    for (const auto& p : pts) {
        EXPECT_NEAR((p - c.getCenter()).norm2(), c.getRadius(), 1e-4);
        EXPECT_TRUE(par.isOnParabola(p, 1e-4));
    }
}
