#include <gtest/gtest.h>
#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/2-M/Circle.hpp>
#include <GeometryLib/builders/Intersection.hpp>
#include <GeometryLib/Exceptions.hpp>

using namespace GeometryLib;

TEST(ConicConicTests, EllipseEllipseIntersection) {
    Vector<double, 2> f1{-3.0, 0.0};
    Vector<double, 2> f2{3.0, 0.0};
    Vector<double, 2> e1{1.0, 0.0};
    Vector<double, 2> e2{0.0, 1.0};
    // E1: x^2/25 + y^2/16 = 1
    Ellipse<double, 2> el1(f1, f2, 10.0, e1, e2);

    // E2: rotated/vertical ellipse x^2/16 + y^2/25 = 1
    Vector<double, 2> f3{0.0, -3.0};
    Vector<double, 2> f4{0.0, 3.0};
    Ellipse<double, 2> el2(f3, f4, 10.0, e2, e1);

    auto pts = intersect(el1, el2);
    ASSERT_EQ(pts.size(), 4u);
    for (const auto& p : pts) {
        EXPECT_TRUE(el1.isOnPerimeter(p, 1e-4));
        EXPECT_TRUE(el2.isOnPerimeter(p, 1e-4));
    }
}

TEST(ConicConicTests, EllipseParabolaIntersection) {
    // E: x^2/25 + y^2/16 = 1
    Vector<double, 2> f1{-3.0, 0.0};
    Vector<double, 2> f2{3.0, 0.0};
    Vector<double, 2> e1{1.0, 0.0};
    Vector<double, 2> e2{0.0, 1.0};
    Ellipse<double, 2> el(f1, f2, 10.0, e1, e2);

    // Parabola y^2 = 4x -> vertex (0,0), focus (1,0)
    Vector<double, 2> focus{1.0, 0.0};
    Line<double, 2> dir(Vector<double, 2>{-1.0, 0.0}, Vector<double, 2>{-1.0, 1.0});
    Parabola<double, 2> par(focus, dir);

    auto pts = intersect(el, par);
    ASSERT_FALSE(pts.empty());
    for (const auto& p : pts) {
        EXPECT_TRUE(el.isOnPerimeter(p, 1e-4));
        EXPECT_TRUE(par.isOnParabola(p, 1e-4));
    }
}

TEST(ConicConicTests, IdenticalThrowsAreSameObject) {
    Vector<double, 2> f1{-3.0, 0.0};
    Vector<double, 2> f2{3.0, 0.0};
    Vector<double, 2> e1{1.0, 0.0};
    Vector<double, 2> e2{0.0, 1.0};
    Ellipse<double, 2> el1(f1, f2, 10.0, e1, e2);
    Ellipse<double, 2> el2(f1, f2, 10.0, e1, e2);

    EXPECT_THROW(intersect(el1, el2), AreSameObject);
}
