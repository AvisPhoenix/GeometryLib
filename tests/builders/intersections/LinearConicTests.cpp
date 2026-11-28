#include <gtest/gtest.h>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/1-M/Ray.hpp>
#include <GeometryLib/1-M/Segment.hpp>
#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/2-M/2D/Conic2D.hpp>
#include <GeometryLib/builders/Intersection.hpp>
#include <GeometryLib/Exceptions.hpp>

using namespace GeometryLib;

TEST(LinearConicTests, LineEllipseIntersection2D) {
    Vector<double, 2> f1{-3.0, 0.0};
    Vector<double, 2> f2{3.0, 0.0};
    Vector<double, 2> e1{1.0, 0.0};
    Vector<double, 2> e2{0.0, 1.0};
    // 2a = 10 -> a = 5, c = 3 -> b = 4. x^2/25 + y^2/16 = 1
    Ellipse<double, 2> el(f1, f2, 10.0, e1, e2);

    // Horizontal line y = 0
    Line<double, 2> l1(Vector<double, 2>{-10.0, 0.0}, Vector<double, 2>{10.0, 0.0});
    auto pts1 = intersect(l1, el);
    ASSERT_EQ(pts1.size(), 2u);
    EXPECT_NEAR(std::abs(pts1[0][0]), 5.0, 1e-5);
    EXPECT_NEAR(std::abs(pts1[1][0]), 5.0, 1e-5);

    // Tangent line y = 4
    Line<double, 2> l2(Vector<double, 2>{-10.0, 4.0}, Vector<double, 2>{10.0, 4.0});
    auto pts2 = intersect(l2, el);
    ASSERT_EQ(pts2.size(), 1u);
    EXPECT_NEAR(pts2[0][0], 0.0, 1e-5);
    EXPECT_NEAR(pts2[0][1], 4.0, 1e-5);

    // Secant line outside y = 5
    Line<double, 2> l3(Vector<double, 2>{-10.0, 5.0}, Vector<double, 2>{10.0, 5.0});
    EXPECT_THROW(intersect(l3, el), NoIntersectionException);
}

TEST(LinearConicTests, SegmentEllipseIntersectionClips) {
    Vector<double, 2> f1{-3.0, 0.0};
    Vector<double, 2> f2{3.0, 0.0};
    Vector<double, 2> e1{1.0, 0.0};
    Vector<double, 2> e2{0.0, 1.0};
    Ellipse<double, 2> el(f1, f2, 10.0, e1, e2);

    // Segment from (0,0) to (10,0): should intersect at (5,0) only
    Segment<double, 2> seg(Vector<double, 2>{0.0, 0.0}, Vector<double, 2>{10.0, 0.0});
    auto pts = intersect(seg, el);
    ASSERT_EQ(pts.size(), 1u);
    EXPECT_NEAR(pts[0][0], 5.0, 1e-5);
}

TEST(LinearConicTests, LineHyperbolaIntersection) {
    Vector<double, 2> f1{-5.0, 0.0};
    Vector<double, 2> f2{5.0, 0.0};
    Vector<double, 2> e1{1.0, 0.0};
    Vector<double, 2> e2{0.0, 1.0};
    // 2a = 6 -> a = 3, c = 5 -> b = 4. x^2/9 - y^2/16 = 1
    Hyperbola<double, 2> hyp(f1, f2, 6.0, e1, e2);

    Line<double, 2> l(Vector<double, 2>{-10.0, 0.0}, Vector<double, 2>{10.0, 0.0});
    auto pts = intersect(l, hyp);
    ASSERT_EQ(pts.size(), 2u);
    EXPECT_NEAR(std::abs(pts[0][0]), 3.0, 1e-5);
    EXPECT_NEAR(std::abs(pts[1][0]), 3.0, 1e-5);
}

TEST(LinearConicTests, LineParabolaIntersection) {
    // Parabola vertex (0,0), focus (1,0), directrix x = -1 -> y^2 = 4x
    Vector<double, 2> focus{1.0, 0.0};
    Line<double, 2> dir(Vector<double, 2>{-1.0, 0.0}, Vector<double, 2>{-1.0, 1.0});
    Parabola<double, 2> par(focus, dir);

    Line<double, 2> l(Vector<double, 2>{1.0, -10.0}, Vector<double, 2>{1.0, 10.0});
    auto pts = intersect(l, par);
    ASSERT_EQ(pts.size(), 2u);
    EXPECT_NEAR(pts[0][0], 1.0, 1e-5);
    EXPECT_NEAR(std::abs(pts[0][1]), 2.0, 1e-5);
    EXPECT_NEAR(std::abs(pts[1][1]), 2.0, 1e-5);
}
