/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/builders/Point.hpp>
#include <GeometryLib/builders/Linear.hpp>
#include <GeometryLib/2-M/Circle.hpp>
#include <GeometryLib/dynamic/DCentralReflectionPoint.hpp>
#include <GeometryLib/dynamic/DCircleReflectionPoint.hpp>
#include <GeometryLib/2-M/dynamic/DCircle.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/Exceptions.hpp>

using namespace GeometryLib;

// ============================================================
// Static Tests — Line Reflection (regression for existing API)
// ============================================================

TEST(ReflectionTest, LineReflection_HorizontalLine) {
    // Horizontal line y = 2 from (0,2) to (10,2)
    Vector<double, 2> start = {0.0, 2.0};
    Vector<double, 2> end   = {10.0, 2.0};
    Line<double, 2> l(start, end);

    Vector<double, 2> A      = {5.0, 5.0};
    Vector<double, 2> result = pointReflection(l, A);

    EXPECT_NEAR(result[0], 5.0, 1e-9);
    EXPECT_NEAR(result[1], -1.0, 1e-9);
}

TEST(ReflectionTest, LineReflection_VerticalLine) {
    // Vertical line x = 3
    Vector<double, 2> start = {3.0, 0.0};
    Vector<double, 2> end   = {3.0, 10.0};
    Line<double, 2> l(start, end);

    Vector<double, 2> A      = {5.0, 4.0};
    Vector<double, 2> result = pointReflection(l, A);

    EXPECT_NEAR(result[0], 1.0, 1e-9);
    EXPECT_NEAR(result[1], 4.0, 1e-9);
}

TEST(ReflectionTest, LineReflection_DiagonalLine) {
    // 45° line y = x through origin
    Vector<double, 2> start = {0.0, 0.0};
    Vector<double, 2> end   = {1.0, 1.0};
    Line<double, 2> l(start, end);

    Vector<double, 2> A      = {3.0, 0.0};
    Vector<double, 2> result = pointReflection(l, A);

    // Reflect (3,0) across y=x → (0,3)
    EXPECT_NEAR(result[0], 0.0, 1e-9);
    EXPECT_NEAR(result[1], 3.0, 1e-9);
}

// ============================================================
// Static Tests — Central Reflection
// ============================================================

TEST(ReflectionTest, CentralReflection_OriginCenter) {
    Vector<double, 2> A = {3.0, 4.0};
    Vector<double, 2> C = {0.0, 0.0};
    auto result = reflect(A, C);
    EXPECT_NEAR(result[0], -3.0, 1e-9);
    EXPECT_NEAR(result[1], -4.0, 1e-9);
}

TEST(ReflectionTest, CentralReflection_ArbitraryCenter) {
    Vector<double, 2> A = {1.0, 2.0};
    Vector<double, 2> C = {5.0, 5.0};
    auto result = reflect(A, C);
    EXPECT_NEAR(result[0], 9.0, 1e-9);
    EXPECT_NEAR(result[1], 8.0, 1e-9);
}

TEST(ReflectionTest, CentralReflection_CoincidentPoint) {
    Vector<double, 2> A = {3.0, 7.0};
    auto result = reflect(A, A);   // A == C → result == A
    EXPECT_NEAR(result[0], 3.0, 1e-9);
    EXPECT_NEAR(result[1], 7.0, 1e-9);
}

TEST(ReflectionTest, CentralReflection_4D) {
    Vector<double, 4> A = {1.0, 2.0, 3.0, 4.0};
    Vector<double, 4> C = {0.0, 0.0, 0.0, 0.0};
    auto result = reflect(A, C);
    EXPECT_NEAR(result[0], -1.0, 1e-9);
    EXPECT_NEAR(result[1], -2.0, 1e-9);
    EXPECT_NEAR(result[2], -3.0, 1e-9);
    EXPECT_NEAR(result[3], -4.0, 1e-9);
}

// ============================================================
// Static Tests — Circle Reflection (Inversion)
// ============================================================

// Helper: build a 2D unit circle centered at origin in the XY-plane
static Circle<double, 2> makeUnitCircle2D() {
    Vector<double, 2> center = {0.0, 0.0};
    Vector<double, 2> e1     = {1.0, 0.0};
    Vector<double, 2> e2     = {0.0, 1.0};
    return Circle<double, 2>(center, 1.0, e1, e2);
}

static Circle<double, 2> makeCircle2D(double cx, double cy, double r) {
    Vector<double, 2> center = {cx, cy};
    Vector<double, 2> e1     = {1.0, 0.0};
    Vector<double, 2> e2     = {0.0, 1.0};
    return Circle<double, 2>(center, r, e1, e2);
}

TEST(ReflectionTest, CircleInversion_BoundaryInvariance) {
    // A point on the boundary should map to itself.
    auto circle = makeUnitCircle2D();
    Vector<double, 2> A = {1.0, 0.0};  // on the unit circle
    auto result = reflect(A, circle);
    EXPECT_NEAR(result[0], 1.0, 1e-9);
    EXPECT_NEAR(result[1], 0.0, 1e-9);
}

TEST(ReflectionTest, CircleInversion_InteriorToExterior) {
    // Point at (r/2, 0) inside circle of radius r → inverted to (2r, 0)
    double r = 3.0;
    auto circle = makeCircle2D(0.0, 0.0, r);
    Vector<double, 2> A = {r / 2.0, 0.0};
    auto result = reflect(A, circle);
    EXPECT_NEAR(result[0], 2.0 * r, 1e-9);
    EXPECT_NEAR(result[1], 0.0,    1e-9);
}

TEST(ReflectionTest, CircleInversion_ExteriorToInterior) {
    // Point at (2r, 0) outside circle of radius r → inverted to (r/2, 0)
    double r = 3.0;
    auto circle = makeCircle2D(0.0, 0.0, r);
    Vector<double, 2> A = {2.0 * r, 0.0};
    auto result = reflect(A, circle);
    EXPECT_NEAR(result[0], r / 2.0, 1e-9);
    EXPECT_NEAR(result[1], 0.0,     1e-9);
}

TEST(ReflectionTest, CircleInversion_CenterThrows) {
    auto circle = makeUnitCircle2D();
    Vector<double, 2> O = {0.0, 0.0};  // = circle center
    EXPECT_THROW(reflect(O, circle), std::invalid_argument);
}

TEST(ReflectionTest, CircleInversion_OffPlaneThrows_3D) {
    // Circle in the XY-plane (z = 0); point off plane → throw
    Vector<double, 3> center = {0.0, 0.0, 0.0};
    Vector<double, 3> e1     = {1.0, 0.0, 0.0};
    Vector<double, 3> e2     = {0.0, 1.0, 0.0};
    Circle<double, 3> circle(center, 1.0, e1, e2);

    Vector<double, 3> A = {1.0, 0.0, 1.0};  // z ≠ 0 → off-plane
    EXPECT_THROW(reflect(A, circle), PointNotOnThePlaneException);
}

TEST(ReflectionTest, CircleInversion_3DOnPlane) {
    // Circle in XY-plane (z=0). Point at (2, 0, 0) on the plane,
    // unit circle → should map to (0.5, 0, 0).
    Vector<double, 3> center = {0.0, 0.0, 0.0};
    Vector<double, 3> e1     = {1.0, 0.0, 0.0};
    Vector<double, 3> e2     = {0.0, 1.0, 0.0};
    Circle<double, 3> circle(center, 1.0, e1, e2);

    Vector<double, 3> A = {2.0, 0.0, 0.0};
    auto result = reflect(A, circle);
    EXPECT_NEAR(result[0], 0.5, 1e-9);
    EXPECT_NEAR(result[1], 0.0, 1e-9);
    EXPECT_NEAR(result[2], 0.0, 1e-9);

    // Verify the inversion property: ‖O-A‖ * ‖O-A'‖ = R²
    double dist_A  = (A - center).norm2();
    double dist_Ap = (result - center).norm2();
    EXPECT_NEAR(dist_A * dist_Ap, 1.0, 1e-9);  // R = 1
}

// ============================================================
// Dynamic Tests — DCentralReflectionPoint
// ============================================================

// Helper proxy to control exists_ for testing
struct DynamicProxy : public DynamicObj {
    void setExists(bool e) { exists_ = e; }
    void update() override {}
};

TEST(DCentralReflectionPointTest, InitialPosition) {
    Point<double, 2> A({1.0, 0.0});
    Point<double, 2> C({0.0, 0.0});
    DCentralReflectionPoint<double, 2> rp(&A, &C);

    EXPECT_TRUE(rp.exists());
    EXPECT_NEAR(rp[0], -1.0, 1e-9);
    EXPECT_NEAR(rp[1],  0.0, 1e-9);
}

TEST(DCentralReflectionPointTest, UpdateOnAMove) {
    Point<double, 2> A({1.0, 0.0});
    Point<double, 2> C({0.0, 0.0});
    DCentralReflectionPoint<double, 2> rp(&A, &C);

    A[0] = 3.0;
    rp.update();

    EXPECT_NEAR(rp[0], -3.0, 1e-9);
    EXPECT_NEAR(rp[1],  0.0, 1e-9);
}

TEST(DCentralReflectionPointTest, UpdateOnCMove) {
    Point<double, 2> A({1.0, 0.0});
    Point<double, 2> C({0.0, 0.0});
    DCentralReflectionPoint<double, 2> rp(&A, &C);

    C[0] = 2.0;
    rp.update();

    // A' = 2*(2,0) - (1,0) = (3,0)
    EXPECT_NEAR(rp[0], 3.0, 1e-9);
    EXPECT_NEAR(rp[1], 0.0, 1e-9);
}

TEST(DCentralReflectionPointTest, ExistsFalseWhenANotExists) {
    Point<double, 2> A({1.0, 0.0});
    Point<double, 2> C({0.0, 0.0});
    DCentralReflectionPoint<double, 2> rp(&A, &C);

    static_cast<DynamicProxy*>(static_cast<DynamicObj*>(&A))->setExists(false);
    rp.update();
    EXPECT_FALSE(rp.exists());
}

TEST(DCentralReflectionPointTest, ExistsFalseWhenCNotExists) {
    Point<double, 2> A({1.0, 0.0});
    Point<double, 2> C({0.0, 0.0});
    DCentralReflectionPoint<double, 2> rp(&A, &C);

    static_cast<DynamicProxy*>(static_cast<DynamicObj*>(&C))->setExists(false);
    rp.update();
    EXPECT_FALSE(rp.exists());
}

// ============================================================
// Dynamic Tests — DCircleReflectionPoint
// ============================================================

TEST(DCircleReflectionPointTest, BoundaryPoint) {
    // Point on circle boundary: inverted position equals the point itself.
    Point<double, 2> p1({1.0, 0.0});
    Point<double, 2> p2({0.0, 1.0});
    Point<double, 2> p3({-1.0, 0.0});
    DCircle<double, 2> circle(&p1, &p2, &p3);  // unit circle at origin

    Point<double, 2> A({1.0, 0.0});
    DCircleReflectionPoint<double, 2> rp(&A, &circle);

    EXPECT_TRUE(rp.exists());
    EXPECT_NEAR(rp[0], 1.0, 1e-6);
    EXPECT_NEAR(rp[1], 0.0, 1e-6);
}

TEST(DCircleReflectionPointTest, InteriorMapsToExterior) {
    // Point at (0.5, 0) inside unit circle → inverted to (2, 0).
    Point<double, 2> p1({1.0, 0.0});
    Point<double, 2> p2({0.0, 1.0});
    Point<double, 2> p3({-1.0, 0.0});
    DCircle<double, 2> circle(&p1, &p2, &p3);

    Point<double, 2> A({0.5, 0.0});
    DCircleReflectionPoint<double, 2> rp(&A, &circle);

    EXPECT_TRUE(rp.exists());
    EXPECT_NEAR(rp[0], 2.0, 1e-6);
    EXPECT_NEAR(rp[1], 0.0, 1e-6);

    // Move A outside
    A[0] = 2.0;
    rp.update();
    EXPECT_TRUE(rp.exists());
    EXPECT_NEAR(rp[0], 0.5, 1e-6);
    EXPECT_NEAR(rp[1], 0.0, 1e-6);
}

TEST(DCircleReflectionPointTest, AtCenterBecomesNonExistent) {
    Point<double, 2> p1({1.0, 0.0});
    Point<double, 2> p2({0.0, 1.0});
    Point<double, 2> p3({-1.0, 0.0});
    DCircle<double, 2> circle(&p1, &p2, &p3);

    Point<double, 2> A({0.5, 0.0});
    DCircleReflectionPoint<double, 2> rp(&A, &circle);

    EXPECT_TRUE(rp.exists());

    // Move A to circle center (0, 0)
    A[0] = 0.0;
    rp.update();
    EXPECT_FALSE(rp.exists());
}

TEST(DCircleReflectionPointTest, OffPlaneBecomesNonExistent) {
    // 3D circle in the XY-plane (z=0)
    Point<double, 3> p1({1.0, 0.0, 0.0});
    Point<double, 3> p2({0.0, 1.0, 0.0});
    Point<double, 3> p3({-1.0, 0.0, 0.0});
    DCircle<double, 3> circle(&p1, &p2, &p3);

    // A is in the plane initially
    Point<double, 3> A({2.0, 0.0, 0.0});
    DCircleReflectionPoint<double, 3> rp(&A, &circle);
    EXPECT_TRUE(rp.exists());

    // Move A off-plane
    A[2] = 1.0;
    rp.update();
    EXPECT_FALSE(rp.exists());
}

TEST(DCircleReflectionPointTest, ExistsFalseWhenANotExists) {
    Point<double, 2> p1({1.0, 0.0});
    Point<double, 2> p2({0.0, 1.0});
    Point<double, 2> p3({-1.0, 0.0});
    DCircle<double, 2> circle(&p1, &p2, &p3);

    Point<double, 2> A({0.5, 0.0});
    DCircleReflectionPoint<double, 2> rp(&A, &circle);

    static_cast<DynamicProxy*>(static_cast<DynamicObj*>(&A))->setExists(false);
    rp.update();
    EXPECT_FALSE(rp.exists());
}

TEST(DCircleReflectionPointTest, ExistsFalseWhenCircleNotExists) {
    Point<double, 2> p1({1.0, 0.0});
    Point<double, 2> p2({0.0, 1.0});
    Point<double, 2> p3({-1.0, 0.0});
    DCircle<double, 2> circle(&p1, &p2, &p3);

    Point<double, 2> A({0.5, 0.0});
    DCircleReflectionPoint<double, 2> rp(&A, &circle);

    static_cast<DynamicProxy*>(static_cast<DynamicObj*>(&circle))->setExists(false);
    rp.update();
    EXPECT_FALSE(rp.exists());
}
