/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/2-M/2D/Parabola2D.hpp>
#include <GeometryLib/2-M/dynamic/DParabola.hpp>
#include <GeometryLib/2-M/dynamic/DParabola2D.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/1-M/dynamic/DLinearObj.hpp>
#include <cmath>

using namespace GeometryLib;

// ─── Helper: Point subclass that can be externally invalidated ────────────────
template <typename T, std::size_t N>
struct TestPoint : public Point<T, N> {
    using Point<T, N>::Point;
    void kill() { this->exists_ = false; }
    void revive() { this->exists_ = true; }
};

// ─── Helper: DLine subclass that can be externally invalidated ────────────────
template <typename T, std::size_t N>
struct TestDLine : public DLine<T, N> {
    TestDLine(Point<T, N>* s, Point<T, N>* e) : LinearObj<T, N>(*s, *e), Line<T, N>(*s, *e), DLinearObj<T, N>(s, e), DLine<T, N>(s, e) {}
    void kill() { this->exists_ = false; }
    void revive() { this->exists_ = true; }
};

// ─── Helper: build a horizontal Line at given y ──────────────────────────────
static Line<double, 2> makeHorizontalLine(double y) {
    Vector<double, 2> A{0.0, y};
    Vector<double, 2> B{1.0, y};
    return Line<double, 2>(A, B);
}

// ─── 6.1  Properties ──────────────────────────────────────────────────────────
TEST(ParabolaTest, Properties) {
    // Focus (0,1), directrix y=-1  →  vertex=(0,0), p=2, e1=(0,1), e2=(1,0)
    Vector<double, 2> focus{0.0, 1.0};
    Parabola2D<double> par(focus, makeHorizontalLine(-1.0));

    EXPECT_NEAR(par.getVertex()[0],         0.0, 1e-9);
    EXPECT_NEAR(par.getVertex()[1],         0.0, 1e-9);
    EXPECT_NEAR(par.getFocalParameter(),    2.0, 1e-9);
    EXPECT_NEAR(par.getE1()[0],             0.0, 1e-9);
    EXPECT_NEAR(par.getE1()[1],             1.0, 1e-9);
    EXPECT_NEAR(std::abs(par.getE2()[0]),   1.0, 1e-9);
    EXPECT_NEAR(par.getE2()[1],             0.0, 1e-9);
}

// ─── 6.2  getPoint(t) parametric ─────────────────────────────────────────────
TEST(ParabolaTest, GetPointParametric) {
    // getPoint(2): t=2, t²/2p = 4/4 = 1 along e1=(0,1), 2 along e2=(±1,0) → (±2, 1)
    Vector<double, 2> focus{0.0, 1.0};
    Parabola2D<double> par(focus, makeHorizontalLine(-1.0));

    Vector<double, 2> P = par.getPoint(2.0);
    // x-component magnitude = 2, y-component = 1
    EXPECT_NEAR(std::abs(P[0]), 2.0, 1e-9);
    EXPECT_NEAR(P[1], 1.0, 1e-9);

    // d(P, F) == d(P, L) == 2
    double dF = (P - focus).norm2();
    double dL = std::abs(P[1] - (-1.0)); // horizontal directrix
    EXPECT_NEAR(dF, 2.0, 1e-9);
    EXPECT_NEAR(dL, 2.0, 1e-9);
}

// ─── 6.3  isOnParabola for generated points ───────────────────────────────────
TEST(ParabolaTest, IsOnParabolaForGeneratedPoints) {
    Vector<double, 2> focus{0.0, 1.0};
    Parabola2D<double> par(focus, makeHorizontalLine(-1.0));

    for (double t : {-3.0, -1.0, 0.0, 1.5, 4.0}) {
        EXPECT_TRUE(par.isOnParabola(par.getPoint(t))) << "t=" << t;
    }
}

// ─── 6.4  Focus is inside ─────────────────────────────────────────────────────
TEST(ParabolaTest, FocusIsInside) {
    Vector<double, 2> focus{0.0, 1.0};
    Parabola2D<double> par(focus, makeHorizontalLine(-1.0));
    EXPECT_TRUE(par.isInside(focus));
}

// ─── 6.5  Point on directrix is outside ──────────────────────────────────────
TEST(ParabolaTest, PointOnDirectrixIsOutside) {
    Vector<double, 2> focus{0.0, 1.0};
    Parabola2D<double> par(focus, makeHorizontalLine(-1.0));
    Vector<double, 2> onDir{3.0, -1.0}; // y = -1
    EXPECT_FALSE(par.isInside(onDir));
}

// ─── 6.6  Degeneracy: focus on directrix ─────────────────────────────────────
TEST(ParabolaTest, DegeneracyException) {
    Vector<double, 2> focus{0.0, -1.0}; // lies ON y=-1
    EXPECT_THROW(Parabola2D<double>(focus, makeHorizontalLine(-1.0)), std::invalid_argument);
}

// ─── 6.7  N-dimensional 3D parabola ──────────────────────────────────────────
TEST(ParabolaTest, NDimensional3D) {
    Vector<double, 3> focusF{0.0, 1.0, 0.0};
    Vector<double, 3> A{0.0, -1.0, 0.0};
    Vector<double, 3> B{1.0, -1.0, 0.0};
    Line<double, 3> dir3(A, B);
    Parabola<double, 3> par3(focusF, dir3);

    for (double t : {-2.0, 0.0, 2.0, 3.5}) {
        Vector<double, 3> P = par3.getPoint(t);
        EXPECT_TRUE(par3.isOnParabola(P)) << "t=" << t;
        double dF = (P - focusF).norm2();
        double dL = (P - dir3.getProjection(P)).norm2();
        EXPECT_NEAR(dF, dL, 1e-9) << "t=" << t;
    }
}

// ─── 6.8  DParabola2D — initial values match static ──────────────────────────
TEST(ParabolaTest, DynamicInitialValues) {
    Point<double, 2>  f({0.0, 1.0});
    Point<double, 2>  dA({0.0, -1.0});
    Point<double, 2>  dB({1.0, -1.0});
    DLine<double, 2>  dLine(&dA, &dB);

    DParabola2D<double> dp(&f, &dLine);
    EXPECT_TRUE(dp.exists());
    EXPECT_NEAR(dp.getVertex()[0],      0.0, 1e-9);
    EXPECT_NEAR(dp.getVertex()[1],      0.0, 1e-9);
    EXPECT_NEAR(dp.getFocalParameter(), 2.0, 1e-9);
}

// ─── 6.9  Move focus → vertex and p update ───────────────────────────────────
TEST(ParabolaTest, DynamicMoveFocus) {
    Point<double, 2> f({0.0, 1.0});
    Point<double, 2> dA({0.0, -1.0});
    Point<double, 2> dB({1.0, -1.0});
    DLine<double, 2> dLine(&dA, &dB);
    DParabola2D<double> dp(&f, &dLine);

    // Move focus to (0, 3): Vp=(0,-1), p=4, vertex=(0,1)
    f[0] = 0.0; f[1] = 3.0;
    dp.update();
    EXPECT_TRUE(dp.exists());
    EXPECT_NEAR(dp.getFocalParameter(), 4.0, 1e-9);
    EXPECT_NEAR(dp.getVertex()[1],      1.0, 1e-9);
}

// ─── 6.10  Move directrix → vertex and e2 update ─────────────────────────────
TEST(ParabolaTest, DynamicMoveDirectrix) {
    Point<double, 2> f({0.0, 1.0});
    Point<double, 2> dA({0.0, -1.0});
    Point<double, 2> dB({1.0, -1.0});
    DLine<double, 2> dLine(&dA, &dB);
    DParabola2D<double> dp(&f, &dLine);

    // Move directrix to y=-3: p = 1-(-3) = 4, vertex=(0,-1)
    dA[0] = 0.0; dA[1] = -3.0;
    dB[0] = 1.0; dB[1] = -3.0;
    dLine.update();
    dp.update();
    EXPECT_TRUE(dp.exists());
    EXPECT_NEAR(dp.getFocalParameter(), 4.0, 1e-9);
    EXPECT_NEAR(dp.getVertex()[1],     -1.0, 1e-9);
}

// ─── 6.11  Focus on directrix → exists() = false ─────────────────────────────
TEST(ParabolaTest, DynamicFocusOnDirectrix) {
    Point<double, 2> f({0.0, 1.0});
    Point<double, 2> dA({0.0, -1.0});
    Point<double, 2> dB({1.0, -1.0});
    DLine<double, 2> dLine(&dA, &dB);
    DParabola2D<double> dp(&f, &dLine);

    f[0] = 0.0; f[1] = -1.0; // focus now on the directrix y=-1
    dp.update();
    EXPECT_FALSE(dp.exists());
}

// ─── 6.12  Focus does not exist → exists() = false ───────────────────────────
TEST(ParabolaTest, DynamicFocusDoesNotExist) {
    TestPoint<double, 2> f({0.0, 1.0});
    Point<double, 2> dA({0.0, -1.0});
    Point<double, 2> dB({1.0, -1.0});
    DLine<double, 2> dLine(&dA, &dB);
    DParabola2D<double> dp(&f, &dLine);

    f.kill();
    dp.update();
    EXPECT_FALSE(dp.exists());
}

// ─── 6.13  Directrix does not exist → exists() = false ───────────────────────
TEST(ParabolaTest, DynamicDirectrixDoesNotExist) {
    Point<double, 2> f({0.0, 1.0});
    TestPoint<double, 2> dA({0.0, -1.0});
    TestPoint<double, 2> dB({1.0, -1.0});
    DLine<double, 2> dLine(&dA, &dB);
    DParabola2D<double> dp(&f, &dLine);

    // Kill a directrix endpoint so DLine reports exists()=false
    dA.kill();
    dLine.update();
    dp.update();
    EXPECT_FALSE(dp.exists());
}
