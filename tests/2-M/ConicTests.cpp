/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/2-M/Conic.hpp>
#include <GeometryLib/2-M/2D/Conic2D.hpp>
#include <GeometryLib/2-M/dynamic/DConic2D.hpp>
#include <GeometryLib/builders/ConicBuilder.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <array>

using namespace GeometryLib;

TEST(ConicTest, CircleFromFivePoints) {
    // x^2 + y^2 = 25
    std::array<Vector<double, 2>, 5> points = {
        Vector<double, 2>{5.0, 0.0},
        Vector<double, 2>{0.0, 5.0},
        Vector<double, 2>{-5.0, 0.0},
        Vector<double, 2>{0.0, -5.0},
        Vector<double, 2>{3.0, 4.0}
    };
    auto conic = ConicBuilder::createConicFromFivePoints(points);
    EXPECT_EQ(conic.getType(), ConicType::Circle);
    for (const auto& p : points) {
        EXPECT_TRUE(conic.isOnConic(p));
    }
}

TEST(ConicTest, EllipseFromFivePoints) {
    // x^2/9 + y^2/4 = 1
    std::array<Vector<double, 2>, 5> points = {
        Vector<double, 2>{3.0, 0.0},
        Vector<double, 2>{-3.0, 0.0},
        Vector<double, 2>{0.0, 2.0},
        Vector<double, 2>{0.0, -2.0},
        Vector<double, 2>{1.5, 1.732050807568877} // 1.5^2/9 + 3/4 = 0.25 + 0.75 = 1
    };
    auto conic = ConicBuilder::createConicFromFivePoints(points);
    EXPECT_EQ(conic.getType(), ConicType::Ellipse);
    for (const auto& p : points) {
        EXPECT_TRUE(conic.isOnConic(p));
    }
}

TEST(ConicTest, HyperbolaFromFivePoints) {
    // x^2/9 - y^2/4 = 1
    std::array<Vector<double, 2>, 5> points = {
        Vector<double, 2>{3.0, 0.0},
        Vector<double, 2>{-3.0, 0.0},
        Vector<double, 2>{6.0, 3.4641016151377544}, // 36/9 - 12/4 = 4 - 3 = 1
        Vector<double, 2>{-6.0, -3.4641016151377544},
        Vector<double, 2>{5.0, 2.6666666666666665} // 25/9 - (64/9)/4 = 25/9 - 16/9 = 9/9 = 1
    };
    auto conic = ConicBuilder::createConicFromFivePoints(points);
    EXPECT_EQ(conic.getType(), ConicType::Hyperbola);
    for (const auto& p : points) {
        EXPECT_TRUE(conic.isOnConic(p, 1e-6));
    }
}

TEST(ConicTest, ParabolaFromFivePoints) {
    // y = x^2  => x^2 - y = 0
    std::array<Vector<double, 2>, 5> points = {
        Vector<double, 2>{0.0, 0.0},
        Vector<double, 2>{1.0, 1.0},
        Vector<double, 2>{-1.0, 1.0},
        Vector<double, 2>{2.0, 4.0},
        Vector<double, 2>{-2.0, 4.0}
    };
    auto conic = ConicBuilder::createConicFromFivePoints(points);
    EXPECT_EQ(conic.getType(), ConicType::Parabola);
    for (const auto& p : points) {
        EXPECT_TRUE(conic.isOnConic(p));
    }
}

TEST(ConicTest, CollinearPointsThrows) {
    std::array<Vector<double, 2>, 5> points = {
        Vector<double, 2>{0.0, 0.0},
        Vector<double, 2>{1.0, 1.0},
        Vector<double, 2>{2.0, 2.0},
        Vector<double, 2>{3.0, 3.0},
        Vector<double, 2>{4.0, 4.0}
    };
    EXPECT_THROW(ConicBuilder::createConicFromFivePoints(points), std::invalid_argument);
}

TEST(ConicTest, DynamicConicCircleToEllipseAndNonExistence) {
    Point<double, 2> p1{5.0, 0.0};
    Point<double, 2> p2{0.0, 5.0};
    Point<double, 2> p3{-5.0, 0.0};
    Point<double, 2> p4{0.0, -5.0};
    Point<double, 2> p5{3.0, 4.0};

    DConic2D<double> dconic(&p1, &p2, &p3, &p4, &p5);
    EXPECT_TRUE(dconic.exists());
    EXPECT_EQ(dconic.getType(), ConicType::Circle);

    // Change points to lie on an ellipse: x^2/9 + y^2/4 = 1
    p1[0] = 3.0; p1[1] = 0.0;
    p2[0] = -3.0; p2[1] = 0.0;
    p3[0] = 0.0; p3[1] = 2.0;
    p4[0] = 0.0; p4[1] = -2.0;
    p5[0] = 1.5; p5[1] = 1.732050807568877;
    dconic.update();

    EXPECT_TRUE(dconic.exists());
    EXPECT_EQ(dconic.getType(), ConicType::Ellipse);

    // Make points collinear
    p1[0] = 0.0; p1[1] = 0.0;
    p2[0] = 1.0; p2[1] = 1.0;
    p3[0] = 2.0; p3[1] = 2.0;
    p4[0] = 3.0; p4[1] = 3.0;
    p5[0] = 4.0; p5[1] = 4.0;
    dconic.update();
    EXPECT_FALSE(dconic.exists());

    // Make one point non-existent
    p1[0] = 3.0; p1[1] = 0.0;
    p2[0] = -3.0; p2[1] = 0.0;
    p3[0] = 0.0; p3[1] = 2.0;
    p4[0] = 0.0; p4[1] = -2.0;
    p5[0] = 1.5; p5[1] = 1.732050807568877;
    // Let's set p1 to not exist
    struct NonExistentPoint : public Point<double, 2> {
        NonExistentPoint(double x, double y) : Point<double, 2>({x, y}) { exists_ = false; }
    };
    NonExistentPoint p1_ne{3.0, 0.0};
    DConic2D<double> dconic2(&p1_ne, &p2, &p3, &p4, &p5);
    EXPECT_FALSE(dconic2.exists());
}
