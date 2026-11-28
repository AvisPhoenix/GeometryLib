/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "GeometryLib/dynamic/DSimpleNumber.hpp"
#include <gtest/gtest.h>
#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/2-M/2D/Ellipse2D.hpp>
#include <GeometryLib/2-M/dynamic/DEllipse.hpp>
#include <GeometryLib/2-M/dynamic/DEllipse2D.hpp>
#include <GeometryLib/builders/EllipseBuilder.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <numbers>
#include <cmath>

using namespace GeometryLib;

TEST(EllipseTest, StandardEllipseProperties) {
    Vector<double, 2> f1{-3.0, 0.0};
    Vector<double, 2> f2{3.0, 0.0};
    double sumDist = 10.0; // 2a = 10 -> a = 5, c = 3 -> b = 4

    Ellipse2D<double> ellipse(f1, f2, sumDist);

    EXPECT_NEAR(ellipse.getCenter()[0], 0.0, 1e-9);
    EXPECT_NEAR(ellipse.getCenter()[1], 0.0, 1e-9);
    EXPECT_NEAR(ellipse.getSemiMajorAxis(), 5.0, 1e-9);
    EXPECT_NEAR(ellipse.getSemiMinorAxis(), 4.0, 1e-9);
    EXPECT_NEAR(ellipse.getEccentricity(), 0.6, 1e-9);
    EXPECT_NEAR(ellipse.getConstantSum(), 10.0, 1e-9);

    auto foci = ellipse.getFoci();
    EXPECT_NEAR(foci.first[0], -3.0, 1e-9);
    EXPECT_NEAR(foci.second[0], 3.0, 1e-9);
}

TEST(EllipseTest, AreaAndPerimeter) {
    Vector<double, 2> f1{-3.0, 0.0};
    Vector<double, 2> f2{3.0, 0.0};
    Ellipse2D<double> ellipse(f1, f2, 10.0); // a=5, b=4

    double expectedArea = std::numbers::pi_v<double> * 5.0 * 4.0;
    EXPECT_NEAR(ellipse.getArea(), expectedArea, 1e-9);

    // Ramanujan 2 approximation for a=5, b=4: h = (1/9)^2 = 1/81
    // pi * [3(9) - sqrt((15+4)(5+12))] = pi * [27 - sqrt(19 * 17)] = pi * [27 - sqrt(323)]
    double expectedPerimeter = std::numbers::pi_v<double> * (27.0 - std::sqrt(323.0));
    EXPECT_NEAR(ellipse.getPerimeter(), expectedPerimeter, 1e-9);
    EXPECT_NEAR(ellipse.getLength(), expectedPerimeter, 1e-9);
}

TEST(EllipseTest, ParametricPointAndContainment) {
    Vector<double, 2> f1{-3.0, 0.0};
    Vector<double, 2> f2{3.0, 0.0};
    Ellipse2D<double> ellipse(f1, f2, 10.0); // a=5, b=4

    Vector<double, 2> vertexRight = ellipse.getPoint(0.0);
    EXPECT_NEAR(vertexRight[0], 5.0, 1e-9);
    EXPECT_NEAR(vertexRight[1], 0.0, 1e-9);
    EXPECT_TRUE(ellipse.isOnPerimeter(vertexRight));

    Vector<double, 2> coVertexTop = ellipse.getPoint(std::numbers::pi_v<double> / 2.0);
    EXPECT_NEAR(coVertexTop[0], 0.0, 1e-9);
    EXPECT_NEAR(coVertexTop[1], 4.0, 1e-9);
    EXPECT_TRUE(ellipse.isOnPerimeter(coVertexTop));

    Vector<double, 2> center{0.0, 0.0};
    EXPECT_TRUE(ellipse.isInside(center));
    EXPECT_FALSE(ellipse.isOnPerimeter(center));
    EXPECT_TRUE(ellipse.contains(center));

    Vector<double, 2> outsidePoint{6.0, 0.0};
    EXPECT_FALSE(ellipse.isInside(outsidePoint));
    EXPECT_FALSE(ellipse.isOnPerimeter(outsidePoint));
    EXPECT_FALSE(ellipse.contains(outsidePoint));
}

TEST(EllipseTest, CircleEquivalence) {
    Vector<double, 2> center{0.0, 0.0};
    double radius = 4.0;
    Ellipse2D<double> ellipse(center, center, 2.0 * radius); // F1 == F2 -> Circle

    EXPECT_NEAR(ellipse.getSemiMajorAxis(), 4.0, 1e-9);
    EXPECT_NEAR(ellipse.getSemiMinorAxis(), 4.0, 1e-9);
    EXPECT_NEAR(ellipse.getEccentricity(), 0.0, 1e-9);
    EXPECT_NEAR(ellipse.getArea(), std::numbers::pi_v<double> * 16.0, 1e-9);
}

TEST(EllipseTest, EllipseBuilder) {
    Vector<double, 2> f1{-3.0, 0.0};
    Vector<double, 2> f2{3.0, 0.0};
    Vector<double, 2> pOnEllipse{0.0, 4.0}; // d1 = 5, d2 = 5 -> sumDistance = 10

    auto ellipse = createEllipseFromThreePoints(f1, f2, pOnEllipse);
    EXPECT_NEAR(ellipse.getSemiMajorAxis(), 5.0, 1e-9);
    EXPECT_NEAR(ellipse.getSemiMinorAxis(), 4.0, 1e-9);
    EXPECT_TRUE(ellipse.isOnPerimeter(pOnEllipse));
}

TEST(EllipseTest, Exceptions) {
    Vector<double, 2> f1{-3.0, 0.0};
    Vector<double, 2> f2{3.0, 0.0}; // focal dist = 6
    EXPECT_THROW(Ellipse2D<double>(f1, f2, 5.0), std::invalid_argument); // sumDist <= focalDist

    Vector<double, 2> collinearPoint{0.0, 0.0};
    EXPECT_THROW(createEllipseFromThreePoints(f1, f2, collinearPoint), std::invalid_argument);
}

TEST(EllipseTest, NDimensional3D) {
    Vector<double, 3> f1{-3.0, 0.0, 0.0};
    Vector<double, 3> f2{3.0, 0.0, 0.0};
    Vector<double, 3> pOnEllipse{0.0, 4.0, 0.0};

    auto ellipse = createEllipseFromThreePoints(f1, f2, pOnEllipse);
    EXPECT_NEAR(ellipse.getSemiMajorAxis(), 5.0, 1e-9);
    EXPECT_NEAR(ellipse.getSemiMinorAxis(), 4.0, 1e-9);
    EXPECT_TRUE(ellipse.isOnPerimeter(pOnEllipse));

    Vector<double, 3> offPlane{0.0, 0.0, 1.0};
    EXPECT_THROW(ellipse.isOnPerimeter(offPlane), PointNotOnThePlaneException);
}

TEST(EllipseTest, DynamicDEllipse2D) {
    Point<double, 2> f1({-3.0, 0.0});
    Point<double, 2> f2({3.0, 0.0});
    DSimpleNumber<double> sumDist;
    sumDist.setValue(10.0);

    DEllipse2D<double> dEllipse(&f1, &f2, &sumDist);
    EXPECT_TRUE(dEllipse.exists());
    EXPECT_NEAR(dEllipse.getSemiMajorAxis(), 5.0, 1e-9);
    EXPECT_NEAR(dEllipse.getSemiMinorAxis(), 4.0, 1e-9);

    // Modify sumDistance -> update
    sumDist.setValue(12.0); // a = 6, c = 3 -> b = sqrt(27)
    dEllipse.update();
    EXPECT_TRUE(dEllipse.exists());
    EXPECT_NEAR(dEllipse.getSemiMajorAxis(), 6.0, 1e-9);
    EXPECT_NEAR(dEllipse.getSemiMinorAxis(), std::sqrt(27.0), 1e-9);

    // Modify sumDistance to invalid
    sumDist.setValue(4.0);
    dEllipse.update();
    EXPECT_FALSE(dEllipse.exists());

    // Restore sumDistance
    sumDist.setValue(10.0);
    dEllipse.update();
    EXPECT_TRUE(dEllipse.exists());
}
