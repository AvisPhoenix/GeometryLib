/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "GeometryLib/dynamic/DSimpleNumber.hpp"
#include <gtest/gtest.h>
#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/2-M/2D/Hyperbola2D.hpp>
#include <GeometryLib/2-M/dynamic/DHyperbola.hpp>
#include <GeometryLib/2-M/dynamic/DHyperbola2D.hpp>
#include <GeometryLib/builders/HyperbolaBuilder.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <cmath>

using namespace GeometryLib;

TEST(HyperbolaTest, StandardHyperbolaProperties) {
    Vector<double, 2> f1{-5.0, 0.0};
    Vector<double, 2> f2{5.0, 0.0}; // focal dist = 10 -> c = 5
    double diffDist = 6.0; // 2a = 6 -> a = 3, b = sqrt(5^2 - 3^2) = 4

    Hyperbola2D<double> hyperbola(f1, f2, diffDist);

    EXPECT_NEAR(hyperbola.getCenter()[0], 0.0, 1e-9);
    EXPECT_NEAR(hyperbola.getCenter()[1], 0.0, 1e-9);
    EXPECT_NEAR(hyperbola.getSemiMajorAxis(), 3.0, 1e-9);
    EXPECT_NEAR(hyperbola.getSemiMinorAxis(), 4.0, 1e-9);
    EXPECT_NEAR(hyperbola.getEccentricity(), 5.0 / 3.0, 1e-9);
    EXPECT_NEAR(hyperbola.getConstantDiff(), 6.0, 1e-9);

    auto foci = hyperbola.getFoci();
    EXPECT_NEAR(foci.first[0], -5.0, 1e-9);
    EXPECT_NEAR(foci.second[0], 5.0, 1e-9);
}

TEST(HyperbolaTest, PointEvaluationAndContainment) {
    Vector<double, 2> f1{-5.0, 0.0};
    Vector<double, 2> f2{5.0, 0.0};
    Hyperbola2D<double> hyperbola(f1, f2, 6.0); // a=3, b=4

    // Vertex on Branch 2 (positive branch closer to F2)
    Vector<double, 2> v2 = hyperbola.getPoint(0.0, Hyperbola<double, 2>::Branch::Branch2);
    EXPECT_NEAR(v2[0], 3.0, 1e-9);
    EXPECT_NEAR(v2[1], 0.0, 1e-9);
    EXPECT_TRUE(hyperbola.isOnHyperbola(v2));

    // Vertex on Branch 1 (negative branch closer to F1)
    Vector<double, 2> v1 = hyperbola.getPoint(0.0, Hyperbola<double, 2>::Branch::Branch1);
    EXPECT_NEAR(v1[0], -3.0, 1e-9);
    EXPECT_NEAR(v1[1], 0.0, 1e-9);
    EXPECT_TRUE(hyperbola.isOnHyperbola(v1));

    // Arbitrary parameter t=1.0 on Branch 2
    Vector<double, 2> p2 = hyperbola.getPoint(1.0, Hyperbola<double, 2>::Branch::Branch2);
    EXPECT_TRUE(hyperbola.isOnHyperbola(p2));

    // Points inside focal region (e.g. (6, 0)) vs center region (0, 0)
    Vector<double, 2> focalRegionPt{6.0, 0.0}; // |d1 - d2| = |11 - 1| = 10 > 6
    EXPECT_TRUE(hyperbola.isInside(focalRegionPt));

    Vector<double, 2> centerRegionPt{0.0, 0.0}; // |d1 - d2| = 0 < 6
    EXPECT_FALSE(hyperbola.isInside(centerRegionPt));
    EXPECT_FALSE(hyperbola.isOnHyperbola(centerRegionPt));
}

TEST(HyperbolaTest, HyperbolaBuilder) {
    Vector<double, 2> f1{-5.0, 0.0};
    Vector<double, 2> f2{5.0, 0.0};
    Vector<double, 2> pOnHyperbola{3.0, 0.0}; // vertex

    auto hyperbola = createHyperbolaFromThreePoints(f1, f2, pOnHyperbola);
    EXPECT_NEAR(hyperbola.getSemiMajorAxis(), 3.0, 1e-9);
    EXPECT_NEAR(hyperbola.getSemiMinorAxis(), 4.0, 1e-9);
    EXPECT_TRUE(hyperbola.isOnHyperbola(pOnHyperbola));
}

TEST(HyperbolaTest, Exceptions) {
    Vector<double, 2> f1{-5.0, 0.0};
    Vector<double, 2> f2{5.0, 0.0};

    // Coincident foci
    EXPECT_THROW(Hyperbola2D<double>(f1, f1, 6.0), std::invalid_argument);

    // Invalid diffDistance (>= focal distance = 10)
    EXPECT_THROW(Hyperbola2D<double>(f1, f2, 10.0), std::invalid_argument);
    EXPECT_THROW(Hyperbola2D<double>(f1, f2, 12.0), std::invalid_argument);

    // Collinear builder point
    Vector<double, 2> collinearPoint{0.0, 0.0};
    EXPECT_THROW(createHyperbolaFromThreePoints(f1, f2, collinearPoint), std::invalid_argument);
}

TEST(HyperbolaTest, DynamicDHyperbola2D) {
    Point<double, 2> f1({-5.0, 0.0});
    Point<double, 2> f2({5.0, 0.0});
    DSimpleNumber<double> diffDist;
    diffDist.setValue(6.0);

    DHyperbola2D<double> dHyperbola(&f1, &f2, &diffDist);
    EXPECT_TRUE(dHyperbola.exists());
    EXPECT_NEAR(dHyperbola.getSemiMajorAxis(), 3.0, 1e-9);
    EXPECT_NEAR(dHyperbola.getSemiMinorAxis(), 4.0, 1e-9);

    // Update diffDist -> update
    diffDist.setValue(8.0); // a = 4, c = 5 -> b = 3
    dHyperbola.update();
    EXPECT_TRUE(dHyperbola.exists());
    EXPECT_NEAR(dHyperbola.getSemiMajorAxis(), 4.0, 1e-9);
    EXPECT_NEAR(dHyperbola.getSemiMinorAxis(), 3.0, 1e-9);

    // Update diffDist to invalid (>= focal dist 10)
    diffDist.setValue(10.0);
    dHyperbola.update();
    EXPECT_FALSE(dHyperbola.exists());

    // Restore valid diffDist
    diffDist.setValue(6.0);
    dHyperbola.update();
    EXPECT_TRUE(dHyperbola.exists());
}
