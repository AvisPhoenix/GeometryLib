/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/2-M/dynamic/DPlane.hpp>
#include <GeometryLib/2-M/dynamic/DPlane3Points.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DVector.hpp>

using namespace GeometryLib;

TEST(DynamicPlaneTest, DPlanePointVectors) {
    Point<double, 3> p{0, 0, 0};
    DVector<double, 3> e1{1, 0, 0};
    DVector<double, 3> e2{0, 1, 0};
    
    DPlane<double, 3> dplane(&p, &e1, &e2);
    
    EXPECT_TRUE(dplane.exists());
    EXPECT_EQ(dplane.getOrigin(), p);
    EXPECT_EQ(dplane.getBasisE1(), e1);
    EXPECT_EQ(dplane.getBasisE2(), e2);
    
    // Update vector
    e1[0] = 2.0;
    dplane.update();
    EXPECT_EQ(dplane.getBasisE1()[0], 2.0);
    
    // Make parallel
    e2[0] = 1.0;
    e2[1] = 0.0;
    dplane.update();
    EXPECT_FALSE(dplane.exists());
}

TEST(DynamicPlaneTest, DPlane3Points) {
    Point<double, 3> p1{0, 0, 0};
    Point<double, 3> p2{1, 0, 0};
    Point<double, 3> p3{0, 1, 0};
    
    DPlane3Points<double, 3> dplane(&p1, &p2, &p3);
    
    EXPECT_TRUE(dplane.exists());
    EXPECT_EQ(dplane.getOrigin(), p1);
    EXPECT_NEAR(dplane.getBasisE1()[0], 1.0, 1e-9);
    EXPECT_NEAR(dplane.getBasisE2()[1], 1.0, 1e-9);
    
    // Update point
    p2[0] = 2.0;
    dplane.update();
    EXPECT_NEAR(dplane.getBasisE1()[0], 2.0, 1e-9);
    
    // Make collinear
    p3 = p2;
    dplane.update();
    EXPECT_FALSE(dplane.exists());
}
