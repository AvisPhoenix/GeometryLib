/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/dynamic/Point.hpp>

using namespace GeometryLib;

TEST(PointClassTest, Inheritance) {
    Point<double, 3> p({1.0, 2.0, 3.0});
    
    // Test Vector inheritance
    EXPECT_EQ(p[0], 1.0);
    EXPECT_EQ(p[1], 2.0);
    EXPECT_EQ(p[2], 3.0);
    EXPECT_EQ(p.size(), 3);
    
    // Test DynamicObj inheritance
    EXPECT_TRUE(p.exists());
    
    // Test update (should do nothing)
    p.update();
    EXPECT_TRUE(p.exists());
}

TEST(PointClassTest, VectorOperations) {
    Point<double, 2> p1({1.0, 0.0});
    Point<double, 2> p2({0.0, 1.0});
    
    auto sum = p1 + p2;
    EXPECT_EQ(sum[0], 1.0);
    EXPECT_EQ(sum[1], 1.0);
    
    EXPECT_DOUBLE_EQ(p1.norm2(), 1.0);
}

TEST(PointClassTest, Constructor) {
    Point<int, 4> p;
    for(size_t i = 0; i < 4; ++i) {
        EXPECT_EQ(p[i], 0);
    }
    EXPECT_TRUE(p.exists());
}
