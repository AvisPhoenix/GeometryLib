/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/Vector.hpp>

using namespace GeometryLib;

TEST(VectorTest, Constructor) {
    Vector<int, 3> v({1, 2, 3});
    EXPECT_EQ(v[0], 1);
    EXPECT_EQ(v[1], 2);
    EXPECT_EQ(v[2], 3);
}

TEST(VectorTest, Addition) {
    Vector<int, 3> v1({1, 2, 3});
    Vector<int, 3> v2({4, 5, 6});
    Vector<int, 3> v3 = v1 + v2;
    EXPECT_EQ(v3[0], 5);
    EXPECT_EQ(v3[1], 7);
    EXPECT_EQ(v3[2], 9);
}

TEST(VectorTest, DotProduct) {
    Vector<int, 3> v1({1, 2, 3});
    Vector<int, 3> v2({4, 5, 6});
    int dot = v1 * v2;
    EXPECT_EQ(dot, 4 + 10 + 18);
}

TEST(VectorTest, ScalarProduct) {
    Vector<int, 3> v1({1, 2, 3});
    Vector<int, 3> v2 = v1 * 2;
    EXPECT_EQ(v2[0], 2);
    EXPECT_EQ(v2[1], 4);
    EXPECT_EQ(v2[2], 6);
}

TEST(VectorTest, Projection) {
    Vector<int, 4> v1({1, 2, 3, 4});
    auto v2 = v1.project<3>();
    EXPECT_EQ(v2.size(), 3);
    EXPECT_EQ(v2[0], 1);
    EXPECT_EQ(v2[2], 3);

    auto v3 = v1.project<6>();
    EXPECT_EQ(v3.size(), 6);
    EXPECT_EQ(v3[0], 1);
    EXPECT_EQ(v3[4], 0);
    EXPECT_EQ(v3[5], 0);
}

TEST(VectorTest, Norms) {
    Vector<int, 3> v1({3, -4, 0});
    EXPECT_EQ(v1.norm1(), 7);
    EXPECT_EQ(v1.square(), 25);
    EXPECT_DOUBLE_EQ(v1.norm2(), 5.0);
}

TEST(VectorTest, Directionality) {
    Vector<double, 2> v1({1.0, 1.0});
    Vector<double, 2> v2({2.0, 2.0});
    Vector<double, 2> v3({-1.0, -1.0});
    Vector<double, 2> v4({1.0, -1.0});
    Vector<double, 2> v_zero({0.0, 0.0});

    // Parallel
    EXPECT_TRUE(v1.isParallel(v2));
    EXPECT_TRUE(v1.isParallel(v3));
    EXPECT_FALSE(v1.isParallel(v4));
    EXPECT_TRUE(v1.isParallel(v_zero));

    // Same Direction
    EXPECT_TRUE(v1.isSameDirection(v2));
    EXPECT_FALSE(v1.isSameDirection(v3));
    EXPECT_FALSE(v1.isSameDirection(v4));
    EXPECT_TRUE(v1.isSameDirection(v_zero));
}

TEST(VectorTest, ComparisonAssignment) {
    Vector<int, 3> v1({1, 2, 3});
    Vector<int, 3> v2 = v1;
    EXPECT_TRUE(v1 == v2);
    EXPECT_FALSE(v1 != v2);

    v2[0] = 10;
    EXPECT_TRUE(v1 != v2);
    EXPECT_FALSE(v1 == v2);

    v1 = v2;
    EXPECT_EQ(v1[0], 10);
    EXPECT_TRUE(v1 == v2);

    Vector<int, 2> vSmall({5, 6});
    Vector<int, 4> vLarge;
    vLarge = vSmall;
    EXPECT_EQ(vLarge[0], 5);
    EXPECT_EQ(vLarge[1], 6);
    EXPECT_EQ(vLarge[2], 0);
    EXPECT_EQ(vLarge[3], 0);

    Vector<int, 4> vLarge2({1, 2, 3, 4});
    Vector<int, 2> vSmall2;
    vSmall2 = vLarge2;
    EXPECT_EQ(vSmall2[0], 1);
    EXPECT_EQ(vSmall2[1], 2);
}

TEST(VectorTest, CrossDimensionAssignment) {
    Vector<int, 5> v5({1, 2, 3, 4, 5});
    Vector<int, 3> v3;
    v3 = v5;
    EXPECT_EQ(v3[0], 1);
    EXPECT_EQ(v3[1], 2);
    EXPECT_EQ(v3[2], 3);

    Vector<int, 2> v2({10, 20});
    Vector<int, 5> v5_new;
    v5_new = v2;
    EXPECT_EQ(v5_new[0], 10);
    EXPECT_EQ(v5_new[1], 20);
    EXPECT_EQ(v5_new[2], 0);
    EXPECT_EQ(v5_new[4], 0);
}

TEST(VectorTest, Normalize) {
    Vector<double, 3> v({3.0, 4.0, 0.0});
    v.normalize();
    EXPECT_DOUBLE_EQ(v[0], 0.6);
    EXPECT_DOUBLE_EQ(v[1], 0.8);
    EXPECT_DOUBLE_EQ(v[2], 0.0);
    EXPECT_DOUBLE_EQ(v.norm2(), 1.0);

    Vector<double, 3> vZero({0.0, 0.0, 0.0});
    vZero.normalize();
    EXPECT_DOUBLE_EQ(vZero[0], 0.0);
    EXPECT_DOUBLE_EQ(vZero[1], 0.0);
    EXPECT_DOUBLE_EQ(vZero[2], 0.0);
}
