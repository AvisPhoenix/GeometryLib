/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/Matrix.hpp>

using namespace GeometryLib;

TEST(MatrixTest, ElementAccess) {
    Matrix<int, 2, 2> m;
    m(0, 0) = 1;
    m(0, 1) = 2;
    m(1, 0) = 3;
    m(1, 1) = 4;
    EXPECT_EQ(m(0, 0), 1);
    EXPECT_EQ(m(1, 1), 4);
}

TEST(MatrixTest, MatrixMultiplication) {
    Matrix<int, 2, 3> m1;
    m1(0, 0) = 1; m1(0, 1) = 2; m1(0, 2) = 3;
    m1(1, 0) = 4; m1(1, 1) = 5; m1(1, 2) = 6;

    Matrix<int, 3, 2> m2;
    m2(0, 0) = 7; m2(0, 1) = 8;
    m2(1, 0) = 9; m2(1, 1) = 10;
    m2(2, 0) = 11; m2(2, 1) = 12;

    auto m3 = m1 * m2;
    // (1*7 + 2*9 + 3*11) = 7 + 18 + 33 = 58
    // (1*8 + 2*10 + 3*12) = 8 + 20 + 36 = 64
    // (4*7 + 5*9 + 6*11) = 28 + 45 + 66 = 139
    // (4*8 + 5*10 + 6*12) = 32 + 50 + 72 = 154
    EXPECT_EQ(m3(0, 0), 58);
    EXPECT_EQ(m3(0, 1), 64);
    EXPECT_EQ(m3(1, 0), 139);
    EXPECT_EQ(m3(1, 1), 154);
}
 
TEST(MatrixTest, MatrixVectorMultiplication) {
    Matrix<int, 2, 3> m;
    m(0, 0) = 1; m(0, 1) = 2; m(0, 2) = 3;
    m(1, 0) = 4; m(1, 1) = 5; m(1, 2) = 6;

    Vector<int, 3> v({7, 8, 9});

    auto res = m * v;
    // (1*7 + 2*8 + 3*9) = 7 + 16 + 27 = 50
    // (4*7 + 5*8 + 6*9) = 28 + 40 + 54 = 122
    EXPECT_EQ(res[0], 50);
    EXPECT_EQ(res[1], 122);
}

TEST(MatrixTest, Determinant) {
    Matrix<int, 2, 2> m2x2;
    m2x2(0, 0) = 4; m2x2(0, 1) = 6;
    m2x2(1, 0) = 3; m2x2(1, 1) = 8;
    EXPECT_EQ(m2x2.det(), 32 - 18); // 14

    Matrix<int, 3, 3> m3x3;
    m3x3(0,0)=1; m3x3(0,1)=2; m3x3(0,2)=3;
    m3x3(1,0)=0; m3x3(1,1)=1; m3x3(1,2)=4;
    m3x3(2,0)=5; m3x3(2,1)=6; m3x3(2,2)=0;
    // 1*(0-24) - 2*(0-20) + 3*(0-5)
    // -24 + 40 - 15 = 1
    EXPECT_EQ(m3x3.det(), 1);

    // 5x5 Determinant via LU decomposition
    Matrix<double, 5, 5> m5;
    for (std::size_t i = 0; i < 5; ++i) m5(i, i) = 2.0; // diag(2, 2, 2, 2, 2)
    EXPECT_NEAR(m5.det(), 32.0, 1e-9);

    // General invertible 5x5 matrix
    m5(0, 1) = 1.0; m5(1, 2) = 1.0; m5(2, 3) = 1.0; m5(3, 4) = 1.0;
    // Upper triangular with diagonal 2, det should still be 2^5 = 32
    EXPECT_NEAR(m5.det(), 32.0, 1e-9);

    // Swap row 0 and 1 -> sign should flip
    Matrix<double, 5, 5> m5_swap = m5;
    for (std::size_t j = 0; j < 5; ++j) {
        m5_swap(0, j) = m5(1, j);
        m5_swap(1, j) = m5(0, j);
    }
    EXPECT_NEAR(m5_swap.det(), -32.0, 1e-9);

    // Singular 5x5 matrix
    Matrix<double, 5, 5> m5_sing = m5;
    for (std::size_t j = 0; j < 5; ++j) m5_sing(4, j) = m5_sing(0, j);
    EXPECT_NEAR(m5_sing.det(), 0.0, 1e-9);

    // 6x6 Matrix determinant
    Matrix<double, 6, 6> m6;
    for (std::size_t i = 0; i < 6; ++i) m6(i, i) = 3.0;
    EXPECT_NEAR(m6.det(), 729.0, 1e-9); // 3^6 = 729
}

TEST(MatrixTest, RowColumnAccess) {
    Matrix<int, 2, 2> m;
    m(0, 0) = 1; m(0, 1) = 2;
    m(1, 0) = 3; m(1, 1) = 4;
    
    auto r1 = m.row(1);
    EXPECT_EQ(r1[0], 3);
    EXPECT_EQ(r1[1], 4);

    auto c0 = m.column(0);
    EXPECT_EQ(c0[0], 1);
    EXPECT_EQ(c0[1], 3);
}

TEST(MatrixTest, SetRowColumn) {
    Matrix<int, 3, 3> m;
    Vector<int, 3> v({7, 8, 9});
    m.setRow(v, 1);
    EXPECT_EQ(m(1, 0), 7);
    EXPECT_EQ(m(1, 2), 9);

    Vector<int, 2> v2({10, 11});
    m.setColumn(v2, 2); // Should fill with 0 at the end
    EXPECT_EQ(m(0, 2), 10);
    EXPECT_EQ(m(1, 2), 11);
    EXPECT_EQ(m(2, 2), 0);
}

TEST(MatrixTest, Transpose) {
    Matrix<int, 2, 3> m;
    m(0,0)=1; m(0,1)=2; m(0,2)=3;
    m(1,0)=4; m(1,1)=5; m(1,2)=6;

    auto t = m.transpose();
    EXPECT_EQ(t(0,0), 1);
    EXPECT_EQ(t(2,1), 6);
}

TEST(MatrixTest, ComparisonAssignment) {
    Matrix<int, 2, 2> m1;
    m1(0, 0) = 1; m1(1, 1) = 2;
    Matrix<int, 2, 2> m2 = m1;
    EXPECT_TRUE(m1 == m2);
    EXPECT_FALSE(m1 != m2);

    m2(0, 0) = 5;
    EXPECT_TRUE(m1 != m2);
    EXPECT_FALSE(m1 == m2);

    m1 = m2;
    EXPECT_EQ(m1(0, 0), 5);
    EXPECT_TRUE(m1 == m2);

    Matrix<int, 2, 2> mSmall;
    mSmall(0, 0) = 8;
    Matrix<int, 3, 3> mLarge;
    mLarge = mSmall;
    EXPECT_EQ(mLarge(0, 0), 8);
    EXPECT_EQ(mLarge(2, 2), 0);
}

TEST(MatrixTest, CrossDimensionAssignment) {
    Matrix<int, 4, 2> mTall;
    mTall(0, 0) = 1; mTall(1, 1) = 2; mTall(2, 0) = 3; mTall(3, 1) = 4;

    Matrix<int, 2, 4> mWide;
    mWide = mTall; // Only (0,0) and (1,1) overlap

    EXPECT_EQ(mWide(0, 0), 1);
    EXPECT_EQ(mWide(1, 1), 2);
    EXPECT_EQ(mWide(0, 1), 0);
    EXPECT_EQ(mWide(1, 0), 0);
    EXPECT_EQ(mWide(0, 2), 0);
    EXPECT_EQ(mWide(1, 3), 0);
}

TEST(MatrixTest, MultiThreadedMultiplication) {
    Matrix<int, 2, 3> m1;
    m1(0, 0) = 1; m1(0, 1) = 2; m1(0, 2) = 3;
    m1(1, 0) = 4; m1(1, 1) = 5; m1(1, 2) = 6;

    Matrix<int, 3, 2> m2;
    m2(0, 0) = 7; m2(0, 1) = 8;
    m2(1, 0) = 9; m2(1, 1) = 10;
    m2(2, 0) = 11; m2(2, 1) = 12;

    auto m3_1 = m1.multiplyT(m2, 1);
    auto m3_2 = m1.multiplyT(m2, 2);
    auto m3_4 = m1.multiplyT(m2, 4);

    EXPECT_EQ(m3_1(0, 0), 58);
    EXPECT_EQ(m3_1(1, 1), 154);
    EXPECT_TRUE(m3_1 == m3_2);
    EXPECT_TRUE(m3_1 == m3_4);
}
