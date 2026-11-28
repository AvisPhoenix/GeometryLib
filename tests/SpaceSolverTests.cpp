/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include "GeometryLib/solvers/SVDSolver.hpp"
#include "GeometryLib/builders/Identity.hpp"
#include <cmath>

using namespace GeometryLib;
using namespace GeometryLib::solvers;

template <typename T, std::size_t Rows, std::size_t Cols>
bool isOrthonormal(const Matrix<T, Rows, Cols>& basis, double epsilon = 1e-10) {
    std::size_t rank = 0;
    for (std::size_t i = 0; i < Cols; ++i) {
        auto colI = basis.column(i);
        double normSq = 0;
        for (std::size_t k = 0; k < Rows; ++k) normSq += colI[k] * colI[k];
        
        if (std::sqrt(normSq) < epsilon) continue; 
        rank++;
        
        if (std::abs(std::sqrt(normSq) - 1.0) > epsilon) return false;

        for (std::size_t j = i + 1; j < Cols; ++j) {
            auto colJ = basis.column(j);
            double dot = 0;
            for (std::size_t k = 0; k < Rows; ++k) dot += colI[k] * colJ[k];
            if (std::abs(dot) > epsilon) return false;
        }
    }
    return true;
}

template <typename T, std::size_t Rows, std::size_t Cols>
std::size_t getBasisRank(const Matrix<T, Rows, Cols>& basis, double epsilon = 1e-10) {
    std::size_t rank = 0;
    for (std::size_t i = 0; i < Cols; ++i) {
        double normSq = 0;
        auto col = basis.column(i);
        for (std::size_t k = 0; k < Rows; ++k) normSq += col[k] * col[k];
        if (std::sqrt(normSq) > epsilon) rank++;
    }
    return rank;
}

// --- Trivial Cases ---

TEST(SpaceSolverTests, ColumnSpaceZeroMatrix) {
    Matrix<double, 3, 3> A; // Defaults to zero
    auto basis = SVDSolver<double, 3, 3>::orthoNormalColumnSpaceMatrix(A);
    EXPECT_EQ(getBasisRank(basis), 0);
}

TEST(SpaceSolverTests, RowSpaceZeroMatrix) {
    Matrix<double, 3, 3> A;
    auto basis = SVDSolver<double, 3, 3>::orthoNormalRowSpaceMatrix(A);
    EXPECT_EQ(getBasisRank(basis), 0);
}

TEST(SpaceSolverTests, ColumnSpaceIdentity) {
    auto A = identityMatrix<double, 3>();
    auto basis = SVDSolver<double, 3, 3>::orthoNormalColumnSpaceMatrix(A);
    EXPECT_TRUE(isOrthonormal(basis));
    EXPECT_EQ(getBasisRank(basis), 3);
}

// --- Square Matrices ---

TEST(SpaceSolverTests, SquareFullRank) {
    Matrix<double, 2, 2> A;
    A(0,0) = 1; A(0,1) = 2;
    A(1,0) = 3; A(1,1) = 4;
    auto colBasis = SVDSolver<double, 2, 2>::orthoNormalColumnSpaceMatrix(A);
    auto rowBasis = SVDSolver<double, 2, 2>::orthoNormalRowSpaceMatrix(A);
    EXPECT_TRUE(isOrthonormal(colBasis));
    EXPECT_TRUE(isOrthonormal(rowBasis));
    EXPECT_EQ(getBasisRank(colBasis), 2);
    EXPECT_EQ(getBasisRank(rowBasis), 2);
}

TEST(SpaceSolverTests, SquareRankDeficient) {
    Matrix<double, 3, 3> A;
    A.setColumn(Vector<double, 3>({1, 0, 0}), 0);
    A.setColumn(Vector<double, 3>({0, 1, 0}), 1);
    A.setColumn(Vector<double, 3>({1, 1, 0}), 2); // Linear combination
    auto colBasis = SVDSolver<double, 3, 3>::orthoNormalColumnSpaceMatrix(A);
    EXPECT_TRUE(isOrthonormal(colBasis));
    EXPECT_EQ(getBasisRank(colBasis), 2);
}

// --- Non-Square Matrices ---

TEST(SpaceSolverTests, NonSquareOverdetermined) {
    // 4x2 matrix, rank 2
    Matrix<double, 4, 2> A;
    A(0,0) = 1; A(1,0) = 1; A(2,0) = 1; A(3,0) = 1;
    A(0,1) = 1; A(1,1) = -1; A(2,1) = 1; A(3,1) = -1;
    auto colBasis = SVDSolver<double, 4, 2>::orthoNormalColumnSpaceMatrix(A);
    EXPECT_TRUE(isOrthonormal(colBasis));
    EXPECT_EQ(getBasisRank(colBasis), 2);
}

TEST(SpaceSolverTests, NonSquareUnderdetermined) {
    // 2x4 matrix, rank 2
    Matrix<double, 2, 4> A;
    A(0,0) = 1; A(0,1) = 2; A(0,2) = 3; A(0,3) = 4;
    A(1,0) = 5; A(1,1) = 6; A(1,2) = 7; A(1,3) = 8;
    auto rowBasis = SVDSolver<double, 2, 4>::orthoNormalRowSpaceMatrix(A);
    EXPECT_TRUE(isOrthonormal(rowBasis));
    EXPECT_EQ(getBasisRank(rowBasis), 2);
}

// --- Non-Trivial (Known Rank Deficiency) ---

TEST(SpaceSolverTests, NonTrivialRankDeficient) {
    Matrix<double, 4, 4> A;
    Vector<double, 4> v1({1, 2, 3, 4});
    Vector<double, 4> v2({5, 6, 7, 8});
    A.setRow(v1, 0);
    A.setRow(v2, 1);
    A.setRow(v1 * 2.0 + v2, 2);
    A.setRow(v1 - v2 * 0.5, 3);
    // Rank should be 2 because 3rd and 4th rows are linear combinations of 1st and 2nd.
    auto rowBasis = SVDSolver<double, 4, 4>::orthoNormalRowSpaceMatrix(A);
    EXPECT_TRUE(isOrthonormal(rowBasis));
    EXPECT_EQ(getBasisRank(rowBasis), 2);
    
    auto colBasis = SVDSolver<double, 4, 4>::orthoNormalColumnSpaceMatrix(A);
    EXPECT_TRUE(isOrthonormal(colBasis));
    EXPECT_EQ(getBasisRank(colBasis), 2);
}
