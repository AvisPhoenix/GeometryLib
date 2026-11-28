/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include "GeometryLib/solvers/SVDSolver.hpp"
#include "GeometryLib/Matrix.hpp"
#include "GeometryLib/Vector.hpp"

using namespace GeometryLib;
using namespace GeometryLib::solvers;

TEST(SVDSolverTest, IdentityMatrix) {
    Matrix<double, 3, 3> A;
    for (int i = 0; i < 3; ++i) A(i, i) = 1.0;
    
    Vector<double, 3> b;
    b[0] = 1.0; b[1] = 2.0; b[2] = 3.0;
    
    auto x = SVDSolver<double, 3, 3>::solve(A, b);
    
    EXPECT_NEAR(x[0], 1.0, 1e-9);
    EXPECT_NEAR(x[1], 2.0, 1e-9);
    EXPECT_NEAR(x[2], 3.0, 1e-9);
}

TEST(SVDSolverTest, SimpleDiagonal) {
    Matrix<double, 2, 2> A;
    A(0, 0) = 2.0; A(1, 1) = 0.5;
    
    Vector<double, 2> b;
    b[0] = 4.0; b[1] = 1.0;
    
    auto x = SVDSolver<double, 2, 2>::solve(A, b);
    
    EXPECT_NEAR(x[0], 2.0, 1e-9);
    EXPECT_NEAR(x[1], 2.0, 1e-9);
}

TEST(SVDSolverTest, Invertible2x2) {
    Matrix<double, 2, 2> A;
    A(0, 0) = 1.0; A(0, 1) = 2.0;
    A(1, 0) = 3.0; A(1, 1) = 4.0;
    
    Vector<double, 2> b;
    b[0] = 5.0; b[1] = 11.0;
    
    auto x = SVDSolver<double, 2, 2>::solve(A, b);
    
    // Exact solution: x1 = 1, x2 = 2
    EXPECT_NEAR(x[0], 1.0, 1e-9);
    EXPECT_NEAR(x[1], 2.0, 1e-9);
}

TEST(SVDSolverTest, OverdeterminedSystem) {
    // 3 rows, 2 columns
    Matrix<double, 3, 2> A;
    A(0, 0) = 1.0; A(0, 1) = 1.0;
    A(1, 0) = 1.0; A(1, 1) = 2.0;
    A(2, 0) = 1.0; A(2, 1) = 3.0;
    
    Vector<double, 3> b;
    b[0] = 6.0; b[1] = 11.0; b[2] = 16.0;
    
    auto x = SVDSolver<double, 3, 2>::solve(A, b);
    
    // This is a least squares problem.
    // A^T A x = A^T b
    // A^T A = [3 6; 6 14]
    // A^T b = [33; 76]
    // 3x + 6y = 33 => x + 2y = 11
    // 6x + 14y = 76 => 3x + 7y = 38
    // 3(11 - 2y) + 7y = 38 => 33 - 6y + 7y = 38 => y = 5
    // x = 11 - 10 = 1
    
    EXPECT_NEAR(x[0], 1.0, 1e-9);
    EXPECT_NEAR(x[1], 5.0, 1e-9);
}

TEST(SVDSolverTest, SingularMatrix) {
    Matrix<double, 2, 2> A;
    A(0, 0) = 1.0; A(0, 1) = 1.0;
    A(1, 0) = 1.0; A(1, 1) = 1.0;
    
    Vector<double, 2> b;
    b[0] = 2.0; b[1] = 2.0;
    
    auto x = SVDSolver<double, 2, 2>::solve(A, b);
    
    // For singular matrices, SVD provides the minimum norm solution.
    // x1 + x2 = 2
    // Minimum norm is x1 = 1, x2 = 1
    EXPECT_NEAR(x[0], 1.0, 1e-9);
    EXPECT_NEAR(x[1], 1.0, 1e-9);
}

TEST(SVDSolverTest, InconsistentSystem) {
    // 3 rows, 2 columns. No exact solution.
    Matrix<double, 3, 2> A;
    A(0, 0) = 1.0; A(0, 1) = 0.0;
    A(1, 0) = 0.0; A(1, 1) = 1.0;
    A(2, 0) = 1.0; A(2, 1) = 1.0;
    
    // b = [1, 1, 0]^T. 
    // Column space: [1, 0, 1]^T and [0, 1, 1]^T.
    // Proj b onto col space: b_proj = [x, y, x+y]^T.
    // Minimize (x-1)^2 + (y-1)^2 + (x+y-0)^2.
    // d/dx: 2(x-1) + 2(x+y) = 4x + 2y - 2 = 0 => 2x + y = 1
    // d/dy: 2(y-1) + 2(x+y) = 2x + 4y - 2 = 0 => x + 2y = 1
    // Result: x = 1/3, y = 1/3.
    
    Vector<double, 3> b;
    b[0] = 1.0; b[1] = 1.0; b[2] = 0.0;
    
    auto x = SVDSolver<double, 3, 2>::solve(A, b);
    
    EXPECT_NEAR(x[0], 1.0/3.0, 1e-9);
    EXPECT_NEAR(x[1], 1.0/3.0, 1e-9);
}

TEST(SVDSolverTest, UnderdeterminedSystem) {
    // 2 rows, 3 columns. Infinite solutions.
    Matrix<double, 2, 3> A;
    A(0, 0) = 1.0; A(0, 1) = 0.0; A(0, 2) = 1.0;
    A(1, 0) = 0.0; A(1, 1) = 1.0; A(1, 2) = 1.0;
    
    Vector<double, 2> b;
    b[0] = 2.0; b[1] = 2.0;
    
    auto x = SVDSolver<double, 2, 3>::solve(A, b);
    
    // Solutions: x1 + x3 = 2, x2 + x3 = 2.
    // x1 = 2-x3, x2 = 2-x3.
    // Min norm: minimize (2-x3)^2 + (2-x3)^2 + x3^2.
    // d/dx3: 2(2-x3)(-1) + 2(2-x3)(-1) + 2x3 = -4 + 2x3 - 4 + 2x3 + 2x3 = 6x3 - 8 = 0.
    // x3 = 8/6 = 4/3.
    // x1 = 2 - 4/3 = 2/3.
    // x2 = 2 - 4/3 = 2/3.
    
    EXPECT_NEAR(x[0], 2.0/3.0, 1e-9);
    EXPECT_NEAR(x[1], 2.0/3.0, 1e-9);
    EXPECT_NEAR(x[2], 4.0/3.0, 1e-9);
}

TEST(SVDSolverTest, SquareInconsistentSystem) {
    // 2x2 Singular matrix, b not in column space.
    Matrix<double, 2, 2> A;
    A(0, 0) = 1.0; A(0, 1) = 1.0;
    A(1, 0) = 1.0; A(1, 1) = 1.0;
    
    Vector<double, 2> b;
    b[0] = 1.0; b[1] = 2.0;
    
    auto x = SVDSolver<double, 2, 2>::solve(A, b);
    
    // Column space: spanned by [1, 1]^T.
    // Projection of b=[1, 2]^T onto [1, 1]^T: 
    // p = (b . [1, 1] / norm([1, 1])^2) * [1, 1] = (3 / 2) * [1, 1] = [1.5, 1.5]^T.
    // Solve [1, 1; 1, 1] x = [1.5, 1.5]^T.
    // x1 + x2 = 1.5. Min norm solution: x1 = 0.75, x2 = 0.75.
    EXPECT_NEAR(x[0], 0.75, 1e-9);
    EXPECT_NEAR(x[1], 0.75, 1e-9);
}

TEST(SVDSolverTest, UnderdeterminedTransposeTrickReconstruction) {
    // 3 rows, 5 columns: test SVD decomposition reconstruction A = U * S * V^T
    Matrix<double, 3, 5> A;
    A(0, 0) = 1.0; A(0, 1) = 2.0; A(0, 2) = 0.0; A(0, 3) = 1.0; A(0, 4) = 0.0;
    A(1, 0) = 0.0; A(1, 1) = 1.0; A(1, 2) = 3.0; A(1, 3) = 0.0; A(1, 4) = 2.0;
    A(2, 0) = 2.0; A(2, 1) = 0.0; A(2, 2) = 1.0; A(2, 3) = 1.0; A(2, 4) = 1.0;

    auto svd = SVDSolver<double, 3, 5>::decompose(A);
    // Reconstruct A_recon = U * diag(S) * V^T
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 5; ++c) {
            double val = 0.0;
            for (std::size_t k = 0; k < 3; ++k) {
                val += svd.U(r, k) * svd.S[k] * svd.V(c, k);
            }
            EXPECT_NEAR(val, A(r, c), 1e-8);
        }
    }

    // Solve Ax = b
    Vector<double, 3> b({1.0, 2.0, 3.0});
    auto x = SVDSolver<double, 3, 5>::solve(A, b);
    auto Ax = A * x;
    EXPECT_NEAR(Ax[0], b[0], 1e-8);
    EXPECT_NEAR(Ax[1], b[1], 1e-8);
    EXPECT_NEAR(Ax[2], b[2], 1e-8);
}
