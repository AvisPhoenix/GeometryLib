/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file SVDSolver.hpp
 * @brief Singular Value Decomposition (SVD) and least-squares solver using one-sided Jacobi rotations.
 * @ingroup Solvers
 */

#include "../Matrix.hpp"
#include "../Vector.hpp"
#include <cmath>
#include <algorithm>
#include <vector>
#include "../builders/Identity.hpp"

namespace GeometryLib {
namespace solvers {

/**
 * @brief Singular Value Decomposition (SVD) and linear system solver for \f$ A \mathbf{x} = \mathbf{b} \f$.
 * @details Implements one-sided Jacobi rotations to factorize a rectangular or square matrix \f$ A \in \mathbb{R}^{\text{Rows} \times \text{Cols}} \f$ into:
 *          \f[
 *          A = U \Sigma V^T
 *          \f]
 *          where \f$ U \f$ has orthonormal columns, \f$ \Sigma \f$ is diagonal with singular values in descending order,
 *          and \f$ V \f$ is an orthogonal matrix. Supports Moore-Penrose pseudo-inversion, rank estimation, and subspace bases.
 * @tparam T Floating-point scalar type.
 * @tparam Rows Row count of the input matrix.
 * @tparam Cols Column count of the input matrix.
 * @ingroup Solvers
 */
template <typename T, std::size_t Rows, std::size_t Cols>
class SVDSolver {
public:
    /**
     * @brief Result container storing factorized SVD components.
     */
    struct SVDResult {
        Matrix<T, Rows, Cols> U; ///< Left singular vectors forming an orthonormal column matrix.
        Vector<T, Cols> S;       ///< Singular values arranged in descending order.
        Matrix<T, Cols, Cols> V; ///< Right singular vectors forming an orthogonal matrix.
    };

    /**
     * @brief Computes the Singular Value Decomposition of matrix @p A: \f$ A = U \Sigma V^T \f$.
     * @details Employs iterative one-sided Jacobi orthogonalization sweeps on columns of @p A.
     *          For underdetermined systems (\f$ \text{Rows} < \text{Cols} \f$), utilizes the SVD transpose
     *          trick by decomposing \f$ A^T \f$ and reconstructing \f$ A = V_t \Sigma_t^T U_t^T \f$ for rapid convergence.
     * @param[in] A Input matrix of dimension \f$ \text{Rows} \times \text{Cols} \f$.
     * @param[in] epsilon Numerical convergence tolerance for off-diagonal orthogonalization (default: 1e-12).
     * @param[in] max_iterations Maximum number of Jacobi sweep iterations (default: 100).
     * @return @ref SVDResult containing matrices \f$ U, \Sigma, V \f$.
     */
    static SVDResult decompose(const Matrix<T, Rows, Cols>& A, double epsilon = 1e-12, int max_iterations = 100) {
        if constexpr (Rows < Cols) {
            auto svd_t = SVDSolver<T, Cols, Rows>::decompose(A.transpose(), epsilon, max_iterations);
            SVDResult res;
            for (std::size_t i = 0; i < Rows; ++i) {
                for (std::size_t r = 0; r < Rows; ++r) {
                    res.U(r, i) = svd_t.V(r, i);
                }
            }
            for (std::size_t i = 0; i < Rows; ++i) {
                res.S[i] = svd_t.S[i];
            }
            for (std::size_t i = 0; i < Rows; ++i) {
                for (std::size_t c = 0; c < Cols; ++c) {
                    res.V(c, i) = svd_t.U(c, i);
                }
            }
            // Complete V to a full orthonormal basis (spanning the nullspace of A)
            std::size_t cur = Rows;
            for (std::size_t j = 0; j < Cols && cur < Cols; ++j) {
                Vector<T, Cols> w;
                w[j] = T{1};
                for (int pass = 0; pass < 2; ++pass) {
                    for (std::size_t i = 0; i < cur; ++i) {
                        T dot = T{0};
                        for (std::size_t r = 0; r < Cols; ++r) {
                            dot += w[r] * res.V(r, i);
                        }
                        for (std::size_t r = 0; r < Cols; ++r) {
                            w[r] -= dot * res.V(r, i);
                        }
                    }
                }
                T norm_sq = w.square();
                if (norm_sq > static_cast<T>(1e-12)) {
                    T inv_norm = T{1} / std::sqrt(norm_sq);
                    for (std::size_t r = 0; r < Cols; ++r) {
                        res.V(r, cur) = w[r] * inv_norm;
                    }
                    ++cur;
                }
            }
            return res;
        } else {
            Matrix<T, Rows, Cols> U = A;
            Matrix<T, Cols, Cols> V = identityMatrix<T, Cols>();
            performJacobiSweeps(U, V, epsilon, max_iterations);
            return finalizeSVD(U, V, epsilon);
        }
    }

    /**
     * @brief Solves the linear system \f$ A \mathbf{x} = \mathbf{b} \f$ via the Moore-Penrose pseudo-inverse.
     * @details Computes the minimum-norm least-squares solution:
     *          \f[
     *          \mathbf{x} = V \Sigma^+ U^T \mathbf{b}
     *          \f]
     *          where \f$ \Sigma^+ \f$ contains reciprocals of singular values exceeding @p epsilon.
     * @param[in] A Coefficient matrix.
     * @param[in] b Right-hand side vector.
     * @param[in] epsilon Numerical cutoff threshold for singular values (default: 1e-12).
     * @return Least-squares solution vector \f$ \mathbf{x} \f$.
     */
    static Vector<T, Cols> solve(const Matrix<T, Rows, Cols>& A, const Vector<T, Rows>& b, double epsilon = 1e-12) {
        auto svd = decompose(A, epsilon);
        auto UTb = computeUTb(svd.U, b);
        auto SUTb = applyPseudoInverseS(svd.S, UTb, epsilon);
        return computeResultX(svd.V, SUTb);
    }

    /**
     * @brief Computes the numerical rank of matrix @p A.
     * @details Count of singular values strictly greater than @p epsilon.
     * @param[in] A Input matrix.
     * @param[in] epsilon Numerical threshold below which singular values are treated as zero.
     * @return Numerical rank (between 0 and \f$ \min(\text{Rows}, \text{Cols}) \f$).
     */
    static std::size_t getRank(const Matrix<T, Rows, Cols>& A, double epsilon = 1e-12) {
        auto svd = decompose(A, epsilon);
        std::size_t rank = 0;
        for (std::size_t i = 0; i < Cols; ++i) {
            if (svd.S[i] > static_cast<T>(epsilon)) rank++;
        }
        return rank;
    }

    /**
     * @brief Computes an orthonormal basis for the column space (image/range) of @p A.
     * @param[in] A Input matrix.
     * @param[in] epsilon Threshold for non-zero singular values.
     * @return Matrix whose leading columns form an orthonormal basis for the column space.
     */
    static Matrix<T, Rows, Cols> orthoNormalColumnSpaceMatrix(const Matrix<T, Rows, Cols>& A, double epsilon = 1e-12) {
        auto result = decompose(A, epsilon);
        Matrix<T, Rows, Cols> basis;
        std::size_t b_col = 0;
        for (std::size_t i = 0; i < Cols; ++i) {
            if (result.S[i] > static_cast<T>(epsilon)) {
                basis.setColumn(result.U.column(i), b_col++);
            }
        }
        return basis;
    }

    /**
     * @brief Computes an orthonormal basis for the row space of @p A.
     * @param[in] A Input matrix.
     * @param[in] epsilon Threshold for non-zero singular values.
     * @return Matrix whose leading columns form an orthonormal basis for the row space.
     */
    static Matrix<T, Cols, Cols> orthoNormalRowSpaceMatrix(const Matrix<T, Rows, Cols>& A, double epsilon = 1e-12) {
        auto result = decompose(A, epsilon);
        Matrix<T, Cols, Cols> basis;
        std::size_t b_col = 0;
        for (std::size_t i = 0; i < Cols; ++i) {
            if (result.S[i] > static_cast<T>(epsilon)) {
                basis.setColumn(result.V.column(i), b_col++);
            }
        }
        return basis;
    }

private:
    static void performJacobiSweeps(Matrix<T, Rows, Cols>& U, Matrix<T, Cols, Cols>& V, double eps, int max_iter) {
        for (int iter = 0; iter < max_iter; ++iter) {
            if (performOneSweep(U, V, eps)) return;
        }
    }

    static bool performOneSweep(Matrix<T, Rows, Cols>& U, Matrix<T, Cols, Cols>& V, double eps) {
        bool converged = true;
        for (std::size_t i = 0; i < Cols; ++i) {
            for (std::size_t j = i + 1; j < Cols; ++j) converged &= !tryJacobiRotation(U, V, i, j, eps);
        }
        return converged;
    }

    static bool tryJacobiRotation(Matrix<T, Rows, Cols>& U, Matrix<T, Cols, Cols>& V, std::size_t i, std::size_t j, double eps) {
        T a = columnDot(U, i, i), b = columnDot(U, j, j), c = columnDot(U, i, j);
        if (std::abs(c) <= static_cast<T>(eps) * std::sqrt(a * b)) return false;
        applyRotation(U, V, i, j, computeRotationParams(a, b, c));
        return true;
    }

    static T columnDot(const Matrix<T, Rows, Cols>& U, std::size_t i, std::size_t j) {
        T sum = T{0};
        for (std::size_t k = 0; k < Rows; ++k) sum += U(k, i) * U(k, j);
        return sum;
    }

    struct RotationParams { T c, s; };

    static RotationParams computeRotationParams(T a, T b, T c) {
        T zeta = (b - a) / (static_cast<T>(2) * c);
        T t = (zeta > 0 ? T{1} : T{-1}) / (std::abs(zeta) + std::sqrt(T{1} + zeta * zeta));
        T cos_theta = T{1} / std::sqrt(T{1} + t * t);
        return {cos_theta, cos_theta * t};
    }

    static void applyRotation(Matrix<T, Rows, Cols>& U, Matrix<T, Cols, Cols>& V, std::size_t i, std::size_t j, RotationParams p) {
        for (std::size_t k = 0; k < Rows; ++k) rotatePair(U(k, i), U(k, j), p);
        for (std::size_t k = 0; k < Cols; ++k) rotatePair(V(k, i), V(k, j), p);
    }

    static void rotatePair(T& xi, T& xj, RotationParams p) {
        T tmp = xi;
        xi = p.c * xi - p.s * xj;
        xj = p.s * tmp + p.c * xj;
    }

    static SVDResult finalizeSVD(Matrix<T, Rows, Cols>& U, const Matrix<T, Cols, Cols>& V, double eps) {
        Vector<T, Cols> S;
        for (std::size_t i = 0; i < Cols; ++i) S[i] = normalizeUColumn(U, i, eps);
        return {U, S, V};
    }

    static T normalizeUColumn(Matrix<T, Rows, Cols>& U, std::size_t i, double eps) {
        T s = std::sqrt(columnDot(U, i, i));
        if (s > static_cast<T>(eps)) {
            for (std::size_t k = 0; k < Rows; ++k) U(k, i) /= s;
        }
        return s;
    }

    static Vector<T, Cols> computeUTb(const Matrix<T, Rows, Cols>& U, const Vector<T, Rows>& b) {
        Vector<T, Cols> res;
        for (std::size_t i = 0; i < Cols; ++i) {
            for (std::size_t j = 0; j < Rows; ++j) res[i] += U(j, i) * b[j];
        }
        return res;
    }

    static Vector<T, Cols> applyPseudoInverseS(const Vector<T, Cols>& S, const Vector<T, Cols>& UTb, double eps) {
        Vector<T, Cols> res;
        for (std::size_t i = 0; i < Cols; ++i) {
            res[i] = (S[i] > static_cast<T>(eps)) ? UTb[i] / S[i] : T{0};
        }
        return res;
    }

    static Vector<T, Cols> computeResultX(const Matrix<T, Cols, Cols>& V, const Vector<T, Cols>& SUTb) {
        Vector<T, Cols> x;
        for (std::size_t i = 0; i < Cols; ++i) {
            for (std::size_t j = 0; j < Cols; ++j) x[i] += V(i, j) * SUTb[j];
        }
        return x;
    }
};

} // namespace solvers
} // namespace GeometryLib
