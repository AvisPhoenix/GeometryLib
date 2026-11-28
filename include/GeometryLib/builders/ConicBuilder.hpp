/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file ConicBuilder.hpp
 * @brief General 2D conic section builder from five points using SVD fitting.
 * @ingroup Builders
 */

#include "../2-M/2D/Conic2D.hpp"
#include <GeometryLib/solvers/SVDSolver.hpp>
#include <GeometryLib/Matrix.hpp>
#include <GeometryLib/Vector.hpp>
#include <array>
#include <stdexcept>

namespace GeometryLib {

/**
 * @brief Builder factory for constructing general algebraic conics in 2D.
 * @details Implements algebraic fitting of the implicit quadric curve
 *          \f$ A x^2 + B xy + C y^2 + D x + E y + F = 0 \f$
 *          given five sample points using singular value decomposition (SVD).
 */
class ConicBuilder {
public:
    /**
     * @brief Creates a Conic2D through five given points in the Euclidean plane.
     * @details Builds a \f$ 5 \times 6 \f$ design matrix \f$ M \f$ where row \f$ i \f$ is
     *          \f$ [x_i^2, x_i y_i, y_i^2, x_i, y_i, 1] \f$. Computes the kernel of \f$ M \f$
     *          via @ref solvers::SVDSolver. If the nullspace has dimension 1, the right singular
     *          vector corresponding to the smallest singular value provides the coefficient vector \f$ (A, B, C, D, E, F) \f$.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @param[in] points Array of five 2D points to interpolate.
     * @param[in] epsilon Numerical tolerance for singular value degeneracy checks.
     * @return Conic2D<T> The unique conic passing through all five points.
     * @throws std::invalid_argument If the points do not define a unique conic (e.g. four or more collinear points).
     */
    template <Real T>
    static Conic2D<T> createConicFromFivePoints(const std::array<Vector<T, 2>, 5>& points, T epsilon = T{1e-8}) {
        auto M = buildDesignMatrix(points);
        auto svd = solvers::SVDSolver<T, 5, 6>::decompose(M, static_cast<double>(epsilon));
        
        // Sort singular values and corresponding columns of V in descending order.
        std::array<std::size_t, 6> indices = {0, 1, 2, 3, 4, 5};
        std::sort(indices.begin(), indices.end(), [&](std::size_t a, std::size_t b) {
            return svd.S[a] > svd.S[b];
        });
        
        // Check if second-smallest singular value is too small (meaning nullspace dimension > 1).
        // Since indices are sorted in descending order:
        // index of smallest singular value is indices[5]
        // index of second-smallest singular value is indices[4]
        if (svd.S[indices[4]] < epsilon) {
            throw std::invalid_argument("Points do not define a unique conic.");
        }
        auto c = svd.V.column(indices[5]);
        return Conic2D<T>(c[0], c[1], c[2], c[3], c[4], c[5]);
    }

private:
    template <Real T>
    static Matrix<T, 5, 6> buildDesignMatrix(const std::array<Vector<T, 2>, 5>& points) {
        Matrix<T, 5, 6> M;
        for (std::size_t i = 0; i < 5; ++i) {
            T x = points[i][0];
            T y = points[i][1];
            M(i, 0) = x * x;
            M(i, 1) = x * y;
            M(i, 2) = y * y;
            M(i, 3) = x;
            M(i, 4) = y;
            M(i, 5) = T{1};
        }
        return M;
    }
};

} // namespace GeometryLib
