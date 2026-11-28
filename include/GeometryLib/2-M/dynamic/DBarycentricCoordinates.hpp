/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DBarycentricCoordinates.hpp
 * @brief Dynamic reactive computation of barycentric coordinate weights for a query point relative to a dynamic triangle.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/dynamic/DTriangle.hpp>
#include <GeometryLib/dynamic/DVector.hpp>
#include <GeometryLib/dynamic/Point.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive computation of barycentric weights \f$ (\lambda_0, \lambda_1, \lambda_2) \f$ in \f$ \mathbb{R}^N \f$.
     * @details Evaluates the affine barycentric coordinate decomposition of a query @ref Point \f$ \mathbf{p} \f$
     *          with respect to a dynamic 2-simplex @ref DTriangle with vertices \f$ \mathbf{p}_0, \mathbf{p}_1, \mathbf{p}_2 \f$:
     *          \f[
     *              \mathbf{p} = \lambda_0 \mathbf{p}_0 + \lambda_1 \mathbf{p}_1 + \lambda_2 \mathbf{p}_2, \quad
     *              \sum_{i=0}^2 \lambda_i = 1
     *          \f]
     *          Inherits from @ref DVector<T, 3> to store the 3-component coordinate vector \f$ (\lambda_0, \lambda_1, \lambda_2)^T \f$.
     *
     *          ### Geometric Properties & Weight Interpretation
     *          - **Interior:** \f$ \lambda_i > 0 \f$ for all \f$ i \in \{0, 1, 2\} \f$.
     *          - **Boundary:** \f$ \lambda_i \ge 0 \f$ with at least one \f$ \lambda_i = 0 \f$.
     *          - **Exterior:** At least one \f$ \lambda_i < 0 \f$.
     *
     *          ### Reactive Updates & Degeneracy
     *          - Reacts automatically to movements in either the query point or any vertex of the host triangle.
     *          - If either dependency is inactive, the triangle vertices are collinear (degenerate zero-area),
     *            or the query point does not lie in the affine plane spanned by the triangle,
     *            `exists()` evaluates to `false`.
     *
     * @tparam T Floating-point scalar coordinate type.
     * @tparam N Dimension of ambient spatial embedding (N >= 2).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class DBarycentricCoordinates : public DVector<T, 3> {
    public:
        /**
         * @brief Constructs dynamic barycentric coordinates from a dynamic triangle and query point.
         * @param[in] triangle Pointer to the dynamic reference triangle.
         * @param[in] point Pointer to the dynamic query point.
         * @throws std::invalid_argument If either `triangle` or `point` is `nullptr`.
         */
        DBarycentricCoordinates(DTriangle<T, N>* triangle, Point<T, N>* point)
            : DVector<T, 3>(),
              _triangle(static_cast<DTriangle<T, N>*>(DynamicObj::nullValidate(triangle))),
              _point(static_cast<Point<T, N>*>(DynamicObj::nullValidate(point)))
        {
            DBarycentricCoordinates::update();
        }

        /**
         * @brief Recomputes barycentric coordinates upon dependency notifications.
         * @details Calls @ref Triangle::getBarycentricCoordinates. Catches exceptions and sets
         *          `exists_` to `false` if dependencies are absent, triangle is degenerate, or
         *          point is non-coplanar.
         */
        void update() override {
            if (!_triangle->exists() || !_point->exists()) { this->exists_ = false; return; }
            tryCompute();
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DBarycentricCoordinates() = default;

    private:
        DTriangle<T, N>* _triangle;   ///< Pointer to dynamic host triangle.
        Point<T, N>*     _point;      ///< Pointer to dynamic query point.

        /**
         * @brief Attempts barycentric coordinate computation and sets exists flag accordingly.
         */
        void tryCompute() {
            try {
                const Vector<T, 3> coords = _triangle->Triangle<T, N>::getBarycentricCoordinates(*_point);
                storeResult(coords);
            } catch (...) {
                this->exists_ = false;
            }
        }

        /**
         * @brief Stores the computed 3-vector into base vector storage and marks exists as true.
         * @param[in] coords Computed barycentric coordinate weights.
         */
        void storeResult(const Vector<T, 3>& coords) {
            static_cast<Vector<T, 3>&>(*this) = coords;
            this->exists_ = true;
        }
    };

} // namespace GeometryLib
