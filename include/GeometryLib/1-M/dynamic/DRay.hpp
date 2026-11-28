/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DRay.hpp
 * @brief Dynamic reactive semi-infinite ray originating at a dynamic point in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DLinearObj.hpp"
#include <GeometryLib/1-M/Ray.hpp>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic semi-infinite ray in \f$ \mathbb{R}^N \f$ defined by an origin point and a direction point.
     * @details Combines static ray geometry (@ref Ray) with reactive DAG updates (@ref DLinearObj).
     *          Defined parametrically by:
     *          \f[
     *              R(t) = \mathbf{P}_{\text{start}} + t \cdot (\mathbf{P}_{\text{end}} - \mathbf{P}_{\text{start}}), \quad t \ge 0
     *          \f]
     *
     *          Maintains active dependencies on `startPoint` (origin) and `endPoint` (direction guide)
     *          in the @ref DependencyGraph. When either point is modified, ray geometry updates automatically.
     *          If either point ceases to exist, the ray's existence flag evaluates to `false`.
     *
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension (N >= 1).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DRay : public Ray<T, N>, public DLinearObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic ray from an origin point through a direction point.
         * @details Validates non-null pointers, registers DAG dependencies in @ref DependencyGraph,
         *          and initializes coordinates.
         * @param[in] startPoint Pointer to the dynamic origin point.
         * @param[in] endPoint Pointer to the dynamic direction reference point.
         * @throws std::invalid_argument If either `startPoint` or `endPoint` is `nullptr`.
         */
        DRay(Point<T, N>* startPoint, Point<T, N>* endPoint) 
            : LinearObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(startPoint)), 
                             *static_cast<Point<T, N>*>(DynamicObj::nullValidate(endPoint))),
              Ray<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(startPoint)), 
                        *static_cast<Point<T, N>*>(DynamicObj::nullValidate(endPoint))), 
              DLinearObj<T, N>(startPoint, endPoint) 
        {}

        /**
         * @brief Virtual destructor for polymorphic cleanup.
         */
        virtual ~DRay() = default;
    };

} // namespace GeometryLib
