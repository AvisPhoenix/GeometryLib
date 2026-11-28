/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DLine.hpp
 * @brief Dynamic reactive affine line passing through two dynamic points in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DLinearObj.hpp"
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic infinite affine line in \f$ \mathbb{R}^N \f$ defined by two control points.
     * @details Combines static infinite line geometry (@ref Line) with reactive DAG updates
     *          (@ref DLinearObj). Defined parametrically by:
     *          \f[
     *              L(t) = \mathbf{P}_{\text{start}} + t \cdot (\mathbf{P}_{\text{end}} - \mathbf{P}_{\text{start}}), \quad t \in \mathbb{R}
     *          \f]
     *
     *          Maintains active dependencies on `startPoint` and `endPoint` in the @ref DependencyGraph.
     *          If either control point is repositioned, this line's base and direction vectors
     *          are re-synchronized. If either point ceases to exist, this line's existence flag
     *          evaluates to `false`.
     *
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension (N >= 1).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DLine : public Line<T, N>, public DLinearObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic line through two dynamic control points.
         * @details Validates non-null pointers, establishes dependencies in @ref DependencyGraph,
         *          and performs initial geometric update.
         * @param[in] startPoint Pointer to the first dynamic defining point.
         * @param[in] endPoint Pointer to the second dynamic defining point.
         * @throws std::invalid_argument If either `startPoint` or `endPoint` is `nullptr`.
         */
        DLine(Point<T, N>* startPoint, Point<T, N>* endPoint)
            : LinearObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(startPoint)),
                             *static_cast<Point<T, N>*>(DynamicObj::nullValidate(endPoint))),
              Line<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(startPoint)),
                        *static_cast<Point<T, N>*>(DynamicObj::nullValidate(endPoint))),
              DLinearObj<T, N>(startPoint, endPoint)
        {}

        /**
         * @brief Virtual destructor for polymorphic cleanup.
         */
        virtual ~DLine() = default;
    };

} // namespace GeometryLib
