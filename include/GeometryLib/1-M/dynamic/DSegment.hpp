/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DSegment.hpp
 * @brief Dynamic reactive finite line segment bounded by two dynamic points in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DLinearObj.hpp"
#include <GeometryLib/1-M/Segment.hpp>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic finite line segment in \f$ \mathbb{R}^N \f$ bounded by two dynamic endpoints.
     * @details Combines static finite line segment geometry (@ref Segment) with reactive DAG updates
     *          (@ref DLinearObj). Defined parametrically by:
     *          \f[
     *              S(t) = (1 - t) \mathbf{P}_{\text{start}} + t \mathbf{P}_{\text{end}}, \quad t \in [0, 1]
     *          \f]
     *
     *          Maintains active dependencies on `startPoint` and `endPoint` in the @ref DependencyGraph.
     *          Whenever either boundary point changes position, segment endpoints and length are updated.
     *          If either endpoint ceases to exist, the segment's existence flag evaluates to `false`.
     *
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension (N >= 1).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DSegment : public Segment<T, N>, public DLinearObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic segment connecting two dynamic endpoints.
         * @details Validates non-null pointers, registers DAG dependencies in @ref DependencyGraph,
         *          and initializes coordinates.
         * @param[in] startPoint Pointer to the dynamic start boundary point.
         * @param[in] endPoint Pointer to the dynamic end boundary point.
         * @throws std::invalid_argument If either `startPoint` or `endPoint` is `nullptr`.
         */
        DSegment(Point<T, N>* startPoint, Point<T, N>* endPoint) 
            : LinearObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(startPoint)), 
                             *static_cast<Point<T, N>*>(DynamicObj::nullValidate(endPoint))),
              Segment<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(startPoint)), 
                           *static_cast<Point<T, N>*>(DynamicObj::nullValidate(endPoint))), 
              DLinearObj<T, N>(startPoint, endPoint) 
        {}

        /**
         * @brief Virtual destructor for polymorphic cleanup.
         */
        virtual ~DSegment() = default;
    };

} // namespace GeometryLib
