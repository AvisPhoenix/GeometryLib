/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Plane.hpp
 * @brief Factory helpers for creating hyperplane primitives.
 * @ingroup Builders
 */

#include <GeometryLib/2-M/Plane.hpp>
#include "../Config.hpp"

namespace GeometryLib {

    /**
     * @brief Creates a Plane passing through three non-collinear points in N-dimensional space.
     * @details Constructs a 2-manifold hyperplane anchored at @p p1, spanned by basis vectors
     *          \f$ \mathbf{e}_1 = p_2 - p_1 \f$ and \f$ \mathbf{e}_2 = p_3 - p_1 \f$.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] p1 The anchor point (origin) on the plane.
     * @param[in] p2 The second point defining the primary spanning direction.
     * @param[in] p3 The third point defining the secondary spanning direction.
     * @return Plane<T, N> The constructed 2-manifold hyperplane.
     * @throws std::invalid_argument If the points are collinear or any two points coincide.
     */
    template <typename T, std::size_t N>
    GeometryLib_API Plane<T, N> planeFromThreePoints(Vector<T, N> const& p1, Vector<T, N> const& p2, Vector<T, N> const& p3) {
        Vector<T, N> e1 = p2 - p1;
        Vector<T, N> e2 = p3 - p1;
        return Plane<T, N>(p1, e1, e2);
    }

} // namespace GeometryLib
