/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Circle.hpp
 * @brief Circle factory functions and planar embedding construction helpers.
 * @ingroup Builders
 */

#include <GeometryLib/2-M/Circle.hpp>
#include <GeometryLib/2-M/CircleConstructionUtils.hpp>
#include "../Config.hpp"

namespace GeometryLib {

/**
 * @brief Creates a Circle passing through three non-collinear boundary points.
 * @details Computes the circumscribed circle in N-dimensional space by determining
 *          the circumcenter and radius in the plane formed by @p a, @p b, and @p c.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
 * @param[in] a First point on the circular circumference.
 * @param[in] b Second point on the circular circumference.
 * @param[in] c Third point on the circular circumference.
 * @return Circle<T, N> The circle passing through the three specified points.
 * @throws std::invalid_argument If the points are collinear or duplicate.
 */
template <typename T, std::size_t N>
GeometryLib_API Circle<T, N> circleFromThreePoints(const Vector<T, N>& a, const Vector<T, N>& b, const Vector<T, N>& c) {
    return Circle<T, N>(a, b, c);
}

/**
 * @brief Creates a Circle given a center, radius, and two arbitrary spanning vectors for the plane.
 * @details Orthonormalizes the spanning vectors @p v1 and @p v2 via Gram-Schmidt projection
 *          to establish the planar orthonormal frame \f$ (\mathbf{e}_1, \mathbf{e}_2) \f$.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
 * @param[in] center The center point of the circle in R^N.
 * @param[in] radius The scalar radius of the circle (must be positive).
 * @param[in] v1 First spanning direction vector of the circle's embedding plane.
 * @param[in] v2 Second spanning direction vector of the circle's embedding plane.
 * @return Circle<T, N> The constructed circle with orthonormal planar basis.
 * @throws std::invalid_argument If @p radius is non-positive or if @p v1 and @p v2 are collinear.
 */
template <typename T, std::size_t N>
GeometryLib_API Circle<T, N> circleFromCenterRadiusBasis(const Vector<T, N>& center, T radius, const Vector<T, N>& v1, const Vector<T, N>& v2) {
    Vector<T, N> e1 = v1;
    e1.normalize();
    // Project v2 onto the plane and normalize to get e2
    Vector<T, N> e2 = v2 - e1 * (v2 * e1);
    if (e2.square() < 1e-12) throw std::invalid_argument("Basis vectors are collinear");
    e2.normalize();
    return Circle<T, N>(center, radius, e1, e2);
}

} // namespace GeometryLib
