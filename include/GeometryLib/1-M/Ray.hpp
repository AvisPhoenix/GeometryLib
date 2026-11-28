/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Ray.hpp
 * @brief Representation of a semi-infinite ray (half-line) in N-dimensional space.
 * @ingroup LinearObjects
 */

#include <GeometryLib/1-M/LinearObj.hpp>
#include <GeometryLib/Exceptions.hpp>

namespace GeometryLib {

/**
 * @brief Represents a semi-infinite directed ray (half-line) in \f$ \mathbb{R}^N \f$.
 * @details A ray originates at start point \f$ P_0 \in \mathbb{R}^N \f$ and extends infinitely
 *          along direction \f$ \mathbf{d} = P_1 - P_0 \f$. Parametrically defined as:
 *          \f[
 *              R(t) = P_0 + t \mathbf{d}, \quad t \in [0, \infty)
 *          \f]
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 1).
 * @ingroup LinearObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API Ray : virtual public LinearObj<T, N> {
public:
    using LinearObj<T, N>::LinearObj;
    using LinearObj<T, N>::start;
    using LinearObj<T, N>::end;
    using LinearObj<T, N>::getDirection;

    /**
     * @brief Computes the orthogonal projection of a query point onto this ray.
     * @details Evaluates the scalar parameter:
     *          \f[
     *              t = \frac{\mathbf{d} \cdot (P - P_0)}{\|\mathbf{d}\|^2}
     *          \f]
     *          If \f$ t < 0 \f$, the orthogonal projection lies behind the origin of the ray,
     *          in which case a @c std::out_of_range exception is thrown.
     * @param[in] point Query point \f$ P \in \mathbb{R}^N \f$.
     * @return Orthogonally projected point on the ray.
     * @throws std::out_of_range If the projection parameter \f$ t < 0 \f$.
     */
    Vector<T, N> getProjection(Vector<T, N> const& point) const override {
        Vector<T, N> direction = getDirection();
        T t = direction * (point - this->start) / direction.square();
        if (t < T{0}) throw std::out_of_range("Projection is not on the ray");
        return this->start + direction * t;
    }

    /**
     * @brief Finds the closest point on this ray to a query point.
     * @details Evaluates the projection parameter \f$ t \f$. If \f$ t < 0 \f$, clamps to the ray's
     *          origin \f$ P_0 \f$; otherwise, returns the projected point \f$ P_0 + t \mathbf{d} \f$.
     * @param[in] point Query point \f$ P \in \mathbb{R}^N \f$.
     * @return Closest point lying on the ray.
     */
    Vector<T, N> getClosestPoint(Vector<T, N> const& point) const override {
        Vector<T, N> direction = getDirection();
        T t = direction * (point - this->start) / direction.square();
        if (t < T{0}) return this->start;
        return this->start + direction * t;
    }

    /**
     * @brief Checks if a given point lies on this ray within tolerance.
     * @details Verifies that the projection parameter satisfies \f$ t \ge 0 \f$ and that the
     *          squared distance to the line is within numerical tolerance \f$ (< 10^{-9}) \f$.
     * @param[in] point Query point \f$ P \in \mathbb{R}^N \f$.
     * @return @c true if @p point lies on the ray, @c false otherwise.
     */
    bool isInside(Vector<T, N> const& point) const override {
        Vector<T, N> direction = getDirection();
        T t = direction * (point - this->start) / direction.square();
        if (t < T{0}) return false;
        return (point - (this->start + direction * t)).square() < T{1e-9};
    }
};

} // namespace GeometryLib
