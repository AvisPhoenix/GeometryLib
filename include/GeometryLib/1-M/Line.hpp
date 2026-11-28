/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Line.hpp
 * @brief Representation of an infinite affine line in N-dimensional space.
 * @ingroup LinearObjects
 */

#include <GeometryLib/1-M/LinearObj.hpp>

namespace GeometryLib {

/**
 * @brief Represents an infinite directed affine line in \f$ \mathbb{R}^N \f$.
 * @details An infinite affine line is defined parametrically by:
 *          \f[
 *              L(t) = P_0 + t \mathbf{d}, \quad t \in (-\infty, \infty)
 *          \f]
 *          where \f$ P_0 \in \mathbb{R}^N \f$ is the start/origin reference point and
 *          \f$ \mathbf{d} = P_1 - P_0 \in \mathbb{R}^N \setminus \{\mathbf{0}\} \f$ is the direction vector.
 *          The parameter domain is unbounded across all real numbers \f$ \mathbb{R} \f$.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 1).
 * @ingroup LinearObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API Line : virtual public LinearObj<T, N> {
public:
    using LinearObj<T, N>::LinearObj;
    using LinearObj<T, N>::start;
    using LinearObj<T, N>::end;
    using LinearObj<T, N>::getDirection;

    /**
     * @brief Computes the orthogonal projection of a query point onto this infinite line.
     * @details Evaluates the projection parameter:
     *          \f[
     *              t = \frac{\mathbf{d} \cdot (P - P_0)}{\|\mathbf{d}\|^2}
     *          \f]
     *          and returns \f$ L(t) = P_0 + t \mathbf{d} \f$. Since the line is infinite,
     *          the projection always exists and is well-defined for all points.
     * @param[in] point Query point \f$ P \in \mathbb{R}^N \f$.
     * @return Orthogonally projected point on this infinite line.
     */
    Vector<T, N> getProjection(Vector<T, N> const& point) const override {
        Vector<T, N> direction = getDirection();
        T t = direction * (point - this->start) / direction.square();
        return this->start + direction * t;
    }

    /**
     * @brief Finds the closest point on this infinite line to a query point.
     * @details For an infinite line, the closest point coincides with the orthogonal projection @ref getProjection.
     * @param[in] point Query point \f$ P \in \mathbb{R}^N \f$.
     * @return Closest point on the line to @p point.
     */
    Vector<T, N> getClosestPoint(Vector<T, N> const& point) const override {
        return getProjection(point);
    }

    /**
     * @brief Checks if a given point lies on this infinite line within tolerance.
     * @details Evaluates the squared Euclidean distance from the query point to its orthogonal projection
     *          on the line, returning @c true if \f$ \|P - \text{proj}(P)\|^2 < 10^{-9} \f$.
     * @param[in] point Query point \f$ P \in \mathbb{R}^N \f$.
     * @return @c true if @p point lies on the line within numerical tolerance, @c false otherwise.
     */
    bool isInside(Vector<T, N> const& point) const override {
        return (point - getClosestPoint(point)).square() < T{1e-9};
    }
};

} // namespace GeometryLib
