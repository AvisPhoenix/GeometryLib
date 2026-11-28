/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Segment.hpp
 * @brief Representation of a bounded line segment in N-dimensional space.
 * @ingroup LinearObjects
 */

#include <GeometryLib/1-M/LinearObj.hpp>
#include <GeometryLib/Exceptions.hpp>

namespace GeometryLib {

/**
 * @brief Represents a bounded line segment in \f$ \mathbb{R}^N \f$ connecting two endpoints.
 * @details A segment is bounded between start point \f$ P_0 \in \mathbb{R}^N \f$ and end point
 *          \f$ P_1 \in \mathbb{R}^N \f$. Parametrically defined as:
 *          \f[
 *              S(t) = P_0 + t (P_1 - P_0), \quad t \in [0, 1]
 *          \f]
 *          Points along the segment represent convex combinations of \f$ P_0 \f$ and \f$ P_1 \f$.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 1).
 * @ingroup LinearObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API Segment : virtual public LinearObj<T, N> {
public:
    using LinearObj<T, N>::LinearObj;
    using LinearObj<T, N>::start;
    using LinearObj<T, N>::end;
    using LinearObj<T, N>::getDirection;

    /**
     * @brief Computes the orthogonal projection of a query point onto this line segment.
     * @details Evaluates the projection parameter:
     *          \f[
     *              t = \frac{\mathbf{d} \cdot (P - P_0)}{\|\mathbf{d}\|^2}
     *          \f]
     *          If \f$ t \notin [0, 1] \f$, the orthogonal projection falls outside the segment's
     *          bounds, in which case a @c std::out_of_range exception is thrown.
     * @param[in] point Query point \f$ P \in \mathbb{R}^N \f$.
     * @return Orthogonally projected point on the segment.
     * @throws std::out_of_range If the projection parameter \f$ t < 0 \f$ or \f$ t > 1 \f$.
     */
    Vector<T, N> getProjection(Vector<T, N> const& point) const override {
        Vector<T, N> direction = getDirection();
        T t = direction * (point - this->start) / direction.square();
        if (t < T{0} || t > T{1}) throw std::out_of_range("Projection is not inside the segment");
        return this->start + direction * t;
    }

    /**
     * @brief Finds the closest point on this segment to a query point.
     * @details Clamps the projection parameter \f$ t \f$ to the closed interval \f$ [0, 1] \f$:
     *          - If \f$ t < 0 \f$, returns start point \f$ P_0 \f$.
     *          - If \f$ t > 1 \f$, returns end point \f$ P_1 \f$.
     *          - Otherwise, returns the projected point \f$ P_0 + t \mathbf{d} \f$.
     * @param[in] point Query point \f$ P \in \mathbb{R}^N \f$.
     * @return Closest point lying on the segment.
     */
    Vector<T, N> getClosestPoint(Vector<T, N> const& point) const override {
        Vector<T, N> direction = getDirection();
        T t = direction * (point - this->start) / direction.square();
        if (t < T{0}) return this->start;
        if (t > T{1}) return this->end;
        return this->start + direction * t;
    }

    /**
     * @brief Checks if a given point lies within this line segment within tolerance.
     * @details Verifies that the projection parameter satisfies \f$ t \in [0, 1] \f$ and that
     *          the squared distance to the carrier line is within numerical tolerance \f$ (< 10^{-9}) \f$.
     * @param[in] point Query point \f$ P \in \mathbb{R}^N \f$.
     * @return @c true if @p point lies on the segment, @c false otherwise.
     */
    bool isInside(Vector<T, N> const& point) const override {
        Vector<T, N> direction = getDirection();
        T t = direction * (point - this->start) / direction.square();
        if (t < T{0} || t > T{1}) return false;
        return (point - (this->start + direction * t)).square() < T{1e-9}; 
    }
};

} // namespace GeometryLib
