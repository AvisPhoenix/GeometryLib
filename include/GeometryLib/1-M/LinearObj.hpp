/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file LinearObj.hpp
 * @brief Abstract base class interface for 1-manifold linear geometric entities.
 * @ingroup LinearObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Matrix.hpp>
#include <GeometryLib/solvers/SVDSolver.hpp>
#include <stdexcept>
#include <string>
#include <GeometryLib/Exceptions.hpp>

namespace GeometryLib {

/**
 * @brief Abstract base class representing a one-dimensional linear geometric object in N-dimensional space.
 * @details A 1-manifold linear object is defined parametrically by a start point (origin) \f$ P_0 \in \mathbb{R}^N \f$
 *          and an end point \f$ P_1 \in \mathbb{R}^N \f$, with direction vector \f$ \mathbf{d} = P_1 - P_0 \f$.
 *          Points along the linear object are parameterized by:
 *          \f[
 *              L(t) = P_0 + t \mathbf{d}
 *          \f]
 *          Concrete derived classes (@ref Line, @ref Ray, @ref Segment) restrict the parameter domain \f$ t \f$:
 *          - @ref Line : \f$ t \in (-\infty, \infty) \f$
 *          - @ref Ray : \f$ t \in [0, \infty) \f$
 *          - @ref Segment : \f$ t \in [0, 1] \f$
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 1).
 * @ingroup LinearObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API LinearObj {
public:
    /**
     * @brief Constructs a linear object defined by two distinct endpoints.
     * @param[in] start Start point (origin \f$ P_0 \f$) of the linear object.
     * @param[in] end Second reference point (\f$ P_1 \f$) defining the direction \f$ \mathbf{d} = P_1 - P_0 \f$.
     */
    LinearObj(Vector<T, N> const& start, Vector<T, N> const& end) : start(start), end(end) {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~LinearObj() = default;

    /**
     * @brief Retrieves the start point (origin) of the linear object.
     * @return Const reference to the start coordinate vector \f$ P_0 \f$.
     */
    Vector<T, N> const& getStart() const { return start; }

    /**
     * @brief Retrieves the secondary reference endpoint of the linear object.
     * @return Const reference to the endpoint coordinate vector \f$ P_1 \f$.
     */
    Vector<T, N> const& getEnd() const { return end; }

    /**
     * @brief Evaluates the linear object at parameter @p t.
     * @details Computes the point \f$ L(t) = P_0 + t (P_1 - P_0) \f$.
     * @param[in] t Real parameter value along the direction vector.
     * @return Coordinate vector of the evaluated point in \f$ \mathbb{R}^N \f$.
     */
    Vector<T, N> getPoint(T t) const { return start + getDirection() * t; }

    /**
     * @brief Computes the midpoint between the start and end reference points.
     * @details Evaluates \f$ L(0.5) = \frac{1}{2}(P_0 + P_1) \f$.
     * @return Coordinate vector of the midpoint.
     */
    Vector<T, N> getMiddle() const { return (start + end) * T{0.5}; }

    /**
     * @brief Computes the unnormalized direction vector of the linear object.
     * @details Evaluates \f$ \mathbf{d} = P_1 - P_0 \f$.
     * @return Direction displacement vector in \f$ \mathbb{R}^N \f$.
     */
    Vector<T, N> getDirection() const { return end - start; }

    /**
     * @brief Computes the Euclidean length (L2 norm) between start and end reference points.
     * @details Evaluates \f$ \|\mathbf{d}\|_2 = \|P_1 - P_0\|_2 \f$.
     * @return Non-negative Euclidean length as a scalar @p T.
     */
    T getLength() const { return getDirection().norm2(); }

    /**
     * @brief Finds the closest point on the linear object to an arbitrary query point in space.
     * @details Clamps the projection parameter \f$ t \f$ according to the specific domain
     *          of the concrete derived geometry (e.g. \f$ [0, 1] \f$ for Segment, \f$ [0, \infty) \f$ for Ray).
     * @param[in] point Arbitrary query point in \f$ \mathbb{R}^N \f$.
     * @return Closest point lying on this linear object.
     */
    virtual Vector<T, N> getClosestPoint(Vector<T, N> const& point) const = 0;

    /**
     * @brief Projects a query point orthogonally onto the underlying infinite linear carrier.
     * @details For bounded or semi-infinite objects, throws an exception if the orthogonal projection
     *          falls outside the valid parameter domain.
     * @param[in] point Arbitrary query point in \f$ \mathbb{R}^N \f$.
     * @return Orthogonal projection point on the linear object.
     * @throws std::out_of_range If the projection falls outside the valid domain of the linear object.
     */
    virtual Vector<T, N> getProjection(Vector<T, N> const& point) const = 0;

    /**
     * @brief Tests whether a given point lies within the linear object within numerical tolerance.
     * @param[in] point Query point in \f$ \mathbb{R}^N \f$.
     * @return @c true if the point lies on this linear object, @c false otherwise.
     */
    virtual bool isInside(Vector<T, N> const& point) const = 0;

    /**
     * @brief Computes the minimum Euclidean distance from a query point to this linear object.
     * @details Evaluates \f$ \text{dist}(P, \mathcal{L}) = \|P - \text{closestPoint}(P)\|_2 \f$.
     * @param[in] point Query point \f$ \mathbb{R}^N \f$.
     * @return Shortest Euclidean distance from the query point to this object.
     */
    T getDistance(Vector<T, N> const& point) const {
        return (point - getClosestPoint(point)).norm2();
    }

    /**
     * @brief Tests whether this linear object is parallel to another linear object.
     * @details Two linear objects are parallel if their direction vectors are linearly dependent (collinear).
     * @param[in] other Another linear object to test parallelism against.
     * @return @c true if directions are parallel, @c false otherwise.
     */
    bool isParallel(const LinearObj<T, N>& other) const {
        return getDirection().isParallel(other.getDirection());
    }

    /**
     * @brief Equality comparison operator.
     * @details Checks if both objects are collinear (parallel) and share the same geometric carrier line/manifold.
     * @param[in] other Linear object to compare against.
     * @return @c true if both linear objects are geometrically coincident, @c false otherwise.
     */
    bool operator==(const LinearObj<T, N>& other) const {
        if (isParallel(other)) {
            return isInside(other.getStart());
        }
        return false;
    }

    /**
     * @brief Inequality comparison operator.
     * @param[in] other Linear object to compare against.
     * @return @c true if linear objects are not geometrically coincident, @c false otherwise.
     */
    bool operator!=(const LinearObj<T, N>& other) const {
        return !isParallel(other) || !isInside(other.getStart());
    }

protected:
    /**
     * @brief Start reference point / origin \f$ P_0 \f$.
     */
    Vector<T, N> start;

    /**
     * @brief End reference point \f$ P_1 \f$.
     */
    Vector<T, N> end;
};

} // namespace GeometryLib
