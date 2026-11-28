/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file CircleObj.hpp
 * @brief Abstract base class interface for circular geometric entities (circles and circular arcs).
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <cmath>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/2-M/CircleConstructionUtils.hpp>

namespace GeometryLib {

/**
 * @brief Abstract base class for planar circular objects embedded in N-dimensional space.
 * @details Represents a circle or circular arc with center \f$ \mathbf{c} \in \mathbb{R}^N \f$,
 *          radius \f$ r > 0 \f$, and orthonormal planar basis vectors \f$ \{\mathbf{e}_1, \mathbf{e}_2\} \f$.
 *          Points on the perimeter are parameterized by angle \f$ \theta \f$:
 *          \f[
 *              C(\theta) = \mathbf{c} + r \cos(\theta) \mathbf{e}_1 + r \sin(\theta) \mathbf{e}_2
 *          \f]
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API CircleObj {
public:
    /**
     * @brief Constructs a circular object from explicit center, radius, and planar basis vectors.
     * @param[in] center Center point coordinate vector \f$ \mathbf{c} \in \mathbb{R}^N \f$.
     * @param[in] radius Radius scalar value \f$ r > 0 \f$.
     * @param[in] e1 First orthonormal planar basis vector \f$ \mathbf{e}_1 \f$.
     * @param[in] e2 Second orthonormal planar basis vector \f$ \mathbf{e}_2 \f$.
     */
    CircleObj(const Vector<T, N>& center, T radius, const Vector<T, N>& e1, const Vector<T, N>& e2)
        : center(center), radius(radius), e1(e1), e2(e2) {}

    /**
     * @brief Constructs a circular object from a precomputed parameter structure.
     * @param[in] params @ref CircleGeometricParams containing center, radius, and orthonormal basis.
     */
    CircleObj(const CircleGeometricParams<T, N>& params)
        : center(params.center), radius(params.radius), e1(params.e1), e2(params.e2) {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~CircleObj() = default;

    /**
     * @brief Retrieves the center point of the circular object.
     * @return Center coordinate vector \f$ \mathbf{c} \f$.
     */
    virtual Vector<T, N> getCenter() const { return center; }

    /**
     * @brief Retrieves the radius of the circular object.
     * @return Radius scalar value \f$ r \f$.
     */
    virtual T getRadius() const { return radius; }

    /**
     * @brief Retrieves the first planar basis vector.
     * @return Const reference to basis vector \f$ \mathbf{e}_1 \f$.
     */
    virtual Vector<T, N> const& getE1() const { return e1; }

    /**
     * @brief Retrieves the second planar basis vector.
     * @return Const reference to basis vector \f$ \mathbf{e}_2 \f$.
     */
    virtual Vector<T, N> const& getE2() const { return e2; }

    /**
     * @brief Evaluates a point on the circular perimeter at polar angle @p angle.
     * @param[in] angle In-plane parameter angle \f$ \theta \f$ in radians.
     * @return Coordinate vector \f$ \mathbf{c} + r \cos(\theta) \mathbf{e}_1 + r \sin(\theta) \mathbf{e}_2 \f$.
     */
    virtual Vector<T, N> getPoint(T angle) const { return center + e1 * std::cos(angle) + e2 * std::sin(angle); }

    /**
     * @brief Computes the closest point on the circular perimeter/arc to a given query point.
     * @param[in] P Arbitrary query point in \f$ \mathbb{R}^N \f$.
     * @return Closest point lying on this circular geometry.
     */
    virtual Vector<T, N> getClosestPoint(const Vector<T, N>& P) const = 0;

    /**
     * @brief Tests whether a query point lies strictly inside the interior disk of this object.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @return @c true if point lies in the interior disk, @c false otherwise.
     */
    virtual bool isInside(const Vector<T, N>& P) const = 0;

    /**
     * @brief Tests whether a query point lies on the circular perimeter within tolerance.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @return @c true if point lies on the boundary perimeter, @c false otherwise.
     */
    virtual bool isOnPerimeter(const Vector<T, N>& P) const {
        if (!isOnPlane(P)) return false;
        T dist_sq = (P - center).square();
        T r_min = (radius > T{1e-8}) ? (radius - T{1e-8}) : T{0};
        T r_max = radius + T{1e-8};
        return dist_sq >= r_min * r_min && dist_sq <= r_max * r_max;
    }

    /**
     * @brief Tests whether a query point lies on the perimeter or in the interior disk.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @return @c true if point is contained within the closed circular figure, @c false otherwise.
     */
    virtual bool contains(const Vector<T, N>& P) const {
        return isOnPerimeter(P) || isInside(P);
    }

    /**
     * @brief Computes the minimum Euclidean distance from a query point to the circular boundary.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @return Shortest Euclidean distance from @p P to the closest boundary point.
     */
    virtual T getDistance(const Vector<T, N>& P) const {
        Vector<T, N> closest = getClosestPoint(P);
        return (P - closest).norm2();
    }

    /**
     * @brief Computes the boundary length (circumference or arc length).
     * @return Non-negative arc length scalar value.
     */
    virtual T getLength() const = 0;

    /**
     * @brief Computes the enclosed area (disk area or circular sector area).
     * @return Enclosed area scalar value.
     */
    virtual T getArea() const = 0;

    /**
     * @brief Computes the normalized tangent direction vector at a boundary perimeter point.
     * @details Evaluates the perpendicular direction \f$ \mathbf{t} = -y \mathbf{e}_1 + x \mathbf{e}_2 \f$
     *          where \f$ (x, y) \f$ are the in-plane coordinates relative to center.
     * @param[in] P Boundary point lying on the perimeter.
     * @return Unit tangent vector in \f$ \mathbb{R}^N \f$.
     * @throws PointNotOnPerimeterException If @p P does not lie on the perimeter.
     */
    virtual Vector<T, N> getTangentDirection(const Vector<T, N>& P) const {
        if (!isOnPerimeter(P)) throw PointNotOnPerimeterException();
        Vector<T, N> radial = P - center;
        T x = radial * e1;
        T y = radial * e2;
        Vector<T, N> tangent = e2 * x - e1 * y;
        tangent.normalize();
        return tangent;
    }

protected:
    /** @brief Center coordinate vector \f$ \mathbf{c} \f$. */
    Vector<T, N> center;
    /** @brief Radius scalar value \f$ r \f$. */
    T radius;
    /** @brief Orthonormal planar basis vector \f$ \mathbf{e}_1 \f$. */
    Vector<T, N> e1;
    /** @brief Orthonormal planar basis vector \f$ \mathbf{e}_2 \f$. */
    Vector<T, N> e2;

    /**
     * @brief Checks if a point lies in the affine plane spanned by \f$ \{\mathbf{e}_1, \mathbf{e}_2\} \f$.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical coplanarity tolerance threshold.
     * @return @c true if point lies on the circle's plane, @c false otherwise.
     */
    bool isOnPlane(const Vector<T, N>& P, T epsilon = T{1e-12}) const {
        Vector<T, N> vector = P - center;
        T vNorm = vector.square();
        if (std::abs(vNorm) < epsilon) {
            return true;
        }
        T p1 = vector * e1;
        T p2 = vector * e2;
        T proj_sq = p1*p1 + p2*p2;
        return std::abs(vNorm - proj_sq) < epsilon;
    }
};

} // namespace GeometryLib
