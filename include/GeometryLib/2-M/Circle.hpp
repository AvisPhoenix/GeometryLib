/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Circle.hpp
 * @brief Representation of a full circle embedded in N-dimensional space.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/2-M/CircleObj.hpp>
#include <GeometryLib/2-M/CircleConstructionUtils.hpp>
#include <numbers>

namespace GeometryLib {

/**
 * @brief Represents a static full 2-manifold circle embedded in N-dimensional space (\f$ \mathbb{R}^N \f$).
 * @details Defined by a center \f$ \mathbf{c} \in \mathbb{R}^N \f$, radius \f$ r > 0 \f$, and
 *          orthonormal planar basis vectors \f$ \mathbf{e}_1, \mathbf{e}_2 \f$.
 *          Perimeter points are parameterized by \f$ C(\theta) = \mathbf{c} + r \cos\theta \mathbf{e}_1 + r \sin\theta \mathbf{e}_2 \f$
 *          for \f$ \theta \in [0, 2\pi) \f$.
 *          Boundary circumference is \f$ 2\pi r \f$ and enclosed area is \f$ \pi r^2 \f$.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API Circle : virtual public CircleObj<T, N> {
public:
    /**
     * @brief Constructs a circle passing through three non-collinear boundary points.
     * @param[in] a First point on the circumference.
     * @param[in] b Second point on the circumference.
     * @param[in] c Third point on the circumference.
     * @throws RepeatedPointsException If any two points coincide.
     * @throws ItIsALineException If the three points are collinear.
     */
    Circle(const Vector<T, N>& a, const Vector<T, N>& b, const Vector<T, N>& c) 
        : Circle(CircleConstructionUtils::computeFromThreePoints(a, b, c)) {}

    /**
     * @brief Constructs a circle from explicit center, radius, and orthonormal planar basis vectors.
     * @param[in] center Center point coordinate vector \f$ \mathbf{c} \in \mathbb{R}^N \f$.
     * @param[in] radius Radius scalar value \f$ r > 0 \f$.
     * @param[in] e1 First orthonormal planar basis vector \f$ \mathbf{e}_1 \f$.
     * @param[in] e2 Second orthonormal planar basis vector \f$ \mathbf{e}_2 \f$.
     */
    Circle(const Vector<T, N>& center, T radius, const Vector<T, N>& e1, const Vector<T, N>& e2) 
        : CircleObj<T, N>(center, radius, e1, e2) {}

    /**
     * @brief Constructs a circle from a precomputed geometric parameter structure.
     * @param[in] params @ref CircleGeometricParams containing center, radius, and planar basis.
     */
    Circle(const CircleGeometricParams<T, N>& params)
        : CircleObj<T, N>(params.center, params.radius, params.e1, params.e2) {}

    /**
     * @brief Finds the closest point on the circle circumference to an arbitrary query point in space.
     * @details Projects @p P onto the circle plane and normalizes radially to the perimeter radius @p r.
     *          If @p P projects exactly to the center, any perimeter point is returned.
     * @param[in] P Arbitrary query point in \f$ \mathbb{R}^N \f$.
     * @return Closest point lying on the circle circumference.
     */
    Vector<T, N> getClosestPoint(const Vector<T, N>& P) const override {
        Vector<T, N> rel = P - this->center;
        T proj1 = rel * this->e1;
        T proj2 = rel * this->e2;
        Vector<T, N> plane_rel = this->e1 * proj1 + this->e2 * proj2;
        T dist_in_plane = plane_rel.norm2();
        
        if (dist_in_plane < T{1e-12}) {
            // Point projects to center, any point on perimeter is equally close
            return this->center + this->e1 * this->getRadius();
        }
        return this->center + plane_rel * (this->getRadius() / dist_in_plane);
    }

    /**
     * @brief Tests if a query point lies strictly in the interior disk of the circle.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @return @c true if point lies on the plane and within distance \f$ < r \f$ from center, @c false otherwise.
     */
    bool isInside(const Vector<T, N>& P) const override {
        if (!this->isOnPlane(P)) return false;
        T r_in = this->getRadius() - T{1e-8};
        if (r_in <= T{0}) return false;
        return (P - this->center).square() < r_in * r_in;
    }

    /**
     * @brief Tests if a query point is contained in the closed circular disk (boundary or interior).
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @return @c true if point lies on the circle plane within distance \f$ \le r \f$ from center, @c false otherwise.
     */
    bool contains(const Vector<T, N>& P) const override {
        if (!this->isOnPlane(P)) return false;
        T r_out = this->getRadius() + T{1e-8};
        return (P - this->center).square() <= r_out * r_out;
    }

    /**
     * @brief Computes the perimeter circumference of the circle.
     * @details Evaluates \f$ C = 2\pi r \f$.
     * @return Circumference scalar value.
     */
    T getLength() const override {
        return T{2} * std::numbers::pi_v<T> * this->getRadius();
    }

    /**
     * @brief Computes the enclosed area of the circle disk.
     * @details Evaluates \f$ A = \pi r^2 \f$.
     * @return Enclosed disk area scalar value.
     */
    T getArea() const override {
        T radius = this->getRadius();
        return std::numbers::pi_v<T> * radius * radius;
    }
};

} // namespace GeometryLib
