/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Plane.hpp
 * @brief Representation of a two-dimensional affine plane (2-manifold) in N-dimensional space.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Matrix.hpp>
#include <GeometryLib/solvers/SVDSolver.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <cmath>
#include <stdexcept>

namespace GeometryLib {

/**
 * @brief Represents an affine 2-manifold plane embedded in N-dimensional space (\f$ \mathbb{R}^N \f$).
 * @details Defined parametrically by an anchor origin \f$ \mathbf{p}_0 \in \mathbb{R}^N \f$ and two linearly
 *          independent directional basis vectors \f$ \mathbf{e}_1, \mathbf{e}_2 \in \mathbb{R}^N \f$:
 *          \f[
 *              P(u, v) = \mathbf{p}_0 + u \mathbf{e}_1 + v \mathbf{e}_2, \quad u, v \in \mathbb{R}
 *          \f]
 *          Orthogonal projection of an arbitrary point \f$ \mathbf{x} \in \mathbb{R}^N \f$ onto the plane
 *          is evaluated using the symmetric Gram matrix:
 *          \f[
 *              G = \begin{pmatrix} \mathbf{e}_1 \cdot \mathbf{e}_1 & \mathbf{e}_1 \cdot \mathbf{e}_2 \\ \mathbf{e}_2 \cdot \mathbf{e}_1 & \mathbf{e}_2 \cdot \mathbf{e}_2 \end{pmatrix}
 *          \f]
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API Plane {
public:
    /**
     * @brief Constructs an affine plane from an origin point and two directional basis vectors.
     * @param[in] p Origin point lying on the plane (\f$ \mathbf{p}_0 \f$).
     * @param[in] e1 First directional basis vector (\f$ \mathbf{e}_1 \f$).
     * @param[in] e2 Second directional basis vector (\f$ \mathbf{e}_2 \f$).
     * @throws std::invalid_argument If \f$ \mathbf{e}_1 \f$ and \f$ \mathbf{e}_2 \f$ are collinear (parallel).
     */
    Plane(Vector<T, N> const& p, Vector<T, N> const& e1, Vector<T, N> const& e2)
        : p(p), e1(e1), e2(e2) {
        if (e1.isParallel(e2)) {
            throw std::invalid_argument("Basis vectors e1 and e2 cannot be parallel.");
        }
    }

    /**
     * @brief Virtual destructor for polymorphic inheritance.
     */
    virtual ~Plane() = default;

    /**
     * @brief Retrieves the origin anchor point of the plane.
     * @return Const reference to origin coordinate vector \f$ \mathbf{p}_0 \f$.
     */
    Vector<T, N> const& getOrigin() const { return p; }
    
    /**
     * @brief Retrieves the first directional basis vector.
     * @return Const reference to basis vector \f$ \mathbf{e}_1 \f$.
     */
    Vector<T, N> const& getBasisE1() const { return e1; }
    
    /**
     * @brief Retrieves the second directional basis vector.
     * @return Const reference to basis vector \f$ \mathbf{e}_2 \f$.
     */
    Vector<T, N> const& getBasisE2() const { return e2; }

    /**
     * @brief Evaluates the plane at coordinates \f$ (u, v) \f$.
     * @param[in] u Parameter coefficient along \f$ \mathbf{e}_1 \f$.
     * @param[in] v Parameter coefficient along \f$ \mathbf{e}_2 \f$.
     * @return Coordinate vector \f$ \mathbf{p}_0 + u \mathbf{e}_1 + v \mathbf{e}_2 \f$ in \f$ \mathbb{R}^N \f$.
     */
    Vector<T, N> getPoint(T u, T v) const { return p + e1 * u + e2 * v; }    

    /**
     * @brief Computes the orthogonal projection of an arbitrary query point onto this plane.
     * @details Solves the normal equations using the Gram matrix of \f$ \{\mathbf{e}_1, \mathbf{e}_2\} \f$.
     * @param[in] point Query point in \f$ \mathbb{R}^N \f$.
     * @return Projected point lying on this plane.
     */
    virtual Vector<T, N> getProjection(Vector<T, N> const& point) const {
        Vector<T, N> v = point - p;
        
        T g11 = e1 * e1;
        T g12 = e1 * e2;
        T g22 = e2 * e2;
        
        T det = g11 * g22 - g12 * g12;
        if (std::abs(det) < T{1e-18}) return p; 
        
        T proj1 = v * e1;
        T proj2 = v * e2;
        
        T c1 = (g22 * proj1 - g12 * proj2) / det;
        T c2 = (g11 * proj2 - g12 * proj1) / det;
        
        return p + e1 * c1 + e2 * c2;
    }

    /**
     * @brief Finds the closest point on the plane to a given query point.
     * @details Equivalent to the orthogonal projection @ref getProjection for an unbounded plane.
     * @param[in] point Query point in \f$ \mathbb{R}^N \f$.
     * @return Closest point lying on the plane.
     */
    virtual Vector<T, N> getClosestPoint(Vector<T, N> const& point) const {
        return getProjection(point);
    }

    /**
     * @brief Tests if a displacement vector belongs to the linear subspace spanned by \f$ \{\mathbf{e}_1, \mathbf{e}_2\} \f$.
     * @param[in] v Query displacement vector in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance threshold for zero residual.
     * @return @c true if \f$ \mathbf{v} \in \text{span}\{\mathbf{e}_1, \mathbf{e}_2\} \f$, @c false otherwise.
     */
    bool isVectorInSpan(Vector<T, N> const& v, T epsilon = T{1e-9}) const {
        T g11 = e1 * e1;
        T g12 = e1 * e2;
        T g22 = e2 * e2;
        
        T det = g11 * g22 - g12 * g12;
        if (std::abs(det) < T{1e-18}) return false; // Should not happen for valid plane
        
        T proj1 = v * e1;
        T proj2 = v * e2;
        
        T c1 = (g22 * proj1 - g12 * proj2) / det;
        T c2 = (g11 * proj2 - g12 * proj1) / det;
        
        Vector<T, N> diff = v - (e1 * c1 + e2 * c2);
        return diff.square() < epsilon;
    }

    /**
     * @brief Tests whether a query point lies on the plane within numerical tolerance.
     * @param[in] point Query point in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance threshold.
     * @return @c true if the point lies on the plane, @c false otherwise.
     */
    virtual bool isInside(Vector<T, N> const& point, T epsilon = T{1e-9}) const {
        return isVectorInSpan(point - p, epsilon);
    }

    /**
     * @brief Tests whether this plane is parallel to another plane.
     * @details Two planes are parallel if the basis vectors of each span the same 2D linear subspace.
     * @param[in] other Plane to test parallelism against.
     * @param[in] epsilon Numerical tolerance threshold.
     * @return @c true if both planes are parallel, @c false otherwise.
     */
    bool isParallel(const Plane& other, T epsilon = T{1e-9}) const {
        return isVectorInSpan(other.e1, epsilon) && isVectorInSpan(other.e2, epsilon);
    }

    /**
     * @brief Equality comparison operator.
     * @details Two planes are equal if they are parallel and share the same affine manifold (contain each other's origin).
     * @param[in] other Plane to compare against.
     * @return @c true if planes are geometrically coincident, @c false otherwise.
     */
    bool operator==(const Plane& other) const {
        if (!isParallel(other)) return false;
        return isInside(other.p);
    }

    /**
     * @brief Inequality comparison operator.
     * @param[in] other Plane to compare against.
     * @return @c true if planes are not geometrically coincident, @c false otherwise.
     */
    bool operator!=(const Plane& other) const {
        return !isParallel(other) || !isInside(other.p);
    }   

protected:
    /**
     * @brief Origin anchor point \f$ \mathbf{p}_0 \f$.
     */
    Vector<T, N> p;

    /**
     * @brief First directional basis vector \f$ \mathbf{e}_1 \f$.
     */
    Vector<T, N> e1;

    /**
     * @brief Second directional basis vector \f$ \mathbf{e}_2 \f$.
     */
    Vector<T, N> e2;
};

} // namespace GeometryLib
