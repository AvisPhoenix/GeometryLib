/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Plane3D.hpp
 * @brief Specialized 3D plane representation with surface normal computation.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/2-M/Plane.hpp>
#include <type_traits>

namespace GeometryLib {

/**
 * @brief Specialized 3-dimensional plane representation supporting normal-vector operations.
 * @details Extends @ref Plane<T, 3> with direct 3D cross-product normal evaluations:
 *          \f[
 *              \mathbf{n} = \mathbf{e}_1 \times \mathbf{e}_2
 *          \f]
 *          and normal-based coplanarity and parallelism tests in \f$ \mathbb{R}^3 \f$.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @ingroup PlanarObjects
 */
template <Real T>
class GeometryLib_API Plane3D : public Plane<T, 3> {
public:
    /**
     * @brief Constructs a 3D plane from an origin point and two directional basis vectors.
     * @param[in] p Origin point \f$ \mathbf{p}_0 \in \mathbb{R}^3 \f$.
     * @param[in] e1 First directional basis vector \f$ \mathbf{e}_1 \in \mathbb{R}^3 \f$.
     * @param[in] e2 Second directional basis vector \f$ \mathbf{e}_2 \in \mathbb{R}^3 \f$.
     * @throws std::invalid_argument If \f$ \mathbf{e}_1 \f$ and \f$ \mathbf{e}_2 \f$ are parallel.
     */
    Plane3D(Vector<T, 3> const& p, Vector<T, 3> const& e1, Vector<T, 3> const& e2)
        : Plane<T, 3>(p, e1, e2) {}

    /**
     * @brief Copy constructor from a generic 3D Plane.
     * @param[in] other Generic 3-dimensional plane.
     */
    Plane3D(Plane<T, 3> const& other)
        : Plane<T, 3>(other) {}

    /**
     * @brief Conversion constructor from a Plane of different spatial dimension.
     * @details Projects origin and basis vectors into 3D using dimension projection.
     * @tparam M Source spatial dimension (M != 3).
     * @param[in] other Source plane in M-dimensional space.
     */
    template <std::size_t M, typename std::enable_if<M != 3, int>::type = 0>
    Plane3D(Plane<T, M> const& other)
        : Plane<T, 3>(
            other.getOrigin().template project<3>(),
            other.getBasisE1().template project<3>(),
            other.getBasisE2().template project<3>()
        ) {}

    /**
     * @brief Computes the surface normal vector via cross product of basis vectors.
     * @details Evaluates \f$ \mathbf{n} = \mathbf{e}_1 \times \mathbf{e}_2 \f$.
     * @return 3D normal vector perpendicular to the plane.
     */
    Vector<T, 3> getNormal() const {
        Vector<T, 3> const& e1 = this->getBasisE1();
        Vector<T, 3> const& e2 = this->getBasisE2();
        Vector<T, 3> normal;
        normal[0] = e1[1] * e2[2] - e1[2] * e2[1];
        normal[1] = e1[2] * e2[0] - e1[0] * e2[2];
        normal[2] = e1[0] * e2[1] - e1[1] * e2[0];
        return normal;
    }

    /**
     * @brief Tests whether this 3D plane is parallel to another 3D plane using surface normals.
     * @param[in] other Another 3D plane to test against.
     * @param[in] epsilon Angular/numerical tolerance threshold.
     * @return @c true if normal vectors are collinear, @c false otherwise.
     */
    bool isParallel(const Plane3D& other, T epsilon = T{1e-9}) const {
        return getNormal().isParallel(other.getNormal(), static_cast<double>(epsilon));
    }

    /**
     * @brief Tests whether this 3D plane is parallel to a generic Plane<T, 3>.
     * @param[in] other Generic 3-dimensional plane.
     * @param[in] epsilon Angular/numerical tolerance threshold.
     * @return @c true if planes are parallel, @c false otherwise.
     */
    bool isParallel(const Plane<T, 3>& other, T epsilon = T{1e-9}) const {
        return isParallel(Plane3D(other), epsilon);
    }
};

} // namespace GeometryLib
