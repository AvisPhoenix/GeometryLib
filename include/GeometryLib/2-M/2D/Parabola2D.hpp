/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Parabola2D.hpp
 * @brief Explicit 2D parabola specialization defined by focus and directrix line.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/2-M/Parabola.hpp>

namespace GeometryLib {

/**
 * @brief Explicit two-dimensional parabola specialization.
 * @details Represents a parabola specialized for the 2D Euclidean plane (\f$ \mathbb{R}^2 \f$).
 *          Defined as the geometric locus of points equidistant from a focal point
 *          \f$ \mathbf{F} \in \mathbb{R}^2 \f$ and a coplanar directrix line \f$ L \subset \mathbb{R}^2 \f$:
 *          \f[
 *              \{\mathbf{x} \in \mathbb{R}^2 : \|\mathbf{x} - \mathbf{F}\| = \text{dist}(\mathbf{x}, L)\}
 *          \f]
 *          In canonical Cartesian coordinates centered at the vertex \f$ (x_0, y_0)^T \f$ opening along the x-axis,
 *          the implicit algebraic equation is:
 *          \f[
 *              (y - y_0)^2 = 4 p (x - x_0)
 *          \f]
 *          where \f$ p = \frac{1}{2} \text{dist}(\mathbf{F}, L) \f$ is the focal parameter.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @ingroup PlanarObjects
 */
template <Real T>
class GeometryLib_API Parabola2D : public Parabola<T, 2> {
public:
    /**
     * @brief Constructs a 2D parabola from a focal point and a directrix line.
     * @param[in] focus 2D focus coordinate vector \f$ \mathbf{F} \in \mathbb{R}^2 \f$.
     * @param[in] directrix Coplanar 2D directrix line \f$ L \subset \mathbb{R}^2 \f$.
     */
    Parabola2D(const Vector<T, 2>& focus, const Line<T, 2>& directrix)
        : Parabola<T, 2>(focus, directrix) {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~Parabola2D() = default;
};

} // namespace GeometryLib
