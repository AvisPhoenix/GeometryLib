/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Circle2D.hpp
 * @brief Explicit 2D circle specialization with canonical Cartesian basis.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/2-M/Circle.hpp>

namespace GeometryLib {

/**
 * @brief Explicit two-dimensional Euclidean circle specialization.
 * @details Represents a circle specialized for the 2D Cartesian plane (\f$ \mathbb{R}^2 \f$).
 *          In standard 2D Cartesian coordinates, the circle satisfies the implicit algebraic equation:
 *          \f[
 *              (x - x_0)^2 + (y - y_0)^2 = r^2
 *          \f]
 *          or the parametric form:
 *          \f[
 *              C(\theta) = \begin{pmatrix} x_0 + r \cos\theta \\ y_0 + r \sin\theta \end{pmatrix}, \quad \theta \in [0, 2\pi)
 *          \f]
 *          where \f$ \mathbf{c} = (x_0, y_0)^T \f$ is the circle center and \f$ r > 0 \f$ is the radius.
 *
 *          Unlike general \f$ N \f$-dimensional circles, @ref Circle2D automatically initializes the in-plane
 *          orthonormal frame with the canonical basis:
 *          \f[
 *              \mathbf{e}_1 = \begin{pmatrix} 1 \\ 0 \end{pmatrix}, \quad \mathbf{e}_2 = \begin{pmatrix} 0 \\ 1 \end{pmatrix}
 *          \f]
 *          simplifying evaluation and avoiding arbitrary N-D coordinate frame projections.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @ingroup PlanarObjects
 */
template <Real T>
class GeometryLib_API Circle2D : public Circle<T, 2> {
public:
    /**
     * @brief Constructs a 2D circle from a center point and radius.
     * @param[in] center 2D center coordinate vector \f$ \mathbf{c} = (x_0, y_0)^T \f$.
     * @param[in] radius Positive radius scalar \f$ r > 0 \f$.
     */
    Circle2D(const Vector<T, 2>& center, T radius)
        : CircleObj<T, 2>(center, radius, Vector<T, 2>{1, 0}, Vector<T, 2>{0, 1}),
          Circle<T, 2>(center, radius, Vector<T, 2>{1, 0}, Vector<T, 2>{0, 1}) {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~Circle2D() = default;
};

} // namespace GeometryLib
