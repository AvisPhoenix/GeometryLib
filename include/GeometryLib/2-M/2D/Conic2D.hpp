/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Conic2D.hpp
 * @brief Explicit 2D general algebraic conic specialization with canonical Cartesian frame.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/2-M/Conic.hpp>

namespace GeometryLib {

/**
 * @brief Explicit two-dimensional general algebraic conic section.
 * @details Represents a general bivariate quadratic conic curve specialized for the 2D Euclidean plane (\f$ \mathbb{R}^2 \f$).
 *          Satisfies the general Cartesian implicit equation:
 *          \f[
 *              A x^2 + B x y + C y^2 + D x + E y + F = 0
 *          \f]
 *          Automatically initializes the planar anchor to the Cartesian origin \f$ (0, 0)^T \f$ and the
 *          basis to the canonical coordinate axes \f$ \mathbf{e}_1 = (1, 0)^T \f$ and \f$ \mathbf{e}_2 = (0, 1)^T \f$.
 *
 *          Inherits complete algebraic invariant classification (ellipse, circle, parabola, hyperbola, degenerate)
 *          via the matrix determinant invariants from @ref Conic<T, 2>.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @ingroup PlanarObjects
 */
template <Real T>
class GeometryLib_API Conic2D : public Conic<T, 2> {
public:
    /**
     * @brief Constructs a 2D algebraic conic from its six polynomial coefficients.
     * @param[in] A Coefficient of \f$ x^2 \f$.
     * @param[in] B Coefficient of \f$ x y \f$.
     * @param[in] C Coefficient of \f$ y^2 \f$.
     * @param[in] D Coefficient of \f$ x \f$.
     * @param[in] E Coefficient of \f$ y \f$.
     * @param[in] F Constant scalar term.
     */
    Conic2D(T A, T B, T C, T D, T E, T F)
        : Conic<T, 2>(A, B, C, D, E, F,
                      Vector<T, 2>{T{0}, T{0}},
                      Vector<T, 2>{T{1}, T{0}},
                      Vector<T, 2>{T{0}, T{1}}) {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~Conic2D() = default;
};

} // namespace GeometryLib
