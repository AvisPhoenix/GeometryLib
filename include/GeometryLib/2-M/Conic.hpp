/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Conic.hpp
 * @brief Representation and algebraic classification of a general quadric conic section in N-dimensional space.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <array>
#include <cmath>
#include <utility>

namespace GeometryLib {

/**
 * @brief Geometric classification type of a general planar conic section.
 */
enum class ConicType {
    Ellipse,    ///< Non-degenerate ellipse (\f$ J > 0 \f$)
    Circle,     ///< Non-degenerate circular special case of ellipse (\f$ A = C, B = 0 \f$)
    Parabola,   ///< Non-degenerate parabola (\f$ J = 0 \f$)
    Hyperbola,  ///< Non-degenerate hyperbola (\f$ J < 0 \f$)
    Degenerate, ///< Degenerate conic (intersecting lines, single line, point, or empty set; \f$ \Delta = 0 \f$)
    Undefined   ///< Uninitialized or unclassifiable conic section
};

/**
 * @brief Represents a general algebraic quadric conic section embedded in an affine plane in N-dimensional space.
 * @details Defined by the general bivariate second-degree polynomial in local in-plane coordinates \f$ (x, y) \f$:
 *          \f[
 *              Q(x, y) = A x^2 + B x y + C y^2 + D x + E y + F = 0
 *          \f]
 *          with planar origin / center \f$ \mathbf{c} \in \mathbb{R}^N \f$ and orthonormal basis \f$ \{\mathbf{e}_1, \mathbf{e}_2\} \f$.
 *          Classification is determined via the invariant determinant \f$ \Delta \f$ of the full 3x3 matrix and
 *          the quadratic discriminant invariant \f$ J = A C - \frac{B^2}{4} \f$.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API Conic {
public:
    /**
     * @brief Constructs a general algebraic conic section from polynomial coefficients and planar frame.
     * @param[in] A Coefficient of \f$ x^2 \f$.
     * @param[in] B Coefficient of \f$ x y \f$.
     * @param[in] C Coefficient of \f$ y^2 \f$.
     * @param[in] D Coefficient of \f$ x \f$.
     * @param[in] E Coefficient of \f$ y \f$.
     * @param[in] F Constant term.
     * @param[in] center Anchor center point \f$ \mathbf{c} \in \mathbb{R}^N \f$.
     * @param[in] e1 First orthonormal in-plane basis vector \f$ \mathbf{e}_1 \f$.
     * @param[in] e2 Second orthonormal in-plane basis vector \f$ \mathbf{e}_2 \f$.
     */
    Conic(T A, T B, T C, T D, T E, T F,
          const Vector<T, N>& center, const Vector<T, N>& e1, const Vector<T, N>& e2)
        : A(A), B(B), C(C), D(D), E(E), F(F), center(center), e1(e1), e2(e2) {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~Conic() = default;

    /**
     * @brief Retrieves the array of polynomial coefficients \f$ [A, B, C, D, E, F] \f$.
     * @return std::array containing the six scalar coefficients.
     */
    std::array<T, 6> getCoefficients() const {
        return {A, B, C, D, E, F};
    }

    /**
     * @brief Classifies the conic section based on algebraic invariants \f$ \Delta \f$ and \f$ J \f$.
     * @details Evaluates determinant \f$ \Delta \f$ and quadratic discriminant \f$ J = A C - B^2/4 \f$.
     * @param[in] epsilon Numerical tolerance threshold.
     * @return Identified @ref ConicType.
     */
    ConicType getType(T epsilon = T{1e-8}) const {
        T delta = computeDelta();
        if (std::abs(delta) < epsilon) return ConicType::Degenerate;
        T J = A * C - B * B / T{4};
        if (J > epsilon) {
            if (std::abs(A - C) < epsilon && std::abs(B) < epsilon) return ConicType::Circle;
            return ConicType::Ellipse;
        }
        if (std::abs(J) < epsilon) return ConicType::Parabola;
        return ConicType::Hyperbola;
    }

    /**
     * @brief Tests whether a query point satisfies the algebraic quadratic curve equation \f$ |Q(x, y)| < \epsilon \f$.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance threshold.
     * @return @c true if point lies on the conic curve, @c false otherwise.
     */
    bool isOnConic(const Vector<T, N>& P, T epsilon = T{1e-8}) const {
        auto [x, y] = getLocalCoords(P);
        return std::abs(evalQuadratic(x, y)) < epsilon;
    }

    /**
     * @brief Retrieves the reference center coordinate vector.
     * @return Const reference to center \f$ \mathbf{c} \f$.
     */
    Vector<T, N> const& getCenter() const { return center; }

    /**
     * @brief Retrieves the first in-plane basis vector.
     * @return Const reference to basis vector \f$ \mathbf{e}_1 \f$.
     */
    Vector<T, N> const& getE1() const { return e1; }

    /**
     * @brief Retrieves the second in-plane basis vector.
     * @return Const reference to basis vector \f$ \mathbf{e}_2 \f$.
     */
    Vector<T, N> const& getE2() const { return e2; }

protected:
    /** @brief Coefficient of \f$ x^2 \f$. */
    T A;
    /** @brief Coefficient of \f$ x y \f$. */
    T B;
    /** @brief Coefficient of \f$ y^2 \f$. */
    T C;
    /** @brief Coefficient of \f$ x \f$. */
    T D;
    /** @brief Coefficient of \f$ y \f$. */
    T E;
    /** @brief Constant coefficient. */
    T F;
    /** @brief Reference center point \f$ \mathbf{c} \f$. */
    Vector<T, N> center;
    /** @brief First in-plane basis vector \f$ \mathbf{e}_1 \f$. */
    Vector<T, N> e1;
    /** @brief Second in-plane basis vector \f$ \mathbf{e}_2 \f$. */
    Vector<T, N> e2;

    /**
     * @brief Projects point @p P into local coordinates \f$ (x, y) = ((P-\mathbf{c})\cdot\mathbf{e}_1, (P-\mathbf{c})\cdot\mathbf{e}_2) \f$.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @return Local coordinates pair \f$ (x, y) \f$.
     */
    std::pair<T, T> getLocalCoords(const Vector<T, N>& P) const {
        Vector<T, N> diff = P - center;
        return {diff * e1, diff * e2};
    }

    /**
     * @brief Evaluates quadratic polynomial value \f$ A x^2 + B x y + C y^2 + D x + E y + F \f$.
     * @param[in] x In-plane coordinate \f$ x \f$.
     * @param[in] y In-plane coordinate \f$ y \f$.
     * @return Computed scalar value.
     */
    T evalQuadratic(T x, T y) const {
        return A * x * x + B * x * y + C * y * y + D * x + E * y + F;
    }

    /**
     * @brief Computes the 3x3 determinant invariant \f$ \Delta \f$ of the quadric matrix.
     * @return Determinant scalar value.
     */
    T computeDelta() const {
        T term1 = A * (C * F - E * E / T{4});
        T term2 = B / T{2} * (E / T{2} * D / T{2} - B / T{2} * F);
        T term3 = D / T{2} * (B / T{2} * E / T{2} - C * D / T{2});
        return term1 - term2 + term3;
    }
};

} // namespace GeometryLib
