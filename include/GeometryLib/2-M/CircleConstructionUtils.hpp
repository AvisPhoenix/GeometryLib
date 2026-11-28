/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file CircleConstructionUtils.hpp
 * @brief Geometric construction utilities and parameter containers for circles and circular arcs.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/Config.hpp>
#include <cmath>
#include <utility>
#include <algorithm>

namespace GeometryLib {

/**
 * @brief Plain data structure encapsulating geometric parameters for circle construction.
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension.
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
struct CircleGeometricParams {
    /** @brief Center point coordinate vector in \f$ \mathbb{R}^N \f$. */
    Vector<T, N> center;
    /** @brief Radius scalar value \f$ r > 0 \f$. */
    T radius;
    /** @brief First orthonormal in-plane basis vector \f$ \mathbf{e}_1 \f$. */
    Vector<T, N> e1;
    /** @brief Second orthonormal in-plane basis vector \f$ \mathbf{e}_2 \f$. */
    Vector<T, N> e2;
};

/**
 * @brief Utility class providing geometric algorithms for circle circumcenters, basis construction, and point validation.
 * @ingroup PlanarObjects
 */
class GeometryLib_API CircleConstructionUtils {
public:
    /** @brief Default numerical tolerance threshold for geometric coincidence and collinearity checks. */
    static constexpr double DEFAULT_TOLERANCE = 1e-12;

    /**
     * @brief Computes circle parameters (circumcenter, radius, and orthonormal planar basis) from three non-collinear points.
     * @details Solves the 2D circumcenter system in the affine plane spanned by \f$ (\mathbf{b}-\mathbf{a}) \f$
     *          and \f$ (\mathbf{c}-\mathbf{a}) \f$.
     * @tparam T Floating-point scalar type satisfying the @ref Real concept.
     * @tparam N Spatial dimension.
     * @param[in] a First point on the circumference.
     * @param[in] b Second point on the circumference.
     * @param[in] c Third point on the circumference.
     * @return @ref CircleGeometricParams containing center, radius, and planar orthonormal basis.
     * @throws RepeatedPointsException If any two input points are coincident within tolerance.
     * @throws ItIsALineException If all three points are collinear.
     */
    template <Real T, std::size_t N>
    static CircleGeometricParams<T, N> computeFromThreePoints(const Vector<T, N>& a, const Vector<T, N>& b, const Vector<T, N>& c) {
        validatePoints(a, b, c);
        Vector<T, N> center = calculateCircumcenter(a, b, c);
        T radius = (a - center).norm2();
        auto [e1, e2] = calculateBasis(a, b, c, center);
        return {center, radius, e1, e2};
    }

    /**
     * @brief Normalizes and orthogonalizes two non-collinear vectors to produce an orthonormal planar basis via Gram-Schmidt.
     * @tparam T Floating-point scalar type satisfying the @ref Real concept.
     * @tparam N Spatial dimension.
     * @param[in] v1 First spanning vector.
     * @param[in] v2 Second spanning vector.
     * @return Pair of orthonormal unit vectors \f$ \{\mathbf{e}_1, \mathbf{e}_2\} \f$.
     * @throws std::invalid_argument If \f$ \mathbf{v}_1 \f$ and \f$ \mathbf{v}_2 \f$ are collinear.
     */
    template <Real T, std::size_t N>
    static std::pair<Vector<T, N>, Vector<T, N>> computeOrthonormalBasis(const Vector<T, N>& v1, const Vector<T, N>& v2) {
        Vector<T, N> e1 = v1;
        e1.normalize();
        Vector<T, N> e2 = v2 - e1 * (v2 * e1);
        if (e2.square() < T{DEFAULT_TOLERANCE}) {
             throw std::invalid_argument("Vectors are collinear, cannot form a basis");
        }
        e2.normalize();
        return {e1, e2};
    }

private:
    template <Real T, std::size_t N>
    static void validatePoints(const Vector<T, N>& a, const Vector<T, N>& b, const Vector<T, N>& c) {
        if ((b - a).square() < T{DEFAULT_TOLERANCE}) throw RepeatedPointsException('a', 'b');
        if ((c - a).square() < T{DEFAULT_TOLERANCE}) throw RepeatedPointsException('a', 'c');
        if ((b - c).square() < T{DEFAULT_TOLERANCE}) throw RepeatedPointsException('b', 'c');
    }

    template <Real T, std::size_t N>
    static Vector<T, N> calculateCircumcenter(const Vector<T, N>& a, const Vector<T, N>& b, const Vector<T, N>& c) {
        Vector<T, N> ba = b - a, ca = c - a;
        T d11 = ba * ba, d12 = ba * ca, d22 = ca * ca;
        T det = d11 * d22 - d12 * d12;
        if (std::abs(det) < T{DEFAULT_TOLERANCE}) throw ItIsALineException();
        T beta = (d11 * (d22 - d12)) / (T{2} * det);
        T alpha = T{0.5} * (1 - ((d12 * (d22 - d12)) / (det)));
        return a + ba * alpha + ca * beta;
    }

    template <Real T, std::size_t N>
    static std::pair<Vector<T, N>, Vector<T, N>> calculateBasis(const Vector<T, N>& a, const Vector<T, N>& b, const Vector<T, N>& c, const Vector<T, N>& center) {
        Vector<T, N> e1 = a - center;
        e1.normalize();
        Vector<T, N> e2 = b - center;
        e2 = e2 - e1 * (e2 * e1);
        if (e2.square() < T{DEFAULT_TOLERANCE}) {
            e2 = c - center;
            e2 = e2 - e1 * (e2 * e1);
        }
        e2.normalize();
        return {e1, e2};
    }
};

} // namespace GeometryLib
