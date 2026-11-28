/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file PlaneProjection.hpp
 * @brief Orthogonal projection utilities onto planar bases and 2D point containment tests.
 * @ingroup Core
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <vector>
#include <utility>
#include <cmath>
#include <cstddef>
#include <limits>

namespace GeometryLib::detail {

    /**
     * @brief Projects a point \f$ P \in \mathbb{R}^N \f$ onto a local 2D planar coordinate frame \f$ (\mathrm{origin}, \mathbf{e}_1, \mathbf{e}_2) \f$.
     * @details Computes displacement vector \f$ \mathbf{d} = P - \mathrm{origin} \f$, coordinates \f$ u = \mathbf{d} \cdot \mathbf{e}_1 \f$,
     *          and \f$ v = \mathbf{d} \cdot \mathbf{e}_2 \f$.
     *          For ambient dimensions \f$ N > 2 \f$, evaluates the squared out-of-plane residual:
     *          \f[
     *              \delta = \|\mathbf{d}\|^2 - (u^2 + v^2)
     *          \f]
     *          If \f$ \delta \ge \epsilon^2 \f$, marks @p onPlane as @c false; otherwise @c true.
     * @tparam T Floating-point coordinate scalar type.
     * @tparam N Dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] P The query point in \f$ \mathbb{R}^N \f$.
     * @param[in] origin Supporting plane origin anchor point.
     * @param[in] e1 First orthonormal basis vector spanning the plane.
     * @param[in] e2 Second orthonormal basis vector spanning the plane.
     * @param[in] epsilon Numerical tolerance threshold for planarity test.
     * @param[out] onPlane Output flag set to @c true if \f$ P \f$ lies within @p epsilon of the plane.
     * @return std::pair<T, T> Local 2D coordinates \f$ (u, v) \f$ in the plane frame.
     */
    template <typename T, std::size_t N>
    std::pair<T, T> projectToPlane(const Vector<T, N>& P,
                                   const Vector<T, N>& origin,
                                   const Vector<T, N>& e1,
                                   const Vector<T, N>& e2,
                                   T epsilon,
                                   bool& onPlane) {
        if constexpr (N == 2) {
            onPlane = true;
            Vector<T, N> d = P - origin;
            return { static_cast<T>(d * e1), static_cast<T>(d * e2) };
        } else {
            Vector<T, N> d = P - origin;
            T u = static_cast<T>(d * e1);
            T v = static_cast<T>(d * e2);
            T dNormSq = d.square();
            T projSq = u * u + v * v;
            T residual = dNormSq - projSq;
            if (residual < T{0}) {
                residual = T{0};
            }
            if (residual >= epsilon * epsilon) {
                onPlane = false;
            } else {
                onPlane = true;
            }
            return { u, v };
        }
    }

    /**
     * @brief Franklin's PNPOLY crossing-number point-in-polygon test in 2D.
     * @details Casts a horizontal ray from \f$ (u_0, v_0) \f$ towards \f$ +u \ (+\infty) \f$ and counts
     *          crossings with planar polygon boundary edges using Jordan curve theorem parity. An odd
     *          number of crossings indicates that the query point lies strictly in the interior.
     * @tparam T Floating-point coordinate scalar type.
     * @param[in] uv2d Ordered 2D vertices \f$ [(u_0, v_0), (u_1, v_1), \dots] \f$ forming the polygon contour.
     * @param[in] u0 Query point \f$ u \f$ coordinate in the local planar frame.
     * @param[in] v0 Query point \f$ v \f$ coordinate in the local planar frame.
     * @return @c true if the crossing count is odd (point is inside); @c false otherwise.
     */
    template <typename T>
    bool pnpolyCrossingTest(const std::vector<std::pair<T, T>>& uv2d, T u0, T v0) {
        const std::size_t n = uv2d.size();
        if (n < 3) return false;

        bool inside = false;
        for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
            const T ui = uv2d[i].first;
            const T vi = uv2d[i].second;
            const T uj = uv2d[j].first;
            const T vj = uv2d[j].second;

            if (((vi > v0) != (vj > v0)) &&
                (u0 < ui + (v0 - vi) * (uj - ui) / (vj - vi))) {
                inside = !inside;
            }
        }
        return inside;
    }

    /**
     * @brief Even-odd ray-conic intersection test for a general implicit 2D conic \f$ Q(u, v) = 0 \f$.
     * @details Evaluates the implicit conic polynomial:
     *          \f[
     *              Q(u, v) = A u^2 + B u v + C v^2 + D u + E v + F = 0
     *          \f]
     *          Along the horizontal test ray \f$ v = v_0 \f$ for \f$ u \ge u_0 \f$, this reduces to:
     *          \f[
     *              \alpha u^2 + \beta u + \gamma = 0
     *          \f]
     *          where:
     *          \f[
     *              \alpha = A, \quad \beta = B v_0 + D, \quad \gamma = C v_0^2 + E v_0 + F
     *          \f]
     *          Counts real roots \f$ u^* > u_0 + \epsilon \f$. If the crossing count is odd, returns @c true.
     * @tparam T Floating-point coordinate scalar type.
     * @param[in] A Coefficient of \f$ u^2 \f$.
     * @param[in] B Coefficient of \f$ u v \f$.
     * @param[in] C Coefficient of \f$ v^2 \f$.
     * @param[in] D Coefficient of \f$ u \f$.
     * @param[in] E Coefficient of \f$ v \f$.
     * @param[in] F Constant term.
     * @param[in] u0 Query point \f$ u \f$ coordinate in the local planar frame.
     * @param[in] v0 Query point \f$ v \f$ coordinate in the local planar frame.
     * @param[in] epsilon Numerical tolerance threshold for root detection.
     * @return @c true if the horizontal ray crosses the conic boundary an odd number of times; @c false otherwise.
     */
    template <typename T>
    bool conicRayEvenOdd(T A, T B, T C, T D, T E, T F, T u0, T v0, T epsilon = T{1e-9}) {
        const T alpha = A;
        const T beta = B * v0 + D;
        const T gamma = C * v0 * v0 + E * v0 + F;

        int crossings = 0;

        // Linear case: alpha == 0
        if (std::abs(alpha) < epsilon) {
            if (std::abs(beta) >= epsilon) {
                T uRoot = -gamma / beta;
                if (uRoot > u0 + epsilon) {
                    crossings++;
                }
            }
        } else {
            // Quadratic: alpha * u^2 + beta * u + gamma = 0
            T disc = beta * beta - T{4} * alpha * gamma;
            if (disc > epsilon * epsilon) { // Distinct roots
                T sqrtDisc = std::sqrt(disc);
                T u1 = (-beta - sqrtDisc) / (T{2} * alpha);
                T u2 = (-beta + sqrtDisc) / (T{2} * alpha);
                if (u1 > u0 + epsilon) crossings++;
                if (u2 > u0 + epsilon) crossings++;
            }
            // If disc is nearly 0 (tangent ray), it grazes the conic without entering/exiting,
            // so crossing count contribution is 0 or 2 (even), not changing parity.
        }

        return (crossings % 2) == 1;
    }

} // namespace GeometryLib::detail
