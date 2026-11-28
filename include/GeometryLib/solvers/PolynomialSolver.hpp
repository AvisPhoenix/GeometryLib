/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file PolynomialSolver.hpp
 * @brief High-precision real root solvers for quadratic, cubic, and quartic polynomials.
 * @ingroup Solvers
 */

#include <vector>
#include <cmath>
#include <numbers>
#include <complex>
#include <algorithm>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {
namespace solvers {

    /**
     * @brief Solves a quadratic polynomial equation: \f$ a t^2 + b t + c = 0 \f$.
     * @details Employs Muller's stable quadratic formulation to prevent catastrophic cancellation:
     *          \f[
     *          q = -\frac{1}{2} (b + \operatorname{sgn}(b)\sqrt{b^2 - 4ac}), \quad t_1 = \frac{q}{a}, \quad t_2 = \frac{c}{q}
     *          \f]
     *          Returns real roots sorted in ascending order.
     * @tparam T Floating-point scalar type satisfying the @ref Real concept.
     * @param[in] a Quadratic term coefficient.
     * @param[in] b Linear term coefficient.
     * @param[in] c Constant term.
     * @param[in] eps Numerical zero tolerance for discriminant and coefficients (default: 1e-9).
     * @return @c std::vector<T> containing 0, 1, or 2 real roots sorted in ascending order.
     * @ingroup Solvers
     */
    template <Real T>
    std::vector<T> solveQuadratic(T a, T b, T c, T eps = T{1e-9}) {
        if (std::abs(a) < eps) {
            if (std::abs(b) < eps) return {};
            return {-c / b};
        }
        T discr = b * b - T{4} * a * c;
        if (discr < -eps) return {};
        if (std::abs(discr) <= eps) return {-b / (T{2} * a)};

        T sqrt_d = std::sqrt(std::max(T{0}, discr));
        T q = (b >= 0) ? T{-0.5} * (b + sqrt_d) : T{-0.5} * (b - sqrt_d);
        T r1 = q / a;
        T r2 = c / q;
        if (r1 > r2) std::swap(r1, r2);
        return {r1, r2};
    }

    /**
     * @brief Solves a cubic polynomial equation: \f$ a t^3 + b t^2 + c t + d = 0 \f$.
     * @details Reduces the equation to depressed cubic form \f$ x^3 + p x + q = 0 \f$ via substitution
     *          \f$ t = x - \frac{b}{3a} \f$. Evaluates the discriminant \f$ \Delta = \frac{q^2}{4} + \frac{p^3}{27} \f$:
     *          - \f$ \Delta > 0 \f$: One real root (Cardano's method).
     *          - \f$ \Delta = 0 \f$: Multiple real roots.
     *          - \f$ \Delta < 0 \f$: Three distinct real roots (Viète's trigonometric solution).
     * @tparam T Floating-point scalar type satisfying the @ref Real concept.
     * @param[in] a Cubic term coefficient.
     * @param[in] b Quadratic term coefficient.
     * @param[in] c Linear term coefficient.
     * @param[in] d Constant term.
     * @param[in] eps Numerical tolerance for discriminant and root deduplication (default: 1e-9).
     * @return @c std::vector<T> containing unique real roots sorted in ascending order.
     * @ingroup Solvers
     */
    template <Real T>
    std::vector<T> solveCubic(T a, T b, T c, T d, T eps = T{1e-9}) {
        if (std::abs(a) < eps) {
            return solveQuadratic(b, c, d, eps);
        }

        // Depressed cubic x^3 + p*x + q = 0 via t = x - b/(3a)
        T inv_a = T{1} / a;
        T b_a = b * inv_a;
        T c_a = c * inv_a;
        T d_a = d * inv_a;

        T p = c_a - (b_a * b_a) / T{3};
        T q = (T{2} * b_a * b_a * b_a) / T{27} - (b_a * c_a) / T{3} + d_a;
        T shift = b_a / T{3};

        T delta = (q * q) / T{4} + (p * p * p) / T{27};

        std::vector<T> roots;
        if (delta > eps) {
            T sqrt_delta = std::sqrt(delta);
            T u_term = -q / T{2} + sqrt_delta;
            T v_term = -q / T{2} - sqrt_delta;
            T u = (u_term >= 0) ? std::cbrt(u_term) : -std::cbrt(-u_term);
            T v = (v_term >= 0) ? std::cbrt(v_term) : -std::cbrt(-v_term);
            roots.push_back(u + v - shift);
        } else if (std::abs(delta) <= eps) {
            if (std::abs(p) <= eps) {
                roots.push_back(-shift);
            } else {
                T u = (q >= 0) ? -std::cbrt(q / T{2}) : std::cbrt(-q / T{2});
                roots.push_back(T{2} * u - shift);
                roots.push_back(-u - shift);
            }
        } else {
            // 3 distinct real roots: delta < -eps, p < 0
            T r = std::sqrt(- (p * p * p) / T{27});
            T cos_phi = std::clamp(-q / (T{2} * r), T{-1}, T{1});
            T phi = std::acos(cos_phi);
            T m = T{2} * std::sqrt(-p / T{3});
            constexpr T pi = std::numbers::pi_v<T>;
            roots.push_back(m * std::cos(phi / T{3}) - shift);
            roots.push_back(m * std::cos((phi + T{2} * pi) / T{3}) - shift);
            roots.push_back(m * std::cos((phi + T{4} * pi) / T{3}) - shift);
        }

        std::sort(roots.begin(), roots.end());
        roots.erase(std::unique(roots.begin(), roots.end(), [eps](T r1, T r2) {
            return std::abs(r1 - r2) < eps;
        }), roots.end());
        return roots;
    }

    namespace detail {
        /**
         * @brief Internal helper solving the general depressed quartic case via Ferrari's resolvent cubic.
         * @tparam T Floating-point scalar type satisfying @ref Real.
         * @param[in] alpha Coefficient of \f$ x^2 \f$ in depressed quartic.
         * @param[in] beta Coefficient of \f$ x \f$ in depressed quartic.
         * @param[in] gamma Constant term in depressed quartic.
         * @param[in] shift Coordinate shift \f$ \frac{b}{4a} \f$.
         * @param[in,out] roots Output vector collecting real roots.
         * @param[in] eps Numerical zero tolerance.
         */
        template <Real T>
        inline void solveFerrariCase(T alpha, T beta, T gamma, T shift, std::vector<T>& roots, T eps) {
            // beta != 0
            // Resolvent cubic for y: 8y^3 + 8alpha y^2 + (2alpha^2 - 8gamma)y - beta^2 = 0
            T rA = T{8};
            T rB = T{8} * alpha;
            T rC = T{2} * alpha * alpha - T{8} * gamma;
            T rD = -beta * beta;
            auto yRoots = solveCubic(rA, rB, rC, rD, eps);
            T y = yRoots.empty() ? T{0} : yRoots.back();
            for (T yr : yRoots) {
                if (T{2} * yr + alpha > 0) { y = yr; break; }
            }
            T val = T{2} * y + alpha;
            T W = std::sqrt(std::max(T{0}, val));
            if (std::abs(W) < eps) return;

            for (T x : solveQuadratic(T{1}, W, alpha + y - beta / (T{2} * W), eps)) roots.push_back(x - shift);
            for (T x : solveQuadratic(T{1}, -W, alpha + y + beta / (T{2} * W), eps)) roots.push_back(x - shift);
        }
    }

    /**
     * @brief Solves a quartic polynomial equation: \f$ a t^4 + b t^3 + c t^2 + d t + e = 0 \f$.
     * @details Reduces to depressed quartic \f$ x^4 + \alpha x^2 + \beta x + \gamma = 0 \f$ via
     *          \f$ t = x - \frac{b}{4a} \f$. Solves biquadratically when \f$ |\beta| < \text{eps} \f$,
     *          otherwise solves via Ferrari's method with a resolvent cubic.
     * @tparam T Floating-point scalar type satisfying the @ref Real concept.
     * @param[in] a Quartic term coefficient.
     * @param[in] b Cubic term coefficient.
     * @param[in] c Quadratic term coefficient.
     * @param[in] d Linear term coefficient.
     * @param[in] e Constant term.
     * @param[in] eps Numerical tolerance threshold for root deduplication (default: 1e-9).
     * @return @c std::vector<T> containing unique real roots sorted in ascending order.
     * @ingroup Solvers
     */
    template <Real T>
    std::vector<T> solveQuartic(T a, T b, T c, T d, T e, T eps = T{1e-9}) {
        if (std::abs(a) < eps) {
            return solveCubic(b, c, d, e, eps);
        }

        // Depressed quartic x^4 + alpha*x^2 + beta*x + gamma = 0 via t = x - b/(4a)
        T inv_a = T{1} / a;
        T B = b * inv_a;
        T C = c * inv_a;
        T D = d * inv_a;
        T E = e * inv_a;

        T shift = B / T{4};
        T alpha = C - (T{3} * B * B) / T{8};
        T beta = (B * B * B) / T{8} - (B * C) / T{2} + D;
        T gamma = -(T{3} * B * B * B * B) / T{256} + (B * B * C) / T{16} - (B * D) / T{4} + E;

        std::vector<T> roots;
        if (std::abs(beta) < eps) {
            // Biquadratic: z^2 + alpha*z + gamma = 0
            auto zRoots = solveQuadratic(T{1}, alpha, gamma, eps);
            for (T z : zRoots) {
                if (z > eps) {
                    T sqrt_z = std::sqrt(z);
                    roots.push_back(sqrt_z - shift);
                    roots.push_back(-sqrt_z - shift);
                } else if (std::abs(z) <= eps) {
                    roots.push_back(-shift);
                }
            }
        } else {
            detail::solveFerrariCase(alpha, beta, gamma, shift, roots, eps);
        }

        std::sort(roots.begin(), roots.end());
        roots.erase(std::unique(roots.begin(), roots.end(), [eps](T r1, T r2) {
            return std::abs(r1 - r2) < eps;
        }), roots.end());
        return roots;
    }

} // namespace solvers
} // namespace GeometryLib
