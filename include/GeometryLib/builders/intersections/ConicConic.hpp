/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file ConicConic.hpp
 * @brief Sylvester resultant quartic polynomial solvers for intersections between general conic sections.
 * @ingroup Builders
 */

#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/2-M/CircleObj.hpp>
#include <GeometryLib/2-M/Conic.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/solvers/PolynomialSolver.hpp>
#include <GeometryLib/builders/intersections/ConicUtils.hpp>
#include <GeometryLib/builders/intersections/PlanePlane.hpp>
#include <GeometryLib/builders/intersections/LinearConic.hpp>
#include <vector>
#include <cmath>
#include <algorithm>

namespace GeometryLib {

    namespace detail {
        /**
         * @brief Evaluates the implicit conic polynomial \f$ Q(x, y) = A x^2 + B x y + C y^2 + D x + E y + F \f$.
         * @tparam T Floating-point scalar type.
         * @param[in] c Conic coefficients \f$ [A, B, C, D, E, F] \f$.
         * @param[in] x Local x coordinate.
         * @param[in] y Local y coordinate.
         * @return T Evaluated residual value.
         */
        template <Real T>
        inline T evalConic2D(const std::array<T, 6>& c, T x, T y) {
            return c[0]*x*x + c[1]*x*y + c[2]*y*y + c[3]*x + c[4]*y + c[5];
        }

        /**
         * @brief Tests if two sets of 2D conic coefficients are linearly dependent (proportional).
         * @tparam T Floating-point scalar type.
         * @param[in] c1 First coefficient vector.
         * @param[in] c2 Second coefficient vector.
         * @param[in] eps Comparison tolerance.
         * @return @c true if both coefficient vectors represent the identical geometric conic; @c false otherwise.
         */
        template <Real T>
        inline bool areCoeffsProportional(const std::array<T, 6>& c1, const std::array<T, 6>& c2, T eps = T{1e-7}) {
            T max1 = 0;
            for (T v : c1) max1 = std::max(max1, std::abs(v));
            T max2 = 0;
            for (T v : c2) max2 = std::max(max2, std::abs(v));
            if (max1 < eps || max2 < eps) return false;
            std::array<T, 6> n1, n2;
            for (std::size_t i = 0; i < 6; ++i) { n1[i] = c1[i] / max1; n2[i] = c2[i] / max2; }
            bool same = true, opp = true;
            for (std::size_t i = 0; i < 6; ++i) {
                if (std::abs(n1[i] - n2[i]) > eps) same = false;
                if (std::abs(n1[i] + n2[i]) > eps) opp = false;
            }
            return same || opp;
        }

        /**
         * @brief Computes the Sylvester resultant eliminating \f$ y \f$ from two bivariate quadratic equations.
         * @details By Bézout's theorem, two plane algebraic curves of degree 2 intersect in at most \f$ 2 \times 2 = 4 \f$ points.
         *          Expressing both equations as polynomials in \f$ y \f$:
         *          \f[
         *              C_i(x, y) = a_i y^2 + (b_{i1} x + b_{i0}) y + (c_{i2} x^2 + c_{i1} x + c_{i0}) = 0
         *          \f]
         *          The Sylvester resultant determinant \f$ \mathrm{Res}(C_1, C_2, y) \f$ expands to a degree-4 univariate
         *          polynomial in \f$ x \f$:
         *          \f[
         *              A_4 x^4 + A_3 x^3 + A_2 x^2 + A_1 x + A_0 = 0
         *          \f]
         *          whose real roots are computed analytically via Ferrari's method in @ref solvers::solveQuartic.
         * @tparam T Floating-point scalar type.
         * @param[in] c1 First conic coefficients.
         * @param[in] c2 Second conic coefficients.
         * @return std::vector<T> Real root candidates for coordinate \f$ x \f$.
         */
        template <Real T>
        inline std::vector<T> computeSylvesterQuarticX(const std::array<T, 6>& c1, const std::array<T, 6>& c2) {
            T a1 = c1[2], a2 = c2[2];

            T P2 = a1 * c2[0] - a2 * c1[0];
            T P1 = a1 * c2[3] - a2 * c1[3];
            T P0 = a1 * c2[5] - a2 * c1[5];

            T Q1 = a1 * c2[1] - a2 * c1[1];
            T Q0 = a1 * c2[4] - a2 * c1[4];

            T b11 = c1[1], b10 = c1[4];
            T b21 = c2[1], b20 = c2[4];
            T c12 = c1[0], c11 = c1[3], c10 = c1[5];
            T c22 = c2[0], c21 = c2[3], c20 = c2[5];

            T R3 = b11 * c22 - b21 * c12;
            T R2 = b11 * c21 + b10 * c22 - (b21 * c11 + b20 * c12);
            T R1 = b11 * c20 + b10 * c21 - (b21 * c10 + b20 * c11);
            T R0 = b10 * c20 - b20 * c10;

            T A4 = P2 * P2 - Q1 * R3;
            T A3 = T{2} * P2 * P1 - (Q1 * R2 + Q0 * R3);
            T A2 = T{2} * P2 * P0 + P1 * P1 - (Q1 * R1 + Q0 * R2);
            T A1 = T{2} * P1 * P0 - (Q1 * R0 + Q0 * R1);
            T A0 = P0 * P0 - Q0 * R0;

            return solvers::solveQuartic(A4, A3, A2, A1, A0);
        }

        /**
         * @brief Solves for 2D intersection points between two planar conic sections.
         * @tparam T Floating-point scalar type.
         * @param[in] c1 First conic coefficients.
         * @param[in] c2 Second conic coefficients.
         * @param[in] eps Residual tolerance threshold.
         * @return std::vector<Vector<T, 2>> List of unique real intersection points (up to 4).
         * @throws AreSameObject If both conics are identical.
         */
        template <Real T>
        inline std::vector<Vector<T, 2>> solveConicConic2D(const std::array<T, 6>& c1, const std::array<T, 6>& c2, T eps = T{1e-5}) {
            if (areCoeffsProportional(c1, c2)) throw AreSameObject();

            auto xRoots = computeSylvesterQuarticX(c1, c2);
            std::vector<Vector<T, 2>> pts;

            for (T x : xRoots) {
                T ay = c1[2];
                T by = c1[1] * x + c1[4];
                T cy = c1[0] * x * x + c1[3] * x + c1[5];
                auto yRoots1 = solvers::solveQuadratic(ay, by, cy);

                if (yRoots1.empty() || std::abs(ay) < T{1e-9}) {
                    T ay2 = c2[2];
                    T by2 = c2[1] * x + c2[4];
                    T cy2 = c2[0] * x * x + c2[3] * x + c2[5];
                    for (T y : solvers::solveQuadratic(ay2, by2, cy2)) yRoots1.push_back(y);
                }

                for (T y : yRoots1) {
                    if (std::abs(evalConic2D(c1, x, y)) < eps && std::abs(evalConic2D(c2, x, y)) < eps) {
                        pts.push_back(Vector<T, 2>{x, y});
                    }
                }
            }

            if (pts.empty()) {
                std::array<T, 6> c1_swp = {c1[2], c1[1], c1[0], c1[4], c1[3], c1[5]};
                std::array<T, 6> c2_swp = {c2[2], c2[1], c2[0], c2[4], c2[3], c2[5]};
                auto yRoots = computeSylvesterQuarticX(c1_swp, c2_swp);
                for (T y : yRoots) {
                    T ax = c1[0];
                    T bx = c1[1] * y + c1[3];
                    T cx = c1[2] * y * y + c1[4] * y + c1[5];
                    auto xRoots1 = solvers::solveQuadratic(ax, bx, cx);
                    if (xRoots1.empty() || std::abs(ax) < T{1e-9}) {
                        T ax2 = c2[0];
                        T bx2 = c2[1] * y + c2[3];
                        T cx2 = c2[2] * y * y + c2[4] * y + c2[5];
                        for (T x : solvers::solveQuadratic(ax2, bx2, cx2)) xRoots1.push_back(x);
                    }
                    for (T x : xRoots1) {
                        if (std::abs(evalConic2D(c1, x, y)) < eps && std::abs(evalConic2D(c2, x, y)) < eps) {
                            pts.push_back(Vector<T, 2>{x, y});
                        }
                    }
                }
            }

            std::vector<Vector<T, 2>> uniquePts;
            for (const auto& p : pts) {
                bool exists = false;
                for (const auto& u : uniquePts) {
                    if ((p - u).square() < eps * eps) { exists = true; break; }
                }
                if (!exists) uniquePts.push_back(p);
            }

            return uniquePts;
        }

        /**
         * @brief Generic N-dimensional intersection solver between any two conic sections.
         * @details Checks supporting planes:
         *          - If planes differ, computes intersection line \f$ L = P_1 \cap P_2 \f$, solves line-conic
         *            intersections on both curves, and matches common points.
         *          - If coplanar, transforms the second conic into the coordinate frame of the first via
         *            @ref transformConicToFrame, executes @ref solveConicConic2D, and lifts resulting points
         *            back to ambient space \f$ \mathbb{R}^N \f$ via @ref toWorld.
         * @tparam T Floating-point scalar type.
         * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
         * @tparam Conic1 First conic primitive type.
         * @tparam Conic2 Second conic primitive type.
         * @param[in] c1 First conic.
         * @param[in] c2 Second conic.
         * @return std::vector<Vector<T, N>> List of up to 4 real intersection points.
         * @throws NoIntersectionException If no intersection points exist.
         * @throws AreSameObject If both conics coincide.
         */
        template <Real T, std::size_t N, typename Conic1, typename Conic2>
        inline std::vector<Vector<T, N>> intersectConicConicGeneral(const Conic1& c1, const Conic2& c2) {
            Plane<T, N> p1 = extractPlane(c1);
            Plane<T, N> p2 = extractPlane(c2);

            if (p1 != p2) {
                Line<T, N> L = intersect(p1, p2);
                std::vector<Vector<T, N>> pts1, pts2;
                try { pts1 = intersect(L, c1); } catch (...) {}
                try { pts2 = intersect(L, c2); } catch (...) {}
                std::vector<Vector<T, N>> common;
                for (const auto& pt1 : pts1) {
                    for (const auto& pt2 : pts2) {
                        if ((pt1 - pt2).square() < T{1e-8}) common.push_back(pt1);
                    }
                }
                if (common.empty()) throw NoIntersectionException();
                return common;
            }

            Vector<T, N> orig1 = getConicOrigin(c1);
            Vector<T, N> e1_1 = c1.getE1();
            Vector<T, N> e2_1 = c1.getE2();

            Vector<T, N> orig2 = getConicOrigin(c2);
            Vector<T, N> e1_2 = c2.getE1();
            Vector<T, N> e2_2 = c2.getE2();

            auto coeffs1 = toConicCoeffs(c1);
            auto coeffs2_local = toConicCoeffs(c2);
            auto coeffs2_in1 = transformConicToFrame(coeffs2_local, orig2, e1_2, e2_2, orig1, e1_1, e2_1);

            auto pts2D = solveConicConic2D(coeffs1, coeffs2_in1);
            if (pts2D.empty()) throw NoIntersectionException();

            std::vector<Vector<T, N>> result;
            for (const auto& uv : pts2D) {
                result.push_back(toWorld(uv, orig1, e1_1, e2_1));
            }
            return result;
        }
    } // namespace detail

    // =========================================================================
    // Ellipse <-> Ellipse
    // =========================================================================

    /**
     * @brief Computes real intersection points between two ellipses.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] e1 First ellipse.
     * @param[in] e2 Second ellipse.
     * @return std::vector<Vector<T, N>> List of up to 4 real intersection points.
     * @throws NoIntersectionException If ellipses do not intersect.
     * @throws AreSameObject If ellipses are identical.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& e1, const Ellipse<T, N>& e2) {
        return detail::intersectConicConicGeneral<T, N>(e1, e2);
    }

    // =========================================================================
    // Ellipse <-> Hyperbola
    // =========================================================================

    /**
     * @brief Computes real intersection points between an ellipse and a hyperbola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] e Ellipse primitive.
     * @param[in] h Hyperbola primitive.
     * @return std::vector<Vector<T, N>> List of up to 4 intersection points.
     * @throws NoIntersectionException If primitives do not intersect.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& e, const Hyperbola<T, N>& h) {
        return detail::intersectConicConicGeneral<T, N>(e, h);
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& h, const Ellipse<T, N>& e) {
        return intersect(e, h);
    }

    // =========================================================================
    // Ellipse <-> Parabola
    // =========================================================================

    /**
     * @brief Computes real intersection points between an ellipse and a parabola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] e Ellipse primitive.
     * @param[in] p Parabola primitive.
     * @return std::vector<Vector<T, N>> List of up to 4 intersection points.
     * @throws NoIntersectionException If primitives do not intersect.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& e, const Parabola<T, N>& p) {
        return detail::intersectConicConicGeneral<T, N>(e, p);
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Parabola<T, N>& p, const Ellipse<T, N>& e) {
        return intersect(e, p);
    }

    // =========================================================================
    // Ellipse <-> Conic / Conic2D
    // =========================================================================

    /**
     * @brief Computes real intersection points between an ellipse and a general conic.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] e Ellipse primitive.
     * @param[in] c General conic section.
     * @return std::vector<Vector<T, N>> List of up to 4 intersection points.
     * @throws NoIntersectionException If primitives do not intersect.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& e, const Conic<T, N>& c) {
        return detail::intersectConicConicGeneral<T, N>(e, c);
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Conic<T, N>& c, const Ellipse<T, N>& e) {
        return intersect(e, c);
    }

    // =========================================================================
    // Hyperbola <-> Hyperbola
    // =========================================================================

    /**
     * @brief Computes real intersection points between two hyperbolas.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] h1 First hyperbola.
     * @param[in] h2 Second hyperbola.
     * @return std::vector<Vector<T, N>> List of up to 4 intersection points.
     * @throws NoIntersectionException If hyperbolas do not intersect.
     * @throws AreSameObject If hyperbolas coincide.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& h1, const Hyperbola<T, N>& h2) {
        return detail::intersectConicConicGeneral<T, N>(h1, h2);
    }

    // =========================================================================
    // Hyperbola <-> Parabola
    // =========================================================================

    /**
     * @brief Computes real intersection points between a hyperbola and a parabola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] h Hyperbola primitive.
     * @param[in] p Parabola primitive.
     * @return std::vector<Vector<T, N>> List of up to 4 intersection points.
     * @throws NoIntersectionException If primitives do not intersect.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& h, const Parabola<T, N>& p) {
        return detail::intersectConicConicGeneral<T, N>(h, p);
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Parabola<T, N>& p, const Hyperbola<T, N>& h) {
        return intersect(h, p);
    }

    // =========================================================================
    // Hyperbola <-> Conic
    // =========================================================================

    /**
     * @brief Computes real intersection points between a hyperbola and a general conic.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] h Hyperbola primitive.
     * @param[in] c General conic section.
     * @return std::vector<Vector<T, N>> List of up to 4 intersection points.
     * @throws NoIntersectionException If primitives do not intersect.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& h, const Conic<T, N>& c) {
        return detail::intersectConicConicGeneral<T, N>(h, c);
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Conic<T, N>& c, const Hyperbola<T, N>& h) {
        return intersect(h, c);
    }

    // =========================================================================
    // Parabola <-> Parabola
    // =========================================================================

    /**
     * @brief Computes real intersection points between two parabolas.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] p1 First parabola.
     * @param[in] p2 Second parabola.
     * @return std::vector<Vector<T, N>> List of up to 4 intersection points.
     * @throws NoIntersectionException If parabolas do not intersect.
     * @throws AreSameObject If parabolas coincide.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Parabola<T, N>& p1, const Parabola<T, N>& p2) {
        return detail::intersectConicConicGeneral<T, N>(p1, p2);
    }

    // =========================================================================
    // Parabola <-> Conic
    // =========================================================================

    /**
     * @brief Computes real intersection points between a parabola and a general conic.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] p Parabola primitive.
     * @param[in] c General conic section.
     * @return std::vector<Vector<T, N>> List of up to 4 intersection points.
     * @throws NoIntersectionException If primitives do not intersect.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Parabola<T, N>& p, const Conic<T, N>& c) {
        return detail::intersectConicConicGeneral<T, N>(p, c);
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Conic<T, N>& c, const Parabola<T, N>& p) {
        return intersect(p, c);
    }

    // =========================================================================
    // Conic <-> Conic
    // =========================================================================

    /**
     * @brief Computes real intersection points between two general conic sections.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c1 First general conic section.
     * @param[in] c2 Second general conic section.
     * @return std::vector<Vector<T, N>> List of up to 4 intersection points.
     * @throws NoIntersectionException If conics do not intersect.
     * @throws AreSameObject If conics coincide.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Conic<T, N>& c1, const Conic<T, N>& c2) {
        return detail::intersectConicConicGeneral<T, N>(c1, c2);
    }

} // namespace GeometryLib
