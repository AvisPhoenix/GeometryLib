/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file LinearConic.hpp
 * @brief Quadratic algebraic intersection solvers between 1-M linear primitives and 2-M conic sections.
 * @ingroup Builders
 */

#include <GeometryLib/1-M/LinearObj.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/1-M/Ray.hpp>
#include <GeometryLib/1-M/Segment.hpp>
#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/2-M/Conic.hpp>
#include <GeometryLib/2-M/2D/Conic2D.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/solvers/PolynomialSolver.hpp>
#include <GeometryLib/builders/intersections/ConicUtils.hpp>
#include <GeometryLib/builders/intersections/PlaneLine.hpp>
#include <vector>
#include <cmath>

namespace GeometryLib {

    namespace detail {
        template <Real T>
        inline bool checkLinearParam(const LinearObj<T, 2>&, T) { return true; }

        template <Real T, std::size_t N>
        inline bool isParamValid(const Line<T, N>&, T) { return true; }

        template <Real T, std::size_t N>
        inline bool isParamValid(const Ray<T, N>&, T t) { return t >= -T{1e-9}; }

        template <Real T, std::size_t N>
        inline bool isParamValid(const Segment<T, N>&, T t) { return t >= -T{1e-9} && t <= T{1} + T{1e-9}; }

        template <Real T, std::size_t N>
        inline bool isParamValid(const LinearObj<T, N>& obj, T t) {
            if (dynamic_cast<const Segment<T, N>*>(&obj)) return t >= -T{1e-9} && t <= T{1} + T{1e-9};
            if (dynamic_cast<const Ray<T, N>*>(&obj)) return t >= -T{1e-9};
            return true;
        }

        template <Real T, std::size_t N>
        inline bool isConicSatisfied(const Ellipse<T, N>& obj, const Vector<T, N>& p, T eps = T{1e-6}) {
            return obj.isOnPerimeter(p, eps);
        }

        template <Real T, std::size_t N>
        inline bool isConicSatisfied(const Hyperbola<T, N>& obj, const Vector<T, N>& p, T eps = T{1e-6}) {
            return obj.isOnHyperbola(p, eps);
        }

        template <Real T, std::size_t N>
        inline bool isConicSatisfied(const Parabola<T, N>& obj, const Vector<T, N>& p, T eps = T{1e-6}) {
            return obj.isOnParabola(p, eps);
        }

        template <Real T, std::size_t N>
        inline bool isConicSatisfied(const Conic<T, N>& obj, const Vector<T, N>& p, T eps = T{1e-6}) {
            return obj.isOnConic(p, eps);
        }

        /**
         * @brief Generic solver implementation for intersecting a 1-M linear primitive with any 2-M conic section.
         * @details Projects the linear object into the 2D local plane of the conic \f$ \mathbf{u}(t) = \mathbf{u}_0 + t \Delta \mathbf{u} \f$.
         *          Expands \f$ Q(\mathbf{u}(t)) = 0 \f$ into the scalar quadratic equation:
         *          \f[
         *              \alpha t^2 + \beta t + \gamma = 0
         *          \f]
         *          where:
         *          \f[
         *              \alpha = A (\Delta u)^2 + B (\Delta u)(\Delta v) + C (\Delta v)^2
         *          \f]
         *          \f[
         *              \beta = 2 A u_0 \Delta u + B (u_0 \Delta v + v_0 \Delta u) + 2 C v_0 \Delta v + D \Delta u + E \Delta v
         *          \f]
         *          \f[
         *              \gamma = A u_0^2 + B u_0 v_0 + C v_0^2 + D u_0 + E v_0 + F
         *          \f]
         *          Solves for real roots \f$ t \f$ via @ref solvers::solveQuadratic and filters against the primitive's parameter domain.
         * @tparam T Coordinate scalar type conforming to @ref Real.
         * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
         * @tparam ConicType Type of the conic primitive (Ellipse, Hyperbola, Parabola, or Conic).
         * @param[in] L Linear primitive.
         * @param[in] C Conic section object.
         * @param[in] origin Supporting plane origin.
         * @param[in] e1 First plane orthonormal basis vector.
         * @param[in] e2 Second plane orthonormal basis vector.
         * @param[in] coeffs Implicit 2D conic coefficients \f$ [A, B, C, D, E, F] \f$.
         * @return std::vector<Vector<T, N>> List of up to 2 real intersection points.
         * @throws NoIntersectionException If no real intersection points satisfy the domain constraints.
         */
        template <Real T, std::size_t N, typename ConicType>
        inline std::vector<Vector<T, N>> intersectLinearConicImpl(const LinearObj<T, N>& L,
                                                                 const ConicType& C,
                                                                 const Vector<T, N>& origin,
                                                                 const Vector<T, N>& e1,
                                                                 const Vector<T, N>& e2,
                                                                 const std::array<T, 6>& coeffs) {
            Plane<T, N> plane(origin, e1, e2);
            bool pStart = plane.isInside(L.getStart());
            bool pEnd = plane.isInside(L.getEnd());

            if (!pStart || !pEnd) {
                Line<T, N> line(L.getStart(), L.getEnd());
                Vector<T, N> p = intersect(plane, line);
                Vector<T, N> dir = L.getDirection();
                T len = dir.norm2();
                T t = (len > T{1e-12}) ? ((p - L.getStart()) * dir) / (len * len) : T{0};
                if (!isParamValid(L, t) || !isConicSatisfied(C, p)) {
                    throw NoIntersectionException();
                }
                return {p};
            }

            Vector<T, 2> u0 = toLocal2D(L.getStart(), origin, e1, e2);
            Vector<T, 2> du = toLocal2D(L.getEnd(), origin, e1, e2) - u0;

            T A = coeffs[0], B = coeffs[1], C_c = coeffs[2], D = coeffs[3], E = coeffs[4], F = coeffs[5];
            T alpha = A * du[0] * du[0] + B * du[0] * du[1] + C_c * du[1] * du[1];
            T beta = T{2} * A * u0[0] * du[0] + B * (u0[0] * du[1] + u0[1] * du[0]) + T{2} * C_c * u0[1] * du[1] + D * du[0] + E * du[1];
            T gamma = A * u0[0] * u0[0] + B * u0[0] * u0[1] + C_c * u0[1] * u0[1] + D * u0[0] + E * u0[1] + F;

            auto tRoots = solvers::solveQuadratic(alpha, beta, gamma);
            std::vector<Vector<T, N>> pts;
            for (T t : tRoots) {
                if (isParamValid(L, t)) {
                    Vector<T, N> p = L.getPoint(t);
                    if (isConicSatisfied(C, p, T{1e-5})) {
                        pts.push_back(p);
                    }
                }
            }
            if (pts.empty()) throw NoIntersectionException();
            return pts;
        }
    } // namespace detail

    // =========================================================================
    // Line / Ray / Segment / LinearObj <-> Ellipse
    // =========================================================================

    /**
     * @brief Computes intersection points between an infinite line and an ellipse.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Infinite line.
     * @param[in] C Ellipse primitive.
     * @return std::vector<Vector<T, N>> List of 1 or 2 intersection points.
     * @throws NoIntersectionException If line misses or is disjoint from the ellipse.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Line<T, N>& L, const Ellipse<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getCenter(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& C, const Line<T, N>& L) { return intersect(L, C); }

    /**
     * @brief Computes intersection points between a semi-infinite ray and an ellipse.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Semi-infinite ray.
     * @param[in] C Ellipse primitive.
     * @return std::vector<Vector<T, N>> List of valid intersection points.
     * @throws NoIntersectionException If ray misses the ellipse.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ray<T, N>& L, const Ellipse<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getCenter(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& C, const Ray<T, N>& L) { return intersect(L, C); }

    /**
     * @brief Computes intersection points between a finite segment and an ellipse.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Finite segment.
     * @param[in] C Ellipse primitive.
     * @return std::vector<Vector<T, N>> List of valid intersection points.
     * @throws NoIntersectionException If segment misses the ellipse.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Segment<T, N>& L, const Ellipse<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getCenter(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& C, const Segment<T, N>& L) { return intersect(L, C); }

    /**
     * @brief Computes intersection points between a polymorphic linear object and an ellipse.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Linear primitive (Line, Ray, or Segment).
     * @param[in] C Ellipse primitive.
     * @return std::vector<Vector<T, N>> List of valid intersection points.
     * @throws NoIntersectionException If no intersection points exist.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const LinearObj<T, N>& L, const Ellipse<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getCenter(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& C, const LinearObj<T, N>& L) { return intersect(L, C); }

    // =========================================================================
    // Line / Ray / Segment / LinearObj <-> Hyperbola
    // =========================================================================

    /**
     * @brief Computes intersection points between an infinite line and a hyperbola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Infinite line.
     * @param[in] C Hyperbola primitive.
     * @return std::vector<Vector<T, N>> List of up to 2 intersection points.
     * @throws NoIntersectionException If line misses the hyperbola branches.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Line<T, N>& L, const Hyperbola<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getCenter(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& C, const Line<T, N>& L) { return intersect(L, C); }

    /**
     * @brief Computes intersection points between a ray and a hyperbola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Semi-infinite ray.
     * @param[in] C Hyperbola primitive.
     * @return std::vector<Vector<T, N>> List of intersection points.
     * @throws NoIntersectionException If ray misses the hyperbola.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ray<T, N>& L, const Hyperbola<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getCenter(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& C, const Ray<T, N>& L) { return intersect(L, C); }

    /**
     * @brief Computes intersection points between a segment and a hyperbola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Finite segment.
     * @param[in] C Hyperbola primitive.
     * @return std::vector<Vector<T, N>> List of intersection points.
     * @throws NoIntersectionException If segment misses the hyperbola.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Segment<T, N>& L, const Hyperbola<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getCenter(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& C, const Segment<T, N>& L) { return intersect(L, C); }

    /**
     * @brief Computes intersection points between a polymorphic linear object and a hyperbola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Linear primitive.
     * @param[in] C Hyperbola primitive.
     * @return std::vector<Vector<T, N>> List of intersection points.
     * @throws NoIntersectionException If no intersection points exist.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const LinearObj<T, N>& L, const Hyperbola<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getCenter(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& C, const LinearObj<T, N>& L) { return intersect(L, C); }

    // =========================================================================
    // Line / Ray / Segment / LinearObj <-> Parabola
    // =========================================================================

    /**
     * @brief Computes intersection points between an infinite line and a parabola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Infinite line.
     * @param[in] C Parabola primitive.
     * @return std::vector<Vector<T, N>> List of up to 2 intersection points.
     * @throws NoIntersectionException If line misses the parabola.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Line<T, N>& L, const Parabola<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getVertex(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Parabola<T, N>& C, const Line<T, N>& L) { return intersect(L, C); }

    /**
     * @brief Computes intersection points between a ray and a parabola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Semi-infinite ray.
     * @param[in] C Parabola primitive.
     * @return std::vector<Vector<T, N>> List of intersection points.
     * @throws NoIntersectionException If ray misses the parabola.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ray<T, N>& L, const Parabola<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getVertex(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Parabola<T, N>& C, const Ray<T, N>& L) { return intersect(L, C); }

    /**
     * @brief Computes intersection points between a segment and a parabola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Finite segment.
     * @param[in] C Parabola primitive.
     * @return std::vector<Vector<T, N>> List of intersection points.
     * @throws NoIntersectionException If segment misses the parabola.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Segment<T, N>& L, const Parabola<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getVertex(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Parabola<T, N>& C, const Segment<T, N>& L) { return intersect(L, C); }

    /**
     * @brief Computes intersection points between a polymorphic linear object and a parabola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Linear primitive.
     * @param[in] C Parabola primitive.
     * @return std::vector<Vector<T, N>> List of intersection points.
     * @throws NoIntersectionException If no intersection points exist.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const LinearObj<T, N>& L, const Parabola<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getVertex(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Parabola<T, N>& C, const LinearObj<T, N>& L) { return intersect(L, C); }

    // =========================================================================
    // Line / Ray / Segment / LinearObj <-> Conic / Conic2D
    // =========================================================================

    /**
     * @brief Computes intersection points between an infinite line and a general conic section.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Infinite line.
     * @param[in] C General conic section.
     * @return std::vector<Vector<T, N>> List of up to 2 intersection points.
     * @throws NoIntersectionException If line misses the conic curve.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Line<T, N>& L, const Conic<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getCenter(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Conic<T, N>& C, const Line<T, N>& L) { return intersect(L, C); }

    /**
     * @brief Computes intersection points between a ray and a general conic section.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Semi-infinite ray.
     * @param[in] C General conic section.
     * @return std::vector<Vector<T, N>> List of intersection points.
     * @throws NoIntersectionException If ray misses the conic curve.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ray<T, N>& L, const Conic<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getCenter(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Conic<T, N>& C, const Ray<T, N>& L) { return intersect(L, C); }

    /**
     * @brief Computes intersection points between a segment and a general conic section.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Finite segment.
     * @param[in] C General conic section.
     * @return std::vector<Vector<T, N>> List of intersection points.
     * @throws NoIntersectionException If segment misses the conic curve.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Segment<T, N>& L, const Conic<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getCenter(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Conic<T, N>& C, const Segment<T, N>& L) { return intersect(L, C); }

    /**
     * @brief Computes intersection points between a polymorphic linear object and a general conic section.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Linear primitive (Line, Ray, Segment).
     * @param[in] C General conic section.
     * @return std::vector<Vector<T, N>> List of intersection points.
     * @throws NoIntersectionException If no intersection points exist.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const LinearObj<T, N>& L, const Conic<T, N>& C) {
        return detail::intersectLinearConicImpl(L, C, C.getCenter(), C.getE1(), C.getE2(), toConicCoeffs(C));
    }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Conic<T, N>& C, const LinearObj<T, N>& L) { return intersect(L, C); }

} // namespace GeometryLib
