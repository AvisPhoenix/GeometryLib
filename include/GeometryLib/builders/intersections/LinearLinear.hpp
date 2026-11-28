/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file LinearLinear.hpp
 * @brief Exact analytical intersection solvers between 1-M linear primitives (Line, Ray, Segment).
 * @ingroup Builders
 */

#include <GeometryLib/1-M/LinearObj.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/1-M/Segment.hpp>
#include <GeometryLib/1-M/Ray.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/Matrix.hpp>
#include <GeometryLib/solvers/SVDSolver.hpp>
#include <vector>

namespace GeometryLib {

    template <typename T, std::size_t N>
    Vector<T, 2> getIntersectionParameters(const LinearObj<T, N>& l1, const LinearObj<T, N>& l2);

    template <typename T, std::size_t N>
    bool areOnSamePlane(const LinearObj<T, N>& l1, const LinearObj<T, N>& l2);

    /**
     * @brief Computes the intersection point between two infinite lines.
     * @details Solves the parametric linear equation \f$ \mathbf{s}_1 + t_1 \mathbf{d}_1 = \mathbf{s}_2 + t_2 \mathbf{d}_2 \f$.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] l1 First infinite line.
     * @param[in] l2 Second infinite line.
     * @return Vector<T, N> The intersection point.
     * @throws NoIntersectionException If lines are skew or parallel disjoint.
     * @throws OverlappingLinearObjectsException If lines are collinear and coincident.
     */
    template <typename T, std::size_t N>
    Vector<T, N> intersect(const Line<T, N>& l1, const Line<T, N>& l2) {
        Vector<T, 2> t = getIntersectionParameters(l1, l2);
        return l1.getStart() + l1.getDirection() * t[0];
    }

    /**
     * @brief Computes the intersection point between two finite segments.
     * @details Validates parameter domain bounds \f$ t_1, t_2 \in [0, 1] \f$.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] s1 First finite segment.
     * @param[in] s2 Second finite segment.
     * @return Vector<T, N> The intersection point.
     * @throws NoIntersectionException If lines do not intersect within segment intervals.
     * @throws OverlappingLinearObjectsException If segments overlap collinear along an interval.
     */
    template <typename T, std::size_t N>
    Vector<T, N> intersect(const Segment<T, N>& s1, const Segment<T, N>& s2) {
        Vector<T, 2> t = getIntersectionParameters(s1, s2);
        if (t[0] < T{0} || t[0] > T{1} || t[1] < T{0} || t[1] > T{1}) throw NoIntersectionException();
        return s1.getPoint(t[0]);
    }

    /**
     * @brief Computes the intersection point between two semi-infinite rays.
     * @details Validates non-negative parameter domains \f$ t_1 \ge 0 \f$ and \f$ t_2 \ge 0 \f$.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] r1 First ray.
     * @param[in] r2 Second ray.
     * @return Vector<T, N> The intersection point.
     * @throws NoIntersectionException If rays do not intersect in positive directions.
     * @throws OverlappingLinearObjectsException If rays overlap collinearly.
     */
    template <typename T, std::size_t N>
    Vector<T, N> intersect(const Ray<T, N>& r1, const Ray<T, N>& r2) {
        Vector<T, 2> t = getIntersectionParameters(r1, r2);
        if (t[0] < T{0} || t[1] < T{0}) throw NoIntersectionException();
        return r1.getPoint(t[0]);
    }

    /**
     * @brief Computes the intersection point between a finite segment and an infinite line.
     * @details Validates parameter bound \f$ t_1 \in [0, 1] \f$ on the segment.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] s1 Finite segment.
     * @param[in] l2 Infinite line.
     * @return Vector<T, N> The intersection point.
     * @throws NoIntersectionException If line misses the segment interval.
     * @throws OverlappingLinearObjectsException If segment is collinear with line.
     */
    template <typename T, std::size_t N>
    Vector<T, N> intersect(const Segment<T, N>& s1, const Line<T, N>& l2) {
        Vector<T, 2> t = getIntersectionParameters(s1, l2);
        if (t[0] < T{0} || t[0] > T{1}) throw NoIntersectionException();
        return s1.getPoint(t[0]);
    }

    /**
     * @brief Computes the intersection point between a finite segment and a ray.
     * @details Validates parameter bounds \f$ t_1 \in [0, 1] \f$ and \f$ t_2 \ge 0 \f$.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] s1 Finite segment.
     * @param[in] r2 Semi-infinite ray.
     * @return Vector<T, N> The intersection point.
     * @throws NoIntersectionException If intersection parameter lies outside bounds.
     * @throws OverlappingLinearObjectsException If collinear and overlapping.
     */
    template <typename T, std::size_t N>
    Vector<T, N> intersect(const Segment<T, N>& s1, const Ray<T, N>& r2) {
        Vector<T, 2> t = getIntersectionParameters(s1, r2);
        if (t[0] < T{0} || t[0] > T{1} || t[1] < T{0}) throw NoIntersectionException();
        return s1.getPoint(t[0]);
    }

    /**
     * @brief Computes the intersection point between a ray and an infinite line.
     * @details Validates parameter bound \f$ t_1 \ge 0 \f$ along the ray.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] r1 Semi-infinite ray.
     * @param[in] l2 Infinite line.
     * @return Vector<T, N> The intersection point.
     * @throws NoIntersectionException If intersection occurs behind the ray origin.
     * @throws OverlappingLinearObjectsException If collinear and overlapping.
     */
    template <typename T, std::size_t N>
    Vector<T, N> intersect(const Ray<T, N>& r1, const Line<T, N>& l2) {
        Vector<T, 2> t = getIntersectionParameters(r1, l2);
        if (t[0] < T{0}) throw NoIntersectionException();
        return r1.getPoint(t[0]);
    }

    /**
     * @brief Computes the intersection point between a ray and a segment (symmetric overload).
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] r1 Semi-infinite ray.
     * @param[in] s2 Finite segment.
     * @return Vector<T, N> The intersection point.
     */
    template <typename T, std::size_t N>
    Vector<T, N> intersect(const Ray<T, N>& r1, const Segment<T, N>& s2) {
        return intersect(s2, r1);
    }

    /**
     * @brief Computes the intersection point between an infinite line and a segment (symmetric overload).
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] l1 Infinite line.
     * @param[in] s2 Finite segment.
     * @return Vector<T, N> The intersection point.
     */
    template <typename T, std::size_t N>
    Vector<T, N> intersect(const Line<T, N>& l1, const Segment<T, N>& s2) {
        return intersect(s2, l1);
    }

    /**
     * @brief Computes the intersection point between an infinite line and a ray (symmetric overload).
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] l1 Infinite line.
     * @param[in] r2 Semi-infinite ray.
     * @return Vector<T, N> The intersection point.
     */
    template <typename T, std::size_t N>
    Vector<T, N> intersect(const Line<T, N>& l1, const Ray<T, N>& r2) {
        return intersect(r2, l1);
    }

    /**
     * @brief Solves the 2-parameter linear system for the intersection coordinates of two linear objects.
     * @details First verifies coplanarity via @ref areOnSamePlane. Constructs matrix
     *          \f$ A = (\mathbf{d}_1 \mid -\mathbf{d}_2) \f$ and rhs \f$ \mathbf{b} = \mathbf{s}_2 - \mathbf{s}_1 \f$.
     *          Computes rank via @ref solvers::SVDSolver.
     *          - If \f$ \mathrm{rank}(A) < 2 \f$, objects are parallel: throws @ref OverlappingLinearObjectsException
     *            if distance between them \f$ < 10^{-6} \f$, otherwise @ref NoIntersectionException.
     *          - If full rank, solves \f$ A \mathbf{x} = \mathbf{b} \f$ returning parameter vector \f$ (t_1, t_2)^T \f$.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] l1 First linear primitive.
     * @param[in] l2 Second linear primitive.
     * @return Vector<T, 2> Pair of parameter values \f$ (t_1, t_2) \f$.
     * @throws NoIntersectionException If objects are non-coplanar or parallel disjoint.
     * @throws OverlappingLinearObjectsException If objects are collinear.
     */
    template <typename T, std::size_t N>
    Vector<T, 2> getIntersectionParameters(const LinearObj<T, N>& l1, const LinearObj<T, N>& l2) {
        if(!areOnSamePlane(l1, l2)) throw NoIntersectionException();
        Vector<T, N> d1 = l1.getDirection();
        Vector<T, N> d2 = l2.getDirection();
        Vector<T, N> b = l2.getStart() - l1.getStart();
        Matrix<T, N, 2> A;
        A.setColumn(d1, 0);
        A.setColumn(d2 * T{-1}, 1);

        std::size_t rank = solvers::SVDSolver<T, N, 2>::getRank(A);

        if (rank < 2) {
            if (l1.getDistance(l2.getStart()) < 1e-6) throw OverlappingLinearObjectsException();
            throw NoIntersectionException();
        }

        Vector<T, 2> x = solvers::SVDSolver<T, N, 2>::solve(A, b);
        return x;
    }

    /**
     * @brief Computes the intersection point between two linear objects polymorphically.
     * @details Dispatches dynamically at runtime across Line, Segment, and Ray combinations via `dynamic_cast`.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] l1 First linear object.
     * @param[in] l2 Second linear object.
     * @return Vector<T, N> The intersection point.
     * @throws std::invalid_argument If the runtime derived type is unrecognized.
     * @throws NoIntersectionException If primitives do not intersect.
     */
    template <typename T, std::size_t N>
    Vector<T, N> intersect(const LinearObj<T, N>& l1, const LinearObj<T, N>& l2) {
        if (auto pL1 = dynamic_cast<const Line<T, N>*>(&l1)) {
            if (auto pL2 = dynamic_cast<const Line<T, N>*>(&l2)) return intersect(*pL1, *pL2);
            if (auto pS2 = dynamic_cast<const Segment<T, N>*>(&l2)) return intersect(*pL1, *pS2);
            if (auto pR2 = dynamic_cast<const Ray<T, N>*>(&l2)) return intersect(*pL1, *pR2);
        } else if (auto pS1 = dynamic_cast<const Segment<T, N>*>(&l1)) {
            if (auto pL2 = dynamic_cast<const Line<T, N>*>(&l2)) return intersect(*pS1, *pL2);
            if (auto pS2 = dynamic_cast<const Segment<T, N>*>(&l2)) return intersect(*pS1, *pS2);
            if (auto pR2 = dynamic_cast<const Ray<T, N>*>(&l2)) return intersect(*pS1, *pR2);
        } else if (auto pR1 = dynamic_cast<const Ray<T, N>*>(&l1)) {
            if (auto pL2 = dynamic_cast<const Line<T, N>*>(&l2)) return intersect(*pR1, *pL2);
            if (auto pS2 = dynamic_cast<const Segment<T, N>*>(&l2)) return intersect(*pR1, *pS2);
            if (auto pR2 = dynamic_cast<const Ray<T, N>*>(&l2)) return intersect(*pR1, *pR2);
        }
        throw std::invalid_argument("Unknown LinearObj type");
    }

    /**
     * @brief Tests whether two linear objects reside in the same 2D affine hyperplane.
     * @details Evaluates coplanarity by computing the determinant of the 3x3 Gram matrix
     *          of the displacement vector \f$ \mathbf{v} = \mathbf{s}_2 - \mathbf{s}_1 \f$
     *          and direction vectors \f$ \mathbf{d}_1, \mathbf{d}_2 \f$.
     *          Avoids exception overhead for parallel or skew configurations.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] l1 First linear object.
     * @param[in] l2 Second linear object.
     * @return @c true if both linear objects are coplanar; @c false otherwise.
     */
    template <typename T, std::size_t N>
    bool areOnSamePlane(const LinearObj<T, N>& l1, const LinearObj<T, N>& l2) {
        if constexpr (N == 2) {
            return true;
        } else {
            Vector<T, N> v = l2.getStart() - l1.getStart();
            Vector<T, N> d1 = l1.getDirection();
            Vector<T, N> d2 = l2.getDirection();

            T g00 = v * v;
            T g01 = v * d1;
            T g02 = v * d2;
            T g11 = d1 * d1;
            T g12 = d1 * d2;
            T g22 = d2 * d2;

            T det = g00 * (g11 * g22 - g12 * g12)
                  - g01 * (g01 * g22 - g02 * g12)
                  + g02 * (g01 * g12 - g02 * g11);

            T scale = g00 * g11 * g22;
            return std::abs(det) <= static_cast<T>(1e-8) * (scale + T{1});
        }
    }

} // namespace GeometryLib
