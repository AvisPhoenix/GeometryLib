/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file PlaneLine.hpp
 * @brief Hyperplane-Line intersection and incidence solvers in 3D and N-D Euclidean spaces.
 * @ingroup Builders
 */

#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/2-M/3D/Plane3D.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <cmath>

namespace GeometryLib {

    /**
     * @brief Computes the intersection point between an N-dimensional affine plane and an infinite line.
     * @details Checks first if the line is fully coincident with the plane via @ref Plane::isInside; if so,
     *          throws @ref LineInPlaneException. For \f$ N = 3 \f$, forwards to the optimized 3D normal solver.
     *          For general dimension \f$ N \ge 3 \f$, constructs the \f$ N \times 3 \f$ system matrix:
     *          \f[
     *              M = \begin{pmatrix} \mathbf{e}_1 & \mathbf{e}_2 & -\mathbf{d} \end{pmatrix}
     *          \f]
     *          and solves \f$ M \mathbf{x} = \mathbf{L}_{\mathrm{start}} - \mathbf{P}_{\mathrm{origin}} \f$ via @ref solvers::SVDSolver.
     *          If \f$ \mathrm{rank}(M) < 3 \f$, the line is parallel to the plane with no intersection.
     * @tparam T Floating-point scalar type satisfying numeric requirements.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] P Supporting affine plane.
     * @param[in] L Infinite line.
     * @return Vector<T, N> The unique intersection point in \f$ \mathbb{R}^N \f$.
     * @throws LineInPlaneException If the line lies entirely within the plane.
     * @throws NoIntersectionException If the line is parallel and disjoint from the plane.
     */
    template <typename T, std::size_t N>
    Vector<T, N> intersect(const Plane<T, N>& P, const Line<T, N>& L) {
        if (P.isInside(L.getStart()) && P.isInside(L.getEnd())){
            throw LineInPlaneException();
        }
        if constexpr (N == 3) {
            return intersect(Plane3D<T>(P),L);
        } else {
            Matrix<T,N,3> M;
            M.setColumn(P.getBasisE1(),0);
            M.setColumn(P.getBasisE2(),1);
            M.setColumn(L.getDirection()*T{-1},2);
            if (solvers::SVDSolver<T, N, 3>::getRank(M) < 3){
                throw NoIntersectionException();
            }
            Vector<T,3> sol = solvers::SVDSolver<T, N, 3>::solve(M,L.getStart()-P.getOrigin());
            return L.getStart() + L.getDirection()*sol[2];
        }
    }

    /**
     * @brief Computes the intersection point between an infinite line and an N-dimensional plane (symmetric overload).
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Infinite line.
     * @param[in] P Supporting affine plane.
     * @return Vector<T, N> The unique intersection point.
     * @throws LineInPlaneException If the line lies entirely within the plane.
     * @throws NoIntersectionException If the line is parallel and disjoint from the plane.
     */
    template <typename T, std::size_t N>
    Vector<T, N> intersect(const Line<T, N>& L, const Plane<T, N>& P) {
        return intersect(P,L);
    }

    /**
     * @brief Computes the analytical intersection point between a 3D plane and a 3D line using the plane normal.
     * @details Evaluates the closed-form ray-plane intersection parameter \f$ t \f$:
     *          \f[
     *              t = \frac{(\mathbf{P}_{\mathrm{origin}} - \mathbf{L}_{\mathrm{start}}) \cdot \mathbf{n}}{\mathbf{d} \cdot \mathbf{n}}
     *          \f]
     *          where \f$ \mathbf{n} \f$ is the plane unit normal and \f$ \mathbf{d} \f$ is the line direction.
     *          Degenerate conditions:
     *          - If \f$ |\mathbf{d} \cdot \mathbf{n}| < 10^{-12} \f$ and \f$ |(\mathbf{P}_{\mathrm{origin}} - \mathbf{L}_{\mathrm{start}}) \cdot \mathbf{n}| < 10^{-12} \f$,
     *            throws @ref LineInPlaneException.
     *          - If \f$ |\mathbf{d} \cdot \mathbf{n}| < 10^{-12} \f$ but the distance is nonzero, throws @ref NoIntersectionException.
     * @tparam T Floating-point scalar type.
     * @param[in] P Supporting plane in 3D Euclidean space.
     * @param[in] L Infinite line in 3D Euclidean space.
     * @return Vector<T, 3> The unique intersection point.
     * @throws LineInPlaneException If the line lies entirely within the plane.
     * @throws NoIntersectionException If the line is parallel and disjoint from the plane.
     */
    template <typename T>
    Vector<T, 3> intersect(const Plane3D<T>& P, const Line<T, 3>& L) {
        Vector<T, 3> n = P.getNormal();
        Vector<T, 3> d = L.getDirection();
        T den = d * n;
        Vector<T, 3> p_orig = P.getOrigin();
        Vector<T, 3> l_orig = L.getStart();
        T num = (p_orig - l_orig) * n;

        if (std::abs(den) < 1e-12) {
            if (std::abs(num) < 1e-12) throw LineInPlaneException();
            throw NoIntersectionException();
        }
        return l_orig + d * (num / den);
    }

    /**
     * @brief Computes the intersection point between a 3D line and a 3D plane (symmetric overload).
     * @tparam T Floating-point scalar type.
     * @param[in] L Infinite line in 3D Euclidean space.
     * @param[in] P Supporting plane in 3D Euclidean space.
     * @return Vector<T, 3> The unique intersection point.
     * @throws LineInPlaneException If the line lies entirely within the plane.
     * @throws NoIntersectionException If the line is parallel and disjoint from the plane.
     */
    template <typename T>
    Vector<T, 3> intersect(const Line<T, 3>& L, const Plane3D<T>& P) {
        return intersect(P,L);
    }

} // namespace GeometryLib
