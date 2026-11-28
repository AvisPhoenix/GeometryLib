/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file PlanePlane.hpp
 * @brief Plane-Plane intersection solvers producing an intersection line in 3D and N-D affine spaces.
 * @ingroup Builders
 */

#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/2-M/3D/Plane3D.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Matrix.hpp>
#include <GeometryLib/solvers/SVDSolver.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/builders/intersections/3Dutils.hpp>
#include <cmath>

namespace GeometryLib {

    /**
     * @brief Computes the intersection line between two affine 2-planes in \f$ \mathbb{R}^N \f$.
     * @details Detects parallel/coincident planes via @ref Plane::isParallel.
     *          For \f$ N = 3 \f$, delegates to the closed-form normal cross-product solver.
     *          For \f$ N > 3 \f$, computes a 3-dimensional joint orthonormal subspace using @ref get3DOrthoNormalBasis,
     *          projects both planes into the embedded 3D subspace via @ref getProjectedPlane3D, solves for the 3D
     *          intersection line, and reconstructs the resulting affine line in \f$ \mathbb{R}^N \f$.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 3 \f$).
     * @param[in] P1 First affine plane.
     * @param[in] P2 Second affine plane.
     * @return Line<T, N> The 1D line representing the subspace intersection of both planes.
     * @throws AreSameObject If both planes are coincident (infinite intersection lines).
     * @throws NoIntersectionException If the planes are parallel and disjoint.
     * @throws UnexpectedException If numerical failure occurs during projection or lifting.
     */
    template <typename T, std::size_t N>
    Line<T, N> intersect(const Plane<T, N>& P1, const Plane<T, N>& P2) {
        if (P1.isParallel(P2)) {
            if (P1.isInside(P2.getOrigin())) throw AreSameObject();
            throw NoIntersectionException();
        }
        if constexpr (N == 3) {
            return intersect<T>(Plane3D<T>(P1), Plane3D<T>(P2));
        } else {
            try {
                Matrix<T,N,3> B = get3DOrthoNormalBasis(P1.getBasisE1(), P1.getBasisE2(), P2.getBasisE1()+P2.getOrigin()-P1.getOrigin(), P2.getBasisE2()+P2.getOrigin()-P1.getOrigin());
                
                Plane3D<T> p1 = getProjectedPlane3D(B,P1.getBasisE1(),P1.getBasisE2(),{T{0}, T{0}, T{0}});
                Plane3D<T> p2 = getProjectedPlane3D(B,P2.getBasisE1(),P2.getBasisE2(),P2.getOrigin()-P1.getOrigin());

                Line<T,3> nline = intersect(p1, p2);

                Vector<T,N> origin = P1.getOrigin() + B*nline.getStart();
                Vector<T,N> direction = B*nline.getDirection();
                
                return Line<T,N>(origin, origin + direction);
            } catch (const std::exception& e) {
                throw UnexpectedException(e.what());
            }
        }
    }

    /**
     * @brief Computes the intersection line between two 3D planes using normal cross products.
     * @details Computes intersection direction vector \f$ \mathbf{d} = \mathbf{n}_1 \times \mathbf{n}_2 \f$.
     *          If \f$ \|\mathbf{d}\|^2 < 10^{-18} \f$, planes are parallel: throws @ref AreSameObject if coincident,
     *          or @ref NoIntersectionException if disjoint.
     *          Determines a particular point on the intersection line by solving the constrained linear system:
     *          \f[
     *              \begin{pmatrix} \mathbf{n}_1^T \\ \mathbf{n}_2^T \\ \mathbf{d}^T \end{pmatrix} \mathbf{p} =
     *              \begin{pmatrix} \mathbf{P}_{1,\mathrm{origin}} \cdot \mathbf{n}_1 \\ \mathbf{P}_{2,\mathrm{origin}} \cdot \mathbf{n}_2 \\ 0 \end{pmatrix}
     *          \f]
     *          via @ref solvers::SVDSolver.
     * @tparam T Floating-point scalar type.
     * @param[in] P1 First 3D plane.
     * @param[in] P2 Second 3D plane.
     * @return Line<T, 3> The intersection line passing through point \f$ \mathbf{p} \f$ along direction \f$ \mathbf{d} \f$.
     * @throws AreSameObject If both planes are identical.
     * @throws NoIntersectionException If the planes are parallel and non-coincident.
     */
    template <typename T>
    Line<T, 3> intersect(const Plane3D<T>& P1, const Plane3D<T>& P2) {
        Vector<T, 3> n1 = P1.getNormal();
        Vector<T, 3> n2 = P2.getNormal();
        
        // Intersection direction: cross product of normals
        Vector<T, 3> d;
        d[0] = n1[1] * n2[2] - n1[2] * n2[1];
        d[1] = n1[2] * n2[0] - n1[0] * n2[2];
        d[2] = n1[0] * n2[1] - n1[1] * n2[0];
        
        if (d.square() < 1e-18) {
            if (P1.isInside(P2.getOrigin())) throw AreSameObject();
            throw NoIntersectionException();
        }
        
        // Find a point on intersection by solving system
        Matrix<T, 3, 3> A;
        A.setRow(n1, 0);
        A.setRow(n2, 1);
        A.setRow(d, 2);
        
        Vector<T, 3> b;
        b[0] = P1.getOrigin() * n1;
        b[1] = P2.getOrigin() * n2;
        b[2] = T{0};
        
        Vector<T, 3> p = solvers::SVDSolver<T, 3, 3>::solve(A, b);
        return Line<T, 3>(p, p + d);
    }

} // namespace GeometryLib
