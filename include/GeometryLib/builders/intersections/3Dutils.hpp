/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file 3Dutils.hpp
 * @brief 3D coordinate frame transformations and projection utilities for N-D plane intersections.
 * @ingroup Solvers
 */

#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Matrix.hpp>
#include <GeometryLib/solvers/SVDSolver.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <cmath>

namespace GeometryLib {

    /**
     * @brief Computes an orthonormal 3-basis in \f$ \mathbb{R}^N \f$ spanning four affine vectors.
     * @details Constructs an \f$ N \times 4 \f$ matrix \f$ M = [\mathbf{e}_1 \mid \mathbf{e}_2 \mid \mathbf{e}_3 \mid \mathbf{e}_4] \f$
     *          and performs Singular Value Decomposition (SVD) via @ref solvers::SVDSolver::orthoNormalColumnSpaceMatrix
     *          to extract the leading 3 orthonormal basis vectors spanning the subspace.
     * @tparam T Floating-point scalar type satisfying numeric requirements.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 3 \f$).
     * @param[in] e1 First direction vector.
     * @param[in] e2 Second direction vector.
     * @param[in] e3 Third direction vector (or relative origin offset).
     * @param[in] e4 Fourth direction vector (or relative origin offset).
     * @return Matrix<T, N, 3> Matrix whose 3 columns form an orthonormal basis of the joint 3D subspace.
     */
    template <typename T, std::size_t N>
    Matrix<T, N, 3> get3DOrthoNormalBasis(Vector<T,N> const&e1, Vector<T,N> const&e2, Vector<T,N> const&e3, Vector<T,N> const&e4) {
        Matrix<T,N,4> M;
        M.setColumn(e1, 0);
        M.setColumn(e2, 1);
        M.setColumn(e3, 2);
        M.setColumn(e4, 3);
        
        M = solvers::SVDSolver<T,N,4>::orthoNormalColumnSpaceMatrix(M);
        Matrix<T,N,3> B;
        B.setColumn(M.column(0), 0);
        B.setColumn(M.column(1), 1);
        B.setColumn(M.column(2), 2);
        return B;
    }
    
    /**
     * @brief Projects an N-dimensional plane into an embedded 3D subspace coordinate frame.
     * @details Uses the orthonormal projection basis \f$ B \in \mathbb{R}^{N \times 3} \f$ to solve for 3D coordinates:
     *          \f[
     *              \tilde{\mathbf{e}}_1 = B^+ \mathbf{e}_1, \quad \tilde{\mathbf{e}}_2 = B^+ \mathbf{e}_2, \quad \tilde{\mathbf{p}} = B^+ \mathbf{p}
     *          \f]
     *          where \f$ B^+ \f$ denotes the Moore-Penrose pseudoinverse computed by @ref solvers::SVDSolver::solve.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 3 \f$).
     * @param[in] B Orthonormal basis matrix with 3 columns spanning the 3D subspace.
     * @param[in] e1 First plane basis vector in \f$ \mathbb{R}^N \f$.
     * @param[in] e2 Second plane basis vector in \f$ \mathbb{R}^N \f$.
     * @param[in] p Plane anchor origin point in \f$ \mathbb{R}^N \f$.
     * @return Plane3D<T> The projected plane embedded in 3D Euclidean space.
     */
    template <typename T, std::size_t N>
    Plane3D<T> getProjectedPlane3D(Matrix<T,N,3> const&B, Vector<T,N> const&e1, Vector<T,N> const&e2, Vector<T, N> const&p){
        Vector<T,3> ne1 = solvers::SVDSolver<T,N,3>::solve(B,e1);
        Vector<T,3> ne2 = solvers::SVDSolver<T,N,3>::solve(B,e2);
        Vector<T,3> np = solvers::SVDSolver<T,N,3>::solve(B,p);
        return Plane3D<T>(np,ne1,ne2);
    }
}
