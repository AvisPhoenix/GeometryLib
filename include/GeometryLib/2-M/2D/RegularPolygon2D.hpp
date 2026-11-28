/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file RegularPolygon2D.hpp
 * @brief Explicit 2D regular polygon specialization with automatic planar orientation.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/2-M/plane/RegularPolygon.hpp>
#include <GeometryLib/Vector.hpp>

namespace GeometryLib {

/**
 * @brief Explicit two-dimensional equilateral regular polygon specialization.
 * @details Represents an equilateral \f$ n \f$-sided regular polygon specialized for the 2D Euclidean plane (\f$ \mathbb{R}^2 \f$).
 *          Unlike the general \f$ N \f$-dimensional @ref RegularPolygon which requires three points to determine
 *          an affine plane embedding, @ref RegularPolygon2D is uniquely constructed from just two consecutive vertices
 *          \f$ \mathbf{p}_1, \mathbf{p}_2 \in \mathbb{R}^2 \f$ and the side count \f$ n \f$.
 *
 *          The planar orientation is automatically established by generating an orthogonal guide point
 *          \f$ \mathbf{p}_3 \f$ via a 90-degree counter-clockwise rotation of the edge vector:
 *          \f[
 *              \mathbf{p}_3 = \mathbf{p}_1 + \begin{pmatrix} -(p_{2,y} - p_{1,y}) \\ p_{2,x} - p_{1,x} \end{pmatrix}
 *          \f]
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @ingroup PlanarObjects
 */
template <Real T>
class GeometryLib_API RegularPolygon2D : public RegularPolygon<T, 2> {
public:
    /**
     * @brief Constructs an n-sided regular polygon in 2D from two consecutive vertices.
     * @param[in] p1 First vertex coordinate vector \f$ \mathbf{p}_1 \in \mathbb{R}^2 \f$.
     * @param[in] p2 Second consecutive vertex coordinate vector \f$ \mathbf{p}_2 \in \mathbb{R}^2 \f$.
     * @param[in] n Number of sides (\f$ n \ge 3 \f$).
     */
    RegularPolygon2D(const Vector<T, 2>& p1, const Vector<T, 2>& p2, int n)
        : RegularPolygon<T, 2>(p1, p2, calculateP3(p1, p2), n) {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~RegularPolygon2D() = default;

private:
    /**
     * @brief Derives a third non-collinear point by rotating the edge vector 90 degrees counter-clockwise.
     * @param[in] p1 First vertex.
     * @param[in] p2 Second vertex.
     * @return Guide point \f$ \mathbf{p}_3 = \mathbf{p}_1 + (- \Delta y, \Delta x)^T \f$.
     */
    static Vector<T, 2> calculateP3(const Vector<T, 2>& p1, const Vector<T, 2>& p2) {
        Vector<T, 2> diff = p2 - p1;
        // Perpendicular vector (-y, x)
        return p1 + Vector<T, 2>({-diff[1], diff[0]});
    }
};

} // namespace GeometryLib
