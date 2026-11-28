/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Ellipse2D.hpp
 * @brief Explicit 2D ellipse specialization with automatic in-plane basis computation.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/2-M/Ellipse.hpp>

namespace GeometryLib {

/**
 * @brief Explicit two-dimensional ellipse specialization.
 * @details Represents an ellipse specialized for the 2D Euclidean plane (\f$ \mathbb{R}^2 \f$).
 *          In canonical Cartesian coordinates centered at \f$ (x_0, y_0)^T \f$ aligned with axes,
 *          the implicit algebraic equation is:
 *          \f[
 *              \frac{(x - x_0)^2}{a^2} + \frac{(y - y_0)^2}{b^2} = 1
 *          \f]
 *          where \f$ a \f$ is the semi-major axis and \f$ b \f$ is the semi-minor axis.
 *
 *          Geometrically defined by two focal points \f$ \mathbf{f}_1, \mathbf{f}_2 \in \mathbb{R}^2 \f$ and
 *          a focal distance sum \f$ 2a \f$:
 *          \f[
 *              \{\mathbf{x} \in \mathbb{R}^2 : \|\mathbf{x} - \mathbf{f}_1\| + \|\mathbf{x} - \mathbf{f}_2\| = 2a\}
 *          \f]
 *          The 2D in-plane orthonormal frame is automatically derived:
 *          - \f$ \mathbf{e}_1 \f$ is directed along the focal segment \f$ \mathbf{f}_2 - \mathbf{f}_1 \f$.
 *          - \f$ \mathbf{e}_2 \f$ is the orthogonal perpendicular vector \f$ (-e_{1,y}, e_{1,x})^T \f$.
 *          When foci are coincident (\f$ \mathbf{f}_1 = \mathbf{f}_2 \f$), the ellipse specializes to a circle
 *          with canonical axis \f$ \mathbf{e}_1 = (1, 0)^T \f$.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @ingroup PlanarObjects
 */
template <Real T>
class GeometryLib_API Ellipse2D : public Ellipse<T, 2> {
public:
    /**
     * @brief Constructs a 2D ellipse from two focal points and the total focal distance sum.
     * @param[in] f1 First focus coordinate vector \f$ \mathbf{f}_1 \in \mathbb{R}^2 \f$.
     * @param[in] f2 Second focus coordinate vector \f$ \mathbf{f}_2 \in \mathbb{R}^2 \f$.
     * @param[in] sumDistance Sum of distances from any point on the ellipse to the two foci (\f$ 2a \f$).
     */
    Ellipse2D(const Vector<T, 2>& f1, const Vector<T, 2>& f2, T sumDistance)
        : Ellipse<T, 2>(f1, f2, sumDistance, computeE1(f1, f2), computeE2(computeE1(f1, f2))) {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~Ellipse2D() = default;

private:
    /**
     * @brief Computes the unit major axis vector directed from \f$ \mathbf{f}_1 \f$ to \f$ \mathbf{f}_2 \f$.
     * @param[in] f1 First focus.
     * @param[in] f2 Second focus.
     * @return Normalized direction vector \f$ \mathbf{e}_1 \f$.
     */
    static Vector<T, 2> computeE1(const Vector<T, 2>& f1, const Vector<T, 2>& f2) {
        Vector<T, 2> diff = f2 - f1;
        T dist = diff.norm2();
        if (dist < T{1e-12}) {
            return Vector<T, 2>{1, 0};
        }
        return diff * (T{1} / dist);
    }

    /**
     * @brief Computes the perpendicular unit vector \f$ \mathbf{e}_2 \f$ from \f$ \mathbf{e}_1 \f$.
     * @param[in] e1 Unit vector along the major axis.
     * @return Perpendicular unit vector \f$ (-e_{1,y}, e_{1,x})^T \f$.
     */
    static Vector<T, 2> computeE2(const Vector<T, 2>& e1) {
        return Vector<T, 2>{-e1[1], e1[0]};
    }
};

} // namespace GeometryLib
