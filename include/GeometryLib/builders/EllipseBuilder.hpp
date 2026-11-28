/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file EllipseBuilder.hpp
 * @brief Ellipse construction helper from foci and boundary point.
 * @ingroup Builders
 */

#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <stdexcept>

namespace GeometryLib {

    /**
     * @brief Creates an Ellipse from two focal points and an incident boundary point.
     * @details Establishes the ellipse focal distance \f$ 2c = \|\mathbf{f}_2 - \mathbf{f}_1\| \f$
     *          and major axis sum \f$ 2a = \|\mathbf{p} - \mathbf{f}_1\| + \|\mathbf{p} - \mathbf{f}_2\| \f$.
     *          Computes orthonormal planar basis vectors \f$ (\mathbf{e}_1, \mathbf{e}_2) \f$
     *          spanning the ellipse plane. When \f$ \mathbf{f}_1 = \mathbf{f}_2 \f$, constructs a degenerate circular ellipse.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] f1 First focus point in R^N.
     * @param[in] f2 Second focus point in R^N.
     * @param[in] pOnEllipse Point lying on the perimeter of the ellipse.
     * @return Ellipse<T, N> The constructed planar ellipse primitive.
     * @throws std::invalid_argument If @p pOnEllipse is collinear with the foci or coincides with a focus in the circle case.
     */
    template <Real T, std::size_t N>
    Ellipse<T, N> createEllipseFromThreePoints(const Vector<T, N>& f1, const Vector<T, N>& f2, const Vector<T, N>& pOnEllipse) {
        T d1 = (pOnEllipse - f1).norm2();
        T d2 = (pOnEllipse - f2).norm2();
        T sumDistance = d1 + d2;
        T focalDist = (f2 - f1).norm2();

        Vector<T, N> e1, e2;
        if (focalDist > T{1e-12}) {
            e1 = (f2 - f1) * (T{1} / focalDist);
            Vector<T, N> v = pOnEllipse - f1;
            Vector<T, N> proj = e1 * (v * e1);
            Vector<T, N> perp = v - proj;
            T perpLen = perp.norm2();
            if (perpLen < T{1e-12}) {
                throw std::invalid_argument("Point on ellipse is collinear with foci.");
            }
            e2 = perp * (T{1} / perpLen);
        } else {
            // Circle case F1 == F2
            Vector<T, N> v = pOnEllipse - f1;
            T vLen = v.norm2();
            if (vLen < T{1e-12}) throw std::invalid_argument("Point on ellipse coincides with focus.");
            e1 = v * (T{1} / vLen);
            // Construct orthogonal e2
            e2 = Vector<T, N>{};
            std::size_t minIdx = 0;
            T minVal = std::abs(e1[0]);
            for (std::size_t i = 1; i < N; ++i) {
                if (std::abs(e1[i]) < minVal) {
                    minVal = std::abs(e1[i]);
                    minIdx = i;
                }
            }
            e2[minIdx] = T{1};
            e2 = e2 - e1 * (e2 * e1);
            e2.normalize();
        }

        return Ellipse<T, N>(f1, f2, sumDistance, e1, e2);
    }

} // namespace GeometryLib
