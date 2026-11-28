/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file HyperbolaBuilder.hpp
 * @brief Hyperbola construction helper from foci and incident boundary point.
 * @ingroup Builders
 */

#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <stdexcept>
#include <cmath>

namespace GeometryLib {

    /**
     * @brief Creates a Hyperbola from two focal points and an incident boundary point.
     * @details Establishes the focal distance \f$ 2c = \|\mathbf{f}_2 - \mathbf{f}_1\| \f$
     *          and transverse axis constant \f$ 2a = |\|\mathbf{p} - \mathbf{f}_1\| - \|\mathbf{p} - \mathbf{f}_2\|| \f$.
     *          Computes orthonormal planar basis vectors \f$ (\mathbf{e}_1, \mathbf{e}_2) \f$
     *          spanning the hyperbola branch plane.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] f1 First focus point in R^N.
     * @param[in] f2 Second focus point in R^N (must be distinct from @p f1).
     * @param[in] pOnHyperbola Point lying on a branch of the hyperbola.
     * @return Hyperbola<T, N> The constructed planar hyperbola primitive.
     * @throws std::invalid_argument If the foci coincide or if @p pOnHyperbola is collinear with the foci (for \f$ N > 2 \f$).
     */
    template <Real T, std::size_t N>
    Hyperbola<T, N> createHyperbolaFromThreePoints(const Vector<T, N>& f1, const Vector<T, N>& f2, const Vector<T, N>& pOnHyperbola) {
        T d1 = (pOnHyperbola - f1).norm2();
        T d2 = (pOnHyperbola - f2).norm2();
        T diffDistance = std::abs(d1 - d2);
        T focalDist = (f2 - f1).norm2();

        if (focalDist < T{1e-12}) {
            throw std::invalid_argument("Foci must be distinct for a hyperbola.");
        }

        Vector<T, N> e1 = (f2 - f1) * (T{1} / focalDist);
        Vector<T, N> v = pOnHyperbola - f1;
        Vector<T, N> proj = e1 * (v * e1);
        Vector<T, N> perp = v - proj;
        T perpLen = perp.norm2();
        Vector<T, N> e2;
        if (perpLen < T{1e-12}) {
            if constexpr (N == 2) {
                e2 = Vector<T, 2>{-e1[1], e1[0]};
            } else {
                throw std::invalid_argument("Point on hyperbola is collinear with foci.");
            }
        } else {
            e2 = perp * (T{1} / perpLen);
        }

        return Hyperbola<T, N>(f1, f2, diffDistance, e1, e2);
    }

} // namespace GeometryLib
