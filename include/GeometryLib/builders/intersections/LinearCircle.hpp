/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file LinearCircle.hpp
 * @brief Intersection solvers between linear primitives and circular objects in N-D space.
 * @ingroup Builders
 */

#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/2-M/CircleObj.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <vector>
#include <cmath>
#include <algorithm>
#include <GeometryLib/builders/intersections/PlaneLine.hpp>

namespace GeometryLib {

    /**
     * @brief Computes the real intersection points between an infinite line and a circular primitive.
     * @details Evaluates plane incidence and chord geometry:
     *          1. Forms supporting plane \f$ P \f$ of the circle. If the line is non-coplanar with \f$ P \f$,
     *             finds the single piercing point \f$ \mathbf{p} \f$ via @ref intersect(const Plane<T, N>&, const Line<T, N>&).
     *             If \f$ \mathbf{p} \f$ lies on the circle perimeter, returns \f$ \{\mathbf{p}\} \f$; else throws @ref NoIntersectionException.
     *          2. If coplanar, computes the orthogonal projection \f$ \mathbf{p}_{\mathrm{proj}} \f$ of the center onto the line,
     *             and distance \f$ d = \|\mathbf{p}_{\mathrm{proj}} - \mathbf{C}_{\mathrm{center}}\| \f$.
     *             - If \f$ d^2 > r^2 + 10^{-9} \f$, throws @ref NoIntersectionException.
     *             - Computes half-chord length \f$ h = \sqrt{\max(0, r^2 - d^2)} \f$.
     *             - Generates tangent point (if \f$ h \le 10^{-12} \f$) or secant pair \f$ \mathbf{p}_{\mathrm{proj}} \pm h \hat{\mathbf{d}} \f$.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Infinite line.
     * @param[in] C Circular object.
     * @return std::vector<Vector<T, N>> List of 1 or 2 intersection points satisfying boundary conditions.
     * @throws NoIntersectionException If no intersection points exist.
     */
    template <typename T, std::size_t N>
    std::vector<Vector<T, N>> intersect(const Line<T, N>& L, const CircleObj<T, N>& C) {
        Plane<T, N>P(C.getCenter(), C.getE1(), C.getE2());
        if (!P.isInside(L.getStart()) || !P.isInside(L.getEnd())){
            Vector<T, N> p = intersect(P,L);
            if (!C.isOnPerimeter(p)) throw NoIntersectionException();
            return {p};
        }
        Vector<T, N> center = C.getCenter();
        T radius = C.getRadius();
        Vector<T, N> direction = L.getDirection();
        direction.normalize();
        
        Vector<T, N> projection = L.getProjection(center);
        T d2 = (projection - center).square();
        T r2 = radius * radius;
        
        if (d2 > r2 + 1e-9) throw NoIntersectionException();
        
        T h = std::sqrt(std::max(0.0, static_cast<double>(r2 - d2)));
        std::vector<Vector<T, N>> pts;
        pts.push_back(projection + direction * h);
        if (h > 1e-12) pts.push_back(projection - direction * h);
        
        std::vector<Vector<T, N>> result;
        for (const auto& p : pts) {
            if (L.isInside(p) && C.isOnPerimeter(p)) result.push_back(p);
        }
        return result;
    }

    /**
     * @brief Computes the real intersection points between a circular primitive and an infinite line (symmetric overload).
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] C Circular object.
     * @param[in] L Infinite line.
     * @return std::vector<Vector<T, N>> List of intersection points.
     */
    template <typename T, std::size_t N>
    std::vector<Vector<T, N>> intersect(const CircleObj<T, N>& C, const Line<T, N>& L) {
        return intersect(L, C);
    }

} // namespace GeometryLib
