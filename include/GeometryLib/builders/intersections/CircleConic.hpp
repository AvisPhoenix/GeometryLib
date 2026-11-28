/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file CircleConic.hpp
 * @brief Quartic polynomial intersection solvers between circular primitives and general conic sections.
 * @ingroup Builders
 */

#include <GeometryLib/2-M/CircleObj.hpp>
#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/2-M/Conic.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/builders/intersections/ConicConic.hpp>
#include <vector>

namespace GeometryLib {

    // =========================================================================
    // CircleObj <-> Ellipse
    // =========================================================================

    /**
     * @brief Computes real intersection points between a circle and an ellipse.
     * @details Solves the 4th-degree algebraic intersection system via @ref detail::intersectConicConicGeneral.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c Circle object.
     * @param[in] e Ellipse primitive.
     * @return std::vector<Vector<T, N>> List of up to 4 real intersection points.
     * @throws NoIntersectionException If primitives do not intersect.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const CircleObj<T, N>& c, const Ellipse<T, N>& e) {
        return detail::intersectConicConicGeneral<T, N>(c, e);
    }

    /**
     * @brief Computes real intersection points between an ellipse and a circle (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] e Ellipse primitive.
     * @param[in] c Circle object.
     * @return std::vector<Vector<T, N>> List of up to 4 real intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& e, const CircleObj<T, N>& c) {
        return intersect(c, e);
    }

    // =========================================================================
    // CircleObj <-> Hyperbola
    // =========================================================================

    /**
     * @brief Computes real intersection points between a circle and a hyperbola.
     * @details Solves the 4th-degree algebraic intersection system via @ref detail::intersectConicConicGeneral.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c Circle object.
     * @param[in] h Hyperbola primitive.
     * @return std::vector<Vector<T, N>> List of up to 4 real intersection points.
     * @throws NoIntersectionException If primitives do not intersect.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const CircleObj<T, N>& c, const Hyperbola<T, N>& h) {
        return detail::intersectConicConicGeneral<T, N>(c, h);
    }

    /**
     * @brief Computes real intersection points between a hyperbola and a circle (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] h Hyperbola primitive.
     * @param[in] c Circle object.
     * @return std::vector<Vector<T, N>> List of up to 4 real intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& h, const CircleObj<T, N>& c) {
        return intersect(c, h);
    }

    // =========================================================================
    // CircleObj <-> Parabola
    // =========================================================================

    /**
     * @brief Computes real intersection points between a circle and a parabola.
     * @details Solves the 4th-degree algebraic intersection system via @ref detail::intersectConicConicGeneral.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c Circle object.
     * @param[in] p Parabola primitive.
     * @return std::vector<Vector<T, N>> List of up to 4 real intersection points.
     * @throws NoIntersectionException If primitives do not intersect.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const CircleObj<T, N>& c, const Parabola<T, N>& p) {
        return detail::intersectConicConicGeneral<T, N>(c, p);
    }

    /**
     * @brief Computes real intersection points between a parabola and a circle (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] p Parabola primitive.
     * @param[in] c Circle object.
     * @return std::vector<Vector<T, N>> List of up to 4 real intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Parabola<T, N>& p, const CircleObj<T, N>& c) {
        return intersect(c, p);
    }

    // =========================================================================
    // CircleObj <-> Conic
    // =========================================================================

    /**
     * @brief Computes real intersection points between a circle and a general conic section.
     * @details Solves the 4th-degree algebraic intersection system via @ref detail::intersectConicConicGeneral.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c1 Circle object.
     * @param[in] c2 General conic section.
     * @return std::vector<Vector<T, N>> List of up to 4 real intersection points.
     * @throws NoIntersectionException If primitives do not intersect.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const CircleObj<T, N>& c1, const Conic<T, N>& c2) {
        return detail::intersectConicConicGeneral<T, N>(c1, c2);
    }

    /**
     * @brief Computes real intersection points between a general conic section and a circle (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c2 General conic section.
     * @param[in] c1 Circle object.
     * @return std::vector<Vector<T, N>> List of up to 4 real intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Conic<T, N>& c2, const CircleObj<T, N>& c1) {
        return intersect(c1, c2);
    }

} // namespace GeometryLib
