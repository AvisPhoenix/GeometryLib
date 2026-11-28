/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file PolygonConic.hpp
 * @brief Boundary intersection solvers between 2-M polygonal primitives and 2-M conic sections.
 * @ingroup Builders
 */

#include <GeometryLib/2-M/PolygonObj.hpp>
#include <GeometryLib/2-M/Triangle.hpp>
#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/2-M/Conic.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/builders/intersections/LinearConic.hpp>
#include <vector>

namespace GeometryLib {

    namespace detail {
        /**
         * @brief Generic solver evaluating boundary intersections between a polygon and any conic section.
         * @details Decomposes the polygon boundary into its constituent segments \f$ S_i \f$ and computes
         *          segment-conic intersections via @ref intersectLinearConicImpl.
         *          Deduplicates intersecting points within distance tolerance \f$ 10^{-4} \f$.
         * @tparam T Coordinate scalar type conforming to @ref Real.
         * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
         * @tparam ConicType Type of the conic section (Ellipse, Hyperbola, Parabola, Conic).
         * @param[in] poly Polygonal primitive.
         * @param[in] conic Conic section curve.
         * @return std::vector<Vector<T, N>> Unique real boundary intersection points.
         * @throws NoIntersectionException If no intersection points exist.
         */
        template <Real T, std::size_t N, typename ConicType>
        inline std::vector<Vector<T, N>> intersectPolygonConicGeneral(const PolygonObj<T, N>& poly, const ConicType& conic) {
            std::size_t n = poly.getNumVertices();
            if (n < 2) throw NoIntersectionException();

            std::vector<Vector<T, N>> allPts;
            for (std::size_t i = 0; i < n; ++i) {
                Segment<T, N> seg = poly.getSegment(i);
                try {
                    auto pts = intersect(seg, conic);
                    for (const auto& p : pts) allPts.push_back(p);
                } catch (...) {
                    // No intersection with this segment
                }
            }

            // Deduplicate
            std::vector<Vector<T, N>> uniquePts;
            for (const auto& p : allPts) {
                bool exists = false;
                for (const auto& u : uniquePts) {
                    if ((p - u).square() < T{1e-8}) { exists = true; break; }
                }
                if (!exists) uniquePts.push_back(p);
            }

            if (uniquePts.empty()) throw NoIntersectionException();
            return uniquePts;
        }
    } // namespace detail

    // =========================================================================
    // PolygonObj <-> Ellipse
    // =========================================================================

    /**
     * @brief Computes intersection points between a polygon boundary and an ellipse.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] p Polygon object.
     * @param[in] e Ellipse primitive.
     * @return std::vector<Vector<T, N>> List of unique boundary intersection points.
     * @throws NoIntersectionException If no intersection points exist.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const PolygonObj<T, N>& p, const Ellipse<T, N>& e) {
        return detail::intersectPolygonConicGeneral(p, e);
    }

    /**
     * @brief Computes intersection points between an ellipse and a polygon boundary (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] e Ellipse primitive.
     * @param[in] p Polygon object.
     * @return std::vector<Vector<T, N>> List of unique boundary intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& e, const PolygonObj<T, N>& p) { return intersect(p, e); }

    // =========================================================================
    // PolygonObj <-> Hyperbola
    // =========================================================================

    /**
     * @brief Computes intersection points between a polygon boundary and a hyperbola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] p Polygon object.
     * @param[in] h Hyperbola primitive.
     * @return std::vector<Vector<T, N>> List of unique boundary intersection points.
     * @throws NoIntersectionException If no intersection points exist.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const PolygonObj<T, N>& p, const Hyperbola<T, N>& h) {
        return detail::intersectPolygonConicGeneral(p, h);
    }

    /**
     * @brief Computes intersection points between a hyperbola and a polygon boundary (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] h Hyperbola primitive.
     * @param[in] p Polygon object.
     * @return std::vector<Vector<T, N>> List of unique boundary intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& h, const PolygonObj<T, N>& p) { return intersect(p, h); }

    // =========================================================================
    // PolygonObj <-> Parabola
    // =========================================================================

    /**
     * @brief Computes intersection points between a polygon boundary and a parabola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] p Polygon object.
     * @param[in] c Parabola primitive.
     * @return std::vector<Vector<T, N>> List of unique boundary intersection points.
     * @throws NoIntersectionException If no intersection points exist.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const PolygonObj<T, N>& p, const Parabola<T, N>& c) {
        return detail::intersectPolygonConicGeneral(p, c);
    }

    /**
     * @brief Computes intersection points between a parabola and a polygon boundary (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c Parabola primitive.
     * @param[in] p Polygon object.
     * @return std::vector<Vector<T, N>> List of unique boundary intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Parabola<T, N>& c, const PolygonObj<T, N>& p) { return intersect(p, c); }

    // =========================================================================
    // PolygonObj <-> Conic
    // =========================================================================

    /**
     * @brief Computes intersection points between a polygon boundary and a general conic section.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] p Polygon object.
     * @param[in] c General conic section.
     * @return std::vector<Vector<T, N>> List of unique boundary intersection points.
     * @throws NoIntersectionException If no intersection points exist.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const PolygonObj<T, N>& p, const Conic<T, N>& c) {
        return detail::intersectPolygonConicGeneral(p, c);
    }

    /**
     * @brief Computes intersection points between a general conic section and a polygon boundary (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c General conic section.
     * @param[in] p Polygon object.
     * @return std::vector<Vector<T, N>> List of unique boundary intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Conic<T, N>& c, const PolygonObj<T, N>& p) { return intersect(p, c); }

    // =========================================================================
    // Triangle overloads (forwarding to PolygonObj)
    // =========================================================================

    /**
     * @brief Computes intersection points between a triangle perimeter and an ellipse.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] t Triangle primitive.
     * @param[in] e Ellipse primitive.
     * @return std::vector<Vector<T, N>> List of boundary intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Triangle<T, N>& t, const Ellipse<T, N>& e) { return intersect(static_cast<const PolygonObj<T, N>&>(t), e); }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& e, const Triangle<T, N>& t) { return intersect(static_cast<const PolygonObj<T, N>&>(t), e); }

    /**
     * @brief Computes intersection points between a triangle perimeter and a hyperbola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] t Triangle primitive.
     * @param[in] h Hyperbola primitive.
     * @return std::vector<Vector<T, N>> List of boundary intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Triangle<T, N>& t, const Hyperbola<T, N>& h) { return intersect(static_cast<const PolygonObj<T, N>&>(t), h); }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& h, const Triangle<T, N>& t) { return intersect(static_cast<const PolygonObj<T, N>&>(t), h); }

    /**
     * @brief Computes intersection points between a triangle perimeter and a parabola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] t Triangle primitive.
     * @param[in] p Parabola primitive.
     * @return std::vector<Vector<T, N>> List of boundary intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Triangle<T, N>& t, const Parabola<T, N>& p) { return intersect(static_cast<const PolygonObj<T, N>&>(t), p); }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Parabola<T, N>& p, const Triangle<T, N>& t) { return intersect(static_cast<const PolygonObj<T, N>&>(t), p); }

    /**
     * @brief Computes intersection points between a triangle perimeter and a general conic section.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] t Triangle primitive.
     * @param[in] c General conic section.
     * @return std::vector<Vector<T, N>> List of boundary intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Triangle<T, N>& t, const Conic<T, N>& c) { return intersect(static_cast<const PolygonObj<T, N>&>(t), c); }
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Conic<T, N>& c, const Triangle<T, N>& t) { return intersect(static_cast<const PolygonObj<T, N>&>(t), c); }

} // namespace GeometryLib
