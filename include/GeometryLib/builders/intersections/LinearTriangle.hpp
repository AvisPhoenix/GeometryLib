/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file LinearTriangle.hpp
 * @brief Boundary intersection solvers between linear primitives (Line, Ray, Segment) and triangles.
 * @ingroup Builders
 */

#include <GeometryLib/builders/intersections/LinearPolygon.hpp>
#include <GeometryLib/2-M/Triangle.hpp>
#include <vector>

namespace GeometryLib {

    /**
     * @brief Computes intersection points between a linear object and the perimeter of a triangle.
     * @details Forwards to @ref intersect(const LinearObj<T, N>&, const PolygonObj<T, N>&, T) by casting
     *          the triangle to its base @ref PolygonObj.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Linear primitive (Line, Ray, or Segment).
     * @param[in] tri Triangle primitive.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> List of ordered intersection points.
     * @throws NoIntersectionException If no intersection points exist.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(
        const LinearObj<T, N>& L,
        const Triangle<T, N>& tri,
        T epsilon = T{1e-9})
    {
        return intersect(L, static_cast<const PolygonObj<T, N>&>(tri), epsilon);
    }

    /**
     * @brief Computes intersection points between a triangle boundary and a linear object (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] tri Triangle primitive.
     * @param[in] L Linear primitive.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> List of ordered intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(
        const Triangle<T, N>& tri,
        const LinearObj<T, N>& L,
        T epsilon = T{1e-9})
    {
        return intersect(L, static_cast<const PolygonObj<T, N>&>(tri), epsilon);
    }

    /**
     * @brief Computes intersection points between an infinite line and a triangle boundary.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] line Infinite line.
     * @param[in] tri Triangle primitive.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> List of ordered intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(
        const Line<T, N>& line,
        const Triangle<T, N>& tri,
        T epsilon = T{1e-9})
    {
        return intersect(static_cast<const LinearObj<T, N>&>(line), static_cast<const PolygonObj<T, N>&>(tri), epsilon);
    }

    /**
     * @brief Computes intersection points between a triangle boundary and an infinite line (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] tri Triangle primitive.
     * @param[in] line Infinite line.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> List of ordered intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(
        const Triangle<T, N>& tri,
        const Line<T, N>& line,
        T epsilon = T{1e-9})
    {
        return intersect(static_cast<const LinearObj<T, N>&>(line), static_cast<const PolygonObj<T, N>&>(tri), epsilon);
    }

    /**
     * @brief Computes intersection points between a ray and a triangle boundary.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] ray Semi-infinite ray.
     * @param[in] tri Triangle primitive.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> List of ordered intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(
        const Ray<T, N>& ray,
        const Triangle<T, N>& tri,
        T epsilon = T{1e-9})
    {
        return intersect(static_cast<const LinearObj<T, N>&>(ray), static_cast<const PolygonObj<T, N>&>(tri), epsilon);
    }

    /**
     * @brief Computes intersection points between a triangle boundary and a ray (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] tri Triangle primitive.
     * @param[in] ray Semi-infinite ray.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> List of ordered intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(
        const Triangle<T, N>& tri,
        const Ray<T, N>& ray,
        T epsilon = T{1e-9})
    {
        return intersect(static_cast<const LinearObj<T, N>&>(ray), static_cast<const PolygonObj<T, N>&>(tri), epsilon);
    }

    /**
     * @brief Computes intersection points between a finite segment and a triangle boundary.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] seg Finite segment.
     * @param[in] tri Triangle primitive.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> List of ordered intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(
        const Segment<T, N>& seg,
        const Triangle<T, N>& tri,
        T epsilon = T{1e-9})
    {
        return intersect(static_cast<const LinearObj<T, N>&>(seg), static_cast<const PolygonObj<T, N>&>(tri), epsilon);
    }

    /**
     * @brief Computes intersection points between a triangle boundary and a finite segment (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] tri Triangle primitive.
     * @param[in] seg Finite segment.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> List of ordered intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(
        const Triangle<T, N>& tri,
        const Segment<T, N>& seg,
        T epsilon = T{1e-9})
    {
        return intersect(static_cast<const LinearObj<T, N>&>(seg), static_cast<const PolygonObj<T, N>&>(tri), epsilon);
    }

} // namespace GeometryLib
