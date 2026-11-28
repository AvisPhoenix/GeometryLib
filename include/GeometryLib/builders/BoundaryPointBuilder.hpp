/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file BoundaryPointBuilder.hpp
 * @brief Boundary projection and closest point calculation helpers for 1-M and 2-M geometric primitives.
 * @ingroup Builders
 */

#include <GeometryLib/Vector.hpp>
#include <GeometryLib/1-M/LinearObj.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/1-M/Ray.hpp>
#include <GeometryLib/1-M/Segment.hpp>
#include <GeometryLib/2-M/CircleObj.hpp>
#include <GeometryLib/2-M/PolygonObj.hpp>
#include <GeometryLib/2-M/Triangle.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <cmath>
#include <algorithm>
#include <limits>

namespace GeometryLib {

    /**
     * @brief Detailed result of projecting a query point onto a geometric boundary.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space.
     */
    template <Real T, std::size_t N>
    struct BoundaryProjectionResult {
        Vector<T, N> point;        ///< Closest orthogonal/Euclidean point coordinates on the boundary.
        T parameter;               ///< Intrinsic parameter (e.g. normalized perimeter \f$ a \in [0, 1) \f$ or linear coordinate).
        std::size_t segmentIndex;  ///< Boundary edge index \f$ k \f$ for polygonal objects.
        T distance;                ///< Euclidean distance from the query point to the closest boundary point.
    };

    /**
     * @brief Projects an arbitrary query point onto the perimeter of a polygon.
     * @details Finds the edge segment minimizing Euclidean distance to @p query.
     *          Calculates normalized perimeter coordinate \f$ a \in [0, 1) \f$.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] poly The polygon whose perimeter boundary is evaluated.
     * @param[in] query The query point in R^N.
     * @return BoundaryProjectionResult<T, N> Projection result containing closest point, parameter, edge index, and distance.
     * @throws EmptyPolygonException If @p poly has no vertices.
     */
    template <Real T, std::size_t N>
    inline BoundaryProjectionResult<T, N> projectToBoundary(const PolygonObj<T, N>& poly, const Vector<T, N>& query) {
        std::size_t n = poly.getNumVertices();
        if (n == 0) {
            throw EmptyPolygonException();
        }
        if (n == 1) {
            Vector<T, N> pt = poly.getVertices()[0];
            T dist = (query - pt).norm2();
            return BoundaryProjectionResult<T, N>{pt, T{0}, 0, dist};
        }

        const auto& vertices = poly.getVertices();
        std::size_t bestIdx = 0;
        T bestDistSq = std::numeric_limits<T>::max();
        Vector<T, N> bestPoint = vertices[0];
        T bestLocalT = T{0};

        for (std::size_t i = 0; i < n; ++i) {
            const Vector<T, N>& v0 = vertices[i];
            const Vector<T, N>& v1 = vertices[(i + 1) % n];
            Vector<T, N> d = v1 - v0;
            T lenSq = d.square();

            T t = T{0};
            Vector<T, N> proj = v0;
            if (lenSq > T{1e-18}) {
                t = std::clamp(((query - v0) * d) / lenSq, T{0}, T{1});
                proj = v0 + d * t;
            }

            T distSq = (query - proj).square();
            if (distSq < bestDistSq) {
                bestDistSq = distSq;
                bestIdx = i;
                bestPoint = proj;
                bestLocalT = t;
            }
        }

        T globalParam = (static_cast<T>(bestIdx) + bestLocalT) / static_cast<T>(n);
        if (globalParam >= T{1}) {
            globalParam = T{0};
        }

        return BoundaryProjectionResult<T, N>{bestPoint, globalParam, bestIdx, std::sqrt(std::max(T{0}, bestDistSq))};
    }

    /**
     * @brief Projects a query point onto the perimeter of a Triangle.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] tri The triangle primitive.
     * @param[in] query The query point in R^N.
     * @return BoundaryProjectionResult<T, N> Projection result.
     */
    template <Real T, std::size_t N>
    inline BoundaryProjectionResult<T, N> projectToBoundary(const Triangle<T, N>& tri, const Vector<T, N>& query) {
        return projectToBoundary(static_cast<const PolygonObj<T, N>&>(tri), query);
    }

    /**
     * @brief Projects a query point orthogonally onto an infinite Line.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space.
     * @param[in] line The infinite line primitive.
     * @param[in] query The query point in R^N.
     * @return BoundaryProjectionResult<T, N> Projection result with linear parameter \f$ t \in \mathbb{R} \f$.
     */
    template <Real T, std::size_t N>
    inline BoundaryProjectionResult<T, N> projectToBoundary(const Line<T, N>& line, const Vector<T, N>& query) {
        Vector<T, N> start = line.getStart();
        Vector<T, N> dir = line.getDirection();
        T dirSq = dir.square();
        T t = (dirSq > T{1e-18}) ? ((query - start) * dir) / dirSq : T{0};
        Vector<T, N> pt = start + dir * t;
        T dist = (query - pt).norm2();
        return BoundaryProjectionResult<T, N>{pt, t, 0, dist};
    }

    /**
     * @brief Projects a query point onto a semi-infinite Ray.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space.
     * @param[in] ray The semi-infinite ray primitive.
     * @param[in] query The query point in R^N.
     * @return BoundaryProjectionResult<T, N> Projection result with parameter clamped to \f$ t \ge 0 \f$.
     */
    template <Real T, std::size_t N>
    inline BoundaryProjectionResult<T, N> projectToBoundary(const Ray<T, N>& ray, const Vector<T, N>& query) {
        Vector<T, N> start = ray.getStart();
        Vector<T, N> dir = ray.getDirection();
        T dirSq = dir.square();
        T t = (dirSq > T{1e-18}) ? std::max(T{0}, ((query - start) * dir) / dirSq) : T{0};
        Vector<T, N> pt = start + dir * t;
        T dist = (query - pt).norm2();
        return BoundaryProjectionResult<T, N>{pt, t, 0, dist};
    }

    /**
     * @brief Projects a query point onto a finite Segment.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space.
     * @param[in] seg The finite line segment.
     * @param[in] query The query point in R^N.
     * @return BoundaryProjectionResult<T, N> Projection result with parameter clamped to \f$ t \in [0, 1] \f$.
     */
    template <Real T, std::size_t N>
    inline BoundaryProjectionResult<T, N> projectToBoundary(const Segment<T, N>& seg, const Vector<T, N>& query) {
        Vector<T, N> start = seg.getStart();
        Vector<T, N> dir = seg.getDirection();
        T dirSq = dir.square();
        T t = (dirSq > T{1e-18}) ? std::clamp(((query - start) * dir) / dirSq, T{0}, T{1}) : T{0};
        Vector<T, N> pt = start + dir * t;
        T dist = (query - pt).norm2();
        return BoundaryProjectionResult<T, N>{pt, t, 0, dist};
    }

    /**
     * @brief Projects a query point onto a polymorphic LinearObj (dispatching dynamically to Line, Ray, or Segment).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space.
     * @param[in] obj The linear object base interface.
     * @param[in] query The query point in R^N.
     * @return BoundaryProjectionResult<T, N> Projection result.
     */
    template <Real T, std::size_t N>
    inline BoundaryProjectionResult<T, N> projectToBoundary(const LinearObj<T, N>& obj, const Vector<T, N>& query) {
        if (auto pSeg = dynamic_cast<const Segment<T, N>*>(&obj)) return projectToBoundary(*pSeg, query);
        if (auto pRay = dynamic_cast<const Ray<T, N>*>(&obj)) return projectToBoundary(*pRay, query);
        if (auto pLine = dynamic_cast<const Line<T, N>*>(&obj)) return projectToBoundary(*pLine, query);
        
        Vector<T, N> start = obj.getStart();
        Vector<T, N> dir = obj.getDirection();
        T dirSq = dir.square();
        T t = (dirSq > T{1e-18}) ? ((query - start) * dir) / dirSq : T{0};
        Vector<T, N> pt = start + dir * t;
        T dist = (query - pt).norm2();
        return BoundaryProjectionResult<T, N>{pt, t, 0, dist};
    }

    /**
     * @brief Projects a query point onto the circular perimeter of a CircleObj.
     * @details Projects @p query onto the circle's embedding plane and radial boundary,
     *          returning normalized angle parameter \f$ \theta / (2\pi) \in [0, 1) \f$.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] circle The circle primitive.
     * @param[in] query The query point in R^N.
     * @param[in] epsilon Numerical tolerance for concentric center-proximity check.
     * @return BoundaryProjectionResult<T, N> Projection result.
     */
    template <Real T, std::size_t N>
    inline BoundaryProjectionResult<T, N> projectToBoundary(const CircleObj<T, N>& circle, const Vector<T, N>& query, T epsilon = T{1e-9}) {
        Vector<T, N> center = circle.getCenter();
        T radius = circle.getRadius();
        Vector<T, N> e1 = circle.getE1();
        Vector<T, N> e2 = circle.getE2();

        Vector<T, N> v = query - center;
        T u = v * e1;
        T w = v * e2;
        T rPlaneSq = u * u + w * w;

        if (rPlaneSq < epsilon * epsilon) {
            Vector<T, N> pt = center + e1 * radius;
            T dist = (query - pt).norm2();
            return BoundaryProjectionResult<T, N>{pt, T{0}, 0, dist};
        }

        T theta = std::atan2(w, u);
        if (theta < T{0}) {
            theta += static_cast<T>(2.0 * M_PI);
        }

        Vector<T, N> pt = center + (e1 * std::cos(theta) + e2 * std::sin(theta)) * radius;
        T dist = (query - pt).norm2();
        T param = theta / static_cast<T>(2.0 * M_PI);
        if (param >= T{1}) param = T{0};

        return BoundaryProjectionResult<T, N>{pt, param, 0, dist};
    }

    /**
     * @brief Computes the closest point on the boundary of a PolygonObj to a given query point.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] poly The polygon object.
     * @param[in] query The query point in R^N.
     * @return Vector<T, N> Coordinates of the closest point on the polygon perimeter.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> closestPointOnBoundary(const PolygonObj<T, N>& poly, const Vector<T, N>& query) {
        return projectToBoundary(poly, query).point;
    }

    /**
     * @brief Computes the closest point on the boundary of a Triangle to a given query point.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] tri The triangle object.
     * @param[in] query The query point in R^N.
     * @return Vector<T, N> Coordinates of the closest point on the triangle perimeter.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> closestPointOnBoundary(const Triangle<T, N>& tri, const Vector<T, N>& query) {
        return projectToBoundary(tri, query).point;
    }

    /**
     * @brief Computes the closest point on an arbitrary LinearObj to a given query point.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space.
     * @param[in] obj The linear object base reference.
     * @param[in] query The query point in R^N.
     * @return Vector<T, N> Coordinates of the closest point on the linear entity.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> closestPointOnBoundary(const LinearObj<T, N>& obj, const Vector<T, N>& query) {
        return projectToBoundary(obj, query).point;
    }

    /**
     * @brief Computes the closest point on an infinite Line to a given query point.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space.
     * @param[in] line The line primitive.
     * @param[in] query The query point in R^N.
     * @return Vector<T, N> Coordinates of the orthogonal projection point.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> closestPointOnBoundary(const Line<T, N>& line, const Vector<T, N>& query) {
        return projectToBoundary(line, query).point;
    }

    /**
     * @brief Computes the closest point on a semi-infinite Ray to a given query point.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space.
     * @param[in] ray The ray primitive.
     * @param[in] query The query point in R^N.
     * @return Vector<T, N> Coordinates of the clamped projection point.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> closestPointOnBoundary(const Ray<T, N>& ray, const Vector<T, N>& query) {
        return projectToBoundary(ray, query).point;
    }

    /**
     * @brief Computes the closest point on a finite Segment to a given query point.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space.
     * @param[in] seg The segment primitive.
     * @param[in] query The query point in R^N.
     * @return Vector<T, N> Coordinates of the closest point along the segment.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> closestPointOnBoundary(const Segment<T, N>& seg, const Vector<T, N>& query) {
        return projectToBoundary(seg, query).point;
    }

    /**
     * @brief Computes the closest point on the circular circumference of a CircleObj to a given query point.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] circle The circle primitive.
     * @param[in] query The query point in R^N.
     * @param[in] epsilon Numerical tolerance for concentric center check.
     * @return Vector<T, N> Coordinates of the closest point on the circle circumference.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> closestPointOnBoundary(const CircleObj<T, N>& circle, const Vector<T, N>& query, T epsilon = T{1e-9}) {
        return projectToBoundary(circle, query, epsilon).point;
    }

} // namespace GeometryLib
