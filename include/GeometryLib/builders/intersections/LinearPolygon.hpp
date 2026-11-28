/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file LinearPolygon.hpp
 * @brief Boundary intersection solvers between 1-M linear primitives and 2-M polygon boundaries.
 * @ingroup Builders
 */

#include <GeometryLib/1-M/LinearObj.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/1-M/Ray.hpp>
#include <GeometryLib/1-M/Segment.hpp>
#include <GeometryLib/2-M/PolygonObj.hpp>
#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/builders/intersections/LinearLinear.hpp>
#include <GeometryLib/builders/intersections/PlaneLine.hpp>
#include <vector>
#include <cmath>
#include <algorithm>

namespace GeometryLib {

    namespace detail {

        /**
         * @brief Appends boundary endpoints of collinear overlapping segments along a linear primitive.
         * @tparam T Coordinate scalar type conforming to @ref Real.
         * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
         * @param[in] edge Polygon boundary edge segment.
         * @param[in] L Linear primitive overlapping the edge.
         * @param[in,out] pts Collection of accumulated intersection points.
         */
        template <Real T, std::size_t N>
        inline void appendOverlapEndpoints(
            const Segment<T, N>& edge,
            const LinearObj<T, N>& L,
            std::vector<Vector<T, N>>& pts)
        {
            Vector<T, N> A = edge.getStart();
            Vector<T, N> B = edge.getEnd();
            Vector<T, N> D = B - A;
            T dSq = D.square();
            if (dSq < T{1e-12}) {
                if (L.isInside(A)) pts.push_back(A);
                return;
            }

            if (auto pSeg = dynamic_cast<const Segment<T, N>*>(&L)) {
                Vector<T, N> P0 = pSeg->getStart();
                Vector<T, N> P1 = pSeg->getEnd();
                T u0 = (P0 - A) * D / dSq;
                T u1 = (P1 - A) * D / dSq;
                T uMin = std::max(T{0}, std::min(u0, u1));
                T uMax = std::min(T{1}, std::max(u0, u1));
                if (uMin <= uMax + T{1e-9}) {
                    pts.push_back(A + D * uMin);
                    if (uMax - uMin > T{1e-9}) {
                        pts.push_back(A + D * uMax);
                    }
                }
            } else if (auto pRay = dynamic_cast<const Ray<T, N>*>(&L)) {
                Vector<T, N> P0 = pRay->getStart();
                Vector<T, N> dir = pRay->getDirection();
                T dirSq = dir.square();
                if (dirSq > T{1e-12}) {
                    T tA = (A - P0) * dir / dirSq;
                    T tB = (B - P0) * dir / dirSq;
                    if (tA >= -T{1e-9} && tB >= -T{1e-9}) {
                        pts.push_back(A);
                        pts.push_back(B);
                    } else if (tA >= -T{1e-9}) {
                        pts.push_back(A);
                        if (edge.isInside(P0)) pts.push_back(P0);
                    } else if (tB >= -T{1e-9}) {
                        pts.push_back(B);
                        if (edge.isInside(P0)) pts.push_back(P0);
                    }
                }
            } else { // Line
                pts.push_back(A);
                pts.push_back(B);
            }
        }

    } // namespace detail

    /**
     * @brief Computes all intersection points between a linear object and a polygon boundary.
     * @details Iterates over all bounding edges of the polygon, computing segment-linear intersections.
     *          Collinear overlaps are resolved to interval endpoints via @ref detail::appendOverlapEndpoints.
     *          For \f$ N \ge 3 \f$, also checks out-of-plane piercing lines intersecting polygon edges.
     *          Deduplicates intersecting points and sorts them monotonically along the line direction:
     *          \f[
     *              t = (P - \mathbf{s}) \cdot \mathbf{d}
     *          \f]
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] L Linear primitive (Line, Ray, or Segment).
     * @param[in] poly Polygon object.
     * @param[in] epsilon Numerical tolerance for deduplication and distance tests.
     * @return std::vector<Vector<T, N>> Ordered list of unique intersection points along @p L.
     * @throws NoIntersectionException If no intersection points exist.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(
        const LinearObj<T, N>& L,
        const PolygonObj<T, N>& poly,
        T epsilon = T{1e-9})
    {
        std::size_t n = poly.getNumVertices();
        if (n < 2) throw NoIntersectionException();

        std::vector<Vector<T, N>> rawPts;

        for (std::size_t i = 0; i < n; ++i) {
            Segment<T, N> edge = poly.getSegment(i);
            try {
                Vector<T, N> p = intersect(L, edge);
                if (L.isInside(p) && edge.isInside(p)) {
                    rawPts.push_back(p);
                }
            } catch (const OverlappingLinearObjectsException&) {
                detail::appendOverlapEndpoints(edge, L, rawPts);
            } catch (...) {
                // No intersection on this edge
            }
        }

        // Deduplicate points
        std::vector<Vector<T, N>> uniquePts;
        for (const auto& p : rawPts) {
            bool exists = false;
            for (const auto& u : uniquePts) {
                if ((p - u).norm2() < static_cast<double>(epsilon) || (p - u).square() < T{1e-12}) {
                    exists = true;
                    break;
                }
            }
            if (!exists) {
                uniquePts.push_back(p);
            }
        }

        // Check 3D/N-D piercing plane intersection if no coplanar edge intersections found
        if (uniquePts.empty() && N >= 3 && n >= 3) {
            const auto& verts = poly.getVertices();
            try {
                // Find supporting plane of polygon
                Vector<T, N> v0 = verts[0];
                Vector<T, N> v1 = verts[1];
                Vector<T, N> dir1 = v1 - v0;
                for (std::size_t j = 2; j < n; ++j) {
                    Vector<T, N> dir2 = verts[j] - v0;
                    try {
                        Plane<T, N> plane(v0, dir1, dir2);
                        Line<T, N> lineL(L.getStart(), L.getEnd());
                        Vector<T, N> Q = intersect(plane, lineL);
                        if (L.isInside(Q)) {
                            // Check if Q lies on any edge of the polygon
                            for (std::size_t e = 0; e < n; ++e) {
                                Segment<T, N> edge = poly.getSegment(e);
                                if (edge.getDistance(Q) < epsilon) {
                                    uniquePts.push_back(Q);
                                    break;
                                }
                            }
                        }
                        if (!uniquePts.empty()) break;
                    } catch (...) {
                        // Collinear points, try next
                    }
                }
            } catch (...) {
                // Could not determine plane
            }
        }

        if (uniquePts.empty()) {
            throw NoIntersectionException();
        }

        // Sort intersection points along L's direction
        Vector<T, N> start = L.getStart();
        Vector<T, N> dir = L.getDirection();
        std::sort(uniquePts.begin(), uniquePts.end(), [&](const Vector<T, N>& a, const Vector<T, N>& b) {
            T tA = (a - start) * dir;
            T tB = (b - start) * dir;
            return tA < tB;
        });

        return uniquePts;
    }

    /**
     * @brief Computes all intersection points between a polygon boundary and a linear object (symmetric overload).
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] poly Polygon object.
     * @param[in] L Linear primitive (Line, Ray, or Segment).
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> Ordered list of unique intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(
        const PolygonObj<T, N>& poly,
        const LinearObj<T, N>& L,
        T epsilon = T{1e-9})
    {
        return intersect(L, poly, epsilon);
    }

    // Explicit overloads for Line, Ray, Segment

    /**
     * @brief Computes intersection points between an infinite line and a polygon boundary.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] line Infinite line.
     * @param[in] poly Polygon object.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> Ordered list of intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Line<T, N>& line, const PolygonObj<T, N>& poly, T epsilon = T{1e-9}) {
        return intersect(static_cast<const LinearObj<T, N>&>(line), poly, epsilon);
    }

    /**
     * @brief Computes intersection points between a polygon boundary and an infinite line (symmetric overload).
     * @tparam T Coordinate scalar type.
     * @tparam N Spatial dimension (\f$ N \ge 2 \f$).
     * @param[in] poly Polygon object.
     * @param[in] line Infinite line.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> Ordered list of intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const PolygonObj<T, N>& poly, const Line<T, N>& line, T epsilon = T{1e-9}) {
        return intersect(static_cast<const LinearObj<T, N>&>(line), poly, epsilon);
    }

    /**
     * @brief Computes intersection points between a ray and a polygon boundary.
     * @tparam T Coordinate scalar type.
     * @tparam N Spatial dimension (\f$ N \ge 2 \f$).
     * @param[in] ray Semi-infinite ray.
     * @param[in] poly Polygon object.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> Ordered list of intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Ray<T, N>& ray, const PolygonObj<T, N>& poly, T epsilon = T{1e-9}) {
        return intersect(static_cast<const LinearObj<T, N>&>(ray), poly, epsilon);
    }

    /**
     * @brief Computes intersection points between a polygon boundary and a ray (symmetric overload).
     * @tparam T Coordinate scalar type.
     * @tparam N Spatial dimension (\f$ N \ge 2 \f$).
     * @param[in] poly Polygon object.
     * @param[in] ray Semi-infinite ray.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> Ordered list of intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const PolygonObj<T, N>& poly, const Ray<T, N>& ray, T epsilon = T{1e-9}) {
        return intersect(static_cast<const LinearObj<T, N>&>(ray), poly, epsilon);
    }

    /**
     * @brief Computes intersection points between a finite segment and a polygon boundary.
     * @tparam T Coordinate scalar type.
     * @tparam N Spatial dimension (\f$ N \ge 2 \f$).
     * @param[in] seg Finite segment.
     * @param[in] poly Polygon object.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> Ordered list of intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const Segment<T, N>& seg, const PolygonObj<T, N>& poly, T epsilon = T{1e-9}) {
        return intersect(static_cast<const LinearObj<T, N>&>(seg), poly, epsilon);
    }

    /**
     * @brief Computes intersection points between a polygon boundary and a finite segment (symmetric overload).
     * @tparam T Coordinate scalar type.
     * @tparam N Spatial dimension (\f$ N \ge 2 \f$).
     * @param[in] poly Polygon object.
     * @param[in] seg Finite segment.
     * @param[in] epsilon Numerical tolerance.
     * @return std::vector<Vector<T, N>> Ordered list of intersection points.
     */
    template <Real T, std::size_t N>
    inline std::vector<Vector<T, N>> intersect(const PolygonObj<T, N>& poly, const Segment<T, N>& seg, T epsilon = T{1e-9}) {
        return intersect(static_cast<const LinearObj<T, N>&>(seg), poly, epsilon);
    }

} // namespace GeometryLib
