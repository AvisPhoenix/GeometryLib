/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file FreePolygon.hpp
 * @brief Representation of a mutable polygon supporting dynamic vertex insertion and 2D crossing tests.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/2-M/PolygonObj.hpp>
#include <GeometryLib/detail/PlaneProjection.hpp>
#include <vector>
#include <stdexcept>
#include <utility>

namespace GeometryLib {

/**
 * @brief Represents a mutable polygon supporting dynamic vertex manipulation and point containment.
 * @details Unlike fixed polygonal primitives, @ref FreePolygon allows:
 *          - Appending and inserting vertices at arbitrary sequence indices.
 *          - Finding closest edges to an external query point and inserting projected or free points.
 *          - Evaluating point-in-polygon containment for 2D polygons using the ray-crossing
 *            (PNPOLY / W. Randolph Franklin) algorithm.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API FreePolygon : virtual public PolygonObj<T, N> {
public:
    inline static T epsilon = static_cast<T>(1e-9); ///< Default tolerance threshold for point coincidence and containment.

    /**
     * @brief Default constructor initializing an empty mutable polygon.
     */
    FreePolygon() = default;

    /**
     * @brief Constructs a free polygon initialized with an ordered vertex sequence.
     * @param[in] vertex Vector of vertex coordinate vectors in \f$ \mathbb{R}^N \f$.
     */
    explicit FreePolygon(const std::vector<Vector<T, N>>& vertex) : PolygonObj<T, N>(vertex) {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~FreePolygon() = default;

    /**
     * @brief Appends a new vertex to the end of the polygon's vertex sequence.
     * @param[in] vertex Coordinate vector of the vertex to append.
     */
    void addVertex(const Vector<T, N>& vertex) {
        this->vertices.push_back(vertex);
    }

    /**
     * @brief Inserts a vertex at the specified position index.
     * @details If index exceeds current vertex count, the vertex is appended to the back.
     * @param[in] index Insertion index.
     * @param[in] vertex Coordinate vector of the vertex to insert.
     */
    void insertVertex(std::size_t index, const Vector<T, N>& vertex) {
        if (index > this->vertices.size()) {
            this->vertices.push_back(vertex);
        } else {
            this->vertices.insert(this->vertices.begin() + index, vertex);
        }
    }

    /**
     * @brief Finds the closest boundary edge to a query point and inserts the projected closest point.
     * @details If the projected point already exists within tolerance @ref epsilon, no new vertex is inserted.
     * @param[in] point External query reference point.
     * @throws std::runtime_error If the polygon contains fewer than 2 vertices.
     */
    void addPointClosestEdge(const Vector<T, N>& point) {
        validateVertexCount();
        Vector<T, N> closest;
        std::size_t idx = findClosestEdge(point, closest);
        if (!hasVertex(closest)) {
            this->insertVertex(idx + 1, closest);
        }
    }

    /**
     * @brief Finds the closest boundary edge to a query point and inserts the query point itself between the edge vertices.
     * @param[in] point Coordinate vector of the point to insert.
     * @throws std::runtime_error If the polygon contains fewer than 2 vertices.
     */
    void addPointFreeClosestEdge(const Vector<T, N>& point) {
        validateVertexCount();
        Vector<T, N> closest;
        std::size_t idx = findClosestEdge(point, closest);
        this->insertVertex(idx + 1, point);
    }

    /**
     * @brief Clears all vertices from the polygon.
     */
    void clear() {
        this->vertices.clear();
    }

    /**
     * @brief Default surface area calculation for an arbitrary free polygon.
     * @note Returns 0 because an arbitrary free vertex sequence may be non-planar, self-intersecting, or non-simple.
     * @return Always returns 0. For area calculation, convert to @ref TriangulatedPolygon.
     */
    T getArea() const override {
        return T{0};
    }

    /**
     * @brief Determines whether a query point is strictly inside the polygon interior.
     * @details In 2D (\f$ N = 2 \f$), uses the Jordan curve ray-crossing test (PNPOLY).
     *          For dimensions \f$ N > 2 \f$, returns `false` (requires explicit planar triangulation).
     * @param[in] P Query point coordinate vector in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance for perimeter exclusion.
     * @return `true` if \f$ P \f$ is strictly inside.
     */
    bool isInsideFigure(const Vector<T, N>& P, T epsilon = T{1e-9}) const override {
        if constexpr (N == 2) {
            if (this->vertices.size() < 3) return false;
            if (this->isOnPerimeter(P, epsilon)) return false;

            std::vector<std::pair<T, T>> uv2d;
            uv2d.reserve(this->vertices.size());
            for (const auto& v : this->vertices) {
                uv2d.emplace_back(v[0], v[1]);
            }
            return detail::pnpolyCrossingTest(uv2d, P[0], P[1]);
        } else {
            // For N > 2, unsupported without explicit triangulation
            (void)P;
            (void)epsilon;
            return false;
        }
    }

    /**
     * @brief Determines whether a query point is contained within the polygon (interior or boundary).
     * @param[in] P Query point coordinate vector in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance.
     * @return `true` if \f$ P \f$ is inside or lies on a perimeter edge.
     */
    bool containsFigure(const Vector<T, N>& P, T epsilon = T{1e-9}) const override {
        if constexpr (N == 2) {
            if (this->vertices.size() < 3) return false;
            if (this->isOnPerimeter(P, epsilon)) return true;
            return isInsideFigure(P, epsilon);
        } else {
            (void)P;
            (void)epsilon;
            return false;
        }
    }

private:
    /**
     * @brief Validates that the polygon contains at least 2 vertices for edge calculations.
     * @throws std::runtime_error If fewer than 2 vertices are present.
     */
    void validateVertexCount() const {
        if (this->vertices.size() < 2) {
            throw std::runtime_error("Polygon must have at least 2 vertices");
        }
    }

    /**
     * @brief Computes squared Euclidean distance from a point to the i-th edge segment.
     * @param[in] idx Edge index.
     * @param[in] point Query point.
     * @param[out] out_closest Reconstructed closest point on the segment.
     * @return Squared Euclidean distance.
     */
    T getSegmentDistSq(std::size_t idx, const Vector<T, N>& point, Vector<T, N>& out_closest) const {
        out_closest = this->getSegment(idx).getClosestPoint(point);
        return (point - out_closest).square();
    }

    /**
     * @brief Helper to update closest edge search candidates.
     * @param[in] idx Candidate edge index.
     * @param[in] point Query point.
     * @param[in,out] best_idx Running index of closest edge.
     * @param[in,out] min_dist_sq Running minimum squared distance.
     * @param[in,out] best_closest Running closest point coordinates.
     */
    void updateBestEdge(std::size_t idx, const Vector<T, N>& point, std::size_t& best_idx, T& min_dist_sq, Vector<T, N>& best_closest) const {
        Vector<T, N> closest;
        T dist_sq = getSegmentDistSq(idx, point, closest);
        if (min_dist_sq < T{0} || dist_sq < min_dist_sq) {
            min_dist_sq = dist_sq;
            best_idx = idx;
            best_closest = closest;
        }
    }

    /**
     * @brief Finds the edge closest to a query point.
     * @param[in] point Query point.
     * @param[out] out_closest Closest point lying on the nearest edge.
     * @return Index of the nearest edge segment.
     */
    std::size_t findClosestEdge(const Vector<T, N>& point, Vector<T, N>& out_closest) const {
        std::size_t best_idx = 0;
        T min_dist_sq = -1;
        for (std::size_t i = 0; i < this->vertices.size(); ++i) {
            updateBestEdge(i, point, best_idx, min_dist_sq, out_closest);
        }
        return best_idx;
    }

    /**
     * @brief Checks if a vertex coincident with the given point already exists within tolerance @ref epsilon.
     * @param[in] point Query vertex coordinate.
     * @return `true` if a coincident vertex exists.
     */
    bool hasVertex(const Vector<T, N>& point) const {
        const double eps_sq = static_cast<double>(epsilon) * static_cast<double>(epsilon);
        for (const auto& vertex : this->vertices) {
            if ((point - vertex).square() <= eps_sq) { return true; }
        }
        return false;
    }
};

} // namespace GeometryLib
