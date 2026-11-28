/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file PolygonObj.hpp
 * @brief Abstract base class for static polygonal 2-manifold geometries in N-dimensional space.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/1-M/Segment.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <vector>
#include <numeric>
#include <cmath>
#include <stdexcept>

namespace GeometryLib {

/**
 * @brief Abstract base class representing a planar polygonal figure embedded in N-dimensional space.
 * @details Represents a polygon defined by an ordered sequence of vertices
 *          \f$ \{\mathbf{v}_0, \mathbf{v}_1, \dots, \mathbf{v}_{n-1}\} \subset \mathbb{R}^N \f$.
 *          By convention, vertices are ordered sequentially along the polygon perimeter (counter-clockwise
 *          with respect to the outward planar normal for standard planar embeddings).
 *
 *          Provides unified geometric calculations including:
 *          - Total perimeter length:
 *            \f[
 *                P = \sum_{i=0}^{n-1} \|\mathbf{v}_{(i+1)\bmod n} - \mathbf{v}_i\|
 *            \f]
 *          - Centroid of vertices:
 *            \f[
 *                \mathbf{c} = \frac{1}{n} \sum_{i=0}^{n-1} \mathbf{v}_i
 *            \f]
 *          - Boundary edge iteration via @ref Segment and @ref Line accessors.
 *          - Normalized parameterization along the boundary perimeter \f$ [0, 1) \f$.
 *          - Point-in-polygon and boundary proximity predicates.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API PolygonObj {
public:
    /**
     * @brief Default constructor initializing an empty polygon with zero vertices.
     */
    PolygonObj() = default;

    /**
     * @brief Constructs a polygon from an ordered sequence of boundary vertices.
     * @param[in] vertices Vector of vertex coordinates in \f$ \mathbb{R}^N \f$.
     */
    explicit PolygonObj(const std::vector<Vector<T, N>>& vertices) : vertices(vertices) {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~PolygonObj() = default;

    /**
     * @brief Retrieves the ordered sequence of vertices defining the polygon.
     * @return Const reference to the vertex vector.
     */
    const std::vector<Vector<T, N>>& getVertices() const { return vertices; }

    /**
     * @brief Retrieves the number of vertices in this polygon.
     * @return Vertex count \f$ n \f$.
     */
    std::size_t getNumVertices() const { return vertices.size(); }

    /**
     * @brief Preallocates internal storage capacity for vertices.
     * @param[in] n Target capacity.
     */
    virtual void reserve(std::size_t n) {
        vertices.reserve(n);
    }

    /**
     * @brief Calculates the total boundary perimeter length of the closed polygon.
     * @details Evaluates the sum of Euclidean distances between successive vertices:
     *          \f[
     *              P = \sum_{i=0}^{n-1} \|\mathbf{v}_{(i+1)\bmod n} - \mathbf{v}_i\|
     *          \f]
     * @return Total perimeter length. Returns 0 if fewer than 2 vertices are present.
     */
    virtual T getPerimeter() const {
        if (vertices.size() < 2) return T{0};
        T perimeter = T{0};
        for (std::size_t i = 0; i < vertices.size(); ++i) {
            perimeter += (vertices[(i + 1) % vertices.size()] - vertices[i]).norm2();
        }
        return perimeter;
    }

    /**
     * @brief Pure virtual method to compute the surface area of the polygon.
     * @return Surface area in units squared.
     */
    virtual T getArea() const = 0;

    /**
     * @brief Computes the vertex centroid (arithmetic mean of vertex positions).
     * @details Evaluates:
     *          \f[
     *              \mathbf{c} = \frac{1}{n} \sum_{i=0}^{n-1} \mathbf{v}_i
     *          \f]
     * @return Centroid coordinate vector in \f$ \mathbb{R}^N \f$. Returns zero vector if empty.
     */
    virtual Vector<T, N> getCentroid() const {
        if (vertices.empty()) return Vector<T, N>();
        Vector<T, N> sum = std::accumulate(vertices.begin(), vertices.end(), Vector<T, N>());
        return sum * (T{1} / static_cast<T>(vertices.size()));
    }

    /**
     * @brief Retrieves the directed finite line segment corresponding to the \f$ i \f$-th polygon edge.
     * @details Connects vertex \f$ \mathbf{v}_{i\bmod n} \f$ to vertex \f$ \mathbf{v}_{(i+1)\bmod n} \f$.
     * @param[in] i Edge index (wrapped modulo \f$ n \f$).
     * @return Finite @ref Segment between the edge endpoints.
     * @throws std::runtime_error If the polygon contains fewer than 2 vertices.
     */
    Segment<T, N> getSegment(std::size_t i) const {
        if (vertices.size() < 2) throw std::runtime_error("Polygon must have at least 2 vertices");
        std::size_t n = vertices.size();
        return Segment<T, N>(vertices[i % n], vertices[(i + 1) % n]);
    }

    /**
     * @brief Retrieves the infinite directed line passing through the \f$ i \f$-th polygon edge.
     * @details Passes through vertex \f$ \mathbf{v}_{i\bmod n} \f$ and \f$ \mathbf{v}_{(i+1)\bmod n} \f$.
     * @param[in] i Edge index (wrapped modulo \f$ n \f$).
     * @return Infinite @ref Line coincident with the edge.
     * @throws std::runtime_error If the polygon contains fewer than 2 vertices.
     */
    Line<T, N> getLine(std::size_t i) const {
        if (vertices.size() < 2) throw std::runtime_error("Polygon must have at least 2 vertices");
        std::size_t n = vertices.size();
        return Line<T, N>(vertices[i % n], vertices[(i + 1) % n]);
    }

    /**
     * @brief Evaluates a point along the polygon boundary perimeter for a normalized parameter \f$ a \f$.
     * @details Treats the boundary edges as piecewise linear segments of equal parametric length \f$ 1/n \f$.
     *          Values outside \f$ [0, 1) \f$ are wrapped into \f$ [0, 1) \f$ via modular arithmetic.
     * @param[in] a Boundary parameter.
     * @return Interpolated coordinate vector on the polygon boundary.
     * @throws EmptyPolygonException If the polygon contains no vertices.
     */
    Vector<T, N> getPoint(T a) const {
        if (vertices.empty()) throw EmptyPolygonException();
        if (vertices.size() == 1) return vertices[0];

        // Wrap a to [0, 1]
        a = a - std::floor(a);

        T n = static_cast<T>(vertices.size());
        T scaled_a = a * n;
        T floor_a = std::floor(scaled_a);
        
        // Handle floating point precision for a=1.0 (after wrapping it becomes 0.0)
        if (a >= T{1}) {
            return vertices[0];
        }

        std::size_t index = static_cast<std::size_t>(floor_a);
        T t = scaled_a - floor_a;

        return vertices[index] * (T{1} - t) + vertices[(index + 1) % vertices.size()] * t;
    }

    /**
     * @brief Determines whether a query point lies on the outer boundary/perimeter of the polygon.
     * @param[in] P Query point coordinate vector in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Maximum Euclidean distance tolerance to any boundary segment.
     * @return `true` if the Euclidean distance from \f$ P \f$ to any boundary edge is \f$ \le \epsilon \f$.
     */
    virtual bool isOnPerimeter(const Vector<T, N>& P, T epsilon = T{1e-8}) const {
        if (vertices.size() < 2) return false;
        for (std::size_t i = 0; i < vertices.size(); ++i) {
            Vector<T, N> closest = getSegment(i).getClosestPoint(P);
            if ((P - closest).square() <= epsilon * epsilon) {
                return true;
            }
        }
        return false;
    }

    /**
     * @brief Determines whether a query point is strictly inside the polygon interior.
     * @details Returns `false` if the point lies outside the figure or on its boundary.
     * @param[in] P Query point coordinate vector in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance for coplanarity and boundary exclusion checks.
     * @return `true` if \f$ P \f$ is strictly contained in the interior.
     */
    virtual bool isInsideFigure(const Vector<T, N>& P, T epsilon = T{1e-9}) const = 0;

    /**
     * @brief Determines whether a query point is contained within the polygon (interior or boundary).
     * @param[in] P Query point coordinate vector in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance for coplanarity and boundary inclusion checks.
     * @return `true` if \f$ P \f$ is in the interior or lies on any outer perimeter edge.
     */
    virtual bool containsFigure(const Vector<T, N>& P, T epsilon = T{1e-9}) const = 0;

protected:
    std::vector<Vector<T, N>> vertices; ///< Ordered sequence of polygon vertex coordinates in \f$ \mathbb{R}^N \f$.
};

} // namespace GeometryLib
