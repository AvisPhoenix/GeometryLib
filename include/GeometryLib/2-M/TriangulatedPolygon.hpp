/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file TriangulatedPolygon.hpp
 * @brief Representation of a polygon decomposed into a triangular mesh for area and containment testing.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/2-M/PolygonObj.hpp>
#include <GeometryLib/2-M/FreePolygon.hpp>
#include <GeometryLib/2-M/Triangle.hpp>
#include <array>
#include <vector>

namespace GeometryLib {

/**
 * @brief Represents a planar polygon whose interior is partitioned into a collection of triangles.
 * @details Decomposes a planar polygon into a triangular mesh (represented by index triplets into the vertex array).
 *          This decomposition enables:
 *          - Exact surface area computation across arbitrary dimensions \f$ N \ge 2 \f$ by summing triangle areas:
 *            \f[
 *                \text{Area} = \sum_{k=0}^{m-1} \text{Area}(T_k)
 *            \f]
 *          - Interior point containment testing via barycentric tests over individual component triangles.
 *
 *          By default, applies a standard fan triangulation originating from vertex \f$ \mathbf{v}_0 \f$,
 *          suitable for convex and star-shaped polygons. Arbitrary triangulation meshes can be provided
 *          via @ref setTriangulationIndices.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API TriangulatedPolygon : virtual public PolygonObj<T, N> {
public:
    /**
     * @brief Default constructor initializing an empty triangulated polygon.
     */
    TriangulatedPolygon() = default;

    /**
     * @brief Constructs a triangulated polygon from a vertex sequence and computes standard fan triangulation.
     * @param[in] v Vector of vertex coordinates in \f$ \mathbb{R}^N \f$.
     */
    explicit TriangulatedPolygon(const std::vector<Vector<T, N>>& v) : PolygonObj<T, N>(v) {
        calculateStandardTriangulation();
    }

    /**
     * @brief Constructs a triangulated polygon from an existing @ref FreePolygon.
     * @param[in] freePoly Free polygon whose vertices are copied.
     */
    explicit TriangulatedPolygon(const FreePolygon<T, N>& freePoly) 
        : PolygonObj<T, N>(freePoly.getVertices()) {
        calculateStandardTriangulation();
    }

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~TriangulatedPolygon() = default;

    /**
     * @brief Generates a standard fan triangulation originating from the first vertex (\f$ \mathbf{v}_0 \f$).
     * @details Generates triangles with indices \f$ (0, i, i+1) \f$ for \f$ i = 1, \dots, n-2 \f$.
     * @note Only valid for convex polygons or star-shaped polygons with kernel containing \f$ \mathbf{v}_0 \f$.
     */
    void calculateStandardTriangulation() {
        indices.clear();
        if (this->vertices.size() < 3) return;

        for (std::size_t i = 1; i < this->vertices.size() - 1; ++i) {
            indices.push_back({0, i, i + 1});
        }
    }

    /**
     * @brief Sets custom triangulation index triplets for the polygon interior.
     * @param[in] idx Vector of 3-element index arrays referencing vertex positions.
     */
    void setTriangulationIndices(const std::vector<std::array<std::size_t, 3>>& idx) {
        indices = idx;
    }

    /**
     * @brief Calculates the total surface area by summing the areas of all constituent triangles.
     * @details Evaluates:
     *          \f[
     *              \text{Area} = \sum_{k} \text{Area}(\Delta(\mathbf{v}_{i_k}, \mathbf{v}_{j_k}, \mathbf{v}_{l_k}))
     *          \f]
     * @return Total surface area in units squared.
     */
    T getArea() const override {
        T totalArea = T{0};
        for (const auto& idx : indices) {
            if (idx[0] < this->vertices.size() && 
                idx[1] < this->vertices.size() && 
                idx[2] < this->vertices.size()) {
                Triangle<T, N> tri(this->vertices[idx[0]], 
                                 this->vertices[idx[1]], 
                                 this->vertices[idx[2]]);
                totalArea += tri.getArea();
            }
        }
        return totalArea;
    }

    /**
     * @brief Determines whether a query point is strictly inside the triangulated polygon interior.
     * @details Tests whether the point is excluded from the perimeter boundary and is contained
     *          within at least one of the component triangles.
     * @param[in] P Query point coordinate vector in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance for boundary and coplanarity checks.
     * @return `true` if \f$ P \f$ is strictly in the interior.
     */
    bool isInsideFigure(const Vector<T, N>& P, T epsilon = T{1e-9}) const override {
        if (this->vertices.size() < 3 || indices.empty()) return false;
        if (this->isOnPerimeter(P, epsilon)) return false;

        for (const auto& idx : indices) {
            if (idx[0] < this->vertices.size() && 
                idx[1] < this->vertices.size() && 
                idx[2] < this->vertices.size()) {
                Triangle<T, N> tri(this->vertices[idx[0]], 
                                   this->vertices[idx[1]], 
                                   this->vertices[idx[2]]);
                if (tri.containsFigure(P, epsilon)) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * @brief Determines whether a query point is contained within the polygon (interior or boundary).
     * @param[in] P Query point coordinate vector in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance.
     * @return `true` if \f$ P \f$ is inside or on the boundary perimeter.
     */
    bool containsFigure(const Vector<T, N>& P, T epsilon = T{1e-9}) const override {
        if (this->vertices.size() < 3 || indices.empty()) return false;
        if (this->isOnPerimeter(P, epsilon)) return true;
        return isInsideFigure(P, epsilon);
    }

protected:
    std::vector<std::array<std::size_t, 3>> indices; ///< Triangulation index triplets referencing vertices.
};

} // namespace GeometryLib
