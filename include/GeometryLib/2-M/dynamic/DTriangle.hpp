/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DTriangle.hpp
 * @brief Dynamic reactive triangle defined by three dynamic points in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/dynamic/DPolygonObj.hpp>
#include <GeometryLib/2-M/Triangle.hpp>
#include <GeometryLib/dynamic/DependencyGraph.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive 2-simplex (triangle) defined by three dynamic vertices in \f$ \mathbb{R}^N \f$.
     * @details Inherits from @ref Triangle and @ref DPolygonObj. Formed by three dynamic control points:
     *          \f$ \mathbf{p}_1, \mathbf{p}_2, \mathbf{p}_3 \f$.
     *
     *          ### Reactive Updates & Degenerate Conditions
     *          - Registers directed dependencies on `p1`, `p2`, and `p3` in the @ref DependencyGraph.
     *          - When any vertex moves, updates its internal coordinates and re-evaluates planar area,
     *            incenter, circumcenter, and barycentric coordinate solvers.
     *          - If any vertex ceases to exist, or if the three points become collinear (degenerate zero-area
     *            triangle), the triangle's existence or query methods reflect the degeneracy.
     *
     * @tparam T Floating-point scalar coordinate type.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class DTriangle : public Triangle<T, N>, public DPolygonObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic triangle from three dynamic control vertices.
         * @param[in] p1 Pointer to the first dynamic vertex.
         * @param[in] p2 Pointer to the second dynamic vertex.
         * @param[in] p3 Pointer to the third dynamic vertex.
         * @throws std::invalid_argument If any pointer is `nullptr`.
         */
        DTriangle(Point<T, N>* p1, Point<T, N>* p2, Point<T, N>* p3)
            : Triangle<T, N>(*p1, *p2, *p3),
              DPolygonObj<T, N>({p1, p2, p3}) {
            DependencyGraph::instance().addDependency(p1, this);
            DependencyGraph::instance().addDependency(p2, this);
            DependencyGraph::instance().addDependency(p3, this);
            DTriangle::update();
        }

        /**
         * @brief Recomputes vertex coordinates and synchronizes existence status.
         */
        void update() override {
            DPolygonObj<T, N>::update();
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DTriangle() = default;
    };

} // namespace GeometryLib
