/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DPolygonObj.hpp
 * @brief Base class for dynamic reactive polygon objects in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DependencyGraph.hpp>
#include <GeometryLib/2-M/PolygonObj.hpp>
#include <vector>
#include <span>

namespace GeometryLib {

    /**
     * @brief Abstract base class for dynamic reactive polygonal entities in \f$ \mathbb{R}^N \f$.
     * @details Connects static polygon representation (@ref PolygonObj) with dynamic DAG dependency
     *          tracking (@ref DynamicObj). Maintains a list of observed dynamic control points:
     *          \f$ \{\mathbf{p}_0, \mathbf{p}_1, \dots, \mathbf{p}_{k-1}\} \f$.
     *
     *          ### Reactive Vertex Synchronization
     *          - Upon notification from any vertex, checks the existence of every defining point.
     *          - When all vertices exist, synchronizes the geometric @ref vertices array from the
     *            current coordinates of the @ref points and marks `exists()` as `true`.
     *          - If any control vertex ceases to exist, marks `exists()` as `false`.
     *
     * @tparam T Floating-point scalar type satisfying @ref Real.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <Real T, std::size_t N>
    class DPolygonObj : public DynamicObj, virtual public PolygonObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic polygon from a span of dynamic point pointers.
         * @param[in] pts Span of pointers to dynamic vertex points.
         * @throws std::invalid_argument If any pointer in the span is `nullptr`.
         */
        explicit DPolygonObj(std::span<Point<T, N>* const> pts) : points(pts.begin(), pts.end()) {
            for (auto p : points) {
                DynamicObj::nullValidate(p);
                DependencyGraph::instance().addDependency(p, this);
            }
            DPolygonObj::update();
        }

        /**
         * @brief Constructs a dynamic polygon from a vector of dynamic point pointers.
         * @param[in] pts Vector of pointers to dynamic vertex points.
         * @throws std::invalid_argument If any pointer in the vector is `nullptr`.
         */
        explicit DPolygonObj(const std::vector<Point<T, N>*>& pts) : DPolygonObj(std::span{pts}) {}

        /**
         * @brief Returns the vector of monitored dynamic control point pointers.
         * @return Const reference to the vector of dynamic point pointers.
         */
        const std::vector<Point<T, N>*>& getPoints() const { return points; }

        /**
         * @brief Pre-allocates vertex and point storage capacity.
         * @param[in] n Capacity to reserve.
         */
        void reserve(std::size_t n) override {
            points.reserve(n);
            this->vertices.reserve(n);
        }

        /**
         * @brief Synchronizes vertex coordinates from monitored dynamic control points.
         */
        void update() override {
            bool allExist = true;

            for (auto p : points) {
                if (!p->exists()) {
                    allExist = false;
                    break;
                }
            }

            if (allExist) {
                if (this->vertices.size() != points.size()) {
                    this->vertices.resize(points.size());
                }
                for (std::size_t i = 0; i < points.size(); ++i) {
                    this->vertices[i] = *(points[i]);
                }
                this->exists_ = true;
            } else {
                this->exists_ = false;
            }
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DPolygonObj() = default;

    protected:
        std::vector<Point<T, N>*> points;   ///< Monitored dynamic vertex control points.
    };

} // namespace GeometryLib
