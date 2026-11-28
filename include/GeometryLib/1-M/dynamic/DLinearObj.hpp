/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DLinearObj.hpp
 * @brief Abstract base class for dynamic reactive 1-manifold linear primitives.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/1-M/LinearObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {

    /**
     * @brief Abstract base class for dynamic 1-manifold linear entities in N-dimensional space.
     * @details Bridges static @ref LinearObj geometric representations with the dynamic reactive
     *          dependency management system provided by @ref DynamicObj.
     *
     *          Maintains references to two dynamic control endpoints (`_startPoint` and `_endPoint`),
     *          automatically registering this object as an observer node in @ref DependencyGraph.
     *          When upstream points reposition, topological updates propagate to this linear object's
     *          @ref update method.
     *
     *          ### Degeneracy and Existence Handling
     *          - If either control point has its @ref DynamicObj::exists flag set to `false`, or is null,
     *            this linear object marks its own existence status as `false`.
     *          - Coincident endpoints result in a degenerate zero-length direction vector; geometric
     *            queries evaluate on the underlying @ref LinearObj representation accordingly.
     *
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension (N >= 1).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DLinearObj : public DynamicObj, virtual public LinearObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic linear object bounded by two dynamic control points.
         * @details Validates non-null pointers, registers this object as a dependent of both
         *          `startPoint` and `endPoint` in the global @ref DependencyGraph, and performs
         *          an initial @ref update synchronization.
         * @param[in] startPoint Pointer to the dynamic start control point.
         * @param[in] endPoint Pointer to the dynamic end control point.
         * @throws std::invalid_argument If either `startPoint` or `endPoint` is `nullptr`.
         */
        DLinearObj(Point<T, N>* startPoint, Point<T, N>* endPoint)
            : LinearObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(startPoint)),
                             *static_cast<Point<T, N>*>(DynamicObj::nullValidate(endPoint))),
              _startPoint(static_cast<Point<T, N>*>(DynamicObj::nullValidate(startPoint))),
              _endPoint(static_cast<Point<T, N>*>(DynamicObj::nullValidate(endPoint)))
        {
            DependencyGraph::instance().addDependency(_startPoint, this);
            DependencyGraph::instance().addDependency(_endPoint, this);
            DLinearObj::update();
        }

        /**
         * @brief Synchronizes internal start and end coordinates with upstream control points.
         * @details Re-evaluates coordinate positions and sets @ref DynamicObj::exists to `true`
         *          only if both endpoints are non-null and currently exist.
         */
        void update() override {
            if (_startPoint && _endPoint && _startPoint->exists() && _endPoint->exists()) {
                this->start = *_startPoint;
                this->end = *_endPoint;
                this->exists_ = true;
            } else {
                this->exists_ = false;
            }
        }

        /**
         * @brief Retrieves a const reference to the start target position vector.
         * @return Const reference to the start coordinate vector in \f$ \mathbb{R}^N \f$.
         */
        Vector<T, N> const& getStartTarget() const { return this->start; }

        /**
         * @brief Retrieves a const reference to the end target position vector.
         * @return Const reference to the end coordinate vector in \f$ \mathbb{R}^N \f$.
         */
        Vector<T, N> const& getEndTarget() const { return this->end; }

        /**
         * @brief Virtual destructor for polymorphic destruction.
         */
        virtual ~DLinearObj() = default;

    protected:
        Point<T, N>* _startPoint{nullptr}; ///< Pointer to dynamic start control point in the DAG.
        Point<T, N>* _endPoint{nullptr};   ///< Pointer to dynamic end control point in the DAG.
    };

} // namespace GeometryLib
