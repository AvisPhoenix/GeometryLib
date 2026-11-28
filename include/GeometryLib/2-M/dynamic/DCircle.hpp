/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DCircle.hpp
 * @brief Dynamic reactive circle defined by three dynamic points in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DCircleObj.hpp"
#include <GeometryLib/2-M/Circle.hpp>
#include "DPlaneObj.hpp"
#include <GeometryLib/dynamic/Point.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive circle passing through three dynamic points in \f$ \mathbb{R}^N \f$.
     * @details Inherits from @ref Circle and @ref DCircleObj. The circle's circumcenter,
     *          radius, and orthonormal planar basis vectors (\f$ \mathbf{e}_1, \mathbf{e}_2 \f$)
     *          are computed reactively from three non-collinear dynamic points:
     *          \f$ \mathbf{p}_1, \mathbf{p}_2, \mathbf{p}_3 \f$.
     *
     *          ### Reactive Behavior & Degeneracy
     *          - Registers directed dependencies on `p1`, `p2`, and `p3` in @ref DependencyGraph.
     *          - Upon notification, recomputes circumcenter and radius via @ref CircleConstructionUtils.
     *          - If any point ceases to exist or if the three points become collinear, the circle
     *            becomes geometrically degenerate and its `exists()` flag becomes `false`.
     *
     * @tparam T Floating-point coordinate scalar type.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DCircle : public Circle<T, N>, public DCircleObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic circle passing through three dynamic control points.
         * @param[in] p1 Pointer to the first dynamic point on the circumference.
         * @param[in] p2 Pointer to the second dynamic point on the circumference.
         * @param[in] p3 Pointer to the third dynamic point on the circumference.
         * @throws std::invalid_argument If any pointer is `nullptr` or if points are collinear.
         */
        DCircle(Point<T, N>* p1, Point<T, N>* p2, Point<T, N>* p3)
            : CircleObj<T, N>(CircleConstructionUtils::computeFromThreePoints(
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p1)), 
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p2)), 
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p3)))),
              Circle<T, N>(CircleConstructionUtils::computeFromThreePoints(
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p1)), 
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p2)), 
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p3)))),
              DCircleObj<T, N>(CircleConstructionUtils::computeFromThreePoints(
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p1)), 
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p2)), 
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p3)))),
              _p1(static_cast<Point<T, N>*>(DynamicObj::nullValidate(p1))),
              _p2(static_cast<Point<T, N>*>(DynamicObj::nullValidate(p2))),
              _p3(static_cast<Point<T, N>*>(DynamicObj::nullValidate(p3)))
        {
            DependencyGraph::instance().addDependency(_p1, this);
            DependencyGraph::instance().addDependency(_p2, this);
            DependencyGraph::instance().addDependency(_p3, this);
            DCircle::update();
        }

        /**
         * @brief Recomputes circle parameters (center, radius, and basis vectors) from control points.
         * @details Sets `exists_` to `false` if dependencies are inactive or if points are collinear.
         */
        void update() override {
            if (_p1->exists() && _p2->exists() && _p3->exists()) {
                try {
                    auto params = CircleConstructionUtils::computeFromThreePoints(*_p1, *_p2, *_p3);
                    this->center = params.center;
                    this->radius = params.radius;
                    this->e1 = params.e1;
                    this->e2 = params.e2;
                    this->exists_ = true;
                } catch (...) {
                    this->exists_ = false;
                }
            } else {
                this->exists_ = false;
            }
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DCircle() = default;

    protected:
        Point<T, N>* _p1;  ///< Pointer to first defining dynamic point.
        Point<T, N>* _p2;  ///< Pointer to second defining dynamic point.
        Point<T, N>* _p3;  ///< Pointer to third defining dynamic point.
    };

} // namespace GeometryLib
