/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DArc.hpp
 * @brief Dynamic reactive circular arc passing through three dynamic points in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DCircleObj.hpp"
#include <GeometryLib/2-M/Arc.hpp>
#include <GeometryLib/dynamic/Point.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive circular arc in \f$ \mathbb{R}^N \f$ defined by three dynamic points.
     * @details Inherits from @ref Arc and @ref DCircleObj. Subtends an arc from start point \f$ \mathbf{a} \f$
     *          to end point \f$ \mathbf{c} \f$ traversing intermediate direction point \f$ \mathbf{b} \f$.
     *          The circumcircle center, radius, supporting basis vectors (\f$ \mathbf{e}_1, \mathbf{e}_2 \f$),
     *          and angular bounds \f$ [\theta_{\text{start}}, \theta_{\text{end}}] \f$ are recomputed reactively.
     *
     *          ### Reactive Updates & Degeneracy
     *          - If any control point moves, circumcenter, radius, and arc angular span are updated.
     *          - If any control point ceases to exist or if points \f$ \mathbf{a}, \mathbf{b}, \mathbf{c} \f$
     *            become collinear, `exists()` evaluates to `false`.
     *
     * @tparam T Floating-point coordinate scalar type.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DArc : public Arc<T, N>, public DCircleObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic circular arc passing through three dynamic points.
         * @param[in] a Pointer to the dynamic start point of the arc.
         * @param[in] b Pointer to the dynamic interior point directing arc traversal.
         * @param[in] c Pointer to the dynamic end point of the arc.
         * @throws std::invalid_argument If any pointer is `nullptr` or if the points are collinear.
         */
        DArc(Point<T, N>* a, Point<T, N>* b, Point<T, N>* c)
            : CircleObj<T, N>(CircleConstructionUtils::computeFromThreePoints(
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(a)), 
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(b)), 
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(c)))),
              Arc<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(a)), 
                       *static_cast<Point<T, N>*>(DynamicObj::nullValidate(b)), 
                       *static_cast<Point<T, N>*>(DynamicObj::nullValidate(c))),
              DCircleObj<T, N>(CircleConstructionUtils::computeFromThreePoints(
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(a)), 
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(b)), 
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(c)))),
              _a(static_cast<Point<T, N>*>(DynamicObj::nullValidate(a))),
              _b(static_cast<Point<T, N>*>(DynamicObj::nullValidate(b))),
              _c(static_cast<Point<T, N>*>(DynamicObj::nullValidate(c)))
        {
            DArc::update();
        }

        /**
         * @brief Recomputes arc geometry and angular extent from control points.
         * @details Re-evaluates circumcenter, radius, and traverses through intermediate point `b`.
         *          Sets `exists_` to `false` if dependencies fail or become collinear.
         */
        void update() override {
            if (_a->exists() && _b->exists() && _c->exists()) {
                try {
                    auto params = CircleConstructionUtils::computeFromThreePoints(*_a, *_b, *_c);
                    this->center = params.center;
                    this->radius = params.radius;
                    this->e1 = params.e1;
                    this->e2 = params.e2;
                    this->pStart = *_a;
                    this->pEnd = *_c;
                    this->initializeArcParameters(*_b);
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
        virtual ~DArc() = default;

    protected:
        Point<T, N>* _a;  ///< Pointer to dynamic arc start point.
        Point<T, N>* _b;  ///< Pointer to dynamic arc interior orientation point.
        Point<T, N>* _c;  ///< Pointer to dynamic arc end point.
    };

} // namespace GeometryLib
