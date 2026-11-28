/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DPlane3Points.hpp
 * @brief Dynamic reactive plane passing through three dynamic points in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DPlaneObj.hpp"
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic affine plane defined by three dynamic control points in \f$ \mathbb{R}^N \f$.
     * @details Establishes a 2-manifold affine plane spanning three dynamic points:
     *          \f$ \mathbf{p}_1 \f$ (anchor origin), \f$ \mathbf{p}_2 \f$, and \f$ \mathbf{p}_3 \f$.
     *          The directional basis vectors are computed as:
     *          \f[
     *              \mathbf{e}_1 = \mathbf{p}_2 - \mathbf{p}_1, \quad \mathbf{e}_2 = \mathbf{p}_3 - \mathbf{p}_1
     *          \f]
     *
     *          ### Degenerate Conditions & Reactive Updates
     *          During an `update()` cycle:
     *          - Checks whether all three points exist in the dependency tree.
     *          - If points are collinear (\f$ \mathbf{e}_1 \parallel \mathbf{e}_2 \f$ or any two points coincide),
     *            the plane collapses and `exists()` evaluates to `false`.
     *          - Otherwise, updates origin and basis vectors and sets `exists()` to `true`.
     *
     * @tparam T Floating-point coordinate scalar type.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DPlane3Points : public DPlaneObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic plane passing through three dynamic control points.
         * @param[in] p1 Pointer to the first dynamic point (origin anchor).
         * @param[in] p2 Pointer to the second dynamic point (defines basis vector \f$ \mathbf{e}_1 \f$).
         * @param[in] p3 Pointer to the third dynamic point (defines basis vector \f$ \mathbf{e}_2 \f$).
         * @throws std::invalid_argument If any pointer is `nullptr` or if the three initial points are collinear.
         */
        DPlane3Points(Point<T, N>* p1, Point<T, N>* p2, Point<T, N>* p3)
            : Plane<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(p1)),
                         *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p2)) - *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p1)),
                         *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p3)) - *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p1))),
              DPlaneObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(p1)),
                          *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p2)) - *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p1)),
                          *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p3)) - *static_cast<Point<T, N>*>(DynamicObj::nullValidate(p1))),
              _p1(static_cast<Point<T, N>*>(DynamicObj::nullValidate(p1))),
              _p2(static_cast<Point<T, N>*>(DynamicObj::nullValidate(p2))),
              _p3(static_cast<Point<T, N>*>(DynamicObj::nullValidate(p3)))
        {
            DPlane3Points::update();
        }

        /**
         * @brief Recomputes plane basis vectors and updates existence status.
         * @details Re-evaluates \f$ \mathbf{e}_1 = \mathbf{p}_2 - \mathbf{p}_1 \f$ and
         *          \f$ \mathbf{e}_2 = \mathbf{p}_3 - \mathbf{p}_1 \f$. If dependencies cease to exist
         *          or collinearity is detected, sets `exists_` to `false`.
         */
        void update() override {
            if (_p1->exists() && _p2->exists() && _p3->exists()) {
                Vector<T, N> new_e1 = *_p2 - *_p1;
                Vector<T, N> new_e2 = *_p3 - *_p1;
                if (new_e1.isParallel(new_e2)) {
                    this->exists_ = false;
                } else {
                    this->p = *_p1;
                    this->e1 = new_e1;
                    this->e2 = new_e2;
                    this->exists_ = true;
                }
            } else {
                this->exists_ = false;
            }
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DPlane3Points() = default;

    protected:
        Point<T, N>* _p1;  ///< Pointer to first dynamic defining point (origin).
        Point<T, N>* _p2;  ///< Pointer to second dynamic defining point.
        Point<T, N>* _p3;  ///< Pointer to third dynamic defining point.
    };

} // namespace GeometryLib
