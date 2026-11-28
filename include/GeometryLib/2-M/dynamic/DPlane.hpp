/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DPlane.hpp
 * @brief Dynamic reactive plane defined by an origin point and two basis vectors in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DPlaneObj.hpp"
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DVector.hpp>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic affine plane defined by an origin point and two basis vectors in \f$ \mathbb{R}^N \f$.
     * @details Represents a reactive 2-manifold affine plane whose geometry is specified parametrically by:
     *          \f[
     *              P(u, v) = \mathbf{p} + u \mathbf{e}_1 + v \mathbf{e}_2, \quad u, v \in \mathbb{R}
     *          \f]
     *          where \f$ \mathbf{p} \f$ is the dynamic origin point, and \f$ \mathbf{e}_1, \mathbf{e}_2 \f$
     *          are directional dynamic basis vectors.
     *
     *          When `update()` is triggered:
     *          - Checks whether \f$ \mathbf{p} \f$, \f$ \mathbf{e}_1 \f$, and \f$ \mathbf{e}_2 \f$ all exist.
     *          - Verifies linear independence: if \f$ \mathbf{e}_1 \f$ is parallel to \f$ \mathbf{e}_2 \f$,
     *            the plane collapses into degenerate geometry and `exists()` evaluates to `false`.
     *          - Otherwise, updates the internal origin and basis vectors and sets `exists()` to `true`.
     *
     * @tparam T Floating-point coordinate scalar type.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DPlane : public DPlaneObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic plane from an origin point and two directional basis vectors.
         * @param[in] p Pointer to the dynamic origin point lying on the plane.
         * @param[in] e1 Pointer to the first dynamic basis vector.
         * @param[in] e2 Pointer to the second dynamic basis vector.
         * @throws std::invalid_argument If any pointer is `nullptr` or if `e1` and `e2` are initially parallel.
         */
        DPlane(Point<T, N>* p, DVector<T, N>* e1, DVector<T, N>* e2)
            : Plane<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(p)),
                         *static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e1)),
                         *static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e2))),
              DPlaneObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(p)),
                           *static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e1)),
                           *static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e2))),
              _p(static_cast<Point<T, N>*>(DynamicObj::nullValidate(p))),
              _e1(static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e1))),
              _e2(static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e2)))
        {
            DPlane::update();
        }

        /**
         * @brief Recomputes the plane geometry from parent origin and basis vectors.
         * @details Validates existence of dependencies and checks for linear independence
         *          via parallelism test. Sets `exists_` to `false` if dependencies cease to exist
         *          or if basis vectors become parallel.
         */
        void update() override {
            if (_p->exists() && _e1->exists() && _e2->exists()) {
                if (_e1->isParallel(*_e2)) {
                    this->exists_ = false;
                } else {
                    this->p = *_p;
                    this->e1 = *_e1;
                    this->e2 = *_e2;
                    this->exists_ = true;
                }
            } else {
                this->exists_ = false;
            }
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DPlane() = default;

    protected:
        Point<T, N>* _p;       ///< Pointer to dynamic origin anchor point.
        DVector<T, N>* _e1;    ///< Pointer to first dynamic directional basis vector.
        DVector<T, N>* _e2;    ///< Pointer to second dynamic directional basis vector.
    };

} // namespace GeometryLib
