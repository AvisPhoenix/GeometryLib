/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DCirclePlane.hpp
 * @brief Dynamic reactive circle embedded in an N-dimensional plane spanned by two basis vectors.
 * @ingroup DynamicObjects
 */

#include "DCircleObj.hpp"
#include <GeometryLib/2-M/Circle.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>
#include <GeometryLib/dynamic/DVector.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic circle embedded in \f$ \mathbb{R}^N \f$ defined by center, radius, and basis vectors.
     * @details Represents a reactive circle whose supporting plane is defined by two basis vectors:
     *          \f[
     *              C(\theta) = \mathbf{c} + r (\cos\theta \cdot \mathbf{e}_1 + \sin\theta \cdot \mathbf{e}_2), \quad \theta \in [0, 2\pi)
     *          \f]
     *          where \f$ \mathbf{c} \f$ is the dynamic center point, \f$ r \f$ is the dynamic radius scalar,
     *          and \f$ \mathbf{e}_1, \mathbf{e}_2 \f$ are the dynamic basis vectors spanning the planar support.
     *
     *          Re-synchronizes when any of the parent components change. If any parent ceases to exist,
     *          `exists()` evaluates to `false`.
     *
     * @tparam T Floating-point coordinate scalar type.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DCirclePlane : public Circle<T, N>, public DCircleObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic circle from a center point, radius scalar, and basis vectors.
         * @param[in] center Pointer to the dynamic center point.
         * @param[in] radius Pointer to the dynamic radius number.
         * @param[in] e1 Pointer to the first dynamic basis vector.
         * @param[in] e2 Pointer to the second dynamic basis vector.
         * @throws std::invalid_argument If any pointer is `nullptr`.
         */
        DCirclePlane(Point<T, N>* center, DNumber<T>* radius, DVector<T, N>* e1, DVector<T, N>* e2)
            : CircleObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(center)),
                             static_cast<DNumber<T>*>(DynamicObj::nullValidate(radius))->getValue(),
                             *static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e1)),
                             *static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e2))),
              Circle<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(center)),
                           static_cast<DNumber<T>*>(DynamicObj::nullValidate(radius))->getValue(),
                           *static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e1)),
                           *static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e2))),
              DCircleObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(center)),
                                static_cast<DNumber<T>*>(DynamicObj::nullValidate(radius))->getValue(),
                                *static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e1)),
                                *static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e2))),
              _center(static_cast<Point<T, N>*>(DynamicObj::nullValidate(center))),
              _radius(static_cast<DNumber<T>*>(DynamicObj::nullValidate(radius))),
              _e1(static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e1))),
              _e2(static_cast<DVector<T, N>*>(DynamicObj::nullValidate(e2)))
        {
            DCirclePlane::update();
        }

        /**
         * @brief Updates circle parameters from parent center, radius, and basis vectors.
         */
        void update() override {
            if (_center->exists() && _radius->exists() && _e1->exists() && _e2->exists()) {
                this->center = *_center;
                this->radius = _radius->getValue();
                this->e1 = *_e1;
                this->e2 = *_e2;
                this->exists_ = true;
            } else {
                this->exists_ = false;
            }
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DCirclePlane() = default;

    protected:
        Point<T, N>* _center;    ///< Pointer to dynamic center point.
        DNumber<T>* _radius;     ///< Pointer to dynamic radius scalar.
        DVector<T, N>* _e1;      ///< Pointer to first dynamic directional basis vector.
        DVector<T, N>* _e2;      ///< Pointer to second dynamic directional basis vector.
    };

} // namespace GeometryLib
