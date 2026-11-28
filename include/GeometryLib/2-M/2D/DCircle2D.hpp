/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DCircle2D.hpp
 * @brief Dynamic reactive 2D circle with canonical basis.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/2D/Circle2D.hpp>
#include <GeometryLib/2-M/dynamic/DCircleObj.hpp>
#include <GeometryLib/dynamic/Point2D.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive circle specialized for two-dimensional space (\f$ \mathbb{R}^2 \f$).
     * @details Integrates @ref Circle2D with @ref DCircleObj. The circle is defined by a dynamic
     *          2D center point \f$ \mathbf{c} \in \mathbb{R}^2 \f$ and a dynamic scalar radius
     *          \f$ r > 0 \f$, using standard canonical orthonormal basis vectors:
     *          \f[
     *              \mathbf{e}_1 = \begin{pmatrix} 1 \\ 0 \end{pmatrix}, \quad \mathbf{e}_2 = \begin{pmatrix} 0 \\ 1 \end{pmatrix}
     *          \f]
     *
     *          Whenever `center` or `radius` is updated, the circle's geometry synchronizes.
     *          If either dependency is inactive, `exists()` returns `false`.
     *
     * @tparam T Floating-point coordinate scalar type.
     * @ingroup DynamicObjects
     */
    template <typename T>
    class DCircle2D : public Circle2D<T>, public DCircleObj<T, 2> {
    public:
        /**
         * @brief Constructs a dynamic 2D circle from a 2D center point and radius scalar.
         * @param[in] center Pointer to the dynamic 2D center point.
         * @param[in] radius Pointer to the dynamic radius scalar number.
         * @throws std::invalid_argument If either pointer is `nullptr`.
         */
        DCircle2D(Point2D<T>* center, DNumber<T>* radius)
            : CircleObj<T, 2>(*static_cast<Point2D<T>*>(DynamicObj::nullValidate(center)),
                             static_cast<DNumber<T>*>(DynamicObj::nullValidate(radius))->getValue(),
                             Vector<T, 2>{1, 0}, Vector<T, 2>{0, 1}),
              Circle2D<T>(*static_cast<Point2D<T>*>(DynamicObj::nullValidate(center)),
                          static_cast<DNumber<T>*>(DynamicObj::nullValidate(radius))->getValue()),
              DCircleObj<T, 2>(*static_cast<Point2D<T>*>(DynamicObj::nullValidate(center)),
                               static_cast<DNumber<T>*>(DynamicObj::nullValidate(radius))->getValue(),
                               Vector<T, 2>{1, 0}, Vector<T, 2>{0, 1}),
              _center(static_cast<Point2D<T>*>(DynamicObj::nullValidate(center))),
              _radius(static_cast<DNumber<T>*>(DynamicObj::nullValidate(radius)))
        {
            DCircle2D::update();
        }

        /**
         * @brief Updates the center coordinates and radius from dependencies.
         */
        void update() override {
            if (_center->exists() && _radius->exists()) {
                this->center = *_center;
                this->radius = _radius->getValue();
                this->e1 = Vector<T, 2>{1, 0};
                this->e2 = Vector<T, 2>{0, 1};
                this->exists_ = true;
            } else {
                this->exists_ = false;
            }
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DCircle2D() = default;

    protected:
        Point2D<T>* _center;    ///< Pointer to dynamic 2D center point.
        DNumber<T>* _radius;    ///< Pointer to dynamic radius scalar.
    };

} // namespace GeometryLib
