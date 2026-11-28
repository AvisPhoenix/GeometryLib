/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DCircleOnPlane.hpp
 * @brief Dynamic reactive circle defined on a reference planar coordinate frame.
 * @ingroup DynamicObjects
 */

#include "DCircleObj.hpp"
#include <GeometryLib/2-M/Circle.hpp>
#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/dynamic/Point2D.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic circle embedded in \f$ \mathbb{R}^N \f$ via a local 2D planar coordinate frame.
     * @details Maps local 2D coordinates \f$ (u, v) \f$ from a dynamic point @ref Point2D onto a reference
     *          affine plane @ref Plane, scaling by dynamic radius @ref DNumber.
     *          The 3D/N-D center is calculated as:
     *          \f[
     *              \mathbf{c} = P(u, v) = \mathbf{p}_0 + u \mathbf{e}_1 + v \mathbf{e}_2
     *          \f]
     *          where \f$ \mathbf{p}_0, \mathbf{e}_1, \mathbf{e}_2 \f$ belong to the host plane.
     *
     *          Recomputes position and radius dynamically when the 2D local center or radius changes.
     *
     * @tparam T Floating-point coordinate scalar type.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DCircleOnPlane : public Circle<T, N>, public DCircleObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic circle on a specified plane from a local 2D center point and radius.
         * @param[in] center2D Pointer to the local 2D center point on the plane.
         * @param[in] radius Pointer to the dynamic radius number.
         * @param[in] plane Reference static/snapshot plane defining the embedding frame.
         * @throws std::invalid_argument If `center2D` or `radius` is `nullptr`.
         */
        DCircleOnPlane(Point2D<T>* center2D, DNumber<T>* radius, const Plane<T, N>& plane)
            : CircleObj<T, N>(plane.getPoint(static_cast<Point2D<T>*>(DynamicObj::nullValidate(center2D))->x(),
                                            static_cast<Point2D<T>*>(DynamicObj::nullValidate(center2D))->y()),
                             static_cast<DNumber<T>*>(DynamicObj::nullValidate(radius))->getValue(),
                             plane.getBasisE1(),
                             plane.getBasisE2()),
              Circle<T, N>(plane.getPoint(static_cast<Point2D<T>*>(DynamicObj::nullValidate(center2D))->x(),
                                         static_cast<Point2D<T>*>(DynamicObj::nullValidate(center2D))->y()),
                           static_cast<DNumber<T>*>(DynamicObj::nullValidate(radius))->getValue(),
                           plane.getBasisE1(),
                           plane.getBasisE2()),
              DCircleObj<T, N>(plane.getPoint(static_cast<Point2D<T>*>(DynamicObj::nullValidate(center2D))->x(),
                                              static_cast<Point2D<T>*>(DynamicObj::nullValidate(center2D))->y()),
                               static_cast<DNumber<T>*>(DynamicObj::nullValidate(radius))->getValue(),
                               plane.getBasisE1(),
                               plane.getBasisE2()),
              _center2D(static_cast<Point2D<T>*>(DynamicObj::nullValidate(center2D))),
              _radius(static_cast<DNumber<T>*>(DynamicObj::nullValidate(radius))),
              _plane(plane)
        {
            DCircleOnPlane::update();
        }

        /**
         * @brief Updates the embedded center point and radius in response to dependency changes.
         */
        void update() override {
            if (_center2D->exists() && _radius->exists()) {
                this->center = _plane.getPoint(_center2D->x(), _center2D->y());
                this->radius = _radius->getValue();
                this->e1 = _plane.getBasisE1();
                this->e2 = _plane.getBasisE2();
                this->exists_ = true;
            } else {
                this->exists_ = false;
            }
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DCircleOnPlane() = default;

    protected:
        Point2D<T>* _center2D;    ///< Pointer to dynamic local 2D center point.
        DNumber<T>* _radius;      ///< Pointer to dynamic radius scalar.
        Plane<T, N> _plane;       ///< Embedding plane coordinate frame.
    };

} // namespace GeometryLib
