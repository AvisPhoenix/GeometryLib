/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DParabola2D.hpp
 * @brief Dynamic reactive 2D parabola defined by a focus point and directrix line.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/2D/Parabola2D.hpp>
#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive parabola specialized for two-dimensional space (\f$ \mathbb{R}^2 \f$).
     * @details Inherits from @ref Parabola2D and @ref DynamicObj. Represents the locus of 2D points
     *          \f$ \mathbf{x} \in \mathbb{R}^2 \f$ equidistant from focus \f$ \mathbf{F} \f$ and directrix
     *          line \f$ L \f$:
     *          \f[
     *              \|\mathbf{x} - \mathbf{F}\| = \operatorname{dist}(\mathbf{x}, L)
     *          \f]
     *
     *          ### Reactive Updates & Degeneracy
     *          - Recomputes vertex, axis direction, and focal parameter \f$ p \f$ upon movements.
     *          - If the focus point lies on the directrix line, or if either dependency ceases to exist,
     *            `exists()` evaluates to `false`.
     *
     * @tparam T Floating-point scalar type satisfying @ref Real.
     * @ingroup DynamicObjects
     */
    template <Real T>
    class DParabola2D : public Parabola2D<T>, public DynamicObj {
    public:
        /**
         * @brief Constructs a dynamic 2D parabola from a dynamic focus and dynamic directrix line.
         * @param[in] focus Pointer to the dynamic 2D focus point.
         * @param[in] directrix Pointer to the dynamic 2D directrix line.
         * @throws std::invalid_argument If either pointer is `nullptr`.
         */
        DParabola2D(Point<T, 2>* focus, DLine<T, 2>* directrix)
            : Parabola2D<T>(
                *static_cast<Point<T, 2>*>(DynamicObj::nullValidate(focus)),
                makeInitialLine(focus, directrix)),
              _focus(static_cast<Point<T, 2>*>(DynamicObj::nullValidate(focus))),
              _directrix(static_cast<DLine<T, 2>*>(DynamicObj::nullValidate(directrix))) {
            DParabola2D::update();
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DParabola2D() = default;

        /**
         * @brief Recomputes the parabola vertex, axis, and focal parameter from dependencies.
         */
        void update() override {
            if (!_focus->exists() || !_directrix->exists()) {
                this->exists_ = false;
                return;
            }
            try {
                this->focus     = *_focus;
                this->directrix = *_directrix;
                this->initFromFocusDirectrix();
                this->exists_ = true;
            } catch (...) {
                this->exists_ = false;
            }
        }

    private:
        Point<T, 2>*  _focus;        ///< Pointer to dynamic 2D focus point.
        DLine<T, 2>*  _directrix;    ///< Pointer to dynamic 2D directrix line.

        /**
         * @brief Helper to initialize the base Parabola2D directrix line.
         */
        static Line<T, 2> makeInitialLine(Point<T, 2>* focus, DLine<T, 2>* directrix) {
            (void)focus;
            return *static_cast<DLine<T, 2>*>(DynamicObj::nullValidate(directrix));
        }
    };

} // namespace GeometryLib
