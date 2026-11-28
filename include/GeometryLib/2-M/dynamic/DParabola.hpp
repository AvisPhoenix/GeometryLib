/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DParabola.hpp
 * @brief Dynamic reactive parabola in N-dimensional space defined by a focus point and directrix line.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive parabola in \f$ \mathbb{R}^N \f$ defined by a focus point and directrix line.
     * @details Inherits from @ref Parabola and @ref DynamicObj. Defined as the planar locus of points
     *          \f$ \mathbf{x} \in \mathbb{R}^N \f$ equidistant from focus \f$ \mathbf{F} \f$ and directrix
     *          line \f$ L \f$:
     *          \f[
     *              \|\mathbf{x} - \mathbf{F}\| = \operatorname{dist}(\mathbf{x}, L)
     *          \f]
     *          The apex (vertex), focal parameter \f$ p \f$, axis of symmetry, and supporting plane
     *          are recomputed reactively when either the focus or the directrix moves.
     *
     *          ### Reactive Updates & Degeneracy
     *          - If either `focus` or `directrix` ceases to exist, `exists()` evaluates to `false`.
     *          - If the focus point lies on the directrix line, the parabola degenerates and
     *            `exists()` evaluates to `false`.
     *
     * @tparam T Floating-point scalar type satisfying @ref Real.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <Real T, std::size_t N>
    class DParabola : public Parabola<T, N>, public DynamicObj {
    public:
        /**
         * @brief Constructs a dynamic parabola from a dynamic focus point and dynamic directrix line.
         * @param[in] focus Pointer to the dynamic focus point.
         * @param[in] directrix Pointer to the dynamic directrix line.
         * @throws std::invalid_argument If either `focus` or `directrix` is `nullptr`.
         */
        DParabola(Point<T, N>* focus, DLine<T, N>* directrix)
            : Parabola<T, N>(
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(focus)),
                makeInitialLine(focus, directrix)),
              _focus(static_cast<Point<T, N>*>(DynamicObj::nullValidate(focus))),
              _directrix(static_cast<DLine<T, N>*>(DynamicObj::nullValidate(directrix))) {
            DParabola::update();
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DParabola() = default;

        /**
         * @brief Recomputes the parabola vertex, axis, and focal parameter from dependencies.
         */
        void update() override {
            if (!_focus->exists() || !_directrix->exists()) {
                this->exists_ = false;
                return;
            }
            try {
                this->focus    = *_focus;
                this->directrix = *_directrix;
                this->initFromFocusDirectrix();
                this->exists_ = true;
            } catch (...) {
                this->exists_ = false;
            }
        }

    private:
        Point<T, N>* _focus;        ///< Pointer to dynamic focus point.
        DLine<T, N>* _directrix;    ///< Pointer to dynamic directrix line.

        /**
         * @brief Helper to initialize the base Parabola directrix line.
         */
        static Line<T, N> makeInitialLine(Point<T, N>* focus, DLine<T, N>* directrix) {
            (void)focus;
            return *static_cast<DLine<T, N>*>(DynamicObj::nullValidate(directrix));
        }
    };

} // namespace GeometryLib
