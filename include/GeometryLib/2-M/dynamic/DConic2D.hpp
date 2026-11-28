/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DConic2D.hpp
 * @brief Dynamic reactive general 2D conic passing through five dynamic points.
 * @ingroup DynamicObjects
 */

#include "../2D/Conic2D.hpp"
#include "../../dynamic/DynamicObj.hpp"
#include "../../dynamic/Point.hpp"
#include "../../builders/ConicBuilder.hpp"
#include <array>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive general 2D conic curve defined by five dynamic points.
     * @details Inherits from @ref Conic2D and @ref DynamicObj. Represents the implicit quadratic locus:
     *          \f[
     *              A x^2 + B xy + C y^2 + D x + E y + F = 0
     *          \f]
     *          uniquely determined by five points in general position in \f$ \mathbb{R}^2 \f$.
     *
     *          ### Reactive Updates & Degeneracy
     *          - Upon notification, re-fits the conic coefficients via @ref ConicBuilder::createConicFromFivePoints
     *            using SVD solver.
     *          - If four or five points are collinear, or if any control point ceases to exist,
     *            the fitting fails and `exists()` evaluates to `false`.
     *
     * @tparam T Floating-point scalar type.
     * @ingroup DynamicObjects
     */
    template <typename T>
    class DConic2D : public Conic2D<T>, public DynamicObj {
    public:
        /**
         * @brief Constructs a dynamic 2D conic passing through five dynamic points.
         * @param[in] p1 Pointer to the first dynamic point.
         * @param[in] p2 Pointer to the second dynamic point.
         * @param[in] p3 Pointer to the third dynamic point.
         * @param[in] p4 Pointer to the fourth dynamic point.
         * @param[in] p5 Pointer to the fifth dynamic point.
         * @throws std::invalid_argument If any pointer is `nullptr`.
         */
        DConic2D(Point<T, 2>* p1, Point<T, 2>* p2, Point<T, 2>* p3, Point<T, 2>* p4, Point<T, 2>* p5)
            : Conic2D<T>(T{0}, T{0}, T{0}, T{0}, T{0}, T{0}),
              _points{
                  static_cast<Point<T, 2>*>(DynamicObj::nullValidate(p1)),
                  static_cast<Point<T, 2>*>(DynamicObj::nullValidate(p2)),
                  static_cast<Point<T, 2>*>(DynamicObj::nullValidate(p3)),
                  static_cast<Point<T, 2>*>(DynamicObj::nullValidate(p4)),
                  static_cast<Point<T, 2>*>(DynamicObj::nullValidate(p5))
              }
        {
            DConic2D::update();
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DConic2D() = default;

        /**
         * @brief Recomputes the algebraic conic coefficients (A, B, C, D, E, F) from the five control points.
         */
        void update() override {
            if (!allPointsExist()) {
                this->exists_ = false;
                return;
            }
            try {
                auto pts = getPointsArray();
                auto conic = ConicBuilder::createConicFromFivePoints(pts);
                auto coeffs = conic.getCoefficients();
                this->A = coeffs[0];
                this->B = coeffs[1];
                this->C = coeffs[2];
                this->D = coeffs[3];
                this->E = coeffs[4];
                this->F = coeffs[5];
                this->exists_ = true;
            } catch (...) {
                this->exists_ = false;
            }
        }

    private:
        std::array<Point<T, 2>*, 5> _points;   ///< Pointers to the five defining dynamic control points.

        /**
         * @brief Checks whether all five control points are currently valid and existing.
         */
        bool allPointsExist() const {
            for (auto* p : _points) {
                if (!p->exists()) return false;
            }
            return true;
        }

        /**
         * @brief Extracts current coordinates of the five control points into an array.
         */
        std::array<Vector<T, 2>, 5> getPointsArray() const {
            return {*_points[0], *_points[1], *_points[2], *_points[3], *_points[4]};
        }
    };

} // namespace GeometryLib
