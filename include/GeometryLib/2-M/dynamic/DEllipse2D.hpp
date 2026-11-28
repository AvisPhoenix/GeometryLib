/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DEllipse2D.hpp
 * @brief Dynamic reactive 2D ellipse defined by two foci and focal distance sum.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/2D/Ellipse2D.hpp>
#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive ellipse specialized for 2D planar space (\f$ \mathbb{R}^2 \f$).
     * @details Inherits from @ref Ellipse2D and @ref DynamicObj. Defined by two dynamic 2D foci
     *          \f$ \mathbf{f}_1, \mathbf{f}_2 \in \mathbb{R}^2 \f$ and dynamic sum distance \f$ 2a \f$.
     *          The canonical 2D orthonormal basis is derived automatically from the focal vector:
     *          \f[
     *              \mathbf{e}_1 = \frac{\mathbf{f}_2 - \mathbf{f}_1}{\|\mathbf{f}_2 - \mathbf{f}_1\|}, \quad
     *              \mathbf{e}_2 = \begin{pmatrix} -e_{1,y} \\ e_{1,x} \end{pmatrix}
     *          \f]
     *
     *          ### Reactive Updates & Degeneracy
     *          - Upon notification, re-evaluates semi-major axis \f$ a = \frac{1}{2}(2a) \f$,
     *            semi-minor axis \f$ b = \sqrt{a^2 - c^2} \f$, and the 2D orthonormal frame.
     *          - If \f$ 2a \le \|\mathbf{f}_2 - \mathbf{f}_1\| \f$ or if dependencies fail,
     *            `exists()` evaluates to `false`.
     *
     * @tparam T Floating-point scalar type satisfying @ref Real.
     * @ingroup DynamicObjects
     */
    template <Real T>
    class DEllipse2D : public Ellipse2D<T>, public DynamicObj {
    public:
        /**
         * @brief Constructs a dynamic 2D ellipse from two foci and a focal distance sum.
         * @param[in] f1 Pointer to the first dynamic 2D focus.
         * @param[in] f2 Pointer to the second dynamic 2D focus.
         * @param[in] sumDistance Pointer to the dynamic focal distance sum \f$ 2a \f$.
         * @throws std::invalid_argument If any pointer is `nullptr`.
         */
        DEllipse2D(Point<T, 2>* f1, Point<T, 2>* f2, DNumber<T>* sumDistance)
            : Ellipse2D<T>(
                *static_cast<Point<T, 2>*>(DynamicObj::nullValidate(f1)),
                *static_cast<Point<T, 2>*>(DynamicObj::nullValidate(f2)),
                initialSumDist(f1, f2, sumDistance)),
              _f1(static_cast<Point<T, 2>*>(DynamicObj::nullValidate(f1))),
              _f2(static_cast<Point<T, 2>*>(DynamicObj::nullValidate(f2))),
              _sumDistance(static_cast<DNumber<T>*>(DynamicObj::nullValidate(sumDistance))) {
            DEllipse2D::update();
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DEllipse2D() = default;

        /**
         * @brief Recomputes the 2D basis vectors and semi-axes from focal dependencies.
         */
        void update() override {
            if (!_f1->exists() || !_f2->exists() || !_sumDistance->exists()) {
                this->exists_ = false;
                return;
            }
            try {
                this->f1 = *_f1;
                this->f2 = *_f2;
                computeBasis2D(this->f1, this->f2, this->e1, this->e2);
                this->initAxes(_sumDistance->getValue());
                this->exists_ = true;
            } catch (...) {
                this->exists_ = false;
            }
        }

    private:
        Point<T, 2>* _f1;            ///< Pointer to first dynamic 2D focus.
        Point<T, 2>* _f2;            ///< Pointer to second dynamic 2D focus.
        DNumber<T>* _sumDistance;    ///< Pointer to dynamic focal distance sum.

        /**
         * @brief Computes initial sum distance safely for constructor delegation.
         */
        static T initialSumDist(Point<T, 2>* f1, Point<T, 2>* f2, DNumber<T>* sumDist) {
            T fDist = (*f1 - *f2).norm2();
            T s = sumDist ? sumDist->getValue() : fDist + T{1};
            return s > fDist ? s : fDist + T{1};
        }

        /**
         * @brief Computes 2D orthonormal basis vectors e1 and e2 from foci.
         */
        static void computeBasis2D(const Vector<T, 2>& f1, const Vector<T, 2>& f2, Vector<T, 2>& e1, Vector<T, 2>& e2) {
            Vector<T, 2> diff = f2 - f1;
            T dist = diff.norm2();
            if (dist > T{1e-12}) {
                e1 = diff * (T{1} / dist);
            } else {
                e1 = Vector<T, 2>{1, 0};
            }
            e2 = Vector<T, 2>{-e1[1], e1[0]};
        }
    };

} // namespace GeometryLib
