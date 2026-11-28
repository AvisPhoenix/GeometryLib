/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DHyperbola2D.hpp
 * @brief Dynamic reactive 2D hyperbola defined by two foci and distance difference.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/2D/Hyperbola2D.hpp>
#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive hyperbola specialized for 2D planar space (\f$ \mathbb{R}^2 \f$).
     * @details Inherits from @ref Hyperbola2D and @ref DynamicObj. Defined by two dynamic 2D foci
     *          \f$ \mathbf{f}_1, \mathbf{f}_2 \in \mathbb{R}^2 \f$ and dynamic difference distance \f$ 2a \f$.
     *          The canonical 2D orthonormal basis is computed automatically:
     *          \f[
     *              \mathbf{e}_1 = \frac{\mathbf{f}_2 - \mathbf{f}_1}{\|\mathbf{f}_2 - \mathbf{f}_1\|}, \quad
     *              \mathbf{e}_2 = \begin{pmatrix} -e_{1,y} \\ e_{1,x} \end{pmatrix}
     *          \f]
     *
     *          ### Reactive Updates & Degeneracy
     *          - Upon focal or distance updates, recomputes semi-transverse axis \f$ a \f$,
     *            semi-conjugate axis \f$ b = \sqrt{c^2 - a^2} \f$, and the 2D orthonormal basis.
     *          - If \f$ 2a \ge \|\mathbf{f}_2 - \mathbf{f}_1\| \f$ or \f$ 2a \le 0 \f$, or if
     *            the foci coincide, `exists()` evaluates to `false`.
     *
     * @tparam T Floating-point scalar type satisfying @ref Real.
     * @ingroup DynamicObjects
     */
    template <Real T>
    class DHyperbola2D : public Hyperbola2D<T>, public DynamicObj {
    public:
        /**
         * @brief Constructs a dynamic 2D hyperbola from two foci and a focal distance difference.
         * @param[in] f1 Pointer to the first dynamic 2D focus.
         * @param[in] f2 Pointer to the second dynamic 2D focus.
         * @param[in] diffDistance Pointer to the dynamic focal distance difference \f$ 2a \f$.
         * @throws std::invalid_argument If any pointer is `nullptr` or if foci coincide.
         */
        DHyperbola2D(Point<T, 2>* f1, Point<T, 2>* f2, DNumber<T>* diffDistance)
            : Hyperbola2D<T>(
                *static_cast<Point<T, 2>*>(DynamicObj::nullValidate(f1)),
                *static_cast<Point<T, 2>*>(DynamicObj::nullValidate(f2)),
                initialDiffDist(f1, f2, diffDistance)),
              _f1(static_cast<Point<T, 2>*>(DynamicObj::nullValidate(f1))),
              _f2(static_cast<Point<T, 2>*>(DynamicObj::nullValidate(f2))),
              _diffDistance(static_cast<DNumber<T>*>(DynamicObj::nullValidate(diffDistance))) {
            DHyperbola2D::update();
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DHyperbola2D() = default;

        /**
         * @brief Recomputes the 2D basis vectors and semi-axes from focal dependencies.
         */
        void update() override {
            if (!_f1->exists() || !_f2->exists() || !_diffDistance->exists()) {
                this->exists_ = false;
                return;
            }
            try {
                this->f1 = *_f1;
                this->f2 = *_f2;
                computeBasis2D(this->f1, this->f2, this->e1, this->e2);
                this->initAxes(_diffDistance->getValue());
                this->exists_ = true;
            } catch (...) {
                this->exists_ = false;
            }
        }

    private:
        Point<T, 2>* _f1;            ///< Pointer to first dynamic 2D focus.
        Point<T, 2>* _f2;            ///< Pointer to second dynamic 2D focus.
        DNumber<T>* _diffDistance;   ///< Pointer to dynamic focal distance difference.

        /**
         * @brief Computes initial difference distance safely for base constructor delegation.
         */
        static T initialDiffDist(Point<T, 2>* f1, Point<T, 2>* f2, DNumber<T>* diffDist) {
            T fDist = (*f1 - *f2).norm2();
            T d = diffDist ? diffDist->getValue() : fDist * T{0.5};
            return (d > T{0} && d < fDist) ? d : fDist * T{0.5};
        }

        /**
         * @brief Computes 2D orthonormal basis vectors e1 and e2 from foci.
         */
        static void computeBasis2D(const Vector<T, 2>& f1, const Vector<T, 2>& f2, Vector<T, 2>& e1, Vector<T, 2>& e2) {
            Vector<T, 2> diff = f2 - f1;
            T dist = diff.norm2();
            if (dist < T{1e-12}) {
                throw std::invalid_argument("Foci must be distinct");
            }
            e1 = diff * (T{1} / dist);
            e2 = Vector<T, 2>{-e1[1], e1[0]};
        }
    };

} // namespace GeometryLib
