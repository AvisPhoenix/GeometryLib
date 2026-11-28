/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DEllipse.hpp
 * @brief Dynamic reactive ellipse in N-dimensional space defined by two foci and focal distance sum.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive ellipse in \f$ \mathbb{R}^N \f$ defined by foci and distance sum.
     * @details Inherits from @ref Ellipse and @ref DynamicObj. Defined as the locus of points
     *          \f$ \mathbf{x} \in \mathbb{R}^N \f$ coplanar with the foci satisfying:
     *          \f[
     *              \|\mathbf{x} - \mathbf{f}_1\| + \|\mathbf{x} - \mathbf{f}_2\| = 2a
     *          \f]
     *          where \f$ \mathbf{f}_1, \mathbf{f}_2 \f$ are dynamic focus points, \f$ 2a \f$ is the
     *          dynamic sum distance (@ref DNumber), and an optional coplanar point `planePoint`
     *          determines the supporting plane when \f$ N \ge 3 \f$.
     *
     *          ### Reactive Updates & Degeneracy
     *          - Upon focal or distance updates, recomputes major axis \f$ a \f$, minor axis
     *            \f$ b = \sqrt{a^2 - c^2} \f$ (with \f$ c = \frac{1}{2}\|\mathbf{f}_2 - \mathbf{f}_1\| \f$),
     *            and orthonormal planar basis vectors \f$ \mathbf{e}_1, \mathbf{e}_2 \f$.
     *          - If \f$ 2a \le 2c \f$, or if the orientation point is collinear with the foci,
     *            or if any dependency ceases to exist, `exists()` evaluates to `false`.
     *
     * @tparam T Floating-point scalar type satisfying @ref Real.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <Real T, std::size_t N>
    class DEllipse : public Ellipse<T, N>, public DynamicObj {
    public:
        /**
         * @brief Constructs a dynamic ellipse from two foci, focal distance sum, and an optional plane orientation point.
         * @param[in] f1 Pointer to the first dynamic focal point.
         * @param[in] f2 Pointer to the second dynamic focal point.
         * @param[in] sumDistance Pointer to the dynamic focal distance sum \f$ 2a \f$.
         * @param[in] planePoint Optional pointer to a dynamic point defining the plane with the foci.
         * @throws std::invalid_argument If `f1`, `f2`, or `sumDistance` is `nullptr`.
         */
        DEllipse(Point<T, N>* f1, Point<T, N>* f2, DNumber<T>* sumDistance, Point<T, N>* planePoint = nullptr)
            : Ellipse<T, N>(
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(f1)),
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(f2)),
                initialSumDist(f1, f2, sumDistance),
                initialE1(f1, f2, planePoint),
                initialE2(f1, f2, planePoint)),
              _f1(static_cast<Point<T, N>*>(DynamicObj::nullValidate(f1))),
              _f2(static_cast<Point<T, N>*>(DynamicObj::nullValidate(f2))),
              _sumDistance(static_cast<DNumber<T>*>(DynamicObj::nullValidate(sumDistance))),
              _planePoint(planePoint) {
            if (_planePoint) {
                DynamicObj::nullValidate(_planePoint);
            }
            DEllipse::update();
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DEllipse() = default;

        /**
         * @brief Recomputes the focal basis vectors, semi-axes, and sets existence flag.
         */
        void update() override {
            if (!checkDependenciesExist()) {
                this->exists_ = false;
                return;
            }
            try {
                this->f1 = *_f1;
                this->f2 = *_f2;
                computeBasis(this->e1, this->e2);
                this->initAxes(_sumDistance->getValue());
                this->exists_ = true;
            } catch (...) {
                this->exists_ = false;
            }
        }

    private:
        Point<T, N>* _f1;            ///< Pointer to first dynamic focus.
        Point<T, N>* _f2;            ///< Pointer to second dynamic focus.
        DNumber<T>* _sumDistance;    ///< Pointer to dynamic focal distance sum.
        Point<T, N>* _planePoint;    ///< Optional pointer to plane orientation point.

        /**
         * @brief Computes initial sum distance safely for constructor delegation.
         */
        static T initialSumDist(Point<T, N>* f1, Point<T, N>* f2, DNumber<T>* sumDist) {
            T fDist = (*f1 - *f2).norm2();
            T s = sumDist ? sumDist->getValue() : fDist + T{1};
            return s > fDist ? s : fDist + T{1};
        }

        /**
         * @brief Computes initial primary basis vector e1 for constructor delegation.
         */
        static Vector<T, N> initialE1(Point<T, N>* f1, Point<T, N>* f2, Point<T, N>* p) {
            Vector<T, N> e1, e2;
            computeBasisHelper(*f1, *f2, p, e1, e2);
            return e1;
        }

        /**
         * @brief Computes initial secondary basis vector e2 for constructor delegation.
         */
        static Vector<T, N> initialE2(Point<T, N>* f1, Point<T, N>* f2, Point<T, N>* p) {
            Vector<T, N> e1, e2;
            computeBasisHelper(*f1, *f2, p, e1, e2);
            return e2;
        }

        /**
         * @brief Checks if all registered dynamic dependencies currently exist.
         */
        bool checkDependenciesExist() const {
            if (!_f1->exists() || !_f2->exists() || !_sumDistance->exists()) return false;
            if (_planePoint && !_planePoint->exists()) return false;
            return true;
        }

        /**
         * @brief Computes orthonormal planar basis vectors e1 and e2.
         */
        void computeBasis(Vector<T, N>& e1, Vector<T, N>& e2) const {
            computeBasisHelper(*_f1, *_f2, _planePoint, e1, e2);
        }

        /**
         * @brief Helper to orthogonalize basis vectors from foci and orientation point.
         */
        static void computeBasisHelper(const Vector<T, N>& f1, const Vector<T, N>& f2, Point<T, N>* p, Vector<T, N>& e1, Vector<T, N>& e2) {
            Vector<T, N> diff = f2 - f1;
            T dist = diff.norm2();
            if (dist > T{1e-12}) {
                e1 = diff * (T{1} / dist);
            } else {
                e1 = Vector<T, N>{};
                e1[0] = T{1};
            }
            if (p) {
                Vector<T, N> v = *p - f1;
                e2 = v - e1 * (v * e1);
                T e2Norm = e2.norm2();
                if (e2Norm < T{1e-12}) throw std::invalid_argument("Plane point collinear with foci");
                e2 = e2 * (T{1} / e2Norm);
            } else {
                e2 = Vector<T, N>{};
                e2[1] = T{1};
            }
        }
    };

} // namespace GeometryLib
