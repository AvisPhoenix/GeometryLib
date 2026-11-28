/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DHyperbola.hpp
 * @brief Dynamic reactive hyperbola in N-dimensional space defined by two foci and distance difference.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive hyperbola in \f$ \mathbb{R}^N \f$ defined by foci and distance difference.
     * @details Inherits from @ref Hyperbola and @ref DynamicObj. Defined as the locus of points
     *          \f$ \mathbf{x} \in \mathbb{R}^N \f$ coplanar with the foci satisfying:
     *          \f[
     *              \Big| \|\mathbf{x} - \mathbf{f}_1\| - \|\mathbf{x} - \mathbf{f}_2\| \Big| = 2a
     *          \f]
     *          where \f$ \mathbf{f}_1, \mathbf{f}_2 \f$ are dynamic focus points, \f$ 2a \f$ is the
     *          dynamic difference distance (@ref DNumber), and an optional point `planePoint`
     *          defines the supporting planar frame when \f$ N \ge 3 \f$.
     *
     *          ### Reactive Updates & Degeneracy
     *          - Upon notification, re-evaluates semi-transverse axis \f$ a \f$, semi-conjugate axis
     *            \f$ b = \sqrt{c^2 - a^2} \f$ (with \f$ c = \frac{1}{2}\|\mathbf{f}_2 - \mathbf{f}_1\| \f$),
     *            and basis vectors \f$ \mathbf{e}_1, \mathbf{e}_2 \f$.
     *          - Fails and marks `exists()` as `false` if \f$ 2a \ge 2c \f$ or \f$ 2a \le 0 \f$,
     *            foci coincide, `planePoint` is collinear with foci, or dependencies do not exist.
     *
     * @tparam T Floating-point scalar type satisfying @ref Real.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <Real T, std::size_t N>
    class DHyperbola : public Hyperbola<T, N>, public DynamicObj {
    public:
        /**
         * @brief Constructs a dynamic hyperbola from two foci, focal distance difference, and optional plane point.
         * @param[in] f1 Pointer to the first dynamic focal point.
         * @param[in] f2 Pointer to the second dynamic focal point.
         * @param[in] diffDistance Pointer to the dynamic focal distance difference \f$ 2a \f$.
         * @param[in] planePoint Optional pointer to a dynamic point defining the plane of the hyperbola.
         * @throws std::invalid_argument If `f1`, `f2`, or `diffDistance` is `nullptr`, or if foci coincide.
         */
        DHyperbola(Point<T, N>* f1, Point<T, N>* f2, DNumber<T>* diffDistance, Point<T, N>* planePoint = nullptr)
            : Hyperbola<T, N>(
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(f1)),
                *static_cast<Point<T, N>*>(DynamicObj::nullValidate(f2)),
                initialDiffDist(f1, f2, diffDistance),
                initialE1(f1, f2, planePoint),
                initialE2(f1, f2, planePoint)),
              _f1(static_cast<Point<T, N>*>(DynamicObj::nullValidate(f1))),
              _f2(static_cast<Point<T, N>*>(DynamicObj::nullValidate(f2))),
              _diffDistance(static_cast<DNumber<T>*>(DynamicObj::nullValidate(diffDistance))),
              _planePoint(planePoint) {
            if (_planePoint) {
                DynamicObj::nullValidate(_planePoint);
            }
            DHyperbola::update();
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DHyperbola() = default;

        /**
         * @brief Recomputes the focal basis vectors, semi-axes, and sets existence status.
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
                this->initAxes(_diffDistance->getValue());
                this->exists_ = true;
            } catch (...) {
                this->exists_ = false;
            }
        }

    private:
        Point<T, N>* _f1;            ///< Pointer to first dynamic focus.
        Point<T, N>* _f2;            ///< Pointer to second dynamic focus.
        DNumber<T>* _diffDistance;   ///< Pointer to dynamic focal distance difference.
        Point<T, N>* _planePoint;    ///< Optional pointer to planar orientation point.

        /**
         * @brief Computes initial difference distance safely for base constructor delegation.
         */
        static T initialDiffDist(Point<T, N>* f1, Point<T, N>* f2, DNumber<T>* diffDist) {
            T fDist = (*f1 - *f2).norm2();
            T d = diffDist ? diffDist->getValue() : fDist * T{0.5};
            return (d > T{0} && d < fDist) ? d : fDist * T{0.5};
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
            if (!_f1->exists() || !_f2->exists() || !_diffDistance->exists()) return false;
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
            if (dist < T{1e-12}) {
                throw std::invalid_argument("Foci must be distinct");
            }
            e1 = diff * (T{1} / dist);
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
