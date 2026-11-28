/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DRegularPolygon2D.hpp
 * @brief Dynamic reactive regular polygon specialized for two-dimensional space.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/2D/RegularPolygon2D.hpp>
#include <GeometryLib/2-M/dynamic/DPolygonObj.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive regular \f$ n \f$-sided polygon specialized for 2D space (\f$ \mathbb{R}^2 \f$).
     * @details Inherits from @ref RegularPolygon2D and @ref DPolygonObj. Uniquely defined by two dynamic
     *          2D points \f$ \mathbf{p}_1, \mathbf{p}_2 \in \mathbb{R}^2 \f$ establishing the first directed edge,
     *          along with an integer vertex count \f$ n \ge 3 \f$.
     *
     *          ### Reactive Generation
     *          - Upon notification, re-generates all \f$ n \f$ vertices using counter-clockwise planar rotation.
     *          - The perpendicular planar orientation vector is automatically derived as:
     *            \f[
     *                \mathbf{d} = \mathbf{p}_2 - \mathbf{p}_1, \quad \mathbf{p}_3 = \mathbf{p}_1 + \begin{pmatrix} -d_y \\ d_x \end{pmatrix}
     *            \f]
     *          - If either control point ceases to exist or coincides, `exists()` evaluates to `false`.
     *
     * @tparam T Floating-point scalar coordinate type.
     * @ingroup DynamicObjects
     */
    template <typename T>
    class DRegularPolygon2D : public RegularPolygon2D<T>, public DPolygonObj<T, 2> {
    public:
        /**
         * @brief Constructs a dynamic 2D regular polygon from two defining edge points and side count.
         * @param[in] p1 Pointer to the first dynamic 2D vertex.
         * @param[in] p2 Pointer to the second dynamic 2D vertex (defines base edge with p1).
         * @param[in] n Number of sides / vertices (\f$ n \ge 3 \f$).
         * @throws std::invalid_argument If either pointer is `nullptr` or if `n < 3`.
         */
        DRegularPolygon2D(Point<T, 2>* p1, Point<T, 2>* p2, int n)
            : RegularPolygon2D<T>(*p1, *p2, n),
              DPolygonObj<T, 2>({p1, p2}), _n(n) {
            DRegularPolygon2D::update();
        }

        /**
         * @brief Recomputes all regular polygon vertices from the base edge points.
         */
        void update() override {
            if (this->points[0]->exists() && this->points[1]->exists()) {
                try {
                    Vector<T, 2> p1 = *this->points[0];
                    Vector<T, 2> p2 = *this->points[1];
                    Vector<T, 2> diff = p2 - p1;
                    Vector<T, 2> p3 = p1 + Vector<T, 2>({-diff[1], diff[0]});
                    
                    this->generateVertices(p1, p2, p3, _n);
                    this->exists_ = true;
                } catch (...) {
                    this->exists_ = false;
                }
            } else {
                this->exists_ = false;
            }
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DRegularPolygon2D() = default;

    protected:
        int _n;   ///< Number of vertices / edges in the 2D regular polygon.
    };

} // namespace GeometryLib
