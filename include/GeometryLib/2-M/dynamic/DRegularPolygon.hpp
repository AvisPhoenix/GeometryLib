/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DRegularPolygon.hpp
 * @brief Dynamic reactive regular polygon in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/dynamic/DPolygonObj.hpp>
#include <GeometryLib/2-M/plane/RegularPolygon.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive regular \f$ n \f$-sided polygon embedded in \f$ \mathbb{R}^N \f$.
     * @details Inherits from @ref RegularPolygon and @ref DPolygonObj. Defined by three dynamic points
     *          \f$ \mathbf{p}_1, \mathbf{p}_2, \mathbf{p}_3 \f$ establishing the planar embedding
     *          and initial edge/radius geometry, along with an integer vertex count \f$ n \ge 3 \f$.
     *
     *          ### Reactive Vertex Regeneration
     *          - Upon notification, re-generates all \f$ n \f$ vertices evenly distributed around
     *            the circumcircle in the plane defined by \f$ \mathbf{p}_1, \mathbf{p}_2, \mathbf{p}_3 \f$.
     *          - If points are collinear or any dependency ceases to exist, marks `exists()` as `false`.
     *
     * @tparam T Floating-point scalar coordinate type.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class DRegularPolygon : public RegularPolygon<T, N>, public DPolygonObj<T, N> {
    public:
        /**
         * @brief Constructs a dynamic regular polygon from three control points and vertex count.
         * @param[in] p1 Pointer to the first dynamic control point.
         * @param[in] p2 Pointer to the second dynamic control point.
         * @param[in] p3 Pointer to the third dynamic control point (planar orientation).
         * @param[in] n Number of vertices/sides (\f$ n \ge 3 \f$).
         * @throws std::invalid_argument If any pointer is `nullptr` or if `n < 3`.
         */
        DRegularPolygon(Point<T, N>* p1, Point<T, N>* p2, Point<T, N>* p3, int n)
            : RegularPolygon<T, N>(*p1, *p2, *p3, n),
              DPolygonObj<T, N>({p1, p2, p3}), _n(n) {
            DRegularPolygon::update();
        }

        /**
         * @brief Re-evaluates regular polygon vertices from updated control points.
         */
        void update() override {
            if (this->points[0]->exists() && this->points[1]->exists() && this->points[2]->exists()) {
                try {
                    this->updateVertices(*this->points[0], *this->points[1], *this->points[2], _n);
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
        virtual ~DRegularPolygon() = default;

    protected:
        /**
         * @brief Helper method invoking protected vertex generation in @ref RegularPolygon.
         * @param[in] p1 First control point.
         * @param[in] p2 Second control point.
         * @param[in] p3 Third control point.
         * @param[in] n Vertex count.
         */
        void updateVertices(const Vector<T, N>& p1, const Vector<T, N>& p2, const Vector<T, N>& p3, int n) {
            this->generateVertices(p1, p2, p3, n);
        }

        int _n;  ///< Number of vertices / edges in the regular polygon.
    };

} // namespace GeometryLib
