/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DTriangulatedPolygon.hpp
 * @brief Dynamic reactive triangulated polygon in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/dynamic/DPolygonObj.hpp>
#include <GeometryLib/2-M/TriangulatedPolygon.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive polygon maintaining an automatic or custom planar triangulation in \f$ \mathbb{R}^N \f$.
     * @details Integrates @ref TriangulatedPolygon with reactive dependency updates (@ref DPolygonObj).
     *          Maintains a dynamic ordered sequence of vertex control points and a set of triangle index triples.
     *
     *          ### Reactive Triangulation Updates
     *          - Upon notification, synchronizes vertex coordinates from dynamic control points.
     *          - If triangle index list is empty and \f$ |V| \ge 3 \f$, automatically executes
     *            standard fan-triangulation via `calculateStandardTriangulation()`.
     *          - Computes total polygon area reactively as the sum of its decomposed triangle areas.
     *          - If any vertex ceases to exist, `exists()` evaluates to `false`.
     *
     * @tparam T Floating-point scalar coordinate type satisfying @ref Real.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <Real T, std::size_t N>
    class DTriangulatedPolygon : public DPolygonObj<T, N>, public TriangulatedPolygon<T, N> {
    public:
        /**
         * @brief Constructs a dynamic triangulated polygon from a vector of dynamic point pointers.
         * @param[in] pts Vector of pointers to dynamic vertex control points.
         * @throws std::invalid_argument If any pointer is `nullptr`.
         */
        explicit DTriangulatedPolygon(const std::vector<Point<T, N>*>& pts) : DPolygonObj<T, N>(pts) {
            DTriangulatedPolygon::update();
        }

        /**
         * @brief Synchronizes vertex coordinates and re-triangulates if necessary.
         */
        void update() override {
            DPolygonObj<T, N>::update();
            if (this->exists()) {
                if (this->indices.empty() && this->vertices.size() >= 3) {
                    this->calculateStandardTriangulation();
                }
            }
        }

        /**
         * @brief Calculates the total surface area by summing constituent triangle areas.
         * @return Sum of individual triangular facet areas.
         */
        T getArea() const override {
            return TriangulatedPolygon<T, N>::getArea();
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DTriangulatedPolygon() = default;
    };

} // namespace GeometryLib
