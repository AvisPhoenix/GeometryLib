/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DFreePolygon.hpp
 * @brief Dynamic reactive arbitrary polygon (n-gon) with mutable dynamic vertices.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/2-M/dynamic/DPolygonObj.hpp>
#include <GeometryLib/2-M/FreePolygon.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive arbitrary \f$ n \f$-gon with runtime-mutable vertices in \f$ \mathbb{R}^N \f$.
     * @details Inherits from @ref DPolygonObj and @ref FreePolygon. Represents a polygon whose vertex list
     *          can be dynamically extended, inserted into, or cleared at runtime while maintaining reactive
     *          dependency connections to dynamic control points.
     *
     *          ### Reactive Dynamics
     *          - Modifying points via @ref addPoint or @ref insertPoint updates both the pointer container
     *            and the static vertex snapshot.
     *          - Moving any constituent point triggers an @ref update cycle across dependent geometry.
     *
     * @tparam T Floating-point scalar coordinate type satisfying @ref Real.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <Real T, std::size_t N>
    class DFreePolygon : public DPolygonObj<T, N>, public FreePolygon<T, N> {
    public:
        /**
         * @brief Default constructor creating an empty dynamic free polygon.
         */
        DFreePolygon() : DPolygonObj<T, N>(std::vector<Point<T, N>*>{}) {}

        /**
         * @brief Constructs a dynamic free polygon initialized with a sequence of dynamic points.
         * @param[in] pts Vector of pointers to dynamic vertex points.
         * @throws std::invalid_argument If any pointer is `nullptr`.
         */
        explicit DFreePolygon(const std::vector<Point<T, N>*>& pts) : DPolygonObj<T, N>(pts) {}

        /**
         * @brief Appends a dynamic point to the end of the polygon's vertex sequence.
         * @param[in] p Pointer to the dynamic point to append.
         * @throws std::invalid_argument If `p` is `nullptr`.
         */
        void addPoint(Point<T, N>* p) {
            DynamicObj::nullValidate(p);
            this->points.push_back(p);
            if (this->exists_ && p->exists()) {
                this->vertices.push_back(*p);
            } else {
                this->update();
            }
        }

        /**
         * @brief Inserts a dynamic point at a specific index in the vertex sequence.
         * @param[in] index Insertion index. If index exceeds current size, appends to the end.
         * @param[in] p Pointer to the dynamic point to insert.
         * @throws std::invalid_argument If `p` is `nullptr`.
         */
        void insertPoint(std::size_t index, Point<T, N>* p) {
            DynamicObj::nullValidate(p);
            if (index >= this->points.size()) {
                this->points.push_back(p);
                if (this->exists_ && p->exists()) {
                    this->vertices.push_back(*p);
                } else {
                    this->update();
                }
            } else {
                this->points.insert(this->points.begin() + index, p);
                if (this->exists_ && p->exists()) {
                    this->vertices.insert(this->vertices.begin() + index, *p);
                } else {
                    this->update();
                }
            }
        }

        /**
         * @brief Removes all points from the dynamic polygon and resets existence status.
         */
        void clearPoints() {
            this->points.clear();
            this->update();
        }

        /**
         * @brief Returns the area of the polygon (returns 0 for unspecialized free polygons).
         * @return Surface area scalar.
         */
        T getArea() const override {
            return FreePolygon<T, N>::getArea();
        }

        /**
         * @brief Virtual destructor.
         */
        virtual ~DFreePolygon() = default;
    };

    /**
     * @brief Convenience type alias for @ref DFreePolygon.
     * @tparam T Coordinate type.
     * @tparam N Spatial dimension.
     */
    template <Real T, std::size_t N>
    using DFreePolygonObj = DFreePolygon<T, N>;

} // namespace GeometryLib
