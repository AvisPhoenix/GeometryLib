/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file PolygonBuilder.hpp
 * @brief Builder utilities for converting static and dynamic polygons into mutable free polygon representations.
 * @ingroup Builders
 */

#include <GeometryLib/2-M/PolygonObj.hpp>
#include <GeometryLib/2-M/FreePolygon.hpp>
#include <GeometryLib/2-M/dynamic/DPolygonObj.hpp>
#include <GeometryLib/2-M/dynamic/DFreePolygon.hpp>
#include <GeometryLib/Config.hpp>
#include <memory>

namespace GeometryLib {

    /**
     * @brief Factory class to convert structured static and dynamic polygons into unconstrained free polygons.
     * @details Extracts vertices from geometric representations such as @ref Triangle and
     *          @ref RegularPolygon to instantiate mutable @ref FreePolygon or @ref DFreePolygon entities.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     */
    template <Real T, std::size_t N>
    class FreePolygonBuilder {
    public:
        /**
         * @brief Converts any static PolygonObj into a value-semantic FreePolygon.
         * @param[in] polygon The source polygon object (e.g. Triangle, RegularPolygon).
         * @return FreePolygon<T, N> The resulting mutable free polygon containing copies of the vertices.
         */
        static FreePolygon<T, N> toFreePolygon(const PolygonObj<T, N>& polygon) {
            return FreePolygon<T, N>(polygon.getVertices());
        }

        /**
         * @brief Converts any dynamic DPolygonObj into a value-semantic DFreePolygon.
         * @param[in] dPolygon The source reactive polygon object.
         * @return DFreePolygon<T, N> The resulting mutable dynamic free polygon tracking reactive vertex handles.
         */
        static DFreePolygon<T, N> toDFreePolygon(const DPolygonObj<T, N>& dPolygon) {
            return DFreePolygon<T, N>(dPolygon.getPoints());
        }

        /**
         * @brief Converts a static PolygonObj into a heap-allocated FreePolygon unique pointer.
         * @param[in] polygon The source polygon object.
         * @return std::unique_ptr<FreePolygon<T, N>> Smart pointer to the newly allocated FreePolygon.
         */
        static std::unique_ptr<FreePolygon<T, N>> toFreePolygonPtr(const PolygonObj<T, N>& polygon) {
            return std::make_unique<FreePolygon<T, N>>(polygon.getVertices());
        }

        /**
         * @brief Converts a dynamic DPolygonObj into a heap-allocated DFreePolygon unique pointer.
         * @param[in] dPolygon The source reactive polygon object.
         * @return std::unique_ptr<DFreePolygon<T, N>> Smart pointer to the newly allocated DFreePolygon.
         */
        static std::unique_ptr<DFreePolygon<T, N>> toDFreePolygonPtr(const DPolygonObj<T, N>& dPolygon) {
            return std::make_unique<DFreePolygon<T, N>>(dPolygon.getPoints());
        }
    };

    /**
     * @brief Alias for FreePolygonBuilder.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension.
     */
    template <Real T, std::size_t N>
    using PolygonBuilder = FreePolygonBuilder<T, N>;

} // namespace GeometryLib
