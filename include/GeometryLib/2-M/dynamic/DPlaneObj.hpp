/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DPlaneObj.hpp
 * @brief Abstract base class for reactive dynamic planes in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {

    /**
     * @brief Abstract base class for dynamic reactive planar objects in \f$ \mathbb{R}^N \f$.
     * @details Integrates affine 2-manifold plane geometry (@ref Plane) into the reactive
     *          dependency graph architecture (@ref DynamicObj). Concrete derived classes
     *          synchronize the origin point and directional basis vectors upon notifications
     *          from dependency nodes.
     *
     * @tparam T Floating-point coordinate scalar type.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DPlaneObj : public DynamicObj, virtual public Plane<T, N> {
    public:
        using Plane<T, N>::Plane;

        /**
         * @brief Virtual destructor for polymorphic cleanup.
         */
        virtual ~DPlaneObj() = default;

        /**
         * @brief Pure virtual callback invoked when upstream dependencies are updated.
         * @details Implementations recompute planar parameters (origin point and basis vectors)
         *          and validate whether the plane remains geometrically valid (non-degenerate).
         */
        virtual void update() override = 0;
    };
}
