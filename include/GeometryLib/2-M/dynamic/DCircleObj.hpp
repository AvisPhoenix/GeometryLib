/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DCircleObj.hpp
 * @brief Base class for dynamic circular and arc objects in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/2-M/CircleObj.hpp>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {

    /**
     * @brief Abstract common base class for all dynamic circular geometric objects in \f$ \mathbb{R}^N \f$.
     * @details Blends the circular geometric representation of @ref CircleObj with the reactive
     *          dependency management of @ref DynamicObj. Subclasses represent circles defined
     *          by three points, planar embedding, or 2D specializations.
     *
     * @tparam T Floating-point coordinate scalar type.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DCircleObj : public DynamicObj, virtual public CircleObj<T, N> {
    public:
        using CircleObj<T, N>::CircleObj;

        /**
         * @brief Virtual destructor.
         */
        virtual ~DCircleObj() = default;
    };

} // namespace GeometryLib
