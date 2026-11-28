/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DVector.hpp
 * @brief Dynamic reactive vector primitive combining Vector algebra and DynamicObj lifecycle.
 * @ingroup DynamicObjects
 */

#include <cstddef>
#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/dynamic/DynamicObj.hpp>

namespace GeometryLib {

/**
 * @brief Represents an N-dimensional dynamic vector combining linear algebra with reactive lifecycle tracking.
 * @details Inherits both from @ref DynamicObj (providing existence state and DAG integration)
 *          and @ref Vector<T, N> (providing full vector arithmetic, norms, and dot products).
 *          Serves as a dynamic vector primitive in the reactive system.
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension.
 * @ingroup DynamicObjects
 */
template <typename T, std::size_t N>
class GeometryLib_API DVector : public DynamicObj, public Vector<T, N> {
public:
    using Vector<T, N>::Vector; ///< Inherit all constructors from Vector<T, N>.

    /**
     * @brief Default constructor initializing a zero vector with active existence status.
     */
    DVector() : DynamicObj(), Vector<T, N>() {}

    /**
     * @brief Update method implementation (no-op for independent base vector).
     */
    void update() override {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~DVector() = default;
};

} // namespace GeometryLib
