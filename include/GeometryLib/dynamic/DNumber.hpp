/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DNumber.hpp
 * @brief Abstract base class for reactive scalar numeric values in the dynamic framework.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/dynamic/DynamicObj.hpp>

namespace GeometryLib {

/**
 * @brief Abstract base class representing a dynamic reactive scalar numeric value.
 * @details Extends @ref DynamicObj to provide a scalar value associated with lifecycle
 *          existence state (`exists()`) and dependency tracking. Serves as the foundation
 *          for independent scalar variables (@ref DSimpleNumber) and derived reactive calculations
 *          (such as @ref DAngle).
 *
 * @tparam T Floating-point or numeric scalar type (e.g. `double`, `float`).
 * @ingroup DynamicObjects
 */
template <typename T>
class GeometryLib_API DNumber : public DynamicObj {
public:
    /**
     * @brief Default constructor.
     */
    DNumber() = default;

    /**
     * @brief Pure virtual method to retrieve the current scalar value.
     * @return Const reference to the scalar value of type `T`.
     */
    virtual const T& getValue() const = 0;

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    ~DNumber() override = default;
};

} // namespace GeometryLib
