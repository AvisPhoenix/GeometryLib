/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DSimpleNumber.hpp
 * @brief Independent dynamic scalar variable holding a concrete numeric value.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>

namespace GeometryLib {

/**
 * @brief Concrete dynamic scalar variable acting as an independent leaf input.
 * @details Stores an explicit scalar value and provides mutator and accessor interfaces.
 *          Because it acts as an independent input source rather than a derived calculation,
 *          its @ref update implementation is an intentional no-op.
 *
 * @tparam T Floating-point or numeric scalar type.
 * @ingroup DynamicObjects
 */
template <typename T>
class GeometryLib_API DSimpleNumber : public DNumber<T> {
public:
    /**
     * @brief Default constructor initializing with default-constructed value.
     */
    DSimpleNumber() = default;

    /**
     * @brief Constructs an independent scalar variable with an initial value.
     * @param[in] val Initial scalar value.
     */
    explicit DSimpleNumber(T val) : value_(val) {}

    /**
     * @brief Mutates the stored scalar value.
     * @param[in] val New scalar value to store.
     */
    void setValue(const T& val) { value_ = val; }

    /**
     * @brief Retrieves the current scalar value.
     * @return Const reference to the stored value.
     */
    const T& getValue() const override { return value_; }

    /**
     * @brief Leaf update implementation (no-op as this is an independent source).
     */
    void update() override {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    ~DSimpleNumber() override = default;

protected:
    T value_{}; ///< Stored scalar numeric value.
};

} // namespace GeometryLib
