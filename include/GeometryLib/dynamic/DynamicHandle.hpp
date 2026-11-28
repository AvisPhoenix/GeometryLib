/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DynamicHandle.hpp
 * @brief Generational index handle for safe, lightweight reference to dynamic objects.
 * @ingroup DynamicObjects
 */

#include <cstdint>
#include <functional>
#include <type_traits>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {

class DynamicObj;

/**
 * @brief A lightweight, type-safe generational index handle referencing a dynamic object in a @ref DynamicPool.
 * @details Models a generational index (slot-map key) comprising a 32-bit slot index and a 32-bit generation counter
 *          (8 bytes total).
 *
 *          ### Memory Safety & Lifetime Semantics
 *          When an object stored in @ref DynamicPool is destroyed, the pool increments the slot's generation counter.
 *          Any outstanding @ref DynamicHandle holding the previous generation becomes instantly invalid in \f$ O(1) \f$ time,
 *          preventing use-after-free errors, dangling pointers, and stale references without reference-counting overhead.
 *
 * @tparam T Type of the dynamic object (must derive from @ref DynamicObj).
 * @ingroup DynamicObjects
 */
template <typename T = DynamicObj>
class DynamicHandle {
    static_assert(std::is_base_of_v<DynamicObj, T>, "T must derive from DynamicObj");

public:
    using IndexType = uint32_t;       ///< Integer type for the internal slot array index.
    using GenerationType = uint32_t;  ///< Integer type for the generational version counter.

    /**
     * @brief Constructs an uninitialized null handle with index 0 and generation 0.
     */
    constexpr DynamicHandle() noexcept : index_(0), generation_(0) {}

    /**
     * @brief Constructs a handle with explicit slot index and generation counter.
     * @param[in] index Slot index in the pool.
     * @param[in] generation Generation counter associated with the slot.
     */
    constexpr DynamicHandle(IndexType index, GenerationType generation) noexcept
        : index_(index), generation_(generation) {}

    /**
     * @brief Upcast constructor enabling implicit conversion from derived handles to base handles.
     * @tparam U Derived type satisfying `std::is_base_of_v<T, U>`.
     * @param[in] other The derived handle to convert.
     */
    template <typename U, typename = std::enable_if_t<std::is_base_of_v<T, U>>>
    constexpr DynamicHandle(const DynamicHandle<U>& other) noexcept
        : index_(other.index()), generation_(other.generation()) {}

    /**
     * @brief Reinterprets this handle to another dynamic object type with identical index and generation.
     * @tparam U Target dynamic object type (must derive from @ref DynamicObj).
     * @return Reinterpreted handle @ref DynamicHandle<U>.
     */
    template <typename U>
    DynamicHandle<U> as() const noexcept {
        return DynamicHandle<U>(index_, generation_);
    }

    /**
     * @brief Retrieves the internal slot array index.
     * @return 32-bit slot index.
     */
    [[nodiscard]] constexpr IndexType index() const noexcept { return index_; }

    /**
     * @brief Retrieves the generational version counter.
     * @return 32-bit generation value.
     */
    [[nodiscard]] constexpr GenerationType generation() const noexcept { return generation_; }

    /**
     * @brief Checks if this handle represents a null (uninitialized) handle format (`generation == 0`).
     * @note To check if the referenced target object is currently alive in its pool, call `pool.isValid(handle)`.
     * @return `true` if this handle has a generation of 0; `false` otherwise.
     */
    [[nodiscard]] constexpr bool isNull() const noexcept { return generation_ == 0; }

    /**
     * @brief Boolean conversion operator checking whether this handle is non-null.
     * @return `true` if non-null (`!isNull()`); `false` otherwise.
     */
    [[nodiscard]] explicit constexpr operator bool() const noexcept { return !isNull(); }

    /**
     * @brief Equality comparison operator.
     * @param[in] other Another handle to compare against.
     * @return `true` if both index and generation match.
     */
    constexpr bool operator==(const DynamicHandle& other) const noexcept {
        return index_ == other.index_ && generation_ == other.generation_;
    }

    /**
     * @brief Inequality comparison operator.
     * @param[in] other Another handle to compare against.
     * @return `true` if either index or generation differs.
     */
    constexpr bool operator!=(const DynamicHandle& other) const noexcept {
        return !(*this == other);
    }

private:
    IndexType index_{0};           ///< Slot index within the pool array.
    GenerationType generation_{0}; ///< Generational counter for validity verification.

    template <typename U> friend class DynamicHandle;
};

} // namespace GeometryLib

namespace std {

/**
 * @brief Hash functor specialization for @ref GeometryLib::DynamicHandle in standard associative containers.
 * @tparam T Dynamic object type.
 */
template <typename T>
struct hash<GeometryLib::DynamicHandle<T>> {
    /**
     * @brief Computes 64-bit hash by combining the index and generation fields.
     * @param[in] h Handle to hash.
     * @return Combined hash value.
     */
    size_t operator()(const GeometryLib::DynamicHandle<T>& h) const noexcept {
        return (static_cast<size_t>(h.index()) << 32) ^ static_cast<size_t>(h.generation());
    }
};

} // namespace std
