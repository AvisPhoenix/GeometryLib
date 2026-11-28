/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DynamicRef.hpp
 * @brief Safe, self-validating smart reference wrapper combining a DynamicPool and DynamicHandle.
 * @ingroup DynamicObjects
 */

#include <stdexcept>
#include <GeometryLib/Config.hpp>
#include <GeometryLib/dynamic/DynamicPool.hpp>

namespace GeometryLib {

/**
 * @brief An ergonomic, self-validating reference wrapper combining a @ref DynamicPool and @ref DynamicHandle.
 * @details Emulates pointer-like semantics (`->`, `*`) while ensuring lifetime safety against object
 *          destruction in the associated pool. If the referenced object has been destroyed or invalidated,
 *          attempting to dereference via `operator->` or `operator*` safely throws a `std::runtime_error`
 *          rather than triggering undefined behavior or memory faults.
 *
 * @tparam T Type of the referenced dynamic object.
 * @ingroup DynamicObjects
 */
template <typename T>
class DynamicRef {
public:
    /**
     * @brief Constructs an unbound, null reference wrapper.
     */
    DynamicRef() : pool_(nullptr), handle_() {}

    /**
     * @brief Constructs a reference wrapper bound to a specific pool and handle.
     * @param[in] pool Pointer to the managing @ref DynamicPool.
     * @param[in] handle Generational handle referencing the target object.
     */
    DynamicRef(DynamicPool* pool, DynamicHandle<T> handle) : pool_(pool), handle_(handle) {}

    /**
     * @brief Checks whether the referenced dynamic object is currently alive in the pool.
     * @return `true` if pool is non-null and the handle is valid; `false` otherwise.
     */
    [[nodiscard]] bool isAlive() const noexcept {
        return pool_ != nullptr && pool_->isValid(handle_);
    }

    /**
     * @brief Explicit boolean conversion operator checking object validity.
     * @return `true` if alive; `false` otherwise.
     */
    [[nodiscard]] explicit operator bool() const noexcept {
        return isAlive();
    }

    /**
     * @brief Retrieves the underlying generational handle.
     * @return Generational @ref DynamicHandle<T>.
     */
    [[nodiscard]] DynamicHandle<T> handle() const noexcept {
        return handle_;
    }

    /**
     * @brief Retrieves the pointer to the managing dynamic pool.
     * @return Pointer to @ref DynamicPool, or `nullptr` if unbound.
     */
    [[nodiscard]] DynamicPool* pool() const noexcept {
        return pool_;
    }

    /**
     * @brief Retrieves a raw pointer to the referenced object without throwing.
     * @return Raw pointer to `T` if alive, or `nullptr` if expired or unbound.
     */
    [[nodiscard]] T* get() const noexcept {
        return pool_ ? pool_->get(handle_) : nullptr;
    }

    /**
     * @brief Member access operator providing pointer-like syntax to the referenced object.
     * @return Raw pointer to `T`.
     * @throws std::runtime_error If the referenced dynamic object has been destroyed or is invalid.
     */
    T* operator->() const {
        T* ptr = get();
        if (!ptr) {
            throw std::runtime_error("Attempted to access a deleted or expired DynamicObj.");
        }
        return ptr;
    }

    /**
     * @brief Indirection operator providing reference syntax to the referenced object.
     * @return Reference to `T`.
     * @throws std::runtime_error If the referenced dynamic object has been destroyed or is invalid.
     */
    T& operator*() const {
        T* ptr = get();
        if (!ptr) {
            throw std::runtime_error("Attempted to dereference a deleted or expired DynamicObj.");
        }
        return *ptr;
    }

    /**
     * @brief Equality comparison operator.
     * @param[in] other Another reference wrapper to compare.
     * @return `true` if bound to the same pool and holding identical handles.
     */
    bool operator==(const DynamicRef& other) const noexcept {
        return pool_ == other.pool_ && handle_ == other.handle_;
    }

    /**
     * @brief Inequality comparison operator.
     * @param[in] other Another reference wrapper to compare.
     * @return `true` if pool or handle differs.
     */
    bool operator!=(const DynamicRef& other) const noexcept {
        return !(*this == other);
    }

private:
    DynamicPool* pool_{nullptr};    ///< Pointer to the owning generational pool.
    DynamicHandle<T> handle_{};    ///< Generational handle to the managed object.
};

} // namespace GeometryLib
