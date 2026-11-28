/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DynamicPool.hpp
 * @brief Generational slot-map memory pool container for reactive dynamic objects.
 * @ingroup DynamicObjects
 */

#include <vector>
#include <memory>
#include <optional>
#include <functional>
#include <type_traits>
#include <stdexcept>
#include <GeometryLib/Config.hpp>
#include <GeometryLib/dynamic/DynamicHandle.hpp>
#include <GeometryLib/dynamic/DynamicObj.hpp>

namespace GeometryLib {

/**
 * @brief Centralized generational slot-map memory container managing dynamic objects and subclasses.
 * @details Implements a generational slot map container (similar to Rust slotmap). Provides:
 *          - Strict single-ownership semantics (move-only container).
 *          - \f$ O(1) \f$ creation, lookup, and destruction of dynamic objects and polymorphic subclasses.
 *          - Safe, non-dangling references via @ref DynamicHandle generational indices.
 *          - Clean decoupled unregistration: when an object is destroyed in the pool, its virtual
 *            destructor @ref DynamicObj::~DynamicObj automatically unregisters from the @ref DependencyGraph.
 *          - Automatic slot recycling via an internal free-list.
 *
 * @ingroup DynamicObjects
 */
class GeometryLib_API DynamicPool {
public:
    /**
     * @brief Constructs an empty dynamic memory pool.
     */
    DynamicPool() = default;

    /**
     * @brief Destructor that clears the pool and destroys all stored dynamic objects.
     */
    ~DynamicPool() { clear(); }

    /// @name Copy & Move Semantics
    /// @{
    DynamicPool(const DynamicPool&) = delete;
    DynamicPool& operator=(const DynamicPool&) = delete;
    DynamicPool(DynamicPool&&) noexcept = default;
    DynamicPool& operator=(DynamicPool&&) noexcept = default;
    /// @}

    /**
     * @brief Creates and stores a dynamic object or polymorphic subclass inside the pool.
     * @tparam T Concrete dynamic object or subclass (must derive from @ref DynamicObj).
     * @tparam Args Argument types forwarded to `T`'s constructor.
     * @param[in] args Arguments forwarded directly to `T`'s constructor.
     * @return Generational @ref DynamicHandle<T> referencing the newly created object.
     */
    template <typename T, typename... Args>
    DynamicHandle<T> create(Args&&... args) {
        static_assert(std::is_base_of_v<DynamicObj, T>, "T must derive from DynamicObj");

        uint32_t slotIndex = 0;
        if (!freeList_.empty()) {
            slotIndex = freeList_.back();
            freeList_.pop_back();
        } else {
            slotIndex = static_cast<uint32_t>(slots_.size());
            slots_.emplace_back();
        }

        auto& slot = slots_[slotIndex];
        slot.object = std::make_unique<T>(std::forward<Args>(args)...);
        slot.alive = true;
        if (slot.generation == 0) {
            slot.generation = 1;
        }

        return DynamicHandle<T>(slotIndex, slot.generation);
    }

    /**
     * @brief Determines whether a generational handle currently refers to a live object in this pool.
     * @tparam T Type of the dynamic object.
     * @param[in] handle The handle to validate.
     * @return `true` if the handle is non-null, within bounds, alive, and matching the current slot generation.
     */
    template <typename T>
    [[nodiscard]] bool isValid(const DynamicHandle<T>& handle) const noexcept {
        if (handle.isNull() || handle.index() >= slots_.size()) {
            return false;
        }
        const auto& slot = slots_[handle.index()];
        return slot.alive && (slot.generation == handle.generation());
    }

    /**
     * @brief Retrieves a raw typed pointer to an object referenced by a generational handle.
     * @details Returns `nullptr` if the handle has expired or is invalid. If downcasting from a base
     *          handle type, performs safe `dynamic_cast`.
     * @tparam Target Desired object type (defaults to `HandleT` if void).
     * @tparam HandleT Type encoded in the handle.
     * @param[in] handle The handle referencing the object.
     * @return Pointer to the requested object if valid, or `nullptr` if invalid/type cast fails.
     */
    template <typename Target = void, typename HandleT = DynamicObj>
    [[nodiscard]] auto* get(const DynamicHandle<HandleT>& handle) const noexcept {
        using RetType = std::conditional_t<std::is_void_v<Target>, HandleT, Target>;
        if (!isValid(handle)) return static_cast<RetType*>(nullptr);
        DynamicObj* base = slots_[handle.index()].object.get();
        if constexpr (std::is_same_v<RetType, DynamicObj>) {
            return base;
        } else {
            return dynamic_cast<RetType*>(base);
        }
    }

    /**
     * @brief Retrieves an optional safe reference wrapper to an object in the pool.
     * @tparam Target Desired object type (defaults to `HandleT` if void).
     * @tparam HandleT Type encoded in the handle.
     * @param[in] handle The handle referencing the object.
     * @return `std::optional` containing `std::reference_wrapper` if valid, or `std::nullopt` if expired.
     */
    template <typename Target = void, typename HandleT = DynamicObj>
    [[nodiscard]] auto getRef(const DynamicHandle<HandleT>& handle) const noexcept 
        -> std::optional<std::reference_wrapper<std::conditional_t<std::is_void_v<Target>, HandleT, Target>>> 
    {
        auto* ptr = get<Target, HandleT>(handle);
        if (ptr == nullptr) return std::nullopt;
        return std::ref(*ptr);
    }

    /**
     * @brief Destroys an object in the pool and invalidates all existing handles to its slot.
     * @details Executes in \f$ O(1) \f$ time:
     *          1. Triggers object destruction via `std::unique_ptr::reset()`, invoking the virtual destructor
     *             and unregistering from the @ref DependencyGraph.
     *          2. Increments the slot's generation counter, immediately expiring all outstanding handles.
     *          3. Reclaims the slot index into the internal free-list for future reuse.
     * @tparam T Dynamic object type.
     * @param[in] handle Handle to the object to destroy.
     * @return `true` if the object was successfully destroyed; `false` if the handle was already invalid.
     */
    template <typename T>
    bool destroy(const DynamicHandle<T>& handle) {
        if (!isValid(handle)) return false;

        uint32_t idx = handle.index();
        auto& slot = slots_[idx];

        // Trigger polymorphic destruction (virtual ~DynamicObj() unregisters from graph)
        slot.object.reset();
        slot.alive = false;
        slot.generation++; // Increments generation: all existing handles now expired!
        freeList_.push_back(idx);

        return true;
    }

    /**
     * @brief Invokes @ref DynamicObj::update on all currently active objects in the pool.
     */
    void updateAll() {
        for (auto& slot : slots_) {
            if (slot.alive && slot.object) {
                slot.object->update();
            }
        }
    }

    /**
     * @brief Clears all objects in the pool, destroying them and invalidating all outstanding handles.
     */
    void clear() {
        for (auto& slot : slots_) {
            if (slot.alive && slot.object) {
                slot.object.reset();
                slot.alive = false;
                slot.generation++;
            }
        }
        slots_.clear();
        freeList_.clear();
    }

    /**
     * @brief Retrieves the count of currently active (live) dynamic objects in the pool.
     * @return Number of live objects.
     */
    [[nodiscard]] size_t activeCount() const noexcept {
        size_t count = 0;
        for (const auto& slot : slots_) {
            if (slot.alive) ++count;
        }
        return count;
    }

private:
    /**
     * @brief Internal slot entry containing the managed dynamic object and its generation counter.
     */
    struct Slot {
        std::unique_ptr<DynamicObj> object{nullptr}; ///< Managed dynamic object unique pointer.
        uint32_t generation{1};                     ///< Current generation version counter.
        bool alive{false};                          ///< Whether this slot currently holds a live object.
    };

    std::vector<Slot> slots_;          ///< Contiguous array of memory slots.
    std::vector<uint32_t> freeList_;   ///< Stack of reclaimed slot indices available for allocation.
};

} // namespace GeometryLib
