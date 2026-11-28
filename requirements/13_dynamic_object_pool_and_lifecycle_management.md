# Requirement 13: Rust-Inspired Dynamic Object Pool and Generational Lifecycle Management

This document defines the requirements, architecture, API design, memory model, and lifecycle management for dynamic objects in `GeometryLib` (`include/GeometryLib/dynamic/`). It introduces a modern, Rust-inspired **Generational Slot Pool** and **Safe Handle** system that eliminates raw pointer pitfalls, prevents dangling pointers and use-after-free bugs, automates deletion propagation, and provides ergonomic memory management using standard **C++20**.

---

## 1. Problem Statement & Motivation

### 1.1 The Current Problem: Unsafe Raw Pointers in Dynamic Geometry

In interactive geometry and dynamic constraint systems (such as CAD, GeoGebra, or parametric modeling), geometric entities interact and depend on one another in a directed dependency graph:
- A `DLine` depends on two `Point` objects.
- A `DCircle` depends on three `Point` objects (or center and radius).
- A `DIntersectPoint` depends on two geometric curves or lines.
- A `DAngle` depends on three `Point` objects.

Currently in `GeometryLib`:
1. **Raw Pointers Everywhere:** Dependencies are passed and stored as raw pointers (e.g., `Point<T, N>* _startPoint`, `_endPoint`).
2. **Dangling Pointers on Deletion:** When an entity is deleted or removed from the scene/pool:
   - `DependencyGraph::unregister(this)` removes edges from the graph.
   - **However, dependent objects still hold the raw pointer to the freed memory!**
   - When any dependent object's `update()` method executes (or when user code queries the object), accessing `_startPoint->exists()` or `*_startPoint` results in **undefined behavior / use-after-free / segmentation fault**.
3. **No Centralized Ownership or Pool:** Objects are allocated via `new` or on the stack arbitrarily. There is no unified lifecycle manager that tracks entity removal, reclaims memory, or notifies dependents.
4. **Developer Friction:** Developers are burdened with manual memory tracking (`delete`, raw pointer null-checking that fails once memory is freed), leading to fragility and leaks.

### 1.2 The Goal: Rust-Inspired Safety with Modern C++ Ergonomics

Rust solves this class of problems with extreme elegance:
- **No Dangling Pointers:** The Rust borrow checker rejects dangling references at compile time.
- **Generational Arena / SlotMap Pattern (`slotmap`, `generational-arena`):** For graphs, entity-component systems (ECS), and object pools where items cross-reference each other and can be removed at runtime, Rust idioms use **Generational Indices** `(index, generation)` instead of raw references.
- **Instant Invalidation Detection:** When an entity is deleted, its slot generation increments. Any handle referencing the old generation immediately becomes invalid without touching deallocated memory.
- **Safe Dereferencing:** Accessing an entity through a handle returns an `Option<&T>` (or in C++, `T*` / `std::optional<std::reference_wrapper<T>>`), never crashing or reading garbage data.

### 1.3 Design Objectives & Constraints

1. **Zero External Dependencies (Strict Requirement):**
   - **100% Standard C++ (C++20):** Absolutely no external libraries, third-party packages, or Boost dependencies.
   - Built exclusively using core C++ standard library headers: `<vector>`, `<memory>`, `<optional>`, `<cstdint>`, `<type_traits>`, `<utility>`, `<functional>`, `<stdexcept>`.
   - The entire generational slot pool and safe handle abstraction are implemented from scratch in header-only / native `GeometryLib` code.
2. **Strict Non-Invasive Independence (Do Not Modify Existing Classes):**
   - The dynamic pool and handle system must be **completely independent** of existing classes.
   - **Do not modify any existing class:** `DynamicObj`, `DependencyGraph`, `Point`, `DLine`, `DAngle`, `DLinearObj`, etc., remain 100% untouched.
   - No intrusive back-pointers or handle storage members are injected into `DynamicObj`. The pool operates as an external, decoupled lifecycle manager.
3. **First-Class Subclass & Polymorphic Lifecycle Management:**
   - Dynamic objects are frequently extended rather than used directly. For example, UI, CAD, and rendering engines define custom subclasses adding behavior such as `draw(Canvas&)`, custom styling, interaction states, or bounding boxes.
   - The pool must seamlessly support creating (`pool.create<SubClass>(args...)`), tracking, accessing, and destroying (`pool.destroy(h)`) arbitrary subclasses derived from `DynamicObj`.
   - Polymorphic handles (`DynamicHandle<SubClass>`) must support upcasting to base handles (e.g., `DynamicHandle<DynamicObj>`), and pool retrieval must safely provide access to both subclass and base interfaces.
   - Deletion must cleanly invoke the subclass's destructor through `DynamicObj`'s existing virtual destructor (`virtual ~DynamicObj()`).
4. **Safety First:** 100% immunity to use-after-free and dangling pointer dereferencing for all pool-managed dynamic objects and subclasses.
5. **Rust-Inspired Generational Handles:** Implement a zero-overhead, generational slot-map mechanism `DynamicHandle<T>`:
   $$\text{Handle} = (\text{index: } u32, \; \text{generation: } u32)$$
6. **Centralized Lifecycle Pool (`DynamicPool`):** A dedicated container that owns the lifetime of dynamic objects and subclasses, manages slot allocation/recycling, and coordinates safe deletion.
7. **Automated Deletion Process:** When an object or subclass is deleted, its slot generation increments immediately. Subsequent handle lookups safely return `nullptr` in $O(1)$ without accessing freed memory.
8. **Ergonomic Smart Wrapper:**
   - Provide `DynamicRef<T>`: a smart wrapper offering familiar `->` and `*` operators that automatically validate generation before access.
   - Support standard C++20 idioms (`std::optional`, concepts, RAII, type traits).

---

## 2. Comparative Architecture: Rust vs. Modern C++20

| Dimension | Legacy C++ Approach | Idiomatic Rust Approach (`slotmap`) | Proposed C++20 Solution (`GeometryLib`) |
| :--- | :--- | :--- | :--- |
| **Object Reference** | Raw pointer `T*` | Generational Key `SlotMapKey` | Type-safe `DynamicHandle<T>` & `DynamicRef<T>` |
| **Memory Ownership** | Dispersed / Manual `new`/`delete` | Arena / `SlotMap<K, V>` | `DynamicPool` (RAII container owning `std::unique_ptr<DynamicObj>`) |
| **Access Safety** | Undefined behavior if freed | Returns `Option<&V>` (`None` if removed) | Returns `T*` / `std::optional<std::reference_wrapper<T>>` (`nullptr`/`nullopt` if removed) |
| **Deletion Detection** | Impossible without external book-keeping | $O(1)$ generation mismatch comparison | $O(1)$ generation check `pool.isValid(handle)` |
| **ABA Problem** | High risk with pointer reuse | Prevented via monotonic generation counter | Prevented via 32-bit generation counter |
| **Cyclic References** | Leaks or dangling pointers | Solved (handles do not hold reference counts) | Solved (handles are lightweight value types, no ref-count cycles) |
| **Developer Overhead** | Heavy (manual lifetime tracking) | Low (compiler-checked, explicit handles) | Minimal (factory methods, smart pointer-like operator syntax) |

---

## 3. Mathematical & Data Structure Specification

### 3.1 Generational Slot Map Model

Let the pool $\mathcal{P}$ contain an array of $M$ slots:
$$\mathcal{S} = \{s_0, s_1, \dots, s_{M-1}\}$$

Each slot $s_i$ contains:
$$s_i = \langle \text{data: } \text{unique\_ptr}\langle\text{DynamicObj}\rangle, \; \text{generation: } g_i \in \mathbb{N}_{\ge 1}, \; \text{alive: } b_i \in \{\text{true}, \text{false}\} \rangle$$

A handle $h$ is a 64-bit value tuple:
$$h = \langle \text{index: } i \in [0, M-1], \; \text{generation: } g_h \in \mathbb{N}_{\ge 1} \rangle$$

#### Validity Invariant
A handle $h = \langle i, g_h \rangle$ is **valid** in pool $\mathcal{P}$ if and only if:
$$\text{isValid}(h, \mathcal{P}) \iff (i < M) \land (s_i.\text{alive} = \text{true}) \land (s_i.\text{generation} = g_h)$$

#### Lifecycle State Transitions

```mermaid
stateDiagram-v2
    [*] --> Unallocated: Pool Initialization
    Unallocated --> Active: pool.create<T>(args...)\n[generation = g, alive = true]
    Active --> Active: pool.get(h) [g_h == g]
    Active --> Destroyed: pool.destroy(h)\n[generation = g + 1, alive = false]
    Destroyed --> Unallocated: Slot pushed to free list
    Destroyed --> [*]: pool.clear() / destruction
    Active --> [*]: pool.clear() / destruction
```

1. **Allocation (`pool.create<T>(...)`):**
   - If the free list is non-empty, pop index $i$; otherwise append a new slot at index $i = M$.
   - The slot's generation is $g_i$ (initialized to $1$ or carried over from previous deletions).
   - $s_i.\text{alive} \leftarrow \text{true}$.
   - Return handle $h = \langle i, g_i \rangle$.
2. **Deallocation (`pool.destroy(h)`):**
   - Verify $\text{isValid}(h, \mathcal{P})$. If invalid, return `false`.
   - Invoke destructor of $s_i.\text{data}$.
   - $s_i.\text{alive} \leftarrow \text{false}$.
   - Increment generation: $s_i.\text{generation} \leftarrow s_i.\text{generation} + 1$.
   - Push $i$ onto the `free_indices` stack.
   - Trigger deletion hooks in `DependencyGraph` (cascade invalidation or cascade deletion).
3. **Lookup with Stale Handle:**
   - Any prior handle $h_{\text{old}} = \langle i, g_{\text{old}} \rangle$ now has $g_{\text{old}} \ne s_i.\text{generation}$.
   - The equality test fails in $O(1)$ without any pointer dereferencing.

---

## 4. API Design & Component Architecture

### 4.1 Component Diagram

```mermaid
graph TD
    UserCode[User / Application Code] -->|Interacts via| DynamicRef[DynamicRef&lt;T&gt;]
    UserCode -->|Creates / Destroys via| DynamicPool[DynamicPool]
    DynamicRef -->|Holds| DynamicHandle[DynamicHandle&lt;T&gt;]
    DynamicRef -->|Queries| DynamicPool
    DynamicPool -->|Owns Slots| Slots[Slot Storage: unique_ptr&lt;DynamicObj&gt;]
    DynamicPool -->|Manages Lifecycle of| Subclasses[Dynamic Subclasses & Entities<br>(e.g. DrawableLine, DLine, Point)]
    Subclasses -->|Self-unregisters on ~DynamicObj| DependencyGraph[DependencyGraph]
    DependencyGraph -->|Topological Updates| Subclasses
```

---

### 4.2 `DynamicHandle<T>`: Lightweight Generational Handle

**Header Location:** `include/GeometryLib/dynamic/DynamicHandle.hpp`

```cpp
#pragma once

#include <cstdint>
#include <functional>
#include <type_traits>
#include "../Config.hpp"

namespace GeometryLib {

    class DynamicObj;

    /**
     * @brief A type-safe generational handle representing a dynamic object in a DynamicPool.
     * 
     * Similar to Rust's slotmap keys. Stored as an index and generation counter (8 bytes total).
     * 
     * @tparam T Type of the dynamic object (defaults to DynamicObj).
     */
    template <typename T = DynamicObj>
    class GeometryLib_API DynamicHandle {
        static_assert(std::is_base_of_v<DynamicObj, T>, "T must derive from DynamicObj");

    public:
        using IndexType = uint32_t;
        using GenerationType = uint32_t;

        constexpr DynamicHandle() noexcept : index_(0), generation_(0) {}
        constexpr DynamicHandle(IndexType index, GenerationType generation) noexcept
            : index_(index), generation_(generation) {}

        /**
         * @brief Upcast constructor: allows DynamicHandle<Derived> -> DynamicHandle<Base>.
         */
        template <typename U, typename = std::enable_if_t<std::is_base_of_v<T, U>>>
        constexpr DynamicHandle(const DynamicHandle<U>& other) noexcept
            : index_(other.index()), generation_(other.generation()) {}

        /**
         * @brief Reinterprets handle to another dynamic object type.
         */
        template <typename U>
        DynamicHandle<U> as() const noexcept {
            return DynamicHandle<U>(index_, generation_);
        }

        [[nodiscard]] constexpr IndexType index() const noexcept { return index_; }
        [[nodiscard]] constexpr GenerationType generation() const noexcept { return generation_; }

        /**
         * @brief Checks if this handle is a non-null handle format.
         * (Note: To check if the target object is still alive in the pool, use pool.isValid(handle)).
         */
        [[nodiscard]] constexpr bool isNull() const noexcept { return generation_ == 0; }
        [[nodiscard]] explicit constexpr operator bool() const noexcept { return !isNull(); }

        constexpr bool operator==(const DynamicHandle& other) const noexcept {
            return index_ == other.index_ && generation_ == other.generation_;
        }
        constexpr bool operator!=(const DynamicHandle& other) const noexcept {
            return !(*this == other);
        }

    private:
        IndexType index_{0};
        GenerationType generation_{0};

        template <typename U> friend class DynamicHandle;
    };

} // namespace GeometryLib

namespace std {
    template <typename T>
    struct hash<GeometryLib::DynamicHandle<T>> {
        size_t operator()(const GeometryLib::DynamicHandle<T>& h) const noexcept {
            return (static_cast<size_t>(h.index()) << 32) ^ static_cast<size_t>(h.generation());
        }
    };
}
```

---

### 4.3 `DynamicPool`: Centralized Arena & Lifecycle Manager

**Header Location:** `include/GeometryLib/dynamic/DynamicPool.hpp`

```cpp
#pragma once

#include <vector>
#include <memory>
#include <optional>
#include <functional>
#include <type_traits>
#include <stdexcept>
#include "DynamicHandle.hpp"
#include "DynamicObj.hpp"
#include "../Config.hpp"

namespace GeometryLib {

    /**
     * @brief Centralized owner of dynamic objects and custom subclasses using a Rust-inspired generational slot map.
     * 
     * Completely non-invasive: does not require modifications to DynamicObj, DependencyGraph, or any other existing class.
     * Natively supports creating, managing, and removing polymorphic subclasses (e.g., custom drawable classes with draw() methods).
     */
    class GeometryLib_API DynamicPool {
    public:
        DynamicPool() = default;
        ~DynamicPool() { clear(); }

        // Move-only container to ensure strict ownership semantics
        DynamicPool(const DynamicPool&) = delete;
        DynamicPool& operator=(const DynamicPool&) = delete;
        DynamicPool(DynamicPool&&) noexcept = default;
        DynamicPool& operator=(DynamicPool&&) noexcept = default;

        /**
         * @brief Creates and registers a dynamic object or custom subclass inside the pool.
         * 
         * @tparam T Concrete DynamicObj or user-defined subclass (e.g. DrawableLine).
         * @tparam Args Constructor argument types.
         * @param args Arguments forwarded directly to T's constructor.
         * @return DynamicHandle<T> Generational handle to the created subclass/object.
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
         * @brief Checks if a handle is currently valid and alive.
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
         * @brief Retrieves a typed pointer to the object or subclass.
         * 
         * If Target type is omitted, defaults to the handle's type T.
         * For downcasting from a base handle to a derived subclass, uses dynamic_cast safely.
         * 
         * @return Target* Pointer to the object/subclass if valid, nullptr if expired or cast fails.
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
         * @brief Retrieves a safe reference wrapper or std::nullopt.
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
         * @brief Destroys an object or subclass in the pool and invalidates all existing handles to it.
         * 
         * Execution sequence:
         * 1. Releasing unique_ptr invokes the virtual destructor ~DynamicObj(), cleanly
         *    executing the subclass destructor followed by DependencyGraph detachment.
         * 2. Slot generation increments in O(1), instantly invalidating all outstanding handles.
         * 3. Slot index is added to freeList_ for reuse.
         * 
         * @param handle The handle to destroy (can be typed to subclass or base).
         * @return true if destroyed, false if already destroyed or invalid.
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
         * @brief Updates all live dynamic objects in the pool.
         */
        void updateAll();

        /**
         * @brief Clears all objects in the pool.
         */
        void clear();

        /**
         * @brief Returns the count of currently active objects.
         */
        [[nodiscard]] size_t activeCount() const noexcept;

    private:
        struct Slot {
            std::unique_ptr<DynamicObj> object{nullptr};
            uint32_t generation{1};
            bool alive{false};
        };

        std::vector<Slot> slots_;
        std::vector<uint32_t> freeList_;
    };

} // namespace GeometryLib
```

---

### 4.4 `DynamicRef<T>`: Ergonomic Smart Handle Wrapper

To make memory and handle management as natural as a pointer while preventing any undefined behavior:

**Header Location:** `include/GeometryLib/dynamic/DynamicRef.hpp`

```cpp
#pragma once

#include "DynamicPool.hpp"
#include "../Exceptions.hpp"

namespace GeometryLib {

    /**
     * @brief An ergonomic, self-validating reference wrapper combining a DynamicPool and DynamicHandle.
     * 
     * Offers pointer-like semantics (->, *) but throws or returns safely if the referenced
     * object has been destroyed.
     */
    template <typename T>
    class GeometryLib_API DynamicRef {
    public:
        DynamicRef() : pool_(nullptr), handle_() {}
        DynamicRef(DynamicPool* pool, DynamicHandle<T> handle) : pool_(pool), handle_(handle) {}

        [[nodiscard]] bool isAlive() const noexcept {
            return pool_ != nullptr && pool_->isValid(handle_);
        }

        [[nodiscard]] explicit operator bool() const noexcept {
            return isAlive();
        }

        [[nodiscard]] DynamicHandle<T> handle() const noexcept {
            return handle_;
        }

        [[nodiscard]] T* get() const noexcept {
            return pool_ ? pool_->get(handle_) : nullptr;
        }

        T* operator->() const {
            T* ptr = get();
            if (!ptr) {
                throw std::runtime_error("Attempted to access a deleted or expired DynamicObj.");
            }
            return ptr;
        }

        T& operator*() const {
            T* ptr = get();
            if (!ptr) {
                throw std::runtime_error("Attempted to dereference a deleted or expired DynamicObj.");
            }
            return *ptr;
        }

    private:
        DynamicPool* pool_{nullptr};
        DynamicHandle<T> handle_{};
    };

} // namespace GeometryLib
```

---

### 4.5 Non-Invasive Independence & Subclass Lifecycle Support (e.g., Custom Draw Subclasses)

#### 4.5.1 Zero Modifications to Existing Implementations
`DynamicPool` is designed as a **completely non-invasive, decoupled container**. It does **not** modify or intrude upon:
- `DynamicObj` (no added data members, no back-pointers, no pool references).
- `DependencyGraph` (uses existing graph registration/unregistration).
- Any existing dynamic primitives (`Point`, `DLine`, `DAngle`, `DCircle`, `DLinearObj`, etc.).

All preexisting classes remain 100% untouched, ensuring total stability and zero regression risk.

#### 4.5.2 First-Class Subclass Support
In dynamic geometry applications (CAD, GIS, UI canvases, interactive math editors), developers typically **do not use bare dynamic classes directly**. Instead, applications derive **subclasses** to add domain-specific features, most notably **drawing / rendering logic**:
- Adding a `virtual void draw(Canvas&)` or `render(Renderer&)` method.
- Attaching visual styling (stroke color, stroke width, fill pattern, dash array).
- Attaching interactive state (isHovered, isSelected, layerId).

`DynamicPool` supports arbitrary subclasses deriving from `DynamicObj` out-of-the-box:

```cpp
// Example: User-defined subclass extending DLine with rendering capabilities
template <typename T, std::size_t N>
class DrawableDLine : public DLine<T, N> {
public:
    DrawableDLine(Point<T, N>* p1, Point<T, N>* p2, std::string color, float strokeWidth = 1.0f)
        : DLine<T, N>(p1, p2), color_(std::move(color)), strokeWidth_(strokeWidth) {}

    virtual ~DrawableDLine() = default;

    // Subclass-specific drawing method
    template <typename Canvas>
    void draw(Canvas& canvas) const {
        if (!this->exists()) return;
        canvas.drawLine(this->start, this->end, color_, strokeWidth_);
    }

    const std::string& color() const noexcept { return color_; }
    void setColor(std::string color) { color_ = std::move(color); }

private:
    std::string color_;
    float strokeWidth_;
};
```

#### 4.5.3 Creating and Managing Subclasses in `DynamicPool`
```cpp
DynamicPool pool;

// 1. Create base points in pool
auto p1 = pool.create<Point<double, 2>>(0.0, 0.0);
auto p2 = pool.create<Point<double, 2>>(10.0, 5.0);

// 2. Create the custom subclass instance in the pool
DynamicHandle<DrawableDLine<double, 2>> lineHandle =
    pool.create<DrawableDLine<double, 2>>(pool.get(p1), pool.get(p2), "red", 2.5f);

// 3. Access subclass methods directly via handle or DynamicRef
pool.get(lineHandle)->draw(myCanvas);

// 4. Handles support polymorphic upcasting:
DynamicHandle<DLine<double, 2>> baseLineHandle = lineHandle;
DynamicHandle<DynamicObj> objHandle = lineHandle;

// 5. Safely remove / destroy the subclass instance
bool removed = pool.destroy(lineHandle);
assert(removed == true);
assert(pool.isValid(lineHandle) == false);
assert(pool.get(lineHandle) == nullptr);
```

---

## 5. Deletion Process & Lifecycle Handling

### 5.1 The Deletion Workflow Step-by-Step

When a developer calls `pool.destroy(handle)`:

```mermaid
sequenceDiagram
    autonumber
    actor Dev as Developer
    participant Pool as DynamicPool
    participant Slot as Slot Storage [index i]
    participant Sub as Subclass (e.g. DrawableDLine)
    participant Base as DynamicObj
    participant Graph as DependencyGraph

    Dev->>Pool: destroy(handle)
    Pool->>Pool: Validate handle (index < size, slot.alive, gen == handle.gen)
    Pool->>Slot: slot.object.reset()
    Slot->>Sub: Execute ~DrawableDLine() (virtual dispatch)
    Sub->>Base: Execute ~DynamicObj()
    Base->>Graph: unregister(this) [Existing built-in behavior!]
    Pool->>Slot: Increment slot.generation, set alive = false, push i to freeList_
    Pool-->>Dev: true (Successfully deleted)

    Note over Dev,Graph: Any subsequent query with handle fails generation check in O(1)!
```

1. **Validation ($O(1)$):** Verify `index < slots_.size()`, `slot.alive == true`, and `slot.generation == handle.generation()`.
2. **Polymorphic Destruction:**
   - Calling `slot.object.reset()` invokes the subclass's destructor via `virtual ~DynamicObj()`.
   - The subclass cleans up its own resources (custom buffers, rendering shaders, etc.).
   - The base `DynamicObj::~DynamicObj()` executes, which calls `DependencyGraph::instance().unregister(this)` automatically (existing behavior in `DynamicObj.hpp`).
3. **Generational Invalidation:**
   - `slot.alive = false`.
   - `slot.generation++` (all existing handles referencing this slot become permanently expired).
   - The slot index is added to `freeList_` for future recycling.
4. **Zero Intrusive Dependencies:**
   - No external modifications to `DependencyGraph` or `DynamicObj` are required.

---

## 6. Developer Experience: Code Comparison

### 6.1 Before (Manual Lifecycle, Dangling Pointers with Subclasses)

```cpp
// ❌ Dangerous: manual allocations, dangling pointers on deletion
Point<double, 2>* p1 = new Point<double, 2>{0.0, 0.0};
Point<double, 2>* p2 = new Point<double, 2>{2.0, 0.0};
DrawableDLine<double, 2>* line = new DrawableDLine<double, 2>(p1, p2, "blue");

delete p1; // p1 memory deallocated!
// CRITICAL BUG / SEGFAULT: line still holds raw pointer to freed p1!
line->draw(canvas); // Attempting to draw or update causes use-after-free or crash!
```

### 6.2 After (Generational Pool Managing Subclasses in C++20)

```cpp
// Safe, clean, non-invasive C++20 with Rust-like generational guarantees
DynamicPool pool;

auto p1 = pool.create<Point<double, 2>>(0.0, 0.0);
auto p2 = pool.create<Point<double, 2>>(2.0, 0.0);

// Subclass instantiated in pool with custom constructor arguments
auto line = pool.create<DrawableDLine<double, 2>>(pool.get(p1), pool.get(p2), "blue");

// Query subclass and call its custom methods
if (auto* ptr = pool.get(line)) {
    ptr->draw(canvas);
}

// Remove point
pool.destroy(p1);

// Stale handle check: O(1), safe rejection
assert(pool.isValid(p1) == false);
assert(pool.get(p1) == nullptr);

// Remove subclass instance cleanly:
pool.destroy(line);
assert(pool.isValid(line) == false);
```

### 6.3 Fluent Smart Reference with Subclasses (`DynamicRef`)

```cpp
DynamicPool pool;
auto p1 = pool.create<Point<double, 2>>(1.0, 2.0);
auto p2 = pool.create<Point<double, 2>>(4.0, 6.0);

DynamicRef<DrawableDLine<double, 2>> lineRef(
    &pool, pool.create<DrawableDLine<double, 2>>(pool.get(p1), pool.get(p2), "green")
);

// Call subclass-specific method via arrow operator:
lineRef->draw(canvas);

// Safe removal:
pool.destroy(lineRef.handle());

// Subsequent access throws descriptive std::runtime_error instead of memory corruption:
assert(!lineRef.isAlive());
```

---

## 7. Safety, Performance & Complexity Guarantees

### 7.1 Algorithmic Complexity

| Operation | Complexity | Rationale |
| :--- | :--- | :--- |
| `pool.create<SubClass>(...)` | $O(1)$ amortized | Vector push or stack pop from `freeList_` |
| `pool.isValid(h)` | $O(1)$ worst-case | Single vector bounds check + integer generation equality |
| `pool.get<SubClass>(h)` | $O(1)$ worst-case | Direct index lookup; safe `dynamic_cast` / `static_cast` |
| `pool.destroy(h)` | $O(1) + O(E)$ | Slot reset + existing `DependencyGraph::unregister()` ($E$ edges) |
| Stale Handle Detection | $O(1)$ worst-case | Integer comparison: $g_{\text{handle}} \ne g_{\text{slot}}$ |

### 7.2 Safety Guarantees

1. **Use-After-Free Immunity:** Once an object or subclass is destroyed in `DynamicPool`, its slot generation increments. No subsequent call using any copy of that handle can access the slot's memory.
2. **Polymorphic Destruction Guarantee:** Destructors of derived subclasses are reliably executed via `virtual ~DynamicObj()`, preventing resource leaks in custom subclasses.
3. **ABA Protection:** The generation counter is 32-bit unsigned (`uint32_t`), requiring over 4 billion reallocations of the same slot before wraparound.
4. **Completely Decoupled:** Existing code is 100% unaffected. No breaking changes, no modifications to legacy classes.

---

## 8. Non-Invasive Architecture & Adoption Strategy

Because `DynamicPool` is **strictly non-invasive and independent**, adoption requires **zero changes** to existing classes:

### Standalone, Additive Design
- `DynamicHandle<T>`, `DynamicPool`, and `DynamicRef<T>` are purely additive new components in `include/GeometryLib/dynamic/`.
- No modifications are made to `DynamicObj.hpp`, `DependencyGraph.hpp`, `DLine.hpp`, `Point.hpp`, or any existing files.
- Users can choose to:
  1. Continue using existing classes with raw pointers as before.
  2. Manage lifetimes of existing classes inside `DynamicPool`.
  3. Derive custom subclasses (e.g. `Drawable*`) and manage their complete lifecycle (creation, drawing, removal) inside `DynamicPool`.

---

## 9. Comprehensive Verification & Test Plan

| Test ID | Test Category | Scenario | Expected Outcome |
| :--- | :--- | :--- | :--- |
| **TEST-DP-01** | Allocation | Create multiple objects of different dynamic types in `DynamicPool`. | Distinct handles returned; each handle has generation 1; `isValid() == true`. |
| **TEST-DP-02** | Deletion | Destroy an object via `pool.destroy(h)`. | Returns `true`; `isValid(h) == false`; `pool.get(h) == nullptr`. |
| **TEST-DP-03** | Slot Recycling | Create obj A, destroy A, create obj B. | B reuses A's slot index, but B has `generation = 2`. Handle for A remains invalid. |
| **TEST-DP-04** | ABA Defense | Destroy and re-create in same slot. Check old handle. | Access with old handle returns `nullptr`; does not access B. |
| **TEST-DP-05** | Subclass Creation & Custom Methods | Create custom subclass `DrawableDLine` with `draw()` and custom fields. | Subclass created successfully; handle typed to `DrawableDLine`; `draw()` and getters callable. |
| **TEST-DP-06** | Subclass Upcasting & Downcasting | Upcast `DynamicHandle<DrawableDLine>` to `DynamicHandle<DynamicObj>`; query via `pool.get<DrawableDLine>()`. | Valid pointer returned; `dynamic_cast` succeeds; invalid downcast returns `nullptr`. |
| **TEST-DP-07** | Subclass Removal & Destructor | Destroy subclass via `pool.destroy(handle)`. | Returns `true`; subclass virtual destructor called; handle invalidated in $O(1)$. |
| **TEST-DP-08** | Smart Wrapper Safety | Access destroyed subclass through `DynamicRef<SubClass>::operator->`. | Throws descriptive `std::runtime_error`; zero segmentation faults. |
| **TEST-DP-09** | RAII Pool Cleanup | Destroy `DynamicPool` with active subclasses and objects. | All objects and subclasses properly destructed without memory leaks. |

---

## 10. Summary

By introducing **Generational Handles** and **`DynamicPool`**, `GeometryLib` brings Rust's renowned memory safety and lifecycle guarantees to dynamic C++ geometry:
- Eliminates dangling pointers and use-after-free crashes when objects are deleted.
- Provides developers with an easy, ergonomic, pointer-like API (`DynamicRef`) that is safe by default.
- Uses standard C++20 features without external dependencies or heavy reference counting.
- Empowers interactive applications, CAD systems, and geometric solvers to dynamically create, modify, and delete elements with confidence.
