# Implementation Plan: Rust-Inspired Dynamic Object Pool and Generational Lifecycle Management

**Target Requirement:** [requirements/13_dynamic_object_pool_and_lifecycle_management.md](requirements/13_dynamic_object_pool_and_lifecycle_management.md)  
**Status:** Approved for Implementation  
**Estimated Complexity:** Medium-High  
**Language / Standard:** C++20 (Strictly zero external dependencies, 100% C++20 standard library)  

---

## 1. Executive Summary & Objectives

This implementation plan defines the architectural roadmap, data structures, safety invariants, integration steps, and verification suites to introduce a **Rust-inspired Generational Slot Pool** and **Safe Handle system** to `GeometryLib`.

### Key Objectives & Strict Constraints:
1. **Strict Non-Invasive Independence (Zero Modifications to Existing Classes):**
   - The dynamic pool and handle system must be **completely independent** of existing implementations.
   - **Do not modify any existing class:** `DynamicObj`, `DependencyGraph`, `Point`, `DLine`, `DAngle`, `DLinearObj`, etc., remain 100% untouched.
   - All new functionality is implemented exclusively in new header files: `DynamicHandle.hpp`, `DynamicPool.hpp`, and `DynamicRef.hpp`.
2. **First-Class Subclass Lifecycle Management:**
   - In real-world applications (CAD, UI, interactive graphics), users rarely instantiate the base dynamic classes directly. Instead, they derive **subclasses** (for example, adding custom drawing/rendering logic such as `draw(Canvas&)`, visual attributes, or user interaction state).
   - `DynamicPool` must natively support creating (`pool.create<SubClass>(args...)`), storing, accessing (`pool.get(handle)->draw()`), and safely removing (`pool.destroy(handle)`) arbitrary subclasses derived from `DynamicObj`.
   - Handles must support polymorphic upcasting (e.g. `DynamicHandle<SubClass>` to `DynamicHandle<DynamicObj>`) and safe downcasting.
3. **Total Elimination of Use-After-Free & Dangling Pointers:**
   - Lightweight, 64-bit generational handles (`DynamicHandle<T>`) validate slot generation in $O(1)$.
   - Deleting an object or subclass increments the slot generation, instantly rendering all existing handles invalid without dangling memory access.
4. **Zero External Dependencies:**
   - Built entirely using standard C++20 headers (`<vector>`, `<memory>`, `<optional>`, `<cstdint>`, `<type_traits>`, `<utility>`, `<functional>`, `<stdexcept>`). No Boost, no third-party libraries.
5. **Ergonomic Smart Wrapper (`DynamicRef<T>`):**
   - Natural pointer syntax (`->`, `*`) that safely checks generation and throws descriptive runtime errors instead of causing segmentation faults.

---

## 2. Generational Memory Model & Architecture

```
                                  +---------------------------------------+
                                  |   Application Code / Custom Subclasses|
                                  |   (e.g., DrawableLine with draw())    |
                                  +-------------------+-------------------+
                                                      |
                         +----------------------------+----------------------------+
                         |                                                         |
                         v                                                         v
              +--------------------+                                    +--------------------+
              |  DynamicRef<T>     |                                    |   DynamicPool      |
              |  (Smart Wrapper)   |                                    |   (Slot Arena)     |
              +---------+----------+                                    +---------+----------+
                        | holds                                                   | owns
                        v                                                         v
              +--------------------+                                    +--------------------+
              |  DynamicHandle<T>  | = (index: u32, generation: u32)    |  vector<Slot>      |
              +--------------------+                                    +---------+----------+
                                                                                  |
                                            +-------------------------------------+
                                            | owns std::unique_ptr<DynamicObj>
                                            v
                                 +--------------------+
                                 | Dynamic Subclasses |
                                 +---------+----------+
                                           | on ~DynamicObj()
                                           v
                                 +--------------------+
                                 |  DependencyGraph   | (Built-in self unregister)
                                 +--------------------+
```

### 2.1 Generational Slot Map Mechanics

Let the pool $\mathcal{P}$ manage an internal array of $M$ slots:
$$\mathcal{S} = \{s_0, s_1, \dots, s_{M-1}\}$$

Each slot $s_i$ contains:
$$s_i = \langle \text{object: } \text{std::unique\_ptr}\langle\text{DynamicObj}\rangle, \; \text{generation: } g_i \in \mathbb{N}_{\ge 1}, \; \text{alive: } b_i \in \{\text{true}, \text{false}\} \rangle$$

A handle $h$ is a 64-bit value tuple:
$$h = \langle \text{index: } i \in [0, M-1], \; \text{generation: } g_h \in \mathbb{N}_{\ge 1} \rangle$$

#### Validity Invariant
A handle $h = \langle i, g_h \rangle$ is valid in pool $\mathcal{P}$ if and only if:
$$\text{isValid}(h, \mathcal{P}) \iff (i < M) \land (s_i.\text{alive} = \text{true}) \land (s_i.\text{generation} = g_h)$$

```mermaid
sequenceDiagram
    autonumber
    actor Dev as Developer
    participant Pool as DynamicPool
    participant Slot as Slot Storage [index i]
    participant Sub as Subclass (e.g. DrawableLine)
    participant Base as DynamicObj
    participant Graph as DependencyGraph

    Dev->>Pool: create<DrawableLine>(args...)
    Pool->>Slot: Allocate unique_ptr<DrawableLine>, gen=1, alive=true
    Pool-->>Dev: DynamicHandle<DrawableLine>(i, 1)

    Dev->>Pool: destroy(handle(i, 1))
    Pool->>Slot: Validate gen==1, alive==true
    Pool->>Slot: object.reset()
    Slot->>Sub: Run ~DrawableLine() (virtual destructor dispatch)
    Sub->>Base: Run ~DynamicObj()
    Base->>Graph: unregister(this) [Existing behavior in DynamicObj!]
    Pool->>Slot: gen++, alive=false, push i to freeList
    Pool-->>Dev: true

    Dev->>Pool: get(handle(i, 1))
    Pool->>Slot: Check gen (1 != 2)
    Pool-->>Dev: nullptr (O(1) Safe Rejection!)
```

---

## 3. Class Design & Component Specifications

### 3.1 `DynamicHandle<T>`
- **Location:** `include/GeometryLib/dynamic/DynamicHandle.hpp`
- **Memory Footprint:** 8 bytes (`uint32_t index_`, `uint32_t generation_`).
- **Key Methods:**
  - `constexpr DynamicHandle() noexcept`: Null handle (`generation_ = 0`).
  - `constexpr DynamicHandle(uint32_t index, uint32_t generation) noexcept`.
  - Upcast constructor: `DynamicHandle<Derived>` implicitly converts to `DynamicHandle<Base>` for any `Base` where `std::is_base_of_v<Base, Derived>`.
  - Reinterpretation: `template <typename U> DynamicHandle<U> as() const noexcept`.
  - Observers: `index()`, `generation()`, `isNull()`, `explicit operator bool()`.
  - Comparators: `operator==`, `operator!=`.
  - Hash specialization: `std::hash<GeometryLib::DynamicHandle<T>>`.

### 3.2 `DynamicPool`
- **Location:** `include/GeometryLib/dynamic/DynamicPool.hpp`
- **Semantics:** Move-only RAII container. Fully decoupled and non-invasive.
- **Key Methods:**
  - `template <typename T, typename... Args> DynamicHandle<T> create(Args&&... args)`:
    - Instantiates subclass `T` using `std::make_unique<T>(std::forward<Args>(args)...)`.
    - Stores in slot as `std::unique_ptr<DynamicObj>`.
    - Returns `DynamicHandle<T>(slotIndex, generation)`.
    - Does NOT modify `T` or call any intrusive back-pointers.
  - `template <typename T> bool isValid(const DynamicHandle<T>& handle) const noexcept`:
    - Checks bounds, `alive == true`, and `generation == handle.generation()`.
  - `template <typename Target = void, typename HandleT = DynamicObj> auto* get(const DynamicHandle<HandleT>& handle) const noexcept`:
    - Safely returns typed pointer to the object/subclass.
    - If `Target` is omitted, returns `HandleT*`.
    - If casting down to a subclass, safely uses `dynamic_cast<Target*>`.
  - `template <typename Target = void, typename HandleT = DynamicObj> auto getRef(const DynamicHandle<HandleT>& handle) const noexcept`:
    - Returns `std::optional<std::reference_wrapper<Target>>`.
  - `template <typename T> bool destroy(const DynamicHandle<T>& handle)`:
    - Validates handle.
    - Invokes `slot.object.reset()`, executing virtual destruction (`~SubClass()` -> `~DynamicObj()`).
    - `DynamicObj::~DynamicObj()` automatically executes `DependencyGraph::instance().unregister(this)` without needing pool intervention.
    - Increments generation, sets `alive = false`, pushes index to `freeList_`.
  - `void updateAll()`: Updates all active dynamic objects in the pool.
  - `void clear()`: Destroys all objects in the pool.
  - `size_t activeCount() const noexcept`.

### 3.3 `DynamicRef<T>`
- **Location:** `include/GeometryLib/dynamic/DynamicRef.hpp`
- **Semantics:** Smart pointer-like wrapper binding `DynamicPool*` and `DynamicHandle<T>`.
- **Key Methods:**
  - `bool isAlive() const noexcept`, `explicit operator bool() const noexcept`.
  - `T* get() const noexcept`.
  - `T* operator->() const`: Validates handle; throws descriptive `std::runtime_error` if expired/destroyed.
  - `T& operator*() const`: Validates handle; throws descriptive `std::runtime_error` if expired/destroyed.
  - `DynamicHandle<T> handle() const noexcept`.

### 3.4 Subclass Support & Decoupled Architecture
- **Non-Invasive Decoupling:**
  - Existing classes (`DynamicObj`, `Point`, `DLine`, `DAngle`, `DependencyGraph`) require **zero modifications**.
  - No new fields, no pool back-pointers, and no intrusive handle members are added to existing classes.
- **Polymorphic Subclasses (e.g. Custom Drawables):**
  - Applications can subclass dynamic entities (e.g., `class DrawableLine : public DLine<double, 2>`) adding custom drawing methods (`draw()`), styling, or interaction state.
  - `DynamicPool` creates, manages, and destroys these subclasses natively.
  - Subclasses are cleanly destructed via `DynamicObj`'s existing virtual destructor `virtual ~DynamicObj()`.

---

## 4. Implementation Tasks & Deliverables

### Task 1: Generational Handle Value Type
- **File to Create:**
  - `include/GeometryLib/dynamic/DynamicHandle.hpp`
- **Deliverables:**
  - Class template `DynamicHandle<T>` with upcasting (`DynamicHandle<Derived> -> DynamicHandle<Base>`), null checking, equality operators, and `std::hash` specialization.

### Task 2: Generational Slot Arena (`DynamicPool`)
- **File to Create:**
  - `include/GeometryLib/dynamic/DynamicPool.hpp`
- **Deliverables:**
  - Slot storage structure holding `std::unique_ptr<DynamicObj>`, generation counter, and alive flag.
  - Template methods: `create<SubClass>(args...)`, `isValid(handle)`, `get<Target>(handle)`, `getRef(handle)`, `destroy(handle)`, `updateAll()`, `clear()`, `activeCount()`.
  - Completely independent of existing class implementations.

### Task 3: Ergonomic Pointer Wrapper (`DynamicRef`)
- **File to Create:**
  - `include/GeometryLib/dynamic/DynamicRef.hpp`
- **Deliverables:**
  - Class template `DynamicRef<T>` with overloaded operators `->` and `*`, handle validity checks, and safe exception throwing on access to destroyed objects.

### Task 4: Subclass Lifecycle Verification Fixture
- **Files to Create:**
  - Test subclasses in `tests/dynamic/DynamicPoolTests.cpp` (e.g., `TestDrawableLine` deriving from `DLine`, with `draw()` and custom attributes).
- **Deliverables:**
  - Verification that subclasses can be created with custom constructor parameters, queried via `pool.get(handle)->draw()`, upcast to `DynamicHandle<DynamicObj>`, and cleanly destroyed via `pool.destroy(handle)`.

### Task 5: Unit Test Suite & CMake Integration
- **File to Create:**
  - `tests/dynamic/DynamicPoolTests.cpp`
- **File to Modify:**
  - `CMakeLists.txt`: Register `tests/dynamic/DynamicPoolTests.cpp` under `GeometryLibTests`.

---

## 5. Test Matrix & Validation Strategy

| Test ID | Test Category | Target Invariant | Expected Result |
| :--- | :--- | :--- | :--- |
| **TEST-DP-01** | Allocation & Handle Validity | `pool.create<Point<T, N>>()` | Distinct handles returned; generation = 1; `isValid(h) == true`; `get(h) != nullptr`. |
| **TEST-DP-02** | Deletion & Stale Rejection | `pool.destroy(h)` | Returns `true`; subsequent `isValid(h) == false`; `get(h) == nullptr`. |
| **TEST-DP-03** | Slot Recycling & Generation Bumping | Alloc A $\to$ Destroy A $\to$ Alloc B | B reuses A's slot index, but has generation 2. Handle to A remains invalid. |
| **TEST-DP-04** | ABA Prevention | Rapid slot recycling (create $\to$ destroy $\times 1000$) | Old handles never resolve to new objects allocated in the same slot. |
| **TEST-DP-05** | Subclass Creation & Custom Draw | Create `DrawableLine` with custom `draw()` method | Created in pool; `pool.get(h)->draw()` functions properly; custom attributes preserved. |
| **TEST-DP-06** | Subclass Upcast & Downcast | Convert `DynamicHandle<SubClass>` to `DynamicHandle<DynamicObj>` | Upcast compiles implicitly; `pool.get<SubClass>(baseHandle)` safely retrieves subclass pointer. |
| **TEST-DP-07** | Subclass Clean Removal | Call `pool.destroy(subclassHandle)` | Subclass virtual destructor is executed; handle invalidated in $O(1)$; slot recycled. |
| **TEST-DP-08** | Smart Wrapper Safety | `DynamicRef<SubClass>::operator->` on destroyed entity | Throws `std::runtime_error`; zero segmentation faults. |
| **TEST-DP-09** | RAII Clean Destruction | Destroy `DynamicPool` containing active subclasses | All subclasses and entities destructed cleanly; zero memory leaks (verified under Valgrind/ASan). |

---

## 6. Execution Order & Milestones

```mermaid
flowchart TD
    M1["Milestone 1: DynamicHandle<T><br>(include/GeometryLib/dynamic/DynamicHandle.hpp)"] --> M2["Milestone 2: DynamicPool Foundation<br>(include/GeometryLib/dynamic/DynamicPool.hpp)"]
    M2 --> M3["Milestone 3: DynamicRef<T> Smart Wrapper<br>(include/GeometryLib/dynamic/DynamicRef.hpp)"]
    M3 --> M4["Milestone 4: Subclass Lifecycle & Polymorphism Tests<br>(tests/dynamic/DynamicPoolTests.cpp)"]
    M4 --> M5["Milestone 5: CMake Registration & Build Integration"]
    M5 --> M6["Milestone 6: ASan/Valgrind Correctness Verification"]
```

1. **Step 1:** Implement `DynamicHandle.hpp` with generational indexing, upcasting support, and hash specialization.
2. **Step 2:** Implement `DynamicPool.hpp` with non-invasive slot storage, polymorphic subclass `create<SubClass>()`, safe `get<Target>()`, and `destroy()`.
3. **Step 3:** Implement `DynamicRef.hpp` for ergonomic pointer-like access to objects and subclasses.
4. **Step 4:** Implement `tests/dynamic/DynamicPoolTests.cpp` covering TEST-DP-01 through TEST-DP-09 (including custom drawable subclass tests).
5. **Step 5:** Register test file in `CMakeLists.txt`.
6. **Step 6:** Verify test execution and memory safety with AddressSanitizer.
