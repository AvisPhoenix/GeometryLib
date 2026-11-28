# Plan: Requirement 10 — Automatic Dependency Tree Update System

## Overview

This plan details the step-by-step implementation of an automatic dependency DAG that propagates `update()` calls through `DynamicObj` instances in topological order whenever a source object changes.

> [!IMPORTANT]
> **Backward Compatibility:** All changes are additive. Existing code that calls `update()` manually will continue to work. The dependency graph only triggers automatic updates when `notifyChange()` is explicitly called.

---

## Phase 1: Core `DependencyGraph` Class

### Step 1.1 — Create `DependencyGraph.hpp`

**File:** `include/GeometryLib/dynamic/DependencyGraph.hpp` (NEW)

Create the singleton `DependencyGraph` class with the following members:

**Data members (private):**
- `std::unordered_map<DynamicObj*, std::vector<DynamicObj*>> _dependents` — adjacency list: for each object, the list of objects that depend on it.
- `std::unordered_map<DynamicObj*, std::vector<DynamicObj*>> _dependencies` — reverse adjacency: for each object, the list of objects it depends on.

**Public API:**
- `static DependencyGraph& instance()` — singleton accessor.
- `void addDependency(DynamicObj* dependency, DynamicObj* dependent)` — registers an edge.
- `void removeDependency(DynamicObj* dependency, DynamicObj* dependent)` — removes a specific edge.
- `void unregister(DynamicObj* obj)` — removes all edges involving `obj`.
- `void notifyChange(DynamicObj* source)` — triggers topological update propagation.
- `bool wouldCreateCycle(DynamicObj* from, DynamicObj* to) const` — BFS reachability check.
- `void clear()` — clears the graph (for testing).
- `std::size_t size() const` — number of registered objects.

**Private helpers:**
- `std::vector<DynamicObj*> topologicalSort(DynamicObj* source) const` — Kahn's algorithm on reachable subgraph.
- `std::vector<DynamicObj*> collectReachable(DynamicObj* source) const` — BFS to discover all transitive dependents.
- `bool hasEdge(DynamicObj* dependency, DynamicObj* dependent) const` — checks for duplicate edge (idempotency).

**Validations inside `addDependency()`:**
1. Throw `std::invalid_argument` if either pointer is null.
2. Throw `std::logic_error` if `dependency == dependent` (self-dependency).
3. Return early (no-op) if edge already exists (idempotent).
4. Throw `std::logic_error` if `wouldCreateCycle(dependency, dependent)` returns true.

> [!NOTE]
> Since all dynamic objects are header-only templates, `DependencyGraph` will be implemented as a **header-only** class with inline methods to keep consistency with the existing codebase. If the implementation grows too large, a `src/DependencyGraph.cpp` can be created, requiring a `CMakeLists.txt` update.

### Step 1.2 — Implement Helper: `hasEdge()`

Check if an edge from `dependency` to `dependent` already exists by scanning `_dependents[dependency]` for `dependent`. This keeps `addDependency()` idempotent.

**5-lines principle:** This is a standalone helper method — one responsibility.

### Step 1.3 — Implement `wouldCreateCycle()` (BFS Reachability)

Use BFS starting from `to`, following `_dependents` edges. If `from` is reached, a cycle would be created. Return `true` if reachable, `false` otherwise.

**5-lines principle:** Extract BFS traversal into `collectReachable()` or use inline BFS since this is a simple pattern.

### Step 1.4 — Implement `collectReachable()` (BFS Discovery)

Starting from `source`, perform BFS following `_dependents` edges. Return all reachable nodes excluding the source itself. This is used by `topologicalSort()`.

### Step 1.5 — Implement `topologicalSort()` (Kahn's Algorithm)

1. Call `collectReachable(source)` to get all transitive dependents.
2. Compute in-degree for each reachable node (count dependencies that are *also* in the reachable set or are the source).
3. Initialize a queue with nodes whose in-degree is 0 (dependencies already satisfied by being the source itself or already-processed nodes).
4. Process the queue: dequeue → add to sorted result → decrement in-degree of its dependents → enqueue those that reach 0.
5. Return the sorted vector.

**5-lines principle:** The main `topologicalSort()` method will delegate to `collectReachable()` and `computeInDegrees()` helpers.

### Step 1.6 — Implement `notifyChange()`

```
sorted = topologicalSort(source)
for each obj in sorted:
    obj->update()
```

Simple and direct. The source itself is **not** updated (it already changed).

### Step 1.7 — Implement `removeDependency()` and `unregister()`

- `removeDependency()`: Remove `dependent` from `_dependents[dependency]` and `dependency` from `_dependencies[dependent]`. Clean up empty map entries.
- `unregister()`: For each dependency in `_dependencies[obj]`, remove `obj` from their `_dependents` list. For each dependent in `_dependents[obj]`, remove `obj` from their `_dependencies` list. Erase `obj` from both maps.

---

## Phase 2: Modify `DynamicObj` Base Class

### Step 2.1 — Add `notifyChanged()` Method

**File:** `include/GeometryLib/dynamic/DynamicObj.hpp` (MODIFY)

Add a public method:
```cpp
void notifyChanged() {
    DependencyGraph::instance().notifyChange(this);
}
```

This requires a forward declaration or `#include` of `DependencyGraph.hpp`. Since `DependencyGraph.hpp` already includes `DynamicObj.hpp` (it uses `DynamicObj*`), we must avoid circular includes. Strategy:

- **Forward declare `DependencyGraph`** in `DynamicObj.hpp`.
- Implement `notifyChanged()` and `~DynamicObj()` **out-of-line** in a `.cpp` file, or after `DependencyGraph.hpp` is included.
- Alternatively, implement both inline in `DynamicObj.hpp` but include `DependencyGraph.hpp` at the *bottom* of `DynamicObj.hpp` (after the class definition), or use a separate implementation header.

**Recommended approach:** Keep `DynamicObj.hpp` with forward declarations and implement `notifyChanged()` inline in a separate `DynamicObj.inl` file, or simply include `DependencyGraph.hpp` in the `.hpp` since `DependencyGraph.hpp` only needs a forward declaration of `DynamicObj` (not the full definition) for its `DynamicObj*` pointers.

> [!TIP]
> **Circular dependency resolution:** `DependencyGraph.hpp` forward-declares `DynamicObj` and uses only `DynamicObj*` (no need for full definition in the header). `DynamicObj.hpp` includes `DependencyGraph.hpp` to call `DependencyGraph::instance()`. This breaks the cycle cleanly.

### Step 2.2 — Modify Destructor

**File:** `include/GeometryLib/dynamic/DynamicObj.hpp` (MODIFY)

Change:
```cpp
virtual ~DynamicObj() = default;
```
To:
```cpp
virtual ~DynamicObj() {
    DependencyGraph::instance().unregister(this);
}
```

This ensures automatic cleanup of all dependency edges when an object is destroyed, preventing dangling pointers.

---

## Phase 3: Add `setPosition()` to `Point`

### Step 3.1 — Add `setPosition()` Method

**File:** `include/GeometryLib/dynamic/Point.hpp` (MODIFY)

Add a public method:
```cpp
void setPosition(const Vector<T, N>& newPos) {
    static_cast<Vector<T, N>&>(*this) = newPos;
    notifyChanged();
}
```

This is the primary way users will trigger automatic dependency updates — by moving a source point.

---

## Phase 4: Auto-Register Dependencies in Constructors

### Step 4.1 — `DLine` Constructor

**File:** `include/GeometryLib/dynamic/DLine.hpp` (MODIFY)

Add to constructor body:
```cpp
DependencyGraph::instance().addDependency(_p1, this);
DependencyGraph::instance().addDependency(_p2, this);
```

### Step 4.2 — `DRay` Constructor

**File:** `include/GeometryLib/dynamic/DRay.hpp` (MODIFY)

Add to constructor body:
```cpp
DependencyGraph::instance().addDependency(_origin, this);
DependencyGraph::instance().addDependency(_direction, this);
```

### Step 4.3 — `DSegment` Constructor

**File:** `include/GeometryLib/dynamic/DSegment.hpp` (MODIFY)

Add to constructor body:
```cpp
DependencyGraph::instance().addDependency(_p1, this);
DependencyGraph::instance().addDependency(_p2, this);
```

### Step 4.4 — `DIntersectPoint` Constructors (3 overloads)

**File:** `include/GeometryLib/dynamic/DIntersectPoint.hpp` (MODIFY)

For each constructor, register the appropriate dependencies:
- `(DLinearObj*, DLinearObj*)` → register both `_l1` and `_l2`.
- `(DLinearObj*, DCircle*, size_t)` → register `_l1` and `_c1`.
- `(DCircle*, DCircle*, size_t)` → register `_c1` and `_c2`.

### Step 4.5 — `DReflectionPoint` Constructor

**File:** `include/GeometryLib/dynamic/DReflectionPoint.hpp` (MODIFY)

Register `_point` and `_mirror`.

### Step 4.6 — `DCentralReflectionPoint` Constructor

**File:** `include/GeometryLib/dynamic/DCentralReflectionPoint.hpp` (MODIFY)

Register `_point` and `_center`.

### Step 4.7 — `DCircleReflectionPoint` Constructor

**File:** `include/GeometryLib/dynamic/DCircleReflectionPoint.hpp` (MODIFY)

Register `_point` and `_circle`.

### Step 4.8 — `DDistancePoint` Constructor

**File:** `include/GeometryLib/dynamic/DDistancePoint.hpp` (MODIFY)

Register `_point` and `_linear`.

### Step 4.9 — `DAngle` Constructor

**File:** `include/GeometryLib/dynamic/DAngle.hpp` (MODIFY)

Register `_l1` and `_l2`.

### Step 4.10 — `DCircle` Constructor

**File:** `include/GeometryLib/dynamic/DCircle.hpp` (MODIFY)

Register `_center` and `_radiusPoint`.

> [!NOTE]
> All 10 dynamic classes above follow the same pattern: add `DependencyGraph::instance().addDependency(dep, this)` for each dependency pointer in the constructor, **before** the `update()` call.

---

## Phase 5: Include Management

### Step 5.1 — Update Include Directives

Each modified `D*.hpp` file needs to include `DependencyGraph.hpp`:
```cpp
#include <GeometryLib/dynamic/DependencyGraph.hpp>
```

Verify that the include order doesn't create circular dependencies. The expected include chain:
1. `DependencyGraph.hpp` forward-declares `DynamicObj` (uses only `DynamicObj*`).
2. `DynamicObj.hpp` includes `DependencyGraph.hpp` for `notifyChanged()` and `~DynamicObj()`.
3. `D*.hpp` files include both `DynamicObj.hpp` (via inheritance) and `DependencyGraph.hpp` (for registration).

---

## Phase 6: Testing

### Step 6.1 — Create `DependencyGraphTests.cpp`

**File:** `tests/dynamic/DependencyGraphTests.cpp` (NEW)

Create a mock/minimal `DynamicObj` subclass for testing:
```cpp
class MockDynamic : public DynamicObj {
public:
    int updateCount = 0;
    void update() override { updateCount++; }
};
```

### Step 6.2 — Unit Tests

| Test Case | Description |
|---|---|
| `BasicRegistration` | Add dependencies, verify `size()`. |
| `TopologicalOrder_Chain` | A → B → C. Notify A. Verify B updates before C (via update counter timestamps). |
| `TopologicalOrder_Diamond` | A → B, A → C, B → D, C → D. Notify A. Verify D updates after both B and C. |
| `CycleDetection` | A → B → C. Attempt C → A. Expect `std::logic_error`. |
| `SelfDependency` | Attempt `addDependency(A, A)`. Expect `std::logic_error`. |
| `NullPointer` | Attempt `addDependency(nullptr, A)`. Expect `std::invalid_argument`. |
| `IdempotentAdd` | Add same edge twice. Verify no duplicate in adjacency list. |
| `RemoveDependency` | Add A → B, remove it, notify A. Verify B is NOT updated. |
| `Unregister` | Register A → B → C. Unregister B. Verify A notification doesn't crash, C is not updated. |
| `DestructorCleanup` | Create object on heap, add deps, delete it. Verify graph is clean. |
| `EmptyNotify` | `notifyChange()` on object with no dependents. Verify no crash. |
| `DisconnectedComponents` | A → B and C → D (separate). Notify A. Verify only B updates, not C or D. |
| `ExistencePropagation` | A → B → C. Make A's data cause B to set `exists_ = false`. Verify C's `update()` is still called. |
| `Clear` | Add edges, call `clear()`, verify `size() == 0`. |

### Step 6.3 — Integration Tests

| Test Case | Description |
|---|---|
| `PointMoveLine` | Create two `Point`s, build `DLine`. Call `setPosition()` on one point. Verify line auto-updates. |
| `PointMoveIntersection` | Point → DLine → DIntersectPoint chain. Move point, verify intersection auto-updates. |
| `PointMoveCircle` | Point → DCircle chain. Move center point, verify circle auto-updates. |
| `PointMoveReflection` | Point → DLine → DReflectionPoint chain. Move point, verify reflection auto-updates. |
| `DeepChain` | A → B → C → D → E. Move A. Verify all update in correct order. |
| `DiamondDependency` | Point → DLine1, Point → DLine2, DLine1 → Intersection, DLine2 → Intersection. Move point. Verify correct update order. |

### Step 6.4 — Register Tests in CMakeLists

**File:** `tests/CMakeLists.txt` (MODIFY)

Add `dynamic/DependencyGraphTests.cpp` to the test executable sources.

---

## Phase 7: Verification

### Step 7.1 — Compile and Run All Tests

```bash
./compile.sh --update
```

Verify:
- [ ] All existing tests pass (no regressions).
- [ ] All new `DependencyGraph` unit tests pass.
- [ ] All new integration tests pass.

### Step 7.2 — Validate 5-Lines Principle

Review all new and modified methods to ensure no function body exceeds ~5 lines. Extract helpers where needed.

### Step 7.3 — Validate Backward Compatibility

Confirm that existing test files (which call `update()` manually) pass without modification. The graph's auto-registration in constructors means those objects *are* registered, but since `notifyChange()` is never called in those tests, behavior is identical.

---

## Implementation Order Summary

```mermaid
graph TD
    A["Phase 1: DependencyGraph.hpp<br/>(Steps 1.1–1.7)"] --> B["Phase 2: Modify DynamicObj<br/>(Steps 2.1–2.2)"]
    B --> C["Phase 3: Point::setPosition<br/>(Step 3.1)"]
    B --> D["Phase 4: Auto-Register in D* Constructors<br/>(Steps 4.1–4.10)"]
    C --> E["Phase 5: Include Management<br/>(Step 5.1)"]
    D --> E
    E --> F["Phase 6: Testing<br/>(Steps 6.1–6.4)"]
    F --> G["Phase 7: Verification<br/>(Steps 7.1–7.3)"]
```

---

## Files Changed Summary

| File | Action | Phase |
|---|---|---|
| `include/GeometryLib/dynamic/DependencyGraph.hpp` | **NEW** | 1 |
| `include/GeometryLib/dynamic/DynamicObj.hpp` | MODIFY | 2 |
| `include/GeometryLib/dynamic/Point.hpp` | MODIFY | 3 |
| `include/GeometryLib/dynamic/DLine.hpp` | MODIFY | 4 |
| `include/GeometryLib/dynamic/DRay.hpp` | MODIFY | 4 |
| `include/GeometryLib/dynamic/DSegment.hpp` | MODIFY | 4 |
| `include/GeometryLib/dynamic/DIntersectPoint.hpp` | MODIFY | 4 |
| `include/GeometryLib/dynamic/DReflectionPoint.hpp` | MODIFY | 4 |
| `include/GeometryLib/dynamic/DCentralReflectionPoint.hpp` | MODIFY | 4 |
| `include/GeometryLib/dynamic/DCircleReflectionPoint.hpp` | MODIFY | 4 |
| `include/GeometryLib/dynamic/DDistancePoint.hpp` | MODIFY | 4 |
| `include/GeometryLib/dynamic/DAngle.hpp` | MODIFY | 4 |
| `include/GeometryLib/dynamic/DCircle.hpp` | MODIFY | 4 |
| `tests/dynamic/DependencyGraphTests.cpp` | **NEW** | 6 |
| `tests/CMakeLists.txt` | MODIFY | 6 |

**Total: 1 new header, 1 new test file, 12 modified headers, 1 modified CMake file.**

---

## Risk Assessment

| Risk | Impact | Mitigation |
|---|---|---|
| Circular `#include` between `DynamicObj.hpp` and `DependencyGraph.hpp` | Build failure | Forward-declare `DynamicObj` in `DependencyGraph.hpp`; include `DependencyGraph.hpp` in `DynamicObj.hpp` |
| Destructor unregister called during graph traversal | Undefined behavior | `unregister()` should not be called during `notifyChange()` traversal; document this constraint |
| Existing tests break due to auto-registration overhead | Test failures | Auto-registration is lightweight (vector push); existing tests should be unaffected |
| Thread safety | Data races in multithreaded use | Document as single-threaded only; defer mutex to future requirement |

---

## Notes

- The `DependencyGraph` is **not thread-safe** (as specified in the requirement). Single-threaded access only.
- The graph uses `DynamicObj*` raw pointers. Object lifetime must be managed by the user. The destructor-based `unregister()` provides automatic cleanup.
- No heap allocations beyond STL containers. Performance is O(V + E) for topological sort on each `notifyChange()` call.
