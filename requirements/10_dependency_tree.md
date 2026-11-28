# Requirement 10: Automatic Dependency Tree Update System

This document details the requirements and implementation details for an automatic dependency tree system that propagates updates through dynamic objects. When a source object changes, all its dependents (and their dependents, recursively) are automatically updated in the correct order.

---

## 1. Problem Statement

Currently, dynamic objects (`DynamicObj` subclasses) hold raw pointers to their dependencies and implement an `update()` method. However:

1. **Manual update calls:** Users must manually call `update()` on each dependent object in the correct order. There is no automatic propagation.
2. **No dependency tracking:** The system does not know which objects depend on which. If a point moves, there is no mechanism to discover and update all objects that depend on it.
3. **Order sensitivity:** If object C depends on B, which depends on A, then updating C before B (after A changes) yields stale results.

### Goal
Create an automatic **dependency tree** (directed acyclic graph / DAG) structure that:
- Tracks which dynamic objects depend on which other dynamic objects.
- When an object is modified, automatically updates all dependents in **topological order** (dependencies before dependents).
- Handles the case where an update causes an object to become non-existent (`exists_ = false`), propagating that status to dependents.

---

## 2. Mathematical / Algorithmic Background

### 2.1 Dependency DAG

The dependency relationship forms a **Directed Acyclic Graph (DAG)**:
- **Nodes:** Each `DynamicObj` instance.
- **Edges:** An edge from $A$ to $B$ means "$B$ depends on $A$" (i.e., when $A$ changes, $B$ must be updated).

### 2.2 Topological Sort for Update Order

When a node $A$ is modified, all reachable nodes from $A$ in the DAG must be updated. The update order must be a **topological ordering** of the subgraph reachable from $A$, ensuring every node is updated only after all its dependencies have been updated.

**Algorithm:**
1. Starting from the modified node(s), perform a BFS/DFS to discover all reachable dependent nodes.
2. Compute a topological sort of the discovered subgraph.
3. Execute `update()` on each node in topological order.

### 2.3 Cycle Detection

Since this is a DAG, cycles must not exist. The system should detect and reject cycles at registration time (when adding a dependency edge).

---

## 3. API Design

### 3.1 Core Class: `DependencyGraph`

A singleton or per-session manager that owns the dependency graph and orchestrates updates.

#### Target Location
- `include/GeometryLib/dynamic/DependencyGraph.hpp` (new file)

```cpp
namespace GeometryLib {

/**
 * @brief Manages a dependency DAG of DynamicObj instances and
 *        orchestrates automatic update propagation.
 * 
 * When a source object is marked as changed, the graph computes
 * the topological order of all transitively dependent objects
 * and calls update() on each in the correct order.
 */
class GeometryLib_API DependencyGraph {
public:
    /**
     * @brief Gets the singleton instance of the DependencyGraph.
     * @return DependencyGraph& The global graph instance.
     */
    static DependencyGraph& instance();

    /**
     * @brief Registers a dependency: dependent depends on dependency.
     * 
     * @param dependency The object that is depended upon.
     * @param dependent The object that depends on dependency.
     * @throws std::invalid_argument if either pointer is null.
     * @throws std::logic_error if adding this edge would create a cycle.
     */
    void addDependency(DynamicObj* dependency, DynamicObj* dependent);

    /**
     * @brief Removes a specific dependency edge.
     * 
     * @param dependency The object that was depended upon.
     * @param dependent The object that was depending.
     */
    void removeDependency(DynamicObj* dependency, DynamicObj* dependent);

    /**
     * @brief Removes all dependency edges involving the given object
     *        (both as a dependency and as a dependent).
     *        Should be called when an object is destroyed.
     * 
     * @param obj The object to unregister.
     */
    void unregister(DynamicObj* obj);

    /**
     * @brief Notifies the graph that a source object has been modified.
     *        Triggers update() on all transitively dependent objects
     *        in topological order.
     * 
     * @param source The object that was modified.
     */
    void notifyChange(DynamicObj* source);

    /**
     * @brief Checks if adding an edge would create a cycle.
     * 
     * @param from Source node.
     * @param to Target node.
     * @return true if the edge would create a cycle.
     */
    bool wouldCreateCycle(DynamicObj* from, DynamicObj* to) const;

    /**
     * @brief Clears all registered dependencies. Useful for testing.
     */
    void clear();

    /**
     * @brief Returns the number of registered objects in the graph.
     */
    std::size_t size() const;

private:
    DependencyGraph() = default;
    DependencyGraph(const DependencyGraph&) = delete;
    DependencyGraph& operator=(const DependencyGraph&) = delete;

    // Adjacency list: for each object, the set of objects that depend on it.
    std::unordered_map<DynamicObj*, std::vector<DynamicObj*>> _dependents;

    // Reverse adjacency: for each object, the set of objects it depends on.
    std::unordered_map<DynamicObj*, std::vector<DynamicObj*>> _dependencies;

    /**
     * @brief Collects all transitively reachable dependents from source
     *        and returns them in topological order.
     */
    std::vector<DynamicObj*> topologicalSort(DynamicObj* source) const;
};

} // namespace GeometryLib
```

### 3.2 Integration with `DynamicObj`

Modify `DynamicObj` to optionally integrate with the `DependencyGraph`:

#### Target Location
- Modify `include/GeometryLib/dynamic/DynamicObj.hpp`

```cpp
class GeometryLib_API DynamicObj {
public:
    DynamicObj() : exists_(true) {}
    virtual ~DynamicObj();  // Modified: unregisters from DependencyGraph

    bool exists() const { return exists_; }
    virtual void update() = 0;

    /**
     * @brief Marks this object as changed and triggers automatic
     *        propagation of updates to all dependents.
     */
    void notifyChanged();

    // ... existing nullValidate() ...

protected:
    bool exists_;
};
```

**Destructor change:** `~DynamicObj()` should call `DependencyGraph::instance().unregister(this)` to clean up all edges involving this object.

**`notifyChanged()` implementation:**
```cpp
void DynamicObj::notifyChanged() {
    DependencyGraph::instance().notifyChange(this);
}
```

### 3.3 Auto-Registration in Dynamic Object Constructors

Each dynamic object constructor should register its dependency edges. For example, in `DIntersectPoint`:

```cpp
DIntersectPoint(DLinearObj<T, N>* l1, DLinearObj<T, N>* l2)
    : Point<T, N>(),
      _l1(static_cast<DLinearObj<T, N>*>(DynamicObj::nullValidate(l1))),
      _l2(static_cast<DLinearObj<T, N>*>(DynamicObj::nullValidate(l2))),
      _c1(nullptr), _c2(nullptr), _index(0)
{
    DependencyGraph::instance().addDependency(l1, this);
    DependencyGraph::instance().addDependency(l2, this);
    DIntersectPoint::update();
}
```

### 3.4 Source Object Modification

When a "source" object (like a `Point<T, N>`) is moved/modified, it should call `notifyChanged()`:

```cpp
template <typename T, std::size_t N>
class Point : public DynamicObj, public Vector<T, N> {
public:
    // ... existing ...

    /**
     * @brief Sets the position and triggers dependency propagation.
     */
    void setPosition(const Vector<T, N>& newPos) {
        static_cast<Vector<T, N>&>(*this) = newPos;
        notifyChanged();
    }
};
```

---

## 4. Implementation Details

### 4.1 `topologicalSort()` Implementation

```
function topologicalSort(source):
    // BFS to discover all reachable nodes
    visited = {}
    queue = [source]
    reachable = []
    
    while queue is not empty:
        node = queue.dequeue()
        if node in visited: continue
        visited.add(node)
        reachable.append(node)
        for dependent in _dependents[node]:
            queue.enqueue(dependent)
    
    // Remove source from reachable (it's already updated)
    reachable.remove(source)
    
    // Kahn's algorithm for topological sort on the subgraph
    inDegree = {}
    for node in reachable:
        inDegree[node] = count of dependencies in reachable
    
    sorted = []
    zeroQueue = [nodes with inDegree == 0]
    
    while zeroQueue is not empty:
        node = zeroQueue.dequeue()
        sorted.append(node)
        for dependent in _dependents[node] ∩ reachable:
            inDegree[dependent] -= 1
            if inDegree[dependent] == 0:
                zeroQueue.enqueue(dependent)
    
    return sorted
```

### 4.2 `notifyChange()` Implementation

```cpp
void DependencyGraph::notifyChange(DynamicObj* source) {
    std::vector<DynamicObj*> order = topologicalSort(source);
    for (DynamicObj* obj : order) {
        obj->update();
    }
}
```

### 4.3 Cycle Detection in `addDependency()`

Before adding an edge from `dependency` to `dependent`, check if `dependent` can already reach `dependency` through existing edges. If so, adding this edge would create a cycle → throw `std::logic_error`.

```
function wouldCreateCycle(from, to):
    // Check if 'to' can reach 'from' via existing edges
    visited = {}
    queue = [to]
    while queue is not empty:
        node = queue.dequeue()
        if node == from: return true
        if node in visited: continue
        visited.add(node)
        for dep in _dependents[node]:
            queue.enqueue(dep)
    return false
```

### 4.4 Thread Safety Considerations

For a single-threaded library, no synchronization is needed. If thread safety is desired in the future:
- Use a `std::shared_mutex` on the graph for read/write locking.
- `notifyChange()` acquires a write lock.
- `addDependency()` / `removeDependency()` acquire write locks.

For now, document that the `DependencyGraph` is **not thread-safe** and should be accessed from a single thread.

### 4.5 Backward Compatibility

The auto-registration and `notifyChanged()` mechanism should be **opt-in** to maintain backward compatibility:
- Existing code that calls `update()` manually should continue to work.
- The `DependencyGraph` only triggers updates when `notifyChange()` is explicitly called (e.g., via `setPosition()`).
- Users who don't use the graph can ignore it entirely.

---

## 5. Corner Cases & Validations

1. **Null pointers:** `addDependency()` and `removeDependency()` should throw `std::invalid_argument` for null pointers.
2. **Self-dependency:** `addDependency(obj, obj)` should throw `std::logic_error` (trivial cycle).
3. **Duplicate edges:** Adding the same dependency twice should be idempotent (no error, no duplicate).
4. **Object destruction:** `~DynamicObj()` must call `unregister(this)` to remove all edges involving the destroyed object. Failure to do this results in dangling pointers.
5. **Empty graph:** `notifyChange()` on an object with no dependents should be a no-op.
6. **Deep chains:** A → B → C → D → ... should update in order A, B, C, D, ...
7. **Diamond dependencies:** If C depends on both A and B, and B depends on A, then changing A should update B first, then C.
8. **Non-existent propagation:** If updating B sets `exists_ = false`, dependents of B should still have their `update()` called (they will check `B->exists()` and set their own `exists_ = false`).
9. **Disconnected components:** `notifyChange()` should only update the connected subgraph reachable from the source, not the entire graph.

---

## 6. Testing Plan

Add test cases in `tests/dynamic/DependencyGraphTests.cpp`:

### Unit Tests for `DependencyGraph`

- **Basic registration:** Add dependencies, verify `size()`.
- **Topological order:** Create A → B → C, notify A, verify B updated before C.
- **Diamond pattern:** A → B, A → C, B → D, C → D. Notify A, verify D updated after both B and C.
- **Cycle detection:** A → B → C, attempt to add C → A, verify `std::logic_error`.
- **Self-dependency:** Attempt `addDependency(A, A)`, verify exception.
- **Unregister:** Register A → B, unregister A, verify B is no longer tracked as dependent of A.
- **Destructor cleanup:** Create object, add dependencies, destroy it, verify graph is clean.
- **Idempotent add:** Add same edge twice, verify no duplicate.
- **Empty notify:** `notifyChange()` on object with no dependents, verify no crash.
- **Disconnected components:** A → B and C → D (separate). Notify A, verify only B is updated, not C or D.

### Integration Tests

- **Point → Line → Intersection:** Create a dynamic point, build a dynamic line through it, build an intersection with another line. Move the point → verify the line updates → verify the intersection updates.
- **Point → Ellipse → Intersection:** Create dynamic foci points, build a dynamic ellipse, build an intersection with a line. Move a focus → verify the ellipse updates → verify the intersection updates.
- **Existence propagation:** Create A → B → C. Make A non-existent. Verify B and C become non-existent.
- **Recovery:** After existence propagation, make A existent again. Verify B and C recover.

### Performance Tests (Optional)

- **Large graph:** Create a chain of 1000 objects. Modify the root, verify all update in < reasonable time.
- **Wide graph:** Create 1000 objects all depending on one root. Modify root, verify all update.

---

## 7. File Structure

```
include/GeometryLib/dynamic/
├── DependencyGraph.hpp          (NEW - core graph class)
├── DynamicObj.hpp               (MODIFIED - add destructor cleanup, notifyChanged())
├── Point.hpp                    (MODIFIED - add setPosition() with notification)
├── DAngle.hpp                   (MODIFIED - auto-register in constructor)
├── DIntersectPoint.hpp          (MODIFIED - auto-register in constructor)
├── DReflectionPoint.hpp         (MODIFIED - auto-register in constructor)
├── DCentralReflectionPoint.hpp  (MODIFIED - auto-register in constructor)
├── DCircleReflectionPoint.hpp   (MODIFIED - auto-register in constructor)
├── DDistancePoint.hpp           (MODIFIED - auto-register in constructor)
└── ... (all other D* classes)

src/
└── DependencyGraph.cpp          (NEW - implementation if not header-only)

tests/dynamic/
└── DependencyGraphTests.cpp     (NEW - comprehensive tests)
```

---

## 8. Requirement Prompt to Create a Plan

```markdown
Role: C++ Geometry Library Expert

Task: Create a detailed, step-by-step implementation plan to add an automatic dependency tree update system for dynamic objects in the library.

Instructions:
1. Create `include/GeometryLib/dynamic/DependencyGraph.hpp` with a singleton class that manages a DAG of `DynamicObj*` nodes. Implement `addDependency()`, `removeDependency()`, `unregister()`, `notifyChange()`, `wouldCreateCycle()`, and `clear()` methods.
2. Implement `notifyChange()` using Kahn's algorithm for topological sort: discover all transitively reachable dependents from the source, compute topological order, and call `update()` on each in order.
3. Implement cycle detection in `addDependency()` via BFS/DFS reachability check. Throw `std::logic_error` on cycle detection.
4. Modify `DynamicObj::~DynamicObj()` to call `DependencyGraph::instance().unregister(this)` for automatic cleanup on destruction.
5. Add `DynamicObj::notifyChanged()` method that calls `DependencyGraph::instance().notifyChange(this)`.
6. Add `Point<T, N>::setPosition(const Vector<T, N>&)` that assigns the new position and calls `notifyChanged()`.
7. Update all existing dynamic object constructors (DIntersectPoint, DReflectionPoint, DCentralReflectionPoint, DCircleReflectionPoint, DDistancePoint, DLine, DRay, DSegment, etc.) to call `DependencyGraph::instance().addDependency(dependency, this)` for each dependency pointer.
8. Plan comprehensive unit tests in `tests/dynamic/DependencyGraphTests.cpp` covering topological ordering, diamond dependencies, cycle detection, destructor cleanup, existence propagation, and integration with existing dynamic objects.
9. Ensure backward compatibility: existing code that calls `update()` manually should continue to work without modification.
10. Adhere to the 5-lines principle by extracting helpers for BFS, topological sort, and edge management.
```
