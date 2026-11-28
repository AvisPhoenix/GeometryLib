---
title: "Dynamic Objects & Reactive Lifecycle Guide"
description: "Comprehensive guide to DynamicObj, DynamicPool, DynamicHandle, DynamicRef, DynamicLogic, and generational lifecycle management in GeometryLib"
---

# Dynamic Objects & Reactive Lifecycle Guide

`GeometryLib` includes a comprehensive reactive dynamic geometry subsystem. It allows you to model parametric, inter-dependent geometric constructions (similar to dynamic geometry software like GeoGebra, parametric CAD tools, or interactive scene graphs) where downstream objects automatically recompute when upstream dependencies move or mutate.

This guide explains:
1. **Dynamic Objects (`DynamicObj`)** and reactive dependency propagation via the **`DependencyGraph` DAG**.
2. **Generational Memory Management (`DynamicPool`)** for safe $O(1)$ allocation and slot recycling.
3. **Generational Handles (`DynamicHandle<T>`)** to prevent use-after-free and the ABA problem.
4. **Ergonomic Smart References (`DynamicRef<T>`)** with pointer-like semantics and exception safety.
5. **Shared Geometric Evaluation Routines (`DynamicLogic`)** for common reactive primitives.
6. **Custom Subclassing** for domain-specific applications (e.g., custom rendering, UI interaction).
7. **Architectural Recommendations vs. Alternatives** (pool-managed vs. stack/smart-pointer-managed).

---

> [!NOTE]
> **Recommended Pattern — Not the Only Way:**
> Managing dynamic objects through `DynamicPool`, `DynamicHandle`, and `DynamicRef` is the **strongly recommended best practice** for applications requiring safe, long-lived, and dynamic object lifetimes (such as CAD applications, interactive GUI editors, and game engines). The generational slot-map completely prevents dangling pointers and use-after-free bugs without the runtime overhead of reference counting.
>
> However, **this is not the only way**. `DynamicObj` and the underlying `DependencyGraph` are completely decoupled from `DynamicPool`. You are free to instantiate dynamic objects on the stack, in `std::unique_ptr`, `std::shared_ptr`, or in your own custom container architecture, provided that dependency lifetimes and destruction order are maintained.

---

## Architecture Overview

The following diagram illustrates how the dynamic subsystem components collaborate:

```mermaid
flowchart TD
    subgraph Storage ["Memory & Lifecycle Management (Recommended)"]
        Pool["DynamicPool (Generational Slot Map)"]
        Handle["DynamicHandle&lt;T&gt; (index, generation)"]
        Ref["DynamicRef&lt;T&gt; (Pool* + Handle)"]
        Pool -->|owns| Obj["DynamicObj Instances / Subclasses"]
        Handle -.->|references| Pool
        Ref -->|wraps| Handle
        Ref -->|queries| Pool
    end

    subgraph DAG ["Reactive Update Engine"]
        DepGraph["DependencyGraph (Singleton DAG)"]
        Obj -->|registers dependencies| DepGraph
        Obj -->|notifies on mutation| DepGraph
        DepGraph -->|"topological update"| Obj
    end

    subgraph MathLogic ["Shared Geometric Math"]
        Logic["DynamicLogic (Bisectors, Parallels, Orthogonals)"]
        Obj -.->|"calls during update"| Logic
    end
```

---

## 1. Dynamic Objects (`DynamicObj`)

`DynamicObj` is the polymorphic abstract base class representing any entity within the reactive framework. Every dynamic primitive—such as dynamic points (`Point<T, N>`), lines (`DLine<T, N>`), angles (`DAngle<T, N>`), circles (`DCircle<T, N>`), and custom subclasses—derives from `DynamicObj`.

### Key Responsibilities of `DynamicObj`

- **Existence State (`exists()` / `setExists(bool)`):**  
  In dynamic geometry, geometric configurations can degenerate or become undefined (e.g., two parallel lines failing to intersect, a point lying outside a valid domain, or a parent dependency being destroyed). Rather than throwing fatal runtime exceptions during calculations, dynamic objects toggle their internal `exists_` flag to `false`. Dependent objects inspect their parents' `exists()` state during their own `update()` cycle.
- **Virtual Update Method (`virtual void update() = 0`):**  
  Subclasses implement `update()` to fetch current coordinates or parameters from their registered upstream dependencies and recompute their geometric state.
- **Change Notification (`notifyChanged()`):**  
  When an independent object's state changes (for instance, a user drags a control point), calling `notifyChanged()` requests the singleton `DependencyGraph` to perform a topological traversal of all downstream dependents and call their `update()` methods in proper topological order.
- **Automatic DAG Unregistration (`~DynamicObj()`):**  
  The virtual destructor automatically unregisters the object from `DependencyGraph`, cleanly detaching all incoming and outgoing dependency edges and preventing dangling graph references.

```cpp
#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>

using namespace GeometryLib;

// Independent dynamic point (no upstream dependencies)
Point<double, 2> p1{0.0, 0.0};
Point<double, 2> p2{5.0, 0.0};

// Dependent dynamic line connecting p1 and p2
DLine<double, 2> line(&p1, &p2);

// Move p2 and propagate the update downstream
p2.setCoordinates({10.0, 5.0});
p2.notifyChanged(); // Automatically triggers line.update() via topological DAG traversal
```

---

## 2. The Dependency Graph (`DependencyGraph`)

The `DependencyGraph` class is a singleton directed acyclic graph (DAG) that governs relationships between dynamic objects:

- **Edge Semantics ($A \to B$):** A directed edge from $A$ to $B$ indicates that $B$ **depends on** $A$. When $A$ is modified, $B$ must update.
- **Cycle Prevention:** Adding a dependency through `DependencyGraph::instance().addDependency(a, b)` performs reachability analysis. If an edge would introduce a cycle ($B \rightsquigarrow A$), it throws `std::logic_error`, preserving DAG acyclicity.
- **Topological Updates (Kahn's Algorithm):** When `notifyChange(source)` is invoked, `DependencyGraph` discovers the reachable downstream subgraph, calculates subgraph in-degrees, and executes Kahn's algorithm so every dependent updates only after all its dependencies have updated.

---

## 3. Generational Pool (`DynamicPool`)

In interactive applications where geometric objects are created, linked, and deleted dynamically, standard raw pointers can easily lead to use-after-free and dangling pointer vulnerabilities.

`DynamicPool` implements a **generational slot map** (inspired by Rust's `slotmap` crate) that guarantees:
- **$O(1)$ Object Creation:** Reuses recycled slots or extends the internal slot vector.
- **$O(1)$ Generational Destruction:** Frees the underlying `std::unique_ptr<DynamicObj>`, increments the slot's generation counter, and adds the slot index to an internal free-list.
- **Total ABA Elimination:** When a slot is recycled for a new object, its generation counter is higher than any stale handle pointing to that slot previously.
- **Zero Reference-Counting Overhead:** Unlike `std::shared_ptr`, no atomic reference counter increments or circular dependency leaks occur.

### Slot Map Mechanics

Each slot in `DynamicPool` maintains:
$$\text{Slot}_i = \langle \text{object: } \text{std::unique\_ptr}\langle\text{DynamicObj}\rangle, \; \text{generation: } g_i \in \mathbb{N}_{\ge 1}, \; \text{alive: } b_i \in \{\text{true}, \text{false}\} \rangle$$

```mermaid
sequenceDiagram
    autonumber
    participant App as Application
    participant Pool as DynamicPool
    participant Slot as Slot Storage [index i]
    participant Obj as Dynamic Object
    participant Graph as DependencyGraph

    App->>Pool: pool.create<Point<double, 2>>(1.0, 2.0)
    Pool->>Slot: Allocate unique_ptr, generation = 1, alive = true
    Pool-->>App: DynamicHandle<Point<double, 2>>(i, 1)

    App->>Pool: pool.destroy(handle)
    Pool->>Slot: Validate generation == 1 and alive == true
    Pool->>Slot: object.reset()
    Slot->>Obj: Run ~DynamicObj() destructor
    Obj->>Graph: unregister(this)
    Pool->>Slot: generation++ (now 2), alive = false
    Pool-->>App: true (destroyed)

    Note over App,Pool: Handle (i, 1) is now instantly invalid in O(1)!
```

---

## 4. Generational Handles (`DynamicHandle<T>`)

`DynamicHandle<T>` is a compact, 64-bit value type consisting of:
- `uint32_t index`: The zero-based array index into the pool's slot storage.
- `uint32_t generation`: The generation number of the slot when the handle was minted.

### Key Characteristics

- **Zero Memory Overhead:** Exactly 8 bytes (two 32-bit integers), suitable for passing by value.
- **Safe Stale Rejection:** Calling `pool.isValid(handle)` compares `handle.generation()` with `slot.generation`. If the object was deleted, the generations mismatch, returning `false` in $O(1)$.
- **Polymorphic Upcasting:** `DynamicHandle<Derived>` implicitly converts to `DynamicHandle<Base>` if `Base` is a base class of `Derived`:
  ```cpp
  DynamicHandle<DrawableLine> derivedHandle = pool.create<DrawableLine>(...);
  DynamicHandle<DynamicObj> baseHandle = derivedHandle; // Implicit upcast
  ```
- **Type Reinterpretation (`as<U>()`):** Reinterprets a handle to another dynamic object type with the same slot index and generation.
- **Hashable:** Specializes `std::hash<DynamicHandle<T>>`, allowing handles to serve directly as keys in `std::unordered_map` and `std::unordered_set`.

---

## 5. Ergonomic Smart References (`DynamicRef<T>`)

While `DynamicHandle<T>` is the storage key, `DynamicRef<T>` provides convenient pointer semantics by pairing a handle with a pointer to its managing pool.

### Features of `DynamicRef<T>`

- **Natural Pointer Syntax (`->`, `*`):** Access members directly using standard arrow or dereference operators.
- **Automatic Lifetime Validation:** If the underlying object was destroyed in the pool, `operator->` and `operator*` throw a descriptive `std::runtime_error("Attempted to access a deleted or expired DynamicObj.")` rather than crashing with a segmentation fault.
- **Non-throwing Access (`get()`):** Returns a typed pointer `T*` or `nullptr` if expired or invalid.
- **Validity Checks (`isAlive()`, `operator bool()`):** Easily query object validity before access.

```cpp
DynamicPool pool;
auto hPoint = pool.create<Point<double, 2>>(3.0, 4.0);

// Wrap in a DynamicRef
DynamicRef<Point<double, 2>> ptRef(&pool, hPoint);

if (ptRef) {
    std::cout << "Point coordinates: (" << (*ptRef)[0] << ", " << (*ptRef)[1] << ")\n";
}

// Destroy through pool
pool.destroy(hPoint);

// Attempting to dereference safely throws std::runtime_error
try {
    ptRef->setCoordinates({0.0, 0.0});
} catch (const std::runtime_error& e) {
    std::cerr << "Caught safe exception: " << e.what() << "\n";
}
```

---

## 6. Shared Geometric Math (`DynamicLogic`)

When building dynamic primitives (such as angle bisectors, parallel lines, or orthogonal projections), the underlying algebraic formulas are identical regardless of whether the object is an infinite line, a ray, or a finite segment.

`DynamicLogic` is a stateless static utility struct that centralizes these reactive updates:

| Method | Description | Degeneracy / Existence Handling |
| :--- | :--- | :--- |
| `DynamicLogic::updateBisector` | Rhombus construction for angle bisectors through vertex $B$ between arms $BA$ and $BC$. | `exists = false` if any point is inactive or if arms collapse. |
| `DynamicLogic::updateParallel` | Computes parallel direction from a dynamic linear primitive anchored at a point. | `exists = false` if anchor point or direction object does not exist. |
| `DynamicLogic::updateOrthogonal` | Orthogonal projection of a start point onto the infinite carrier line of a linear object. | `exists = false` if anchor point or reference object does not exist. |

### Example: Implementing a Custom Dynamic Bisector

```cpp
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <GeometryLib/dynamic/DynamicLogic.hpp>

template <typename T, std::size_t N>
class CustomBisectorLine : public DLine<T, N> {
public:
    CustomBisectorLine(Point<T, N>* a, Point<T, N>* b, Point<T, N>* c)
        : LinearObj<T, N>(*b, *a),
          DLine<T, N>(b, a),
          pA_(a), pB_(b), pC_(c)
    {
        update();
    }

    void update() override {
        // Reuse DynamicLogic for consistent, robust math
        DynamicLogic::updateBisector(pA_, pB_, pC_, this->start, this->end, this->exists_);
    }

private:
    Point<T, N>* pA_;
    Point<T, N>* pB_;
    Point<T, N>* pC_;
};
```

---

## 7. Concrete Examples of Use

### Example A: Full Reactive Construction using `DynamicPool`

This example constructs a dynamic right-angle triangle where the hypotenuse bisector automatically tracks the moving vertex:

```cpp
#include <GeometryLib/dynamic/DynamicPool.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <GeometryLib/1-M/dynamic/DBisectorLine.hpp>
#include <iostream>

using namespace GeometryLib;

int main() {
    DynamicPool pool;

    // 1. Create three dynamic points in 2D space
    auto hA = pool.create<Point<double, 2>>(0.0, 4.0);
    auto hB = pool.create<Point<double, 2>>(0.0, 0.0); // Vertex
    auto hC = pool.create<Point<double, 2>>(4.0, 0.0);

    // 2. Create dynamic lines connecting the vertices
    auto hLineAB = pool.create<DLine<double, 2>>(pool.get(hA), pool.get(hB));
    auto hLineBC = pool.create<DLine<double, 2>>(pool.get(hB), pool.get(hC));

    // 3. Create an angle bisector at vertex B
    auto hBisector = pool.create<DBisectorLine<double, 2>>(
        pool.get(hA), pool.get(hB), pool.get(hC)
    );

    auto* bisector = pool.get(hBisector);
    std::cout << "Initial Bisector Direction: ("
              << bisector->getDirection()[0] << ", "
              << bisector->getDirection()[1] << ")\n";

    // 4. Move vertex A from (0, 4) to (0, 8)
    pool.get(hA)->setCoordinates({0.0, 8.0});

    // 5. Trigger reactive update across the entire pool
    pool.updateAll();

    std::cout << "Updated Bisector Direction: ("
              << bisector->getDirection()[0] << ", "
              << bisector->getDirection()[1] << ")\n";

    return 0;
}
```

---

### Example B: Custom Subclassing with Domain Attributes & Rendering

In real-world applications (e.g., interactive GUI canvas or CAD layer), geometry objects often require visual properties (color, stroke thickness, visibility) or specialized draw routines:

```cpp
#include <GeometryLib/dynamic/DynamicPool.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/1-M/dynamic/DSegment.hpp>
#include <string>
#include <iostream>

using namespace GeometryLib;

// Simulated rendering canvas
class RenderCanvas {
public:
    void drawSegment(const Vector<double, 2>& start, const Vector<double, 2>& end, 
                     const std::string& color, float stroke) {
        std::cout << "Rendering [" << color << " stroke=" << stroke << "] segment from ("
                  << start[0] << ", " << start[1] << ") to ("
                  << end[0] << ", " << end[1] << ")\n";
    }
};

// Derived subclass extending DSegment with rendering logic
class DrawableSegment : public DSegment<double, 2> {
public:
    DrawableSegment(Point<double, 2>* p1, Point<double, 2>* p2, 
                    std::string color, float strokeWidth)
        : LinearObj<double, 2>(*p1, *p2),
          DSegment<double, 2>(p1, p2),
          color_(std::move(color)),
          strokeWidth_(strokeWidth) {}

    void render(RenderCanvas& canvas) const {
        if (this->exists()) {
            canvas.drawSegment(this->getStart(), this->getEnd(), color_, strokeWidth_);
        }
    }

    void setColor(std::string color) { color_ = std::move(color); }

private:
    std::string color_;
    float strokeWidth_;
};

int main() {
    DynamicPool pool;
    RenderCanvas canvas;

    auto p1 = pool.create<Point<double, 2>>(1.0, 1.0);
    auto p2 = pool.create<Point<double, 2>>(6.0, 8.0);

    // Create custom subclass directly within the pool
    auto hSegment = pool.create<DrawableSegment>(pool.get(p1), pool.get(p2), "navy", 2.0f);

    // Safe access to subclass methods
    DrawableSegment* seg = pool.get(hSegment);
    seg->render(canvas);

    // Polymorphic downcast from base handle
    DynamicHandle<DynamicObj> baseHandle = hSegment;
    DrawableSegment* downcasted = pool.get<DrawableSegment>(baseHandle);
    if (downcasted) {
        downcasted->setColor("crimson");
        downcasted->render(canvas);
    }

    // Cleanup: Increments slot generation, invalidating hSegment
    pool.destroy(hSegment);
    return 0;
}
```

---

### Example C: Direct Lifecycle Management (Without `DynamicPool`)

If your project does not need generational slot pools, you can use `DynamicObj` instances directly on the stack or with standard C++ smart pointers. `DependencyGraph` handles dynamic reactivity regardless of allocation strategy:

```cpp
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <iostream>

using namespace GeometryLib;

void runDirectStackExample() {
    // Allocation on the stack
    Point<double, 2> a{0.0, 0.0};
    Point<double, 2> b{2.0, 2.0};

    // Dependent line
    DLine<double, 2> line(&a, &b);

    std::cout << "Original line direction: ("
              << line.getDirection()[0] << ", "
              << line.getDirection()[1] << ")\n";

    // Modifying independent point a
    a.setCoordinates({-2.0, 0.0});
    a.notifyChanged(); // Topologically updates 'line'

    std::cout << "Updated line direction: ("
              << line.getDirection()[0] << ", "
              << line.getDirection()[1] << ")\n";

    // When a, b, and line go out of scope, ~DynamicObj()
    // automatically unregisters them from DependencyGraph.
}
```

---

## 8. Summary of Best Practices

1. **Use `DynamicPool` for Interactive Scenes:** Whenever objects can be deleted or replaced at runtime by user input, use `DynamicPool` to prevent dangling pointers.
2. **Store `DynamicHandle<T>` across Data Structures:** Handles are 64-bit value types, trivialize ownership, and can be stored in standard collections (`std::vector<DynamicHandle<T>>`, `std::unordered_map`).
3. **Use `DynamicRef<T>` for Scoped Operations:** When operating on an object across a function boundary, `DynamicRef<T>` gives you pointer ergonomics with built-in stale exception checking.
4. **Inspect `exists()` Before Consuming Geometry:** Downstream objects may cease to exist when parent geometry collapses (e.g. parallel lines or degenerate triangles). Always verify `obj->exists()` before rendering or querying geometric properties.
5. **Leverage `DynamicLogic` in Custom Primitives:** When implementing custom dynamic types, reuse `DynamicLogic` functions to ensure uniform degeneracy handling and robust floating-point evaluation.
