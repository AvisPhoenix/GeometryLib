# Getting Started with GeometryLib

`GeometryLib` is a modern, high-performance C++20 header-only geometry library supporting $N$-dimensional Euclidean geometry, $1\text{-M}$ linear and $2\text{-M}$ planar/conic primitives, dynamic reactive objects with DAG update propagation, and generational pool lifecycle management.

---

## Prerequisites

- **C++ Compiler:** C++20 compliant compiler:
  - GCC 11+
  - Clang 13+
  - MSVC 2019+ (19.29+)
- **Build System:** CMake 3.14 or later
- **Documentation (Optional):** Doxygen 1.9+ and Node.js 22+ (for generating Sourcey static docs)

---

## Integration with CMake

### 1. Using `FetchContent` (Recommended)

You can pull `GeometryLib` directly into your CMake project via `FetchContent`:

```cmake
include(FetchContent)

FetchContent_Declare(
    GeometryLib
    GIT_REPOSITORY https://github.com/your-username/GeometryLib.git
    GIT_TAG main
)

FetchContent_MakeAvailable(GeometryLib)

# Link GeometryLib to your application or library target
target_link_libraries(MyApplication PRIVATE GeometryLib)
```

### 2. Using `add_subdirectory` (Git Submodule or Local Clone)

If you have cloned `GeometryLib` as a submodule into `third_party/GeometryLib`:

```cmake
add_subdirectory(third_party/GeometryLib)

target_link_libraries(MyApplication PRIVATE GeometryLib)
```

---

## Quick-Start Examples

### Example 1: Basic Vectors, Points, and Lines

```cpp
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/1-M/Point.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <iostream>

int main() {
    using namespace GeometryLib;

    // Create 3D points
    Point<double, 3> p1{0.0, 0.0, 0.0};
    Point<double, 3> p2{1.0, 1.0, 1.0};

    // Construct a line passing through two points
    Line<double, 3> line(p1, p2);

    // Compute squared distance to another point
    Point<double, 3> testPoint{0.0, 1.0, 0.0};
    double sqDist = line.squaredDistanceTo(testPoint);

    std::cout << "Squared distance from point to line: " << sqDist << "\n";
    return 0;
}
```

### Example 2: Planar Primitives and Circle Intersection

```cpp
#include <GeometryLib/1-M/Point.hpp>
#include <GeometryLib/2-M/Circle.hpp>
#include <GeometryLib/builders/Intersection.hpp>
#include <iostream>

int main() {
    using namespace GeometryLib;

    // Define two 2D circles
    Point<double, 2> c1{0.0, 0.0};
    Point<double, 2> c2{2.0, 0.0};

    Circle<double, 2> circle1(c1, 1.5);
    Circle<double, 2> circle2(c2, 1.5);

    // Compute intersections
    auto intersections = Intersection::intersect(circle1, circle2);

    std::cout << "Number of intersection points: " << intersections.size() << "\n";
    for (const auto& pt : intersections) {
        std::cout << "  Intersection at: (" << pt[0] << ", " << pt[1] << ")\n";
    }

    return 0;
}
```

### Example 3: Dynamic Reactive Dependency Graph

`GeometryLib` includes a reactive dependency system where downstream objects automatically recompute when parent dependencies change. You can manage objects safely using `DynamicPool`, `DynamicHandle`, and `DynamicRef`:

```cpp
#include <GeometryLib/dynamic/DynamicPool.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <iostream>

int main() {
    using namespace GeometryLib;

    DynamicPool pool;

    // Create reactive dynamic points in generational pool
    auto p1 = pool.create<Point<double, 2>>(0.0, 0.0);
    auto p2 = pool.create<Point<double, 2>>(1.0, 0.0);

    // Create dynamic line dependent on p1 and p2
    auto line = pool.create<DLine<double, 2>>(pool.get(p1), pool.get(p2));

    // Update parent point coordinates
    pool.get(p2)->setCoordinates({2.0, 2.0});

    // Update pool: propagates topological changes across the dependency graph
    pool.updateAll();

    std::cout << "Updated line direction: (" 
              << pool.get(line)->getDirection()[0] << ", " 
              << pool.get(line)->getDirection()[1] << ")\n";

    return 0;
}
```

> For an in-depth guide on `DynamicPool`, `DynamicHandle`, `DynamicRef`, `DynamicLogic`, and custom subclassing, see the [Dynamic Objects & Reactive Lifecycle Guide](dynamic-objects-guide.html).

---

## Building and Running Tests

```bash
# Configure the build directory
cmake -B build -DCMAKE_BUILD_TYPE=Release

# Build the library and test suite
cmake --build build

# Run unit tests
ctest --test-dir build --output-on-failure
```

---

## Generating Documentation

GeometryLib uses **Doxygen** to extract XML symbol information and **Sourcey** to render an interactive web portal.

### Generate Doxygen XML

```bash
# Using CMake target
./compile

# Or directly using Doxygen
doxygen docs/Doxyfile
```

### Launch Sourcey Docs Portal

```bash
# Install doc dependencies
npm install

# Start local hot-reloading development preview
npm run docs:dev

# Build static production bundle into dist/
npm run docs:build
```

---

## Guides & Further Reading

- [Dynamic Objects & Reactive Lifecycle Guide](dynamic-objects-guide.html) — Architecture and use of `DynamicObj`, generational slot-maps (`DynamicPool`), `DynamicHandle`, `DynamicRef`, and `DynamicLogic`.
- [Circle-Circle Intersection](circleintersectionmath.html) — Hyper-spherical proximity testing, radical axis chord decomposition, and arc sweep validation.
- [Line-Circle Intersection](linecircleintersectionmath.html) — Analytical quadratic formulations and stable geometric projection solvers.
- [Plane-Line Intersection](planelineintersection.html) — Overdetermined SVD matrix solver for $N$-D and optimized normal-based formulation for 3D.
- [Plane-Plane Intersection](planeplaneintersectionmath.html) — Minimal 3D affine subspace projection and back-mapping to $N$-D space.
