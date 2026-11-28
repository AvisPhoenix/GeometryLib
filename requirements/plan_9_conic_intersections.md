# Implementation Plan: Conic Object Intersections (Requirement 9)

> [!NOTE]
> This plan covers the comprehensive implementation of **static conic intersection functions** across all geometric primitives (Linear, Circle, Conic sections, Polygon, Triangle) and the extension of **dynamic intersection classes** (`DIntersectPoint`), adhering to project guidelines, SOLID principles, and the 5-lines rule.

---

## Overview

```mermaid
graph TD
    subgraph Solvers & Math Utilities
        PS["PolynomialSolver.hpp<br/>(Quartic / Cubic / Quadratic solvers)"]
        CU["ConicUtils.hpp<br/>(Local 2D transform, Coeff extraction)"]
    end

    subgraph Static Intersection Builders
        LC["LinearConic.hpp<br/>(Line/Ray/Segment ↔ Conics)"]
        CC["CircleConic.hpp<br/>(CircleObj ↔ Conics)"]
        KC["ConicConic.hpp<br/>(Ellipse/Hyperbola/Parabola/Conic pairs)"]
        PC["PolygonConic.hpp<br/>(Polygon/Triangle ↔ Conics)"]
    end

    subgraph Umbrella & Dynamic
        UI["Intersection.hpp<br/>(Umbrella header)"]
        DIP["DIntersectPoint.hpp<br/>(Dynamic Conic constructors & update)"]
    end

    PS --> KC
    PS --> CC
    CU --> LC
    CU --> CC
    CU --> KC
    CU --> PC

    LC --> UI
    CC --> UI
    KC --> UI
    PC --> UI
    UI --> DIP
```

### Files to Create / Modify

| Action | File | Purpose |
|---|---|---|
| **Create** | `include/GeometryLib/solvers/PolynomialSolver.hpp` | Numerical & analytical root finders for degree $\le 4$ polynomials (companion matrix / Ferrari) |
| **Create** | `include/GeometryLib/builders/intersections/ConicUtils.hpp` | World $\leftrightarrow$ 2D local coordinate transforms and conic coefficient extraction |
| **Create** | `include/GeometryLib/builders/intersections/LinearConic.hpp` | Static intersection functions for Line, Ray, Segment $\leftrightarrow$ Ellipse, Hyperbola, Parabola, Conic |
| **Create** | `include/GeometryLib/builders/intersections/CircleConic.hpp` | Static intersection functions for CircleObj $\leftrightarrow$ Ellipse, Hyperbola, Parabola, Conic |
| **Create** | `include/GeometryLib/builders/intersections/ConicConic.hpp` | Static intersection functions for all pairwise Conic combinations via resultant method |
| **Create** | `include/GeometryLib/builders/intersections/PolygonConic.hpp` | Static intersection functions for Polygon/Triangle $\leftrightarrow$ Conic objects via edge decomposition |
| **Modify** | [Intersection.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Intersection.hpp) | Include the new intersection headers |
| **Modify** | [DIntersectPoint.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/dynamic/DIntersectPoint.hpp) | Add dynamic constructors and update logic for conic object combinations |
| **Create** | `tests/builders/intersections/LinearConicTests.cpp` | Unit tests for Linear $\leftrightarrow$ Conic intersections |
| **Create** | `tests/builders/intersections/CircleConicTests.cpp` | Unit tests for Circle $\leftrightarrow$ Conic intersections |
| **Create** | `tests/builders/intersections/ConicConicTests.cpp` | Unit tests for Conic $\leftrightarrow$ Conic intersections |
| **Create** | `tests/builders/intersections/PolygonConicTests.cpp` | Unit tests for Polygon/Triangle $\leftrightarrow$ Conic intersections |
| **Create** | `tests/dynamic/DConicIntersectTests.cpp` | Unit tests for dynamic conic intersection point tracking and reactivity |
| **Modify** | [CMakeLists.txt](file:///home/deck/Documents/dev/CPP/GeometryLib/CMakeLists.txt) | Register new test suites |

---

## Phase 1: Mathematical Foundations & Utilities

### Step 1.1 — Implement Polynomial Solver (`PolynomialSolver.hpp`)

**File:** `include/GeometryLib/solvers/PolynomialSolver.hpp` *(new file)*  
**Namespace:** `GeometryLib::solvers`

Provide robust root solvers for polynomial equations $c_n t^n + \dots + c_1 t + c_0 = 0$ (degree $n \le 4$):
- Quadratic solver: discriminant evaluation with numerical stability checks.
- Cubic solver: Cardano's method or companion matrix eigenvalues.
- Quartic solver: Ferrari's method or Companion Matrix (e.g. using Eigen or custom QR / Durand-Kerner / SVD) returning real roots within tolerance `epsilon`.

```cpp
namespace GeometryLib::solvers {
    template <typename T>
    std::vector<T> solveQuadratic(T a, T b, T c, T eps = T{1e-9});

    template <typename T>
    std::vector<T> solveCubic(T a, T b, T c, T d, T eps = T{1e-9});

    template <typename T>
    std::vector<T> solveQuartic(T a, T b, T c, T d, T e, T eps = T{1e-9});
}
```

---

### Step 1.2 — Implement Coordinate Transformation and Conic Form Helpers (`ConicUtils.hpp`)

**File:** `include/GeometryLib/builders/intersections/ConicUtils.hpp` *(new file)*  
**Namespace:** `GeometryLib`

Provide:
1. `toLocal2D(point, origin, e1, e2)`: Projects a point in $\mathbb{R}^N$ onto local 2D $(u, v)$ plane coordinates.
2. `toWorld(u, v, origin, e1, e2)`: Maps local $(u, v)$ back to $\mathbb{R}^N$.
3. Conic coefficient extraction `toConicCoeffs(...)` returning $\begin{bmatrix} A & B & C & D & E & F \end{bmatrix}$ for:
   - `Ellipse<T, N>`: $A = 1/a^2, B = 0, C = 1/b^2, D = 0, E = 0, F = -1$
   - `Hyperbola<T, N>`: $A = 1/a^2, B = 0, C = -1/b^2, D = 0, E = 0, F = -1$
   - `Parabola<T, N>`: $A = 1/(2p), B = 0, C = 0, D = -1, E = 0, F = 0$ (or standard local orientation form)
   - `CircleObj<T, N>`: $A = 1, B = 0, C = 1, D = 0, E = 0, F = -r^2$
   - `Conic<T, N>`: Matrix or polynomial coefficients directly from the object.
4. Plane extraction helper `extractPlane(const Object& obj)` returning `Plane<T, N>`.

---

## Phase 2: Static Intersection Implementations

### Step 2.1 — Linear $\leftrightarrow$ Conic Intersections (`LinearConic.hpp`)

**File:** `include/GeometryLib/builders/intersections/LinearConic.hpp` *(new file)*  
**Targets:** Line, Ray, Segment $\leftrightarrow$ Ellipse, Hyperbola, Parabola, Conic (and symmetric overloads).

#### Algorithm:
1. **Plane Check:**
   - If the linear object is coplanar with the conic object plane:
     - Convert line origin and direction to 2D local coordinates: $(u(t), v(t)) = (u_0 + t \cdot d_u, v_0 + t \cdot d_v)$.
     - Substitute into $A u^2 + B u v + C v^2 + D u + E v + F = 0$.
     - Solve the resulting quadratic in $t$: $\alpha t^2 + \beta t + \gamma = 0$.
     - Filter $t$ based on Ray / Segment boundaries if applicable.
     - Convert valid $t$ parameter roots back to $\mathbb{R}^N$ points.
   - If not coplanar:
     - Compute intersection point $P = \text{intersect}(\text{Plane}_{\text{conic}}, \text{Line})$.
     - Verify if $P$ satisfies the conic equation (and Ray / Segment limits).
     - Return $\{P\}$ or throw `NoIntersectionException`.
2. Throw `NoIntersectionException` when no valid intersections exist.

---

### Step 2.2 — Conic $\leftrightarrow$ Conic Intersections (`ConicConic.hpp`)

**File:** `include/GeometryLib/builders/intersections/ConicConic.hpp` *(new file)*  
**Targets:** Pairwise combinations of Ellipse, Hyperbola, Parabola, Conic.

#### Algorithm:
1. **Identical Object Check:** Check if both objects represent the exact same curve on the same plane $\rightarrow$ throw `AreSameObject`.
2. **Plane Check:**
   - **Same Plane:**
     - Transform both conics to a common 2D coordinate system.
     - Use the Sylvester Resultant / Bézout matrix to eliminate $y$ (or $x$), yielding a 1D polynomial of degree $\le 4$.
     - Solve for real roots of the first variable using `PolynomialSolver`.
     - For each root, solve the corresponding quadratic for the second variable.
     - Validate points against both conic implicit equations (filtering spurious roots from resultant degree elevation).
     - Map valid 2D $(u, v)$ points back to $\mathbb{R}^N$.
   - **Different Planes:**
     - Compute line $L = \text{intersect}(\text{Plane}_1, \text{Plane}_2)$.
     - Compute $pts_1 = \text{intersect}(L, \text{Conic}_1)$ and $pts_2 = \text{intersect}(L, \text{Conic}_2)$.
     - Find and return points common to both sets (within numerical tolerance).
3. If no points found $\rightarrow$ throw `NoIntersectionException`.

---

### Step 2.3 — Circle $\leftrightarrow$ Conic Intersections (`CircleConic.hpp`)

**File:** `include/GeometryLib/builders/intersections/CircleConic.hpp` *(new file)*  
**Targets:** CircleObj $\leftrightarrow$ Ellipse, Hyperbola, Parabola, Conic (and symmetric overloads).

#### Algorithm:
- Express `CircleObj` as general conic coefficients $(A=1, B=0, C=1, D=0, E=0, F=-r^2)$ in its plane coordinate system.
- Forward call to `ConicConic` solver or use specialized circle-conic algebraic reduction.

---

### Step 2.4 — Polygon / Triangle $\leftrightarrow$ Conic Intersections (`PolygonConic.hpp`)

**File:** `include/GeometryLib/builders/intersections/PolygonConic.hpp` *(new file)*  
**Targets:** PolygonObj, Triangle, TriangulatedPolygon $\leftrightarrow$ Ellipse, Hyperbola, Parabola, Conic.

#### Algorithm:
1. Decompose Polygon / Triangle into its boundary segments $\{S_1, S_2, \dots, S_k\}$.
2. For each segment $S_i$, compute `intersect(S_i, Conic)`.
3. Collect all intersection points into a flat list.
4. Deduplicate shared vertex points (using euclidean distance $< \varepsilon$).
5. Return collected points, or throw `NoIntersectionException` if empty.

---

### Step 2.5 — Update Umbrella Header (`Intersection.hpp`)

**File:** [Intersection.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/builders/Intersection.hpp)

Include:
```cpp
#include "intersections/ConicUtils.hpp"
#include "intersections/LinearConic.hpp"
#include "intersections/CircleConic.hpp"
#include "intersections/ConicConic.hpp"
#include "intersections/PolygonConic.hpp"
```

---

## Phase 3: Dynamic Intersection Extension

### Step 3.1 — Extend `DIntersectPoint<T, N>`

**File:** [DIntersectPoint.hpp](file:///home/deck/Documents/dev/CPP/GeometryLib/include/GeometryLib/dynamic/DIntersectPoint.hpp)

Add constructors and dependency management for dynamic conic objects:
- `DLinearObj<T, N>*` $\leftrightarrow$ `DEllipse<T, N>*`, `DHyperbola<T, N>*`, `DParabola<T, N>*`, `DConic2D<T, N>*`
- `DCircleObj<T, N>*` $\leftrightarrow$ `DEllipse<T, N>*`, `DHyperbola<T, N>*`, `DParabola<T, N>*`, `DConic2D<T, N>*`
- `DEllipse<T, N>*` $\leftrightarrow$ `DEllipse<T, N>*`, `DHyperbola<T, N>*`, etc.
- Multi-intersection index handling: `_index` selector (0 to 3) with safe fallback / sorting for trajectory continuity.

#### Update Method Pattern (5-Lines Compliant):
```cpp
void update() override {
    if (!checkDependenciesExist()) { this->exists_ = false; return; }
    try {
        std::vector<Vector<T, N>> pts = computeIntersection();
        selectPointByIndex(pts);
    } catch (...) {
        this->exists_ = false;
    }
}
```

---

## Phase 4: Testing & Verification

### Step 4.1 — Create Static Unit Test Suites

1. `tests/builders/intersections/LinearConicTests.cpp`
   - Line/Ray/Segment $\leftrightarrow$ Ellipse: 2 secant points, 1 tangent point, 0 points (exception), bounded segment clipping.
   - Line $\leftrightarrow$ Hyperbola: 2 points (both branches), 1 point (parallel to asymptote), 0 points.
   - Line $\leftrightarrow$ Parabola: 2 points, 1 point (parallel to axis or tangent), 0 points.
   - Cross-plane 3D tests (line piercing conic plane).
2. `tests/builders/intersections/CircleConicTests.cpp`
   - Circle $\leftrightarrow$ Ellipse with 0, 1, 2, 3, and 4 intersection points.
   - Circle $\leftrightarrow$ Hyperbola and Parabola across various configurations.
3. `tests/builders/intersections/ConicConicTests.cpp`
   - Ellipse $\leftrightarrow$ Ellipse: up to 4 intersection points, concentric (no intersection), identical (`AreSameObject`).
   - Hyperbola $\leftrightarrow$ Parabola, Parabola $\leftrightarrow$ Parabola.
   - General conic cases and Degenerate conics.
4. `tests/builders/intersections/PolygonConicTests.cpp`
   - Triangle / Regular Polygon $\leftrightarrow$ Ellipse crossing multiple edges and corner vertices.

---

### Step 4.2 — Create Dynamic Unit Test Suites

`tests/dynamic/DConicIntersectTests.cpp`:
- Verify `DIntersectPoint` updates dynamically as the conic center/radii or line endpoints move.
- Test `exists()` transition to `false` when objects pull apart (no intersection) and recover to `true` when moving back.
- Test dependency invalidation (`exists_ = false` propagation).

---

### Step 4.3 — Build & Regression Verification

1. Register all new test files in `CMakeLists.txt`.
2. Compile and run test suite:
   ```bash
   ./compile.sh
   ./build/GeometryLibTests --gtest_filter="*Conic*Intersect*"
   ./build/GeometryLibTests # Full regression test run
   ```

---

## Execution Sequence

```mermaid
gantt
    title Implementation Sequence
    dateFormat X
    axisFormat %s

    section Phase 1 - Math & Utilities
    PolynomialSolver.hpp           :p1, 0, 2
    ConicUtils.hpp                 :p2, 2, 4

    section Phase 2 - Static Intersections
    LinearConic.hpp                :s1, 4, 6
    CircleConic.hpp                :s2, 6, 7
    ConicConic.hpp                 :s3, 7, 10
    PolygonConic.hpp               :s4, 10, 11
    Intersection.hpp update        :s5, 11, 12

    section Phase 3 - Dynamic
    DIntersectPoint.hpp extension  :d1, 12, 14

    section Phase 4 - Testing & Verification
    Static test suites             :t1, 14, 17
    Dynamic test suite             :t2, 17, 19
    CMakeLists.txt & Full verify   :t3, 19, 20
```

---

## Adherence to Project Guidelines

- **5-Lines Principle:** Complex resultant matrix generation, polynomial root filtering, and cross-plane line intersections are broken down into small, dedicated private helper functions.
- **SOLID Design:** Clean separation of mathematical polynomial solvers (`solvers/`), coordinate projection utilities (`ConicUtils.hpp`), and geometric intersection dispatchers.
- **Performance:** Local 2D reduction minimizes dimensional complexity; analytical / companion matrix solvers avoid heavy iterative approximations where unnecessary.
