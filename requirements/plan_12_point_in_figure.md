# Implementation Plan: Point-in-Figure Containment Test (Even-Odd / PNPOLY / Ray-Intersection)

**Target Requirement:** [requirements/12_point_in_figure.md](requirements/12_point_in_figure.md)  
**Status:** Approved for Implementation  
**Estimated Complexity:** Medium-High  
**Language / Standard:** C++20  

---

## 1. Executive Summary & Objectives

This implementation plan outlines the architectural design, mathematical foundations, class hierarchy extensions, step-by-step tasks, edge-case handling, and validation test suites required to implement point containment tests (`isInsideFigure` and `containsFigure`) across all closed 2-manifold figures (polygons and conic sections) in `GeometryLib`.

The deliverables encompass:

1. **Internal Projection & Intersection Utilities (`include/GeometryLib/detail/PlaneProjection.hpp`):**
   - Higher-dimensional ($N > 2$) out-of-plane residual checking and orthogonal plane projection to local 2D coordinates $(u, v)$.
   - W. Randolph Franklin's **PNPOLY** (even-odd crossing rule) 2D algorithm for arbitrary polygons.
   - Quadratic horizontal ray intersection solver for general implicit conics $Q(u, v) = 0$.

2. **Polymorphic Polygon Containment Interface (`PolygonObj<T, N>`):**
   - Declare pure virtual methods `isInsideFigure(...)` and `containsFigure(...)` on abstract base `PolygonObj<T, N>`.
   - Concrete implementations tailored to specific geometries:
     - `Triangle<T, N>`: Barycentric coordinate verification ($\lambda_i > \epsilon$ vs. $\lambda_i \ge 0$).
     - `RegularPolygon<T, N>`: Plane projection using constructor-stored orthonormal basis $(\mathbf{e}_1, \mathbf{e}_2)$ followed by 2D PNPOLY.
     - `TriangulatedPolygon<T, N>`: Triangle-by-triangle barycentric testing with distinction between internal triangulation diagonals (interior) and outer polygon edges (boundary).
     - `FreePolygon<T, N>`: Native 2D PNPOLY for $N = 2$; explicit, non-throwing return of `false` for $N > 2$ (unsupported without explicit triangulation).

3. **Conic Section Containment Integration:**
   - Unification and reuse of existing `isInside()` / `contains()` methods on `Circle<T, N>`, `CircleObj<T, N>`, `Ellipse<T, N>`, `Hyperbola<T, N>`, and `Parabola<T, N>`.
   - General `Conic<T, N>` containment solver via horizontal ray-conic intersection root counting.

4. **Public Free-Function Builder Interface (`include/GeometryLib/builders/PointInFigure.hpp`):**
   - Free functions `isInsideFigure(figure, P, epsilon)` and `containsFigure(figure, P, epsilon)` providing unified, non-intrusive geometric queries with compile-time or virtual dispatch.

5. **Dynamic Indicator Object (`DPointInFigure<T, N>`):**
   - Reactive `DynamicObj` that observes a dynamic query point and a dynamic closed figure, updating cached boolean values `isInside()` and `contains()` in topological order via `DependencyGraph`.

---

## 2. Mathematical & Algorithmic Architecture

```
                                  +---------------------------------------+
                                  |            GeometryLib API            |
                                  +-------------------+-------------------+
                                                      |
                    +---------------------------------+---------------------------------+
                    |                                                                   |
+-------------------+-------------------+                       +-----------------------+-----------------------+
|     Public Free Functions & Builders   |                       |               Dynamic System                  |
|     builders/PointInFigure.hpp        |                       |   2-M/dynamic/DPointInFigure.hpp              |
+-------------------+-------------------+                       +-----------------------+-----------------------+
                    |                                                                   |
      +-------------+-------------+                                                     |
      |                           |                                                     |
      v                           v                                                     v
+------------+              +------------+                                      +---------------+
| Polygons   |              | Conics     |                                      | DPointInFigure|
| PolygonObj |              | Ellipse,   |                                      | (DynamicObj)  |
| Virtual    |              | CircleObj, |                                      | boolean cache |
| Dispatch   |              | Conic, ... |                                      +---------------+
+-----+------+              +-----+------+
      |                           |
      +-------------+-------------+
                    |
                    v
    +-------------------------------+
    | detail/PlaneProjection.hpp    |
    | - projectToPlane (N > 2)      |
    | - pnpolyCrossingTest (2D)     |
    | - conicRayEvenOdd             |
    +-------------------------------+
```

### 2.1 Higher-Dimensional Reduction ($N > 2$)

Planar figures in $\mathbb{R}^N$ ($N \ge 2$) define an affine supporting plane $\Pi = \mathbf{O} + \operatorname{span}\{\mathbf{e}_1, \mathbf{e}_2\}$ where $\mathbf{e}_1, \mathbf{e}_2 \in \mathbb{R}^N$ are orthonormal basis vectors and $\mathbf{O} \in \mathbb{R}^N$ is the origin.

For a query point $P \in \mathbb{R}^N$:
1. Compute the displacement vector: $\mathbf{d} = P - \mathbf{O}$.
2. Project onto plane basis:
   $$u = \mathbf{d} \cdot \mathbf{e}_1, \quad v = \mathbf{d} \cdot \mathbf{e}_2$$
3. Compute out-of-plane residual:
   $$\delta = \|\mathbf{d}\|^2 - u^2 - v^2$$
4. **Plane Tolerance Check:**
   - If $\delta \ge \epsilon^2$, $P$ does not lie on the figure's supporting plane $\Pi$. The containment test immediately evaluates to `false` without throwing an exception.
   - For native 2D types ($N = 2$), this step is skipped entirely at compile-time via `if constexpr (N == 2)`, setting $u = P_0 - O_0$, $v = P_1 - O_1$.

---

### 2.2 PNPOLY Crossing-Number Algorithm

For a 2D projected query point $\hat{P} = (u_0, v_0)$ and a planar polygon having ordered vertices $(u_0, v_0), \dots, (u_{m-1}, v_{m-1})$:

A horizontal ray is cast from $(u_0, v_0)$ toward $+u$ ($\{(u, v_0) \mid u \ge u_0\}$). For each edge connecting vertex $i$ to vertex $j = (i + 1) \bmod m$:

$$\operatorname{crosses} \iff \bigl[(v_i > v_0) \ne (v_j > v_0)\bigr] \;\land\; \left[u_0 < u_i + \frac{(v_0 - v_i)(u_j - u_i)}{v_j - v_i}\right]$$

- **Strict Interior:** Point $\hat{P}$ is strictly inside if and only if the total crossing count is odd.
- **Ray Passing Through a Vertex:** Handled naturally by the strict inequality $(v_i > v_0) \ne (v_j > v_0)$. When a vertex lies on the ray ($v_i = v_0$), exactly one of the two incident edges satisfies the strict inequality, preventing double-counting.
- **Boundary Handling:** If $\min_k \operatorname{dist}(\hat{P}, \text{edge}_k) < \epsilon$:
  - `isInsideFigure` returns `false` (strict interior).
  - `containsFigure` returns `true` (inclusive closure).

---

### 2.3 Concrete Polygon Containment Logic

```
                    +-----------------------------+
                    |      PolygonObj<T, N>       |
                    | (virtual isInsideFigure = 0)|
                    | (virtual containsFigure = 0)|
                    +--------------+--------------+
                                   |
         +-----------------+-------+---------+-----------------+
         |                 |                 |                 |
         v                 v                 v                 v
+-----------------+ +----------------+ +----------------+ +------------------+
| Triangle<T, N>  | |RegularPolygon  | |Triangulated    | | FreePolygon<T,N> |
| Barycentric     | |Plane Basis +   | |Triangle-by-    | | N=2: PNPOLY      |
| coords test     | |PNPOLY test     | |triangle test   | | N>2: false       |
+-----------------+ +----------------+ +----------------+ +------------------+
```

1. **`Triangle<T, N>`:**
   - Computes barycentric coordinates $(\lambda_0, \lambda_1, \lambda_2)$ via existing `getBarycentricCoordinates(P)`.
   - `isInsideFigure`: returns `true` if $\lambda_0 > \epsilon$, $\lambda_1 > \epsilon$, and $\lambda_2 > \epsilon$. Catches `PointNotOnThePlaneException` or `DegenerateGeometryException` and returns `false`.
   - `containsFigure`: returns `true` if $\lambda_i \ge -\epsilon$ for all $i$ and $|\sum \lambda_i - 1| \le \epsilon$.

2. **`RegularPolygon<T, N>`:**
   - Always possesses valid orthonormal vectors $\mathbf{e}_1, \mathbf{e}_2$ stored at construction.
   - Projects $P$ to local $(u, v)$ coordinates via `projectToPlane`. If not coplanar, returns `false`.
   - Executes `pnpolyCrossingTest` on projected vertices.
   - `containsFigure`: evaluates PNPOLY or `isOnPerimeter(P, epsilon)`.

3. **`TriangulatedPolygon<T, N>`:**
   - Evaluates containment against each constituent triangle $\Delta_k = (V_{i_0^k}, V_{i_1^k}, V_{i_2^k})$.
   - `isInsideFigure`: returns `true` if $P$ is strictly inside **at least one** $\Delta_k$.
   - **Internal Diagonals vs. Outer Edges:** Points on shared internal triangulation edges are in the interior of the polygon. For `containsFigure`, outer boundary points are verified strictly against edges $(V_a, V_b)$ where $|a - b| = 1 \pmod m$.

4. **`FreePolygon<T, N>`:**
   - $N = 2$: Directly executes `pnpolyCrossingTest` on coordinates without projection.
   - $N > 2$: Vertices are not guaranteed coplanar; returns `false` unconditionally without throwing.

---

### 2.4 Conic Containment & Ray-Conic Quadratic Solver

1. **`CircleObj<T, N>` & `Ellipse<T, N>`:**
   - Direct reuse of existing elliptic algebraic inequality: $\frac{u^2}{a^2} + \frac{v^2}{b^2} < 1$.
2. **`Hyperbola<T, N>`:**
   - Reuse existing branch separation metric: $|d_1 - d_2| > 2a$.
3. **`Parabola<T, N>`:**
   - Reuse existing focus-directrix distance comparison: $\|P - F\| < \operatorname{dist}(P, \ell)$.
4. **General `Conic<T, N>` (Even-Odd Ray Test):**
   - For implicit equation $A u^2 + B u v + C v^2 + D u + E v + F = 0$:
   - Set $v = v_0$ (horizontal ray from $(u_0, v_0)$ along $+u$):
     $$A u^2 + (B v_0 + D) u + (C v_0^2 + E v_0 + F) = 0 \implies \alpha u^2 + \beta u + \gamma = 0$$
   - Solve quadratic roots $u^*$. Count roots with $u^* > u_0 + \epsilon$.
   - Odd count $\implies$ inside.

---

## 3. Implementation Tasks & Deliverables

### Task 1: Internal Math & Plane Utilities
- **File to Create:**
  - `include/GeometryLib/detail/PlaneProjection.hpp`
- **Functions to Implement:**
  - `template <typename T, std::size_t N> std::pair<T, T> projectToPlane(const Vector<T, N>& P, const Vector<T, N>& origin, const Vector<T, N>& e1, const Vector<T, N>& e2, T epsilon, bool& onPlane)`
  - `template <typename T> bool pnpolyCrossingTest(const std::vector<std::pair<T, T>>& uv2d, T u0, T v0)`
  - `template <typename T> bool conicRayEvenOdd(T A, T B, T C, T D, T E, T F, T u0, T v0, T epsilon)`

### Task 2: Public Free-Function Builder
- **File to Create:**
  - `include/GeometryLib/builders/PointInFigure.hpp`
- **Functions to Implement:**
  - `template <typename T, std::size_t N> bool isInsideFigure(const PolygonObj<T, N>& poly, const Vector<T, N>& P, T epsilon = T{1e-9})`
  - `template <typename T, std::size_t N> bool containsFigure(const PolygonObj<T, N>& poly, const Vector<T, N>& P, T epsilon = T{1e-9})`
  - Overloads for `Ellipse<T, N>`, `CircleObj<T, N>`, `Hyperbola<T, N>`, `Parabola<T, N>`, `Conic<T, N>`.

### Task 3: Pure Virtual Declarations & Subclass Implementations
- **Files to Modify:**
  - `include/GeometryLib/2-M/PolygonObj.hpp`: Add pure virtual methods `isInsideFigure` and `containsFigure`.
  - `include/GeometryLib/2-M/Triangle.hpp`: Override via barycentric coordinates.
  - `include/GeometryLib/2-M/plane/RegularPolygon.hpp`: Override via plane projection + PNPOLY.
  - `include/GeometryLib/2-M/TriangulatedPolygon.hpp`: Override via triangle decomposition and outer-edge filtering.
  - `include/GeometryLib/2-M/FreePolygon.hpp`: Override via 2D PNPOLY ($N=2$) and fallback `false` ($N>2$).

### Task 4: Dynamic Object `DPointInFigure<T, N>`
- **File to Create:**
  - `include/GeometryLib/2-M/dynamic/DPointInFigure.hpp`
- **Class Design:**
  - Subclasses `DynamicObj`.
  - Constructors taking `Point<T, N>*` query point and dynamic figure (`PolygonObj`, `Ellipse`, `CircleObj`, etc.).
  - Methods: `bool isInside() const`, `bool contains() const`, `void update() override`.
  - Dependency registration via `DependencyGraph::instance().addDependency()`.
  - Handles dependency existence invalidation (`exists_ == false` $\implies$ `isInside() == false`).

### Task 5: Unit Test Suites & CMake Integration
- **Files to Create:**
  - `tests/2-M/PointInFigurePolygonTests.cpp`
  - `tests/2-M/PointInFigureConicTests.cpp`
  - `tests/dynamic/DPointInFigureTests.cpp`
- **File to Modify:**
  - `CMakeLists.txt`: Register the new test files in `GeometryLibTests`.

---

## 4. Test Matrix & Validation Strategy

| Test Suite | Test Cases | Validation Criteria |
| :--- | :--- | :--- |
| **`PointInFigurePolygonTests`** | - `Triangle<double, 2>`: centroid (inside), edge midpoint (boundary), outside.<br>- `Triangle<double, 3>`: coplanar interior vs. elevated off-plane point ($\delta > \epsilon^2$).<br>- `RegularPolygon<double, 2>`: center, edge, outside.<br>- `RegularPolygon<double, 3>`: in-plane vs. off-plane points.<br>- `TriangulatedPolygon<double, 2>`: point on shared internal diagonal returns `isInside == true`.<br>- `FreePolygon<double, 2>`: non-convex L-shape notch (outside), interior (inside).<br>- `FreePolygon<double, 3>`: returns `false` unconditionally. | Strict interior returns `false` on boundaries. `containsFigure` returns `true` on outer boundaries and internal diagonals. Non-coplanar points return `false`. |
| **`PointInFigureConicTests`** | - `CircleObj<double, 2>` / `Circle<double, 3>`: center, boundary, exterior, off-plane.<br>- `Ellipse<double, 2>`: $(0, 0)$, boundary, outside.<br>- `Hyperbola<double, 2>`: region between branches (inside) vs. outside.<br>- `Parabola<double, 2>`: interior region between focus and directrix.<br>- `Conic<double, 2>`: ray-intersection matches analytical circular/elliptical checks. | Correct region classifications and parity results matching analytical inequalities. |
| **`DPointInFigureTests`** | - Reactive update: Moving query point across boundary changes `isInside()` from `true` to `false`.<br>- Figure vertex deformation: Moving polygon vertex moves boundary, updating containment.<br>- Dependency invalidation: Setting `figure->setExists(false)` sets `isInside() == false`. | Reactive graph updates correctly without missed updates or infinite loops. |

---

## 5. Execution Order & Milestones

```mermaid
flowchart TD
    M1["Milestone 1: Projection & PNPOLY Math<br>(PlaneProjection.hpp)"] --> M2["Milestone 2: Virtual Interface in PolygonObj<br>& Concrete Subclass Implementations"]
    M2 --> M3["Milestone 3: Free-Function Builders<br>(PointInFigure.hpp)"]
    M3 --> M4["Milestone 4: Dynamic Indicator Object<br>(DPointInFigure.hpp)"]
    M4 --> M5["Milestone 5: Comprehensive Unit Tests<br>& CMakeLists.txt Registration"]
    M5 --> M6["Milestone 6: Verification & Test Execution"]
```

1. **Step 1:** Implement `include/GeometryLib/detail/PlaneProjection.hpp` with projection and crossing algorithms.
2. **Step 2:** Declare pure virtual methods in `PolygonObj.hpp` and implement them in `Triangle.hpp`, `RegularPolygon.hpp`, `TriangulatedPolygon.hpp`, and `FreePolygon.hpp`.
3. **Step 3:** Implement public free functions in `include/GeometryLib/builders/PointInFigure.hpp`.
4. **Step 4:** Implement `include/GeometryLib/2-M/dynamic/DPointInFigure.hpp`.
5. **Step 5:** Create test suites (`PointInFigurePolygonTests.cpp`, `PointInFigureConicTests.cpp`, `DPointInFigureTests.cpp`) and link in `CMakeLists.txt`.
6. **Step 6:** Run the complete test suite to ensure zero regressions and 100% pass rate.
