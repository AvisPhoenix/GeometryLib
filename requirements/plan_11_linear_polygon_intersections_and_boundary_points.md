# Implementation Plan: Linear-Polygon Intersections and Boundary Dynamic Points

**Target Requirement:** [requirements/11_linear_polygon_intersections_and_boundary_points.md](requirements/11_linear_polygon_intersections_and_boundary_points.md)  
**Status:** Approved for Implementation  
**Estimated Complexity:** High  
**Language / Standard:** C++20  

---

## 1. Executive Summary & Objectives

This implementation plan outlines the architectural design, algorithmic details, class hierarchies, step-by-step tasks, error handling strategies, and test suites required to deliver:

1. **Static Linear ↔ Polygon & Triangle Intersections**:
   - Comprehensive intersection algorithms for all combinations of `Line<T, N>`, `Ray<T, N>`, `Segment<T, N>`, `LinearObj<T, N>` with `PolygonObj<T, N>`, `Triangle<T, N>`, and derived polygonal types in $\mathbb{R}^N$ ($N \ge 2$).
   - Both coplanar boundary edge intersections and 3D/higher-dimensional plane-piercing boundary checks.
   - Integration into `include/GeometryLib/builders/Intersection.hpp`.

2. **Static Closest Boundary Point & Parametric Projection Builders**:
   - `closestPointOnBoundary(...)` and `projectToBoundary(...)` algorithms for linear objects (`Line`, `Ray`, `Segment`), circles/arcs (`CircleObj`, `Arc`), polygons/triangles (`PolygonObj`, `Triangle`), and conics (`Ellipse`, `Hyperbola`, `Parabola`, `Conic`).
   - Standardized `BoundaryProjectionResult<T, N>` struct returning coordinates, normalized perimeter/local parameters, segment indices, and Euclidean distance.

3. **Dynamic Boundary Point Hierarchy**:
   - Abstract base class `DBoundaryPoint<T, N>` (inheriting `Point<T, N>`) with lifecycle management, dependency graph tracking, and dual tracking modes:
     - `BoundaryTrackingMode::PositionGuided`: recomputes closest boundary point from a static coordinate or dynamic guide point `Point<T, N>*`.
     - `BoundaryTrackingMode::ParametricAnchor`: preserves intrinsic boundary parameter ($a \in [0, 1)$ or $\theta \in [0, 2\pi)$) across transformations and deformations.
   - Concrete implementations:
     - `DPolygonBoundaryPoint<T, N>`: anchored to `DPolygonObj<T, N>` / `DTriangle<T, N>`.
     - `DCurveBoundaryPoint<T, N>`: anchored to `DCircleObj<T, N>`, `DCircle<T, N>`, `DEllipse<T, N>`, `DHyperbola<T, N>`, `DParabola<T, N>`, `DConic2D<T, N>`.
     - `DLinearBoundaryPoint<T, N>`: anchored to `DLinearObj<T, N>`, `DLine<T, N>`, `DRay<T, N>`, `DSegment<T, N>`.

4. **Dynamic Intersection Point Extensions**:
   - Add template constructor overloads to `DIntersectPoint<T, N>` to seamlessly support intersections between dynamic linear objects (`DLinearObj`) and dynamic polygons (`DPolygonObj` / `DTriangle`).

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
|          Static Builders & Solvers     |                       |               Dynamic System                  |
+-------------------+-------------------+                       +-----------------------+-----------------------+
                    |                                                                   |
     +--------------+--------------+                                     +--------------+--------------+
     |                             |                                     |                             |
     v                             v                                     v                             v
+-----------------------+  +------------------------+             +-----------------------+  +------------------------+
| Linear-Polygon        |  | Boundary Projection    |             | DBoundaryPoint<T, N>  |  | DIntersectPoint<T, N>  |
| Intersections         |  | & Closest Point        |             | (Abstract Base)       |  | (Polygonal Overloads)  |
| LinearPolygon.hpp     |  | BoundaryPointBuilder   |             +-----------+-----------+  +------------------------+
| LinearTriangle.hpp    |  | Point.hpp              |                         |
+-----------------------+  +------------------------+            +------------+------------+
                                                                 |            |            |
                                                                 v            v            v
                                                            +---------+  +---------+  +---------+
                                                            | DPolygon|  | DCurve  |  | DLinear |
                                                            | Boundary|  | Boundary|  | Boundary|
                                                            | Point   |  | Point   |  | Point   |
                                                            +---------+  +---------+  +---------+
```

### 2.1 Static Linear-Polygon Intersections (`LinearPolygon.hpp`)

#### 2.1.1 Coplanar Case ($L$ and $\mathcal{P}$ share an affine plane)
1. Let polygon $\mathcal{P}$ have $m$ vertices $V_0, \dots, V_{m-1}$ ($m \ge 3$).
2. For each edge index $i \in \{0, \dots, m-1\}$, extract segment $S_i = \operatorname{Segment}(V_i, V_{(i+1) \bmod m})$.
3. Compute linear-segment intersection $P_i = \operatorname{intersect}(L, S_i)$ using `LinearLinear.hpp`. If $S_i$ and $L$ intersect, collect $P_i$ along with its 1D parameter $t_i$ along $L$.
4. **Deduplication:** When $L$ passes through a vertex $V_i$, it intersects both $S_{i-1}$ and $S_i$. Deduplicate points with Euclidean distance $\|P_a - P_b\| < \epsilon$ ($\epsilon = 10^{-8}$).
5. **Collinear Overlap:** When $L$ is collinear with edge $S_i$:
   - For `Segment`: compute 1D interval overlap $[t_{\min}, t_{\max}]$ and collect bounded endpoints.
   - For `Ray` / `Line`: clip edge $S_i$ within the valid parameter domain and return the distinct endpoints.
6. Order intersection points along $L$'s direction by parameter $t$.
7. If no intersection points exist, throw `NoIntersectionException`.

#### 2.1.2 Non-Coplanar / 3D Embedded Case
1. Compute the supporting plane $\Pi_{\mathcal{P}}$ of the polygon using origin $V_0$ and basis vectors $V_1 - V_0$, $V_2 - V_0$ (or SVD / cross product).
2. Compute piercing point $Q = \operatorname{intersect}(\Pi_{\mathcal{P}}, L)$ via `PlaneLine.hpp`.
3. Test if $Q$ lies on the polygon perimeter:
   - Compute minimal distance $\min_i \operatorname{dist}(Q, S_i)$.
   - If $\min_i \operatorname{dist}(Q, S_i) < \epsilon$ and $Q$ is within $L$'s valid parameter range, return $\{Q\}$.
   - Otherwise, throw `NoIntersectionException`.

---

### 2.2 Boundary Projection & Closest Point Algorithms (`BoundaryPointBuilder.hpp`)

#### 2.2.1 Data Structure
```cpp
template <typename T, std::size_t N>
struct BoundaryProjectionResult {
    Vector<T, N> point;        // Coordinates of closest point on boundary
    T parameter;               // Intrinsic normalized perimeter parameter a in [0, 1) or angle theta
    std::size_t segmentIndex;  // Edge index k (for polygonal objects)
    T distance;                // Euclidean distance ||query - point||
};
```

#### 2.2.2 Polygonal Projection (`PolygonObj<T, N>`, `Triangle<T, N>`)
1. For each edge $S_i = \overline{V_i V_{i+1}}$ ($i = 0, \dots, m-1$):
   - Project query $P$ onto segment $S_i$:
     $$t_i = \operatorname{clamp}\left( \frac{(P - V_i) \cdot (V_{i+1} - V_i)}{\|V_{i+1} - V_i\|^2}, 0, 1 \right)$$
     $$Q_i = V_i + t_i (V_{i+1} - V_i)$$
     $$d_i = \|P - Q_i\|$$
2. Find $k = \arg\min_i d_i$, setting $P^* = Q_k$.
3. Compute normalized perimeter parameter $a \in [0, 1)$:
   - Compute cumulative edge lengths: $L_i = \|V_{i+1} - V_i\|$, Total Perimeter $L_{\text{total}} = \sum_{i=0}^{m-1} L_i$.
   - Cumulative length to $P^*$: $s = \sum_{j=0}^{k-1} L_j + t_k L_k$.
   - $a = \frac{s}{L_{\text{total}}}$ (or segment-index proportional parameter $\frac{k + t_k}{m}$, consistent with `PolygonObj::getPoint(a)`).
4. Return `BoundaryProjectionResult<T, N>{P*, a, k, d_k}`.

#### 2.2.3 Linear Objects (`Segment`, `Ray`, `Line`)
- **Segment:** $t = \operatorname{clamp}\left( \frac{(P - P_0) \cdot D}{\|D\|^2}, 0, 1 \right)$, $P^* = P_0 + t D$, parameter $= t$.
- **Ray:** $t = \max\left(0, \frac{(P - P_0) \cdot D}{\|D\|^2}\right)$, $P^* = P_0 + t D$, parameter $= t$.
- **Line:** $t = \frac{(P - P_0) \cdot D}{\|D\|^2}$, $P^* = P_0 + t D$, parameter $= t$.

#### 2.2.4 Circles and Curves (`CircleObj`, `Arc`, Conics)
- **Circle:** Project $P$ onto circle plane $P_{\Pi}$, compute angle $\theta = \operatorname{atan2}(P_{\Pi} \cdot e_2, P_{\Pi} \cdot e_1)$, $P^* = C + R (\cos\theta\, e_1 + \sin\theta\, e_2)$, parameter $= \theta \pmod{2\pi} / (2\pi)$.
- **Conic (Ellipse, Hyperbola, Parabola):** Orthogonal projection onto 2D conic curve via algebraic closest point solver.

---

### 2.3 Dynamic Boundary Point Model

```
                    +--------------------+
                    |     DynamicObj     |
                    +---------+----------+
                              |
                    +---------+----------+
                    |    Point<T, N>     |
                    +---------+----------+
                              |
                    +---------+----------+
                    | DBoundaryPoint<T,N>|  (Abstract base with BoundaryTrackingMode)
                    +----+----+----+-----+
                         |    |    |
     +-------------------+    |    +-------------------+
     |                        |                        |
     v                        v                        v
+----+-------------------+ +--+-------------------+ +--+-------------------+
|DPolygonBoundaryPoint   | |DCurveBoundaryPoint   | |DLinearBoundaryPoint  |
|* DynamicObj* dynPoly   | |* DynamicObj* dynCurve| |* DynamicObj* dynLine |
|* PolygonObj<T, N>* ref | |* Circle/Conic ref    | |* LinearObj<T, N>* ref|
|* Point<T, N>* guidePt  | |* Point<T, N>* guidePt| |* Point<T, N>* guidePt|
|* T perimeterParam_     | |* T curveParam_       | |* T linearParam_      |
|* BoundaryTrackingMode  | |* BoundaryTrackingMode| |* BoundaryTrackingMode|
+------------------------+ +----------------------+ +----------------------+
```

#### Dual Tracking Mode Behavior
| Feature | `PositionGuided` Mode | `ParametricAnchor` Mode |
| :--- | :--- | :--- |
| **Trigger on Parent Change** | Projects `guidePos_` (or `*dynamicGuidePoint_`) to parent's new boundary. | Calls `parent->getPoint(param_)` directly, preserving boundary fraction. |
| **Trigger on Guide Point Move** | Updates boundary point to new projection and updates `param_`. | Re-anchors: computes new `param_` from guide position. |
| **Explicit `setGuidePosition(p)`** | Sets `guidePos_ = p`, projects to boundary, updates `param_`. | Recomputes `param_` and moves point to new projection. |
| **Explicit `setBoundaryParameter(a)`**| Sets `param_ = a`, updates position to `parent->getPoint(a)`. | Sets `param_ = a`, updates position to `parent->getPoint(a)`. |
| **Dependency Propagation** | Dependent on parent and `dynamicGuidePoint_` (if dynamic). Sets `exists_ = false` if either is invalid. | Dependent on parent (and dynamic guide if active). Sets `exists_ = false` if parent is invalid. |

---

## 3. Implementation Tasks & Deliverables

### Task 1: Static Linear-Polygon & Linear-Triangle Intersections
- **Files to Create:**
  - `include/GeometryLib/builders/intersections/LinearPolygon.hpp`
  - `include/GeometryLib/builders/intersections/LinearTriangle.hpp`
- **Files to Modify:**
  - `include/GeometryLib/builders/Intersection.hpp` (include `LinearPolygon.hpp` and `LinearTriangle.hpp`)
- **Key Functions:**
  - `intersect(const LinearObj<T, N>& L, const PolygonObj<T, N>& poly, T epsilon)`
  - `intersect(const Line<T, N>&, const PolygonObj<T, N>&, T epsilon)`
  - `intersect(const Ray<T, N>&, const PolygonObj<T, N>&, T epsilon)`
  - `intersect(const Segment<T, N>&, const PolygonObj<T, N>&, T epsilon)`
  - `intersect(const LinearObj<T, N>& L, const Triangle<T, N>& tri, T epsilon)`
  - Commutative overloads (`intersect(poly, L)`, `intersect(tri, L)`).

### Task 2: Static Boundary Projections & Closest Point Solvers
- **Files to Create:**
  - `include/GeometryLib/builders/BoundaryPointBuilder.hpp`
- **Files to Modify:**
  - `include/GeometryLib/builders/Point.hpp` (forwarding overloads and declarations)
- **Key Functions:**
  - `closestPointOnBoundary(const LinearObj<T, N>&, const Vector<T, N>&)`
  - `closestPointOnBoundary(const CircleObj<T, N>&, const Vector<T, N>&, T epsilon)`
  - `closestPointOnBoundary(const PolygonObj<T, N>&, const Vector<T, N>&)`
  - `closestPointOnBoundary(const Triangle<T, N>&, const Vector<T, N>&)`
  - `projectToBoundary(const PolygonObj<T, N>&, const Vector<T, N>&)`
  - `projectToBoundary(const LinearObj<T, N>&, const Vector<T, N>&)`
  - `projectToBoundary(const CircleObj<T, N>&, const Vector<T, N>&)`

### Task 3: Base Dynamic Boundary Point (`DBoundaryPoint`)
- **Files to Create:**
  - `include/GeometryLib/dynamic/DBoundaryPoint.hpp`
- **Design Details:**
  - `enum class BoundaryTrackingMode { PositionGuided, ParametricAnchor };`
  - Pure virtual functions: `getTrackingMode()`, `setTrackingMode()`, `setGuidePosition()`, `setBoundaryParameter()`, `getBoundaryParameter()`.
  - Base lifecycle support and dependency integration.

### Task 4: Concrete Dynamic Boundary Points
- **Files to Create:**
  - `include/GeometryLib/dynamic/DPolygonBoundaryPoint.hpp`
  - `include/GeometryLib/dynamic/DCurveBoundaryPoint.hpp`
  - `include/GeometryLib/dynamic/DLinearBoundaryPoint.hpp`
- **Design Details:**
  - Multiple constructors for each class:
    1. `(DynamicObj* parent, const GeomType* geomRef, Point<T, N>* dynamicGuidePoint)`
    2. `(DynamicObj* parent, const GeomType* geomRef, const Vector<T, N>& initialGuidePos, BoundaryTrackingMode mode)`
    3. `(DynamicObj* parent, const GeomType* geomRef, T intrinsicParameter)`
  - Registration with `DependencyGraph::instance().addDependency()`.
  - Robust `update()` methods that handle parent existence, guide existence, and numerical edge cases.

### Task 5: Dynamic Intersection Point Extension for Polygons
- **Files to Modify:**
  - `include/GeometryLib/dynamic/DIntersectPoint.hpp`
- **Design Details:**
  - Add template constructors for `(DLinearObj<T, N>* l, DPolygonObj<T, N>* p, int index = 0)` and `(DPolygonObj<T, N>* p, DLinearObj<T, N>* l, int index = 0)`.
  - Support `DTriangle<T, N>` seamlessly via base type compatibility or explicit overloads.

### Task 6: Unit Test Suites & CMake Integration
- **Files to Create:**
  - `tests/builders/intersections/LinearPolygonTests.cpp`
  - `tests/builders/BoundaryPointTests.cpp`
  - `tests/dynamic/DBoundaryPointTests.cpp`
- **Files to Modify:**
  - `CMakeLists.txt` (register new test source files in `GeometryLibTests`).

---

## 4. Test Matrix & Validation Strategy

| Test Suite | Test Cases | Target Invariants |
| :--- | :--- | :--- |
| **`LinearPolygonTests`** | - Line intersecting 2D Convex Polygon (2 points)<br>- Segment piercing Polygon boundary (1 or 2 points)<br>- Ray originating inside Polygon (1 point)<br>- Line passing through Polygon Vertex (deduplication check)<br>- Line collinear with edge (interval / bounded endpoints)<br>- Line parallel / disjoint (throws `NoIntersectionException`)<br>- 3D Line piercing Triangle plane at boundary vs outside<br>- Triangle barycentric edge-crossing intersections | Returned coordinates match analytic solutions within $10^{-8}$. Correct deduplication when crossing vertices. |
| **`BoundaryPointTests`** | - Point projection on Line, Ray, Segment endpoints and interior<br>- Point projection on Circle and Arc perimeter<br>- Point projection on Triangle and general Polygon edges<br>- Guide point in polygon interior vs exterior vs vertex<br>- Equidistant tie-breaking stability | $\operatorname{dist}(P^*, \text{Boundary}) == 0$. Projection minimizes $\|P - P^*\|$. |
| **`DBoundaryPointTests`** | - `PositionGuided` mode with dynamic guide point: moving guide point moves boundary point<br>- `PositionGuided` mode: moving polygon vertices updates boundary point closest to fixed guide<br>- `ParametricAnchor` mode: moving polygon translates/scales boundary point while preserving $a$<br>- Dynamic Linear Boundary Point on `DSegment`<br>- Dynamic Curve Boundary Point on `DCircle`<br>- Dependency invalidation: setting `guide->setExists(false)` or `polygon->setExists(false)` propagates `exists() == false` | Full reactive graph update order verified. Topological propagation triggers exactly once without infinite loops. |
| **`DIntersectPolygonTests`**| - `DIntersectPoint` with `DLine` and `DPolygonObj`<br>- Dynamic updates when polygon vertices move | Dynamic intersection tracks edge motion smoothly. |

---

## 5. Execution Order & Milestones

```mermaid
flowchart TD
    M1["Milestone 1: Static Intersections<br>(LinearPolygon.hpp, LinearTriangle.hpp)"] --> M2["Milestone 2: Static Boundary Projections<br>(BoundaryPointBuilder.hpp, Point.hpp)"]
    M2 --> M3["Milestone 3: Dynamic Base Class<br>(DBoundaryPoint.hpp)"]
    M3 --> M4["Milestone 4: Concrete Dynamic Classes<br>(DPolygonBoundaryPoint, DCurveBoundaryPoint, DLinearBoundaryPoint)"]
    M4 --> M5["Milestone 5: Dynamic Intersections<br>(DIntersectPoint.hpp extension)"]
    M5 --> M6["Milestone 6: Test Suite Implementation<br>& CMakeLists Integration"]
    M6 --> M7["Milestone 7: Verification & Build Validation"]
```

1. **Step 1:** Implement static intersection headers `LinearPolygon.hpp` and `LinearTriangle.hpp`, update `Intersection.hpp`.
2. **Step 2:** Implement `BoundaryPointBuilder.hpp` and wire `closestPointOnBoundary` / `projectToBoundary` into `Point.hpp`.
3. **Step 3:** Implement base dynamic class `DBoundaryPoint.hpp`.
4. **Step 4:** Implement concrete dynamic classes `DPolygonBoundaryPoint.hpp`, `DCurveBoundaryPoint.hpp`, `DLinearBoundaryPoint.hpp`.
5. **Step 5:** Extend `DIntersectPoint.hpp` with polymorphic polygon-linear constructors.
6. **Step 6:** Add test suites (`LinearPolygonTests.cpp`, `BoundaryPointTests.cpp`, `DBoundaryPointTests.cpp`) and update `CMakeLists.txt`.
7. **Step 7:** Run full test suite to ensure all unit tests pass with zero warnings/regressions.
