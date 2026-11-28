# Requirement 11: Linear-Polygon Intersections and Boundary (On-Border) Dynamic Points

This document details the requirements, mathematical formulations, software architecture, API design, validation rules, and testing strategies for two major functional extensions in `GeometryLib`:
1. **Linear Object ↔ Polygon / Triangle Intersections** (static and dynamic).
2. **Boundary Points / Points on Object Borders** (static projection builders and dynamic reactive point objects with position-guided or intrinsic parameter tracking).

---

## 1. Mathematical Background

### 1.1 Linear Object ↔ Polygon & Triangle Intersections

A polygon $\mathcal{P}$ (including general `PolygonObj`, `Triangle`, `FreePolygon`, `RegularPolygon2D`, and `TriangulatedPolygon`) embedded in $\mathbb{R}^N$ ($N \ge 2$) consists of an ordered sequence of vertices $\{V_0, V_1, \dots, V_{m-1}\}$ defining $m$ boundary segments $S_i = \overline{V_i V_{i+1}}$ (where $V_m = V_0$).

When intersecting a linear object $L$ (`Line`, `Ray`, `Segment`) with a polygon $\mathcal{P}$, two geometric scenarios exist:

#### 1.1.1 Coplanar Case (Linear Object and Polygon lie in the same plane)
1. Decompose the boundary of $\mathcal{P}$ into $m$ individual line segments $S_i = [V_i, V_{i+1}]$.
2. For each edge $S_i$, compute the segment-linear intersection:
   $$P_{i} = \operatorname{intersect}(L, S_i)$$
   using the existing linear-linear intersection solver (`LinearLinear.hpp`).
3. Filter duplicate intersection points within a tolerance $\epsilon$ (e.g., when a line crosses exactly through a polygon vertex shared by two edges).
4. For segments or rays that overlap collinearly with a polygon edge, return the endpoint(s) of the intersection segment or throw `InfiniteIntersectionsException` / return unique bounded endpoints depending on configuration.

#### 1.1.2 Non-Coplanar / 3D Embedded Case
When the linear object $L$ does not lie completely in the plane $\Pi_{\mathcal{P}}$ of the polygon:
1. Determine the intersection point $Q = \operatorname{intersect}(\Pi_{\mathcal{P}}, L)$ between the polygon's supporting plane $\Pi_{\mathcal{P}}$ and the linear object $L$ (using `PlaneLine.hpp`).
2. If no plane-line intersection exists (parallel and disjoint), return an empty set or throw `NoIntersectionException`.
3. Check whether $Q$ lies on the boundary or in the interior/perimeter of $\mathcal{P}$:
   - **Boundary intersection:** Check if $Q$ lies on any boundary edge $S_i$ ($\operatorname{dist}(Q, S_i) < \epsilon$).
   - **Full surface / polygonal disk intersection (optional flag):** Test if $Q$ is inside the polygon using 2D winding number or ray-casting algorithm after projecting to the plane's 2D coordinate system.
4. If $Q$ satisfies the boundary condition and lies within the valid parameter domain of $L$ ($t \in \mathbb{R}$ for Line, $t \ge 0$ for Ray, $t \in [0, 1]$ for Segment), return $\{Q\}$. Otherwise, throw `NoIntersectionException`.

---

### 1.2 Closest Point on Object Boundary (Border Projection)

Given an arbitrary query point $P \in \mathbb{R}^N$ and a geometric target object $\mathcal{O}$, the closest boundary point $P^* \in \partial \mathcal{O}$ solves the constrained minimization problem:
$$P^* = \arg\min_{X \in \partial \mathcal{O}} \|X - P\|^2$$

#### 1.2.1 Boundary of Linear Objects (`Segment`, `Ray`, `Line`)
- **Line:** $P^* = \operatorname{proj}_L(P) = P_0 + \frac{(P - P_0) \cdot D}{\|D\|^2} D$
- **Ray:** $P^* = P_0 + \max\left(0, \frac{(P - P_0) \cdot D}{\|D\|^2}\right) D$
- **Segment:** $P^* = P_0 + \operatorname{clamp}\left(\frac{(P - P_0) \cdot D}{\|D\|^2}, 0, 1\right) D$

#### 1.2.2 Boundary of Circle / Arc (`CircleObj`, `Arc`)
1. Project $P$ onto the plane of the circle: $P_{\Pi} = \operatorname{proj}_{\Pi}(P)$.
2. If $\|P_{\Pi} - C\| < \epsilon$, the direction is degenerate; project to an arbitrary default point on the circle or throw `DegenerateGeometryException`.
3. Otherwise, project radially to the perimeter:
   $$P^* = C + R \frac{P_{\Pi} - C}{\|P_{\Pi} - C\|}$$
4. For an `Arc`, clamp the angular parameter $\theta = \operatorname{atan2}(v, u)$ to the arc's angular interval $[\theta_{\min}, \theta_{\max}]$.

#### 1.2.3 Boundary of Polygons and Triangles (`PolygonObj`, `Triangle`)
1. For each edge $S_i = \overline{V_i V_{i+1}}$ ($i = 0, \dots, m-1$):
   $$Q_i = \operatorname{proj}_{S_i}(P) = V_i + \operatorname{clamp}\left(\frac{(P - V_i) \cdot (V_{i+1} - V_i)}{\|V_{i+1} - V_i\|^2}, 0, 1\right) (V_{i+1} - V_i)$$
   $$d_i = \|P - Q_i\|$$
2. Select the edge index $k$ with minimal distance:
   $$k = \arg\min_{i} d_i, \quad P^* = Q_k$$
3. Compute the normalized perimeter parameter $a^* \in [0, 1)$ or edge-local parameter $(k, t)$ such that `polygon.getPoint(a*) == P*`.

#### 1.2.4 Boundary of Conics (`Ellipse`, `Hyperbola`, `Parabola`, `Conic`)
- Project $P$ to the local 2D plane of the conic $(u, v)$.
- Solve the orthogonal projection distance minimization $\min_{f(u, v) = 0} (u - u_P)^2 + (v - v_P)^2$ via Lagrange multipliers or Newton-Raphson iteration.
- Map local 2D closest point $(u^*, v^*)$ back to $\mathbb{R}^N$.

---

### 1.3 Reactive Update Models for Dynamic Boundary Points

A dynamic boundary point $P_{\text{bound}}$ tied to a dynamic geometric parent object $\mathcal{O}_{\text{dyn}}$ must support two primary recalculation policies:

1. **External Guide Position Tracking (Position-Guided):**
   - The boundary point stores a reference guide point $P_{\text{guide}}$ (or dynamic guide `Point<T, N>*`).
   - When $\mathcal{O}_{\text{dyn}}$ moves, deforms, or when $P_{\text{guide}}$ moves, the update step recalculates:
     $$P_{\text{bound}} \leftarrow \operatorname{closestPointOnBoundary}(\mathcal{O}_{\text{dyn}}, P_{\text{guide}})$$

2. **Intrinsic Parameter Tracking (Form-Preserving / Parametric Anchor):**
   - When initialized via a guide point, the boundary point computes its intrinsic parameter (e.g., arc length parameter $a \in [0, 1)$ for `PolygonObj`, angle $\theta \in [0, 2\pi)$ for `CircleObj`, or normalized $t \in [0, 1]$ on segment/ray).
   - If the parent object undergoes rigid body transformation or vertex shifts without user re-anchoring, $P_{\text{bound}}$ maintains its relative position using its intrinsic parameter:
     $$P_{\text{bound}} \leftarrow \mathcal{O}_{\text{dyn}}.\operatorname{getPoint}(a)$$
   - When explicitly dragged or updated with a new target position, the intrinsic parameter $a$ is recalculated and stored.

---

## 2. API Design & Target File Structure

### 2.1 File Organization

```
include/GeometryLib/
├── builders/
│   ├── intersections/
│   │   ├── LinearPolygon.hpp          <-- [NEW] Static linear-polygon intersections
│   │   └── LinearTriangle.hpp         <-- [NEW] Specialized linear-triangle intersections
│   ├── Point.hpp                      <-- [EXTEND] closestPointOnBoundary static builders
│   └── BoundaryPointBuilder.hpp       <-- [NEW] Static helper builders for boundary points
├── dynamic/
│   ├── DBoundaryPoint.hpp             <-- [NEW] Generic dynamic point constrained to object boundary
│   ├── DPolygonBoundaryPoint.hpp      <-- [NEW] Dynamic boundary point on Polygon/Triangle
│   ├── DCurveBoundaryPoint.hpp        <-- [NEW] Dynamic boundary point on Circle/Conic
│   └── DLinearBoundaryPoint.hpp       <-- [NEW] Dynamic boundary point on Segment/Ray/Line
```

---

### 2.2 Static Intersection APIs

#### `include/GeometryLib/builders/intersections/LinearPolygon.hpp`
```cpp
namespace GeometryLib {

/**
 * @brief Computes all intersection points between a linear object and a polygon boundary.
 * 
 * @tparam T Coordinate type.
 * @tparam N Dimension (N >= 2).
 * @param L Linear object (Line, Ray, or Segment).
 * @param poly Polygon object (PolygonObj, Triangle, FreePolygon, etc.).
 * @param epsilon Numerical tolerance for intersection tests.
 * @return std::vector<Vector<T, N>> List of unique intersection points ordered along the linear object.
 * @throws NoIntersectionException If no intersection points exist.
 */
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(
    const LinearObj<T, N>& L,
    const PolygonObj<T, N>& poly,
    T epsilon = T{1e-9}
);

template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(
    const PolygonObj<T, N>& poly,
    const LinearObj<T, N>& L,
    T epsilon = T{1e-9}
) {
    return intersect(L, poly, epsilon);
}

/**
 * @brief Specific overloads for Line, Ray, and Segment with PolygonObj and Triangle.
 */
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Line<T, N>& line, const PolygonObj<T, N>& poly, T epsilon = T{1e-9});

template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Ray<T, N>& ray, const PolygonObj<T, N>& poly, T epsilon = T{1e-9});

template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Segment<T, N>& seg, const PolygonObj<T, N>& poly, T epsilon = T{1e-9});

template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const LinearObj<T, N>& L, const Triangle<T, N>& tri, T epsilon = T{1e-9});

} // namespace GeometryLib
```

---

### 2.3 Static Closest Boundary Point Builders

#### `include/GeometryLib/builders/Point.hpp` & `BoundaryPointBuilder.hpp`
```cpp
namespace GeometryLib {

/**
 * @brief Computes the closest point on a linear object's boundary/domain to a query point.
 */
template <typename T, std::size_t N>
Vector<T, N> closestPointOnBoundary(const LinearObj<T, N>& obj, const Vector<T, N>& query);

/**
 * @brief Computes the closest point on a circle perimeter to a query point.
 */
template <typename T, std::size_t N>
Vector<T, N> closestPointOnBoundary(const CircleObj<T, N>& circle, const Vector<T, N>& query, T epsilon = T{1e-9});

/**
 * @brief Computes the closest point on a polygon perimeter to a query point.
 */
template <typename T, std::size_t N>
Vector<T, N> closestPointOnBoundary(const PolygonObj<T, N>& poly, const Vector<T, N>& query);

/**
 * @brief Computes the closest point on a triangle perimeter to a query point.
 */
template <typename T, std::size_t N>
Vector<T, N> closestPointOnBoundary(const Triangle<T, N>& tri, const Vector<T, N>& query);

/**
 * @brief Returns both the closest boundary point and the parametric coordinate along the boundary.
 */
template <typename T, std::size_t N>
struct BoundaryProjectionResult {
    Vector<T, N> point;      // Coordinates in Rn
    T parameter;             // Normalized parameter a in [0, 1) or local t
    std::size_t segmentIndex;// For polygonal objects: edge index k
    T distance;              // Euclidean distance ||query - point||
};

template <typename T, std::size_t N>
BoundaryProjectionResult<T, N> projectToBoundary(const PolygonObj<T, N>& poly, const Vector<T, N>& query);

} // namespace GeometryLib
```

---

### 2.4 Dynamic Object Classes

#### 2.4.1 `DBoundaryPoint<T, N>` (Base & General Concept)
```cpp
namespace GeometryLib {

enum class BoundaryTrackingMode {
    PositionGuided,   // Recalculates closest point from external guide position
    ParametricAnchor  // Preserves intrinsic parameter along object boundary
};

template <typename T, std::size_t N>
class DBoundaryPoint : public Point<T, N> {
public:
    virtual ~DBoundaryPoint() = default;

    virtual BoundaryTrackingMode getTrackingMode() const = 0;
    virtual void setTrackingMode(BoundaryTrackingMode mode) = 0;

    /**
     * @brief Manually reposition the boundary point by providing a new guide coordinate.
     */
    virtual void setGuidePosition(const Vector<T, N>& guidePos) = 0;

    /**
     * @brief Set the intrinsic boundary parameter directly (e.g. normalized perimeter [0, 1)).
     */
    virtual void setBoundaryParameter(T param) = 0;

    virtual T getBoundaryParameter() const = 0;
};

} // namespace GeometryLib
```

#### 2.4.2 `DPolygonBoundaryPoint<T, N>`
```cpp
namespace GeometryLib {

template <typename T, std::size_t N>
class DPolygonBoundaryPoint : public DBoundaryPoint<T, N> {
public:
    /**
     * @brief Construct with dynamic polygon and initial guide point (Position-Guided mode).
     */
    DPolygonBoundaryPoint(
        DynamicObj* dynamicPolygon,
        const PolygonObj<T, N>* polygonRef,
        Point<T, N>* guidePoint
    );

    /**
     * @brief Construct with dynamic polygon and static initial guide position.
     */
    DPolygonBoundaryPoint(
        DynamicObj* dynamicPolygon,
        const PolygonObj<T, N>* polygonRef,
        const Vector<T, N>& initialGuidePos,
        BoundaryTrackingMode mode = BoundaryTrackingMode::PositionGuided
    );

    /**
     * @brief Construct with dynamic polygon and fixed intrinsic perimeter parameter a in [0, 1).
     */
    DPolygonBoundaryPoint(
        DynamicObj* dynamicPolygon,
        const PolygonObj<T, N>* polygonRef,
        T perimeterParameter
    );

    void update() override;

    BoundaryTrackingMode getTrackingMode() const override { return mode_; }
    void setTrackingMode(BoundaryTrackingMode mode) override { mode_ = mode; }
    void setGuidePosition(const Vector<T, N>& guidePos) override;
    void setBoundaryParameter(T param) override;
    T getBoundaryParameter() const override { return perimeterParam_; }

private:
    DynamicObj* dynamicPolygon_;
    const PolygonObj<T, N>* polygonRef_;
    Point<T, N>* dynamicGuidePoint_{nullptr};
    Vector<T, N> staticGuidePos_{};
    T perimeterParam_{0};
    BoundaryTrackingMode mode_{BoundaryTrackingMode::PositionGuided};
};

} // namespace GeometryLib
```

#### 2.4.3 `DCurveBoundaryPoint<T, N>` & `DLinearBoundaryPoint<T, N>`
- `DCurveBoundaryPoint<T, N>`: Attached to `DCircle<T, N>`, `DArc<T, N>`, or dynamic conics (`DEllipse`, `DHyperbola`, `DParabola`).
- `DLinearBoundaryPoint<T, N>`: Attached to `DSegment<T, N>`, `DRay<T, N>`, or `DLine<T, N>`.

---

## 3. Corner Cases & Error Handling

### 3.1 Linear-Polygon Intersections
1. **Parallel / Non-intersecting Plane:**
   - If the linear object is strictly parallel to the polygon plane and non-coplanar, or lies outside, throw `NoIntersectionException`.
2. **Intersection at Vertex:**
   - If the line passes through vertex $V_i$, it intersects both edge $S_{i-1}$ and edge $S_i$ at the identical coordinate. The result must deduplicate this point so that it appears exactly once.
3. **Collinear Edge Overlap:**
   - When a linear object is collinear with an edge $S_i$:
     - For `Segment`: compute segment-segment 1D overlap interval. Return the distinct endpoints of the intersection interval.
     - For `Ray` / `Line`: return the clipped overlapping endpoints within the edge domain.
4. **Degenerate Polygons:**
   - Empty polygon or polygon with $< 3$ vertices: throw `EmptyPolygonException` or `InvalidPolygonException`.
   - Zero-length edges: ignore degenerate sub-segments.

### 3.2 Boundary Points
1. **Guide Point Far from Object / Out of Plane:**
   - Always project the guide point onto the polygon's plane first, then find the closest perimeter point.
2. **Equidistant Multiple Closest Points:**
   - If a guide point is centered equidistant to multiple edges (e.g. center of a regular polygon), choose a deterministic edge (e.g., lowest segment index $k$) without numerical oscillation.
3. **Object Deformation & Parameter Wrapping:**
   - In `ParametricAnchor` mode, parameter $a \in [0, 1)$ automatically wraps via $a - \lfloor a \rfloor$. As vertices move, `polygon.getPoint(a)` produces a smoothly moving point along the deformed boundary.
4. **Dependency Status (`exists_`):**
   - If parent polygon or dynamic guide point has `exists_ == false`, `DBoundaryPoint` sets `this->exists_ = false` during `update()`.

---

## 4. Execution Plan & Implementation Steps

1. **Step 1: Core Mathematical Algorithms & Static Builders**
   - Implement `LinearPolygon.hpp` in `include/GeometryLib/builders/intersections/LinearPolygon.hpp`.
   - Add polygon and triangle overloads to `include/GeometryLib/builders/Intersection.hpp`.
   - Implement `closestPointOnBoundary` and `projectToBoundary` in `include/GeometryLib/builders/Point.hpp` / `BoundaryPointBuilder.hpp`.

2. **Step 2: Dynamic Classes Implementation**
   - Implement `DBoundaryPoint<T, N>`, `DPolygonBoundaryPoint<T, N>`, `DCurveBoundaryPoint<T, N>`, and `DLinearBoundaryPoint<T, N>`.
   - Register dependencies via `addDependency()` and trigger updates via `notifyChanged()`.

3. **Step 3: Integration with Builders & Factory Helpers**
   - Provide factory functions in `include/GeometryLib/builders/` for constructing dynamic boundary points seamlessly from dynamic objects.

4. **Step 4: Unit Testing & Verification**
   - Static test suite:
     - Linear vs Triangle (piercing 3D, coplanar secant, vertex pass-through, parallel disjoint).
     - Linear vs Convex & Non-convex Polygons.
     - Closest boundary point for 2D/3D points against triangles, rectangles, regular polygons, and circles.
   - Dynamic test suite:
     - Dragging guide point dynamically updates boundary point.
     - Transforming/translating polygon moves boundary point in both `PositionGuided` and `ParametricAnchor` modes.
     - Dependency deletion/invalidation propagates `exists_ = false`.
