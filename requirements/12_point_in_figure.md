# Requirement 12: Point-in-Figure Test (Even-Odd / PNPOLY / Ray-Intersection)

This document defines the requirements, mathematical formulations, software architecture, API design, validation rules, and testing strategies for determining whether a given point lies **inside** or **outside** a closed 2-manifold figure (polygon or conic section) in `GeometryLib`.

---

## 1. Mathematical Background

### 1.1 Scope and Applicable Objects

The feature applies to all closed figure types under `include/GeometryLib/2-M/`:

| Category     | Types                                                                                        | Notes |
|--------------|----------------------------------------------------------------------------------------------|-------|
| **Polygons** | `PolygonObj<T,N>` | **Abstract base class only.** Declares `isInsideFigure` / `containsFigure` as pure virtual. No implementation; cannot be instantiated or used directly for containment. |
| **Polygons** | `Triangle<T,N>`, `RegularPolygon<T,N>` | Full support for all N ≥ 2. Plane basis always available (derived from vertices or stored at construction). |
| **Polygons** | `FreePolygon<T,N>` | **N = 2 only.** For N > 2 vertices may not be coplanar; containment is undefined — `isInsideFigure` returns **false** and is not supported. |
| **Polygons** | `TriangulatedPolygon<T,N>` | Triangle-by-triangle test. A point is inside if it is inside **any** constituent triangle. Only the polygon boundary edges (not internal triangulation diagonals) are considered for boundary (`containsFigure`) checks. |
| **Conics**   | `Ellipse<T,N>`, `Circle<T,N>` / `CircleObj<T,N>`, `Hyperbola<T,N>`, `Parabola<T,N>` | Full support for all N ≥ 2. |
| **2D specializations** | `RegularPolygon2D<T>`, `Conic2D<T>`, `Ellipse2D<T>`, `Hyperbola2D<T>`, `Parabola2D<T>` | Native 2D; plane projection step is skipped. |

---

### 1.2 Higher-Dimensional Reduction (N > 2)

All objects in `2-M/` embed a planar figure in $\mathbb{R}^N$ via a pair of orthonormal basis vectors $(\mathbf{e}_1, \mathbf{e}_2)$ and an origin $\mathbf{O}$ (either `center`, `vertex`, or derived from the geometric definition). When $N > 2$ the algorithm proceeds as:

1. **Plane membership check:** Verify that the query point $P$ lies on the figure's supporting plane $\Pi$. Compute the out-of-plane residual:
   $$\delta = \|P - \mathbf{O}\|^2 - \bigl[(P - \mathbf{O}) \cdot \mathbf{e}_1\bigr]^2 - \bigl[(P - \mathbf{O}) \cdot \mathbf{e}_2\bigr]^2$$
   If $\delta \ge \epsilon^2$, the point is not on the plane and `isInside` returns **false** (point is strictly outside in space).

2. **Projection to 2D:** Compute local coordinates:
   $$u = (P - \mathbf{O}) \cdot \mathbf{e}_1, \quad v = (P - \mathbf{O}) \cdot \mathbf{e}_2$$
   forming the 2D query point $\hat{P} = (u, v)$.

3. **2D containment test:** Apply the appropriate algorithm (§1.3 or §1.4) in the $(u, v)$ plane.

4. **Return to real space:** The result is a boolean; no coordinate lifting is required.

---

### 1.3 PNPOLY Algorithm — Polygons

For polygons, containment is determined via the **PNPOLY** (Point-in-Polygon) algorithm by W. Randolph Franklin, which implements the **even-odd (crossing number) rule**:

Cast a horizontal ray from $\hat{P} = (u_0, v_0)$ toward $+\infty$ in $u$ and count the number of polygon edges $[V_i, V_{i+1}]$ that it crosses. The point is **inside** if and only if the count is **odd**.

For each edge $[(u_i, v_i), (u_j, v_j)]$ (with $j = (i+1) \bmod m$), the crossing condition is:

$$\bigl[(v_i > v_0) \ne (v_j > v_0)\bigr] \;\wedge\; \left[u_0 < u_i + \frac{(v_0 - v_i)(u_j - u_i)}{v_j - v_i}\right]$$

This test is numerically robust for:
- Points strictly inside or outside (crossing count is well-defined).
- Points near edges (see §3 for boundary handling).
- Non-convex and self-intersecting polygons (general correctness under the even-odd rule).

> **Note on vertices:** Vertices lying exactly on the test ray require careful treatment (see §3.1).

#### 1.3.1 `TriangulatedPolygon<T,N>` — Triangle-by-Triangle Decomposition

`TriangulatedPolygon<T,N>` stores an explicit triangulation as a list of index triples $\{(i_0^k, i_1^k, i_2^k)\}_{k=0}^{K-1}$, where each triple references three vertices of the polygon forming a triangle $\Delta_k$.

The containment test does **not** use PNPOLY on the polygon boundary. Instead:

1. For each triangle $\Delta_k = (V_{i_0^k},\, V_{i_1^k},\, V_{i_2^k})$:
   - Run the **barycentric coordinates test** (§1.3, `Triangle` case): compute $(\lambda_0, \lambda_1, \lambda_2)$.
   - The query point is inside $\Delta_k$ if $\lambda_i > \epsilon$ for all $i$.

2. The query point is **inside the triangulated polygon** if it is inside **at least one** triangle $\Delta_k$.

**Key invariant — internal vs. boundary edges:**  
In a fan triangulation or any valid polygon triangulation, internal edges (diagonals used to split the polygon into triangles) are shared between exactly two triangles. A query point lying on an internal diagonal lies on the boundary of two triangles but is in the **interior** of the polygon. This is correctly handled because at least one of the two adjacent triangles will report the point as inside (non-strict test) or both will report it as strictly inside for points not exactly on the diagonal.

For `containsFigure`, boundary membership must be checked **only against the outer polygon edges** (i.e., the edges of `PolygonObj<T,N>::getSegment(i)` for $i = 0, \dots, m-1$), not against internal triangulation diagonals. The implementation must distinguish outer boundary edges from internal diagonals. An edge $(V_a, V_b)$ is an **outer boundary edge** if and only if $|a - b| = 1 \pmod{m}$ (consecutive vertex indices in the original polygon vertex list).

#### 1.3.2 `FreePolygon<T,N>` — 2D Only

`FreePolygon<T,N>` is a general-purpose polygon whose vertices may have been added in arbitrary order and, for $N > 2$, are not guaranteed to be coplanar. Because the interior of a non-planar closed polygon in $\mathbb{R}^N$ ($N > 2$) is geometrically undefined without an explicit triangulation or additional structure, this feature explicitly **does not support** `isInsideFigure` for `FreePolygon<T,N>` when $N > 2$.

- **$N = 2$:** Apply the standard PNPOLY algorithm directly (no plane projection needed). The implementation must work correctly for both convex and non-convex 2D free polygons.
- **$N > 2$:** `isInsideFigure` and `containsFigure` return **false** unconditionally. No exception is thrown; the unsupported case is treated as "cannot determine → not inside".

> **Rationale:** If a caller needs point-in-figure for a non-planar boundary in higher dimensions, they should construct a `TriangulatedPolygon<T,N>` from the `FreePolygon` using an explicit triangulation, which makes the interior definition unambiguous.


---

### 1.4 Conic Sections — Algebraic and Ray-Intersection Methods

#### 1.4.1 Ellipse and Circle


`Ellipse<T,N>` and `Circle<T,N>` / `CircleObj<T,N>` **already expose** `isInside()` and `contains()` methods based on the elliptic inequality:

$$\frac{u^2}{a^2} + \frac{v^2}{b^2} < 1$$

These existing implementations **must be reused** (not duplicated) by the unified API described in §2.

#### 1.4.2 Hyperbola

`Hyperbola<T,N>` already exposes `isInside()` based on the hyperbolic inequality $|d_1 - d_2| > 2a$, which identifies the **exterior region between the two branches**. This existing implementation **must be reused**.

> **Semantic note:** For a hyperbola, "inside" refers to the region between the two branches (the region that a ray from infinity crosses an odd number of times under the even-odd rule applied to both branches). The requirement inherits this existing semantics.

#### 1.4.3 Parabola

`Parabola<T,N>` already exposes `isInside()` based on the parabolic focus-directrix inequality:

$$\|P - F\| < \operatorname{dist}(P, \ell)$$

This existing implementation **must be reused**.

#### 1.4.4 General `Conic<T,N>` (via Ray Intersection)

For the general `Conic<T,N>` class (which may represent any conic type), the **even-odd rule via ray-conic intersections** shall be used. The ray cast from $\hat{P}$ along $+u$ is substituted into the conic equation $Q(u, v) = 0$:

$$Au^2 + Buv + Cv^2 + Du + Ev + F = 0$$

Substituting $v = v_0$ (constant horizontal ray) yields a quadratic in $u$:

$$Au^2 + (Bv_0 + D)u + (Cv_0^2 + Ev_0 + F) = 0$$

Solutions $u^*$ with $u^* > u_0$ are counted. The point is **inside** if and only if the **crossing count is odd**.

This leverages the **existing ray-intersection infrastructure** present in the codebase (e.g., `intersections/` builders and the `isOnConic` method) to determine the discriminant and valid roots without reimplementing root-finding.

---

## 2. Software Architecture and API Design

### 2.1 Free-function interface (static builders)

A new header `include/GeometryLib/builders/PointInFigure.hpp` shall expose the following free functions:

```cpp
namespace GeometryLib {

/**
 * @brief Tests if a point is inside a polygon figure.
 *
 * Delegates entirely to the concrete polygon's own virtual
 * isInsideFigure() implementation via virtual dispatch.
 * The actual algorithm (PNPOLY, barycentric, triangle-by-triangle, etc.)
 * depends on the runtime type of `poly`.
 *
 * For FreePolygon<T,N> with N > 2 this always returns false (unsupported).
 *
 * @param poly     Any concrete PolygonObj subclass passed by base reference.
 * @param P        The query point in R^N.
 * @param epsilon  Numerical tolerance forwarded to the concrete implementation.
 * @return true if P is strictly inside the polygon.
 */
template <typename T, std::size_t N>
bool isInsideFigure(const PolygonObj<T, N>& poly,
                    const Vector<T, N>& P,
                    T epsilon = T{1e-9});

/**
 * @brief Tests if a point is inside a closed conic section.
 *
 * Delegates to the conic's own isInside() method (for Ellipse, Circle,
 * Hyperbola, Parabola) or uses the even-odd ray-intersection method for
 * the general Conic<T,N> base class.
 *
 * For N > 2 the point is first projected onto the conic's supporting plane.
 * Points not on the plane return false.
 *
 * @param conic    The conic section object.
 * @param P        The query point in R^N.
 * @param epsilon  Numerical tolerance.
 * @return true if P is strictly inside the conic region.
 */
template <typename T, std::size_t N>
bool isInsideFigure(const Ellipse<T, N>& conic,
                    const Vector<T, N>& P,
                    T epsilon = T{1e-9});

template <typename T, std::size_t N>
bool isInsideFigure(const CircleObj<T, N>& circle,
                    const Vector<T, N>& P,
                    T epsilon = T{1e-9});

template <typename T, std::size_t N>
bool isInsideFigure(const Hyperbola<T, N>& hyp,
                    const Vector<T, N>& P,
                    T epsilon = T{1e-9});

template <typename T, std::size_t N>
bool isInsideFigure(const Parabola<T, N>& par,
                    const Vector<T, N>& P,
                    T epsilon = T{1e-9});

template <typename T, std::size_t N>
bool isInsideFigure(const Conic<T, N>& conic,
                    const Vector<T, N>& P,
                    T epsilon = T{1e-9});

/**
 * @brief Convenience: returns true if P is inside OR on the boundary.
 */
template <typename T, std::size_t N>
bool containsFigure(const PolygonObj<T, N>& poly,
                    const Vector<T, N>& P,
                    T epsilon = T{1e-9});

template <typename T, std::size_t N>
bool containsFigure(const Ellipse<T, N>& conic,
                    const Vector<T, N>& P,
                    T epsilon = T{1e-9});

// ... analogous containsFigure overloads for CircleObj, Hyperbola, Parabola, Conic

} // namespace GeometryLib
```

#### 2.1.1 Internal Helpers (in anonymous namespace or `detail::`)

```cpp
namespace GeometryLib::detail {

/**
 * @brief Projects P onto the local 2D coordinate system (e1, e2, origin).
 * Returns {u, v} and sets onPlane = false if |delta| >= epsilon^2.
 */
template <typename T, std::size_t N>
std::pair<T, T> projectToPlane(const Vector<T, N>& P,
                               const Vector<T, N>& origin,
                               const Vector<T, N>& e1,
                               const Vector<T, N>& e2,
                               T epsilon,
                               bool& onPlane);

/**
 * @brief PNPOLY crossing-number test in 2D.
 * @param uv2d  2D projected vertices [(u0,v0), (u1,v1), ...]
 * @param u0    Query u coordinate
 * @param v0    Query v coordinate
 * @return true if crossing count is odd (point inside).
 */
template <typename T>
bool pnpolyCrossingTest(const std::vector<std::pair<T, T>>& uv2d,
                        T u0, T v0);

/**
 * @brief Even-odd ray-conic intersection for general Conic<T,N>.
 * Casts a horizontal ray at v = v0 and counts crossings u > u0.
 * @return true if odd number of crossings.
 */
template <typename T>
bool conicRayEvenOdd(T A, T B, T C, T D, T E, T F, T u0, T v0);

} // namespace GeometryLib::detail
```

---

### 2.2 Member method additions to `PolygonObj<T,N>`

`PolygonObj<T,N>` is an **abstract base class** that provides a common vertex storage and perimeter interface for all polygon types, but it carries **no knowledge of its own geometric category** (planar vs. non-planar, triangulated vs. free-form). Because the correct containment algorithm depends entirely on the concrete subclass, it is **impossible to provide a meaningful default implementation** at the `PolygonObj` level without type-checking — which would violate the Liskov Substitution and Open/Closed principles.

Therefore `isInsideFigure` and `containsFigure` are added as **pure virtual** methods:

```cpp
/**
 * @brief Returns true if P is strictly inside this polygon figure.
 *
 * Each concrete subclass implements the algorithm appropriate to its
 * geometry. The caller never needs to know the concrete type; virtual
 * dispatch handles the routing.
 *
 * @param P        Query point in R^N.
 * @param epsilon  Numerical tolerance for plane membership and boundary checks.
 * @return true if P is strictly inside (not on the boundary).
 */
virtual bool isInsideFigure(const Vector<T, N>& P, T epsilon = T{1e-9}) const = 0;

/**
 * @brief Returns true if P is inside or on the boundary of this polygon.
 *
 * @param P        Query point in R^N.
 * @param epsilon  Numerical tolerance.
 * @return true if P is inside or lies on any outer boundary edge.
 */
virtual bool containsFigure(const Vector<T, N>& P, T epsilon = T{1e-9}) const = 0;
```

**Dispatch rule:** The free-function overload `isInsideFigure(const PolygonObj<T,N>&, ...)` (§2.1) simply delegates to the virtual method:

```cpp
template <typename T, std::size_t N>
bool isInsideFigure(const PolygonObj<T, N>& poly, const Vector<T, N>& P, T epsilon) {
    return poly.isInsideFigure(P, epsilon);
}
```

This makes C++ virtual dispatch the sole routing mechanism — no `dynamic_cast`, no type-tag enum, no visitor boilerplate is needed.

**Per-class implementation responsibilities:**

| Subclass | `isInsideFigure` | `containsFigure` |
|---|---|---|
| `Triangle<T,N>` | Barycentric coordinates ($\lambda_i > \epsilon$ for all $i$); catches `PointNotOnThePlaneException` → `false` | Same with $\lambda_i \ge 0$; additionally checks `isOnPerimeter` |
| `RegularPolygon<T,N>` | Plane projection (basis from constructor-stored $\mathbf{e}_1, \mathbf{e}_2$) + PNPOLY on projected 2D vertices | Same + `isOnPerimeter` check |
| `TriangulatedPolygon<T,N>` | Triangle-by-triangle barycentric test; `true` if inside **any** $\Delta_k$ (§1.3.1) | Triangle-by-triangle non-strict containment OR point on outer boundary edge only (§1.3.1) |
| `FreePolygon<T,N>` | N = 2: PNPOLY on raw 2D vertices directly. N > 2: returns `false` unconditionally (§1.3.2) | N = 2: as above + `isOnPerimeter`. N > 2: `false` |

> **Why `RegularPolygon` can use PNPOLY but `FreePolygon` cannot for N > 2:** `RegularPolygon` is **always** constructed from a plane — its constructor takes two spanning vectors $\mathbf{e}_1, \mathbf{e}_2$ and the generated vertices are guaranteed coplanar by construction. `FreePolygon` accepts arbitrary vertex additions with no coplanarity guarantee.

---

### 2.3 Plane-embedded origin derivation per concrete class

Since each concrete class owns its `isInsideFigure` implementation, each class is also responsible for deriving its own 2D projection basis $(\mathbf{e}_1, \mathbf{e}_2, \mathbf{O})$:

| Concrete class | $\mathbf{O}$ | $\mathbf{e}_1$ | $\mathbf{e}_2$ | Source |
|---|---|---|---|---|
| `Triangle<T,N>` | `vertices[0]` | normalized `V1 - V0` | Gram-Schmidt from `V2 - V0` w.r.t. $\mathbf{e}_1$ | Derived lazily from vertex data |
| `RegularPolygon<T,N>` | `vertices[0]` | Constructor-stored $\mathbf{e}_1$ | Constructor-stored $\mathbf{e}_2$ | Stored at construction time — always available |
| `TriangulatedPolygon<T,N>` | Per-triangle $V_{i_0^k}$ | Per-triangle basis | Per-triangle basis | Each `Triangle<T,N>` sub-object resolves its own basis |
| `FreePolygon<T,N>` (N=2 only) | `vertices[0]` | $(1, 0)$ | $(0, 1)$ | Native 2D — no projection needed |
| `Ellipse<T,N>`, `Hyperbola<T,N>`, `Parabola<T,N>` | `getCenter()` / `getVertex()` | `getE1()` | `getE2()` | Stored fields |
| `CircleObj<T,N>` | `getCenter()` | `getE1()` | `getE2()` | Stored fields |
| `Conic<T,N>` | `getCenter()` | `getE1()` | `getE2()` | Stored fields |

> **`Triangle` basis derivation:** The plane basis is not stored in `Triangle<T,N>` — it is computed on demand inside `isInsideFigure`. The implementation scans `V0, V1, V2` to build $\mathbf{e}_1$ and $\mathbf{e}_2$ via Gram-Schmidt, then projects the query point. For N = 2 this degenerates to the identity and the projection step is skipped via `if constexpr (N == 2)`.



---

### 2.4 Dynamic Object — `DPointInFigure<T, N>`

A new dynamic object class shall track whether a dynamic query point is inside a dynamic figure, exposing a reactive boolean value.

**File:** `include/GeometryLib/2-M/dynamic/DPointInFigure.hpp`

```cpp
namespace GeometryLib {

/**
 * @brief A dynamic boolean indicator: is a given dynamic point inside a figure?
 *
 * Implements DynamicObj. Recomputes the containment boolean whenever
 * the observed point or figure changes.
 *
 * @tparam T  Scalar type.
 * @tparam N  Dimension.
 *
 * Usage example:
 *   DPoint<T,N>  queryPoint = ...;
 *   DTriangle<T,N> tri = ...;
 *   DPointInFigure<T,N> indicator(&queryPoint, &tri, &tri);
 *   // indicator.isInside() reflects the current containment state.
 */
template <Real T, std::size_t N>
class DPointInFigure : public DynamicObj {
public:
    /**
     * @brief Construct from a dynamic query point and a dynamic polygon.
     *
     * @param queryPoint    Pointer to the query dynamic point. Must not be null.
     * @param polygonDyn    Pointer to the DynamicObj interface of the polygon
     *                      (for dependency tracking). Must not be null.
     * @param polygonFig    Pointer to the PolygonObj<T,N> interface of the
     *                      same object (for geometry queries). Must not be null.
     * @param epsilon       Numerical tolerance.
     */
    DPointInFigure(Point<T, N>* queryPoint,
                   DynamicObj* polygonDyn,
                   const PolygonObj<T, N>* polygonFig,
                   T epsilon = T{1e-9});

    /**
     * @brief Construct from a dynamic query point and a dynamic conic (Ellipse).
     */
    DPointInFigure(Point<T, N>* queryPoint,
                   DynamicObj* conicDyn,
                   const Ellipse<T, N>* conicFig,
                   T epsilon = T{1e-9});

    // ... analogous constructors for CircleObj, Hyperbola, Parabola, Conic

    /**
     * @brief Returns true if the tracked point is currently inside the figure.
     *
     * Returns false if either the query point or the figure does not exist
     * (exists_ == false).
     */
    bool isInside() const;

    /**
     * @brief Returns true if the tracked point is currently inside or on the boundary.
     */
    bool contains() const;

    /**
     * @brief Recomputes the containment boolean from the current state of dependencies.
     */
    void update() override;

private:
    Point<T, N>* queryPoint_;
    DynamicObj*  figureDyn_;
    T            epsilon_;

    // Type-erased figure reference (variant or virtual dispatch strategy).
    // Implementation detail: use a std::function<bool(const Vector<T,N>&, T)>
    // capturing the concrete figure pointer.
    std::function<bool(const Vector<T, N>&, T)> insideFn_;
    std::function<bool(const Vector<T, N>&, T)> containsFn_;

    bool inside_{false};
    bool containsVal_{false};
};

} // namespace GeometryLib
```

> **Design note:** `DPointInFigure` does **not** inherit from `Point<T,N>` since it does not represent a spatial location. It holds a single boolean value, accessible via `isInside()` and `contains()`. It uses `DynamicObj::addDependency()` to register both `queryPoint_` (as a `DynamicObj`) and `figureDyn_`.

---

### 2.5 2D Specialization Classes

The 2D types in `2-M/2D/` (`RegularPolygon2D`, `Conic2D`, `Ellipse2D`, `Hyperbola2D`, `Parabola2D`) are specializations with $N = 2$. They inherit the full behaviour via template instantiation. No separate overloads are required; the 2D projection step degenerates to a trivial identity (no plane check needed since the figures are natively 2D), which the implementation shall special-case via `if constexpr (N == 2)` to skip the plane membership test.

---

## 3. Corner Cases and Error Handling

### 3.1 Point on the Boundary

- `isInsideFigure` returns **false** for points exactly on the boundary (strictly inside semantics).
- `containsFigure` / `DPointInFigure::contains()` returns **true** for points on the boundary.
- The PNPOLY algorithm has known edge-case behavior for points exactly on an edge or vertex (crossing count ambiguity). This is acceptable in strict interior (`isInsideFigure`) but `containsFigure` must additionally call the existing boundary-membership predicates (`isOnPerimeter`, `isOnConic`, etc.) before returning.

### 3.2 Point Not on the Supporting Plane (N > 2)

- Both `isInsideFigure` and `containsFigure` return **false**. No exception is thrown.
- `DPointInFigure::isInside()` returns **false**; `exists_` of the indicator itself remains **true** (the indicator is valid, but the answer is false).

### 3.3 Degenerate or Invalid Figures

| Condition                              | Behavior                                     |
|----------------------------------------|----------------------------------------------|
| `Triangle` / `FreePolygon` (N=2) with fewer than 3 distinct non-collinear vertices | `isInsideFigure` returns **false** (see §3.4) |
| `TriangulatedPolygon` with empty triangulation index list | `isInsideFigure` returns **false**    |
| `FreePolygon` with N > 2              | `isInsideFigure` always returns **false** (unsupported) |
| Degenerate conic (`ConicType::Degenerate`) | `isInsideFigure` returns **false**       |
| Open / non-closed conic (Parabola, Hyperbola) | Semantics defined by `isInside()` in §1.4.2–1.4.3 |
| `exists_ == false` on any dependency   | `DPointInFigure::isInside()` returns **false**, `exists_` = **true** |

### 3.4 Degenerate Plane Basis per Concrete Class

Each class handles the degenerate case in its own implementation:

| Class | Degenerate condition | Behavior |
|---|---|---|
| `Triangle<T,N>` | All three vertices collinear (no valid plane basis) | `getBarycentricCoordinates` throws a degenerate error; `isInsideFigure` catches it and returns **false** |
| `RegularPolygon<T,N>` | Cannot be degenerate — constructor enforces valid $\mathbf{e}_1, \mathbf{e}_2$ at construction time | N/A — construction throws before a degenerate instance can exist |
| `TriangulatedPolygon<T,N>` | Empty index list or a degenerate triangle $\Delta_k$ in the list | Empty list → **false**; degenerate triangle $\Delta_k$ → skip that triangle (catches exception), continue loop |
| `FreePolygon<T,N>` (N=2) | Fewer than 3 vertices | **false** unconditionally — no valid polygon interior |



### 3.5 PNPOLY Ray Passing Through a Vertex

The PNPOLY algorithm handles vertex-on-ray via the strict inequality on $v$:

```
(vi > v0) != (vj > v0)
```

When a vertex has $v_i = v_0$, only one adjacent edge participates in the count, avoiding double-counting. This is the standard Franklin convention and shall be preserved exactly.

---

## 4. Execution Plan and Implementation Steps

### Step 1: Internal 2D projection utility

- Implement `detail::projectToPlane` in a private header `include/GeometryLib/detail/PlaneProjection.hpp`.
- Implement `detail::pnpolyCrossingTest` (2D PNPOLY) in the same header.
- Implement `detail::conicRayEvenOdd` for the general `Conic<T,N>` case.
- Use `if constexpr (N == 2)` to skip projection for native 2D figures.

### Step 2: Free-function builder

- Create `include/GeometryLib/builders/PointInFigure.hpp` with all `isInsideFigure` and `containsFigure` overloads (§2.1).
- For the `PolygonObj<T,N>` overload: delegate **entirely** to `poly.isInsideFigure(P, epsilon)` via virtual dispatch — no algorithm logic here.
- Delegate conic overloads to existing `isInside` / `contains` methods on `Ellipse`, `CircleObj`, `Hyperbola`, `Parabola`.
- Implement the general `Conic<T,N>` overload using `conicRayEvenOdd`.

### Step 3: Pure virtual declaration + per-class implementations

**3a — `PolygonObj<T,N>`** (`PolygonObj.hpp`):
  - Declare `isInsideFigure` and `containsFigure` as **pure virtual** (§2.2). No body provided.

**3b — `Triangle<T,N>`** (`Triangle.hpp`):
  - Implement `isInsideFigure`: call `getBarycentricCoordinates`; return `true` if $\lambda_i > \epsilon$ for all $i$; catch `PointNotOnThePlaneException` → `false`.
  - Implement `containsFigure`: same barycentric test with $\lambda_i \ge 0$; additionally call `isOnPerimeter` for exact boundary detection.

**3c — `RegularPolygon<T,N>`** (`plane/RegularPolygon.hpp`):
  - Implement `isInsideFigure`: read stored $\mathbf{e}_1, \mathbf{e}_2$ from the constructor; call `detail::projectToPlane`; then `detail::pnpolyCrossingTest` on the projected 2D vertex list.
  - Implement `containsFigure`: PNPOLY result OR `isOnPerimeter`.

**3d — `TriangulatedPolygon<T,N>`** (`TriangulatedPolygon.hpp`):
  - Implement `isInsideFigure`: iterate over the stored index triples; construct a temporary `Triangle<T,N>` for each and call its `isInsideFigure`; return `true` on the first hit.
  - Implement `containsFigure`: same triangle loop with `containsFigure`, but additionally check whether the point lies on any **outer boundary edge** (consecutive-index edges only, §1.3.1).

**3e — `FreePolygon<T,N>`** (`FreePolygon.hpp`):
  - Implement `isInsideFigure`: use `if constexpr (N == 2)` — call `detail::pnpolyCrossingTest` directly on the raw vertex coords; for N > 2, return `false`.
  - Implement `containsFigure`: same guard; for N = 2 also call `isOnPerimeter`.


### Step 4: `DPointInFigure<T,N>` dynamic class

- Implement `DPointInFigure` in `include/GeometryLib/2-M/dynamic/DPointInFigure.hpp` (§2.4).
- Register `queryPoint_` and `figureDyn_` as dependencies via `addDependency()`.
- In `update()`:
  1. Check `exists_` of both dependencies.
  2. If either is invalid, set `inside_ = false`, `containsVal_ = false`.
  3. Otherwise, evaluate `insideFn_(*queryPoint_, epsilon_)` and `containsFn_(*queryPoint_, epsilon_)`.

### Step 5: Unit Testing

#### 5.1 Static Tests — Polygons

**`Triangle<T,N>`:**
- 2D: point at centroid → inside; midpoint of an edge → on boundary (`containsFigure` true, `isInsideFigure` false); vertex itself → on boundary; point clearly outside → outside.
- 3D (N=3): point above the triangle plane → outside; point in the plane interior → inside.
- Degenerate: collinear vertices → `isInsideFigure` returns false.

**`RegularPolygon<T,N>`:**
- 2D hexagon: center point → inside; point on a side → boundary; point outside → outside.
- 3D hexagon (N=3): point displaced off-plane by ε → outside; center (in-plane) → inside.

**`TriangulatedPolygon<T,N>`:**
- Convex quad (fan triangulation: two triangles): point in triangle 0 → inside; point in triangle 1 → inside; point on the shared diagonal → **inside** (not boundary); point on an outer edge → boundary only (`containsFigure` true); point outside → outside.
- Non-convex polygon with custom triangulation: point in the concave notch that is outside the polygon but inside the bounding box → outside; point in the body → inside.
- Empty triangulation index list → false.

**`FreePolygon<T,N>`:**
- N=2, convex: point inside → inside; point on edge → boundary.
- N=2, non-convex (L-shape): point in the concave notch → outside; point in the body → inside.
- N=2, fewer than 3 vertices → false.
- N=3: any point → always false (unsupported).


#### 5.2 Static Tests — Conics

- **Circle**: point inside disk → inside; point on perimeter → on boundary; point outside → outside.
- **Ellipse**: point at `(a/2, b/2)` → inside; point at `(a, 0)` → on boundary; point at `(2a, 0)` → outside.
- **Hyperbola**: point between branches (on axis, $|u| < a$) → inside; point on asymptote region outside branches → outside.
- **Parabola**: point between focus and directrix → inside; point beyond focus → outside.
- **General Conic** (circle case): validate ray-intersection result matches direct `isInside`.

#### 5.3 Dynamic Tests — `DPointInFigure`

- **Reactive update**: move query point from inside to outside → `isInside()` transitions from `true` to `false` after `update()`.
- **Figure deformation**: translate triangle vertices so the query point moves from inside to outside → correct re-evaluation.
- **Dependency invalidation**: set `exists_ = false` on figure → `DPointInFigure::isInside()` returns `false`.
- **2D and 3D variants**: verify both instantiations work correctly.

---

## 5. Files to Create or Modify

| Action   | File                                                                        | Description                                         |
|----------|-----------------------------------------------------------------------------|-----------------------------------------------------|
| Create   | `include/GeometryLib/detail/PlaneProjection.hpp`                           | `projectToPlane`, `pnpolyCrossingTest`, `conicRayEvenOdd` helpers |
| Create   | `include/GeometryLib/builders/PointInFigure.hpp`                           | Public free-function API — delegates polygons via virtual dispatch, conics via existing methods |
| Modify   | `include/GeometryLib/2-M/PolygonObj.hpp`                                   | Declare `isInsideFigure` / `containsFigure` as **pure virtual** |
| Modify   | `include/GeometryLib/2-M/Triangle.hpp`                                     | Implement via barycentric coordinates (reuses `getBarycentricCoordinates`) |
| Modify   | `include/GeometryLib/2-M/plane/RegularPolygon.hpp`                         | Implement via plane projection + PNPOLY using stored $\mathbf{e}_1, \mathbf{e}_2$ |
| Modify   | `include/GeometryLib/2-M/TriangulatedPolygon.hpp`                          | Implement via triangle-by-triangle loop; outer-edge check for `containsFigure` |
| Modify   | `include/GeometryLib/2-M/FreePolygon.hpp`                                  | Implement: PNPOLY for N=2; unconditional `false` for N>2 |
| Create   | `include/GeometryLib/2-M/dynamic/DPointInFigure.hpp`                       | Dynamic boolean indicator class (`isInside`, `contains`) |
| Create   | `tests/unit/PointInFigure/PolygonTests.cpp`                                | GoogleTest: Triangle, RegularPolygon, TriangulatedPolygon, FreePolygon; 2D and 3D; boundary/diagonal edge cases |
| Create   | `tests/unit/PointInFigure/ConicTests.cpp`                                  | GoogleTest: Circle, Ellipse, Hyperbola, Parabola, general Conic |
| Create   | `tests/unit/PointInFigure/DynamicTests.cpp`                                | GoogleTest: `DPointInFigure` reactivity, invalidation, 2D/3D |

