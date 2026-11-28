# Requirement 9: Conic Object Intersections

This document details the requirements and implementation details for adding intersection calculations between the new conic-section objects (Ellipse, Hyperbola, Parabola, Conic) and all existing geometric objects (Line, Ray, Segment, Circle, Polygon, Triangle), as well as among themselves, in both static and dynamic versions.

---

## 1. Mathematical Background

All conic-section objects (Ellipse, Hyperbola, Parabola, Conic) and Circle, Polygon, Triangle are **planar objects** — they live on a 2D plane embedded in $\mathbb{R}^N$. Intersection computation therefore has two fundamental scenarios:

### 1.1 Same-Plane Intersection
When both objects share the same plane, reduce the problem to **local 2D coordinates** using the plane's basis vectors $(e_1, e_2)$ and origin. Solve the 2D intersection, then map the results back to $\mathbb{R}^N$.

#### 2D Intersection Methods

- **Linear ↔ Conic:** Parametrize the line as $(x_0 + t \cdot d_x,\; y_0 + t \cdot d_y)$. Substitute into the conic equation $A x^2 + B xy + C y^2 + D x + E y + F = 0$ to obtain a quadratic in $t$. Solve using the discriminant.
- **Circle ↔ Conic:** Substitute the circle equation $x^2 + y^2 = r^2$ (in centered form) into the conic equation to reduce to a lower-degree system. Alternatively, subtract the two implicit equations to get a linear or quadratic relation, then solve.
- **Conic ↔ Conic:** Use the resultant method. Given two conics $f(x, y) = 0$ and $g(x, y) = 0$, eliminate one variable using the Sylvester resultant (or Bézout's resultant) to obtain a polynomial of degree ≤ 4 in the remaining variable. Solve the polynomial numerically, then back-substitute.
- **Ellipse/Hyperbola/Parabola ↔ Specific:** Each of these objects can be expressed as a general conic $A x^2 + B xy + C y^2 + D x + E y + F = 0$. Convert to this form and use the Conic ↔ Conic or Linear ↔ Conic method.
- **Polygon/Triangle ↔ Conic:** Decompose the polygon/triangle into its edges (segments). Intersect each edge with the conic using Linear ↔ Conic. Collect all intersection points.

### 1.2 Different-Plane Intersection
When two planar objects live on different planes:

1. **Check if the planes intersect:** Use the existing `PlanePlane.hpp` intersection to find the intersection line $L$ between the two planes.
   - If the planes are **parallel and distinct**: no intersection → throw `NoIntersectionException`.
   - If the planes are **the same**: fall back to same-plane intersection.
2. **Intersect each object with line $L$:** Use the Linear ↔ Object intersection to find candidate points on $L$ for each object. The final intersection is the set of points that lie on **both** objects.

### 1.3 Conversion to General Conic Form

To unify intersection logic, all conic-section objects should be convertible to the general conic equation in their local 2D coordinate system:

| Object     | General Conic Coefficients $(A, B, C, D, E, F)$ |
|------------|---------------------------------------------------|
| **Ellipse** (semi-axes $a$, $b$) | $A = 1/a^2$, $B = 0$, $C = 1/b^2$, $D = 0$, $E = 0$, $F = -1$ |
| **Hyperbola** (semi-axes $a$, $b$) | $A = 1/a^2$, $B = 0$, $C = -1/b^2$, $D = 0$, $E = 0$, $F = -1$ |
| **Parabola** (focal param $p$) | $A = 1/(2p)$, $B = 0$, $C = 0$, $D = -1$, $E = 0$, $F = 0$ (or equivalent local form) |
| **Circle** (radius $r$) | $A = 1$, $B = 0$, $C = 1$, $D = 0$, $E = 0$, $F = -r^2$ |
| **Conic** | Already in general form $(A, B, C, D, E, F)$ |

---

## 2. API Design

### 2.1 Architecture: Coordinate Transformation Utilities

Create a utility to convert between $\mathbb{R}^N$ world coordinates and local 2D plane coordinates.

#### Target Location
- `include/GeometryLib/builders/intersections/ConicUtils.hpp` (new file)

```cpp
namespace GeometryLib {

/**
 * @brief Converts a point from world Rn coordinates to local 2D plane coordinates.
 * @param point The Rn point.
 * @param origin The plane's origin.
 * @param e1 First basis vector.
 * @param e2 Second basis vector.
 * @return std::pair<T, T> The (u, v) local coordinates.
 */
template <typename T, std::size_t N>
std::pair<T, T> toLocal2D(const Vector<T, N>& point, const Vector<T, N>& origin,
                          const Vector<T, N>& e1, const Vector<T, N>& e2);

/**
 * @brief Converts local 2D coordinates back to world Rn coordinates.
 */
template <typename T, std::size_t N>
Vector<T, N> toWorld(T u, T v, const Vector<T, N>& origin,
                     const Vector<T, N>& e1, const Vector<T, N>& e2);

/**
 * @brief Extracts general conic coefficients from an Ellipse in its local frame.
 */
template <typename T, std::size_t N>
std::array<T, 6> toConicCoeffs(const Ellipse<T, N>& ellipse);

/**
 * @brief Extracts general conic coefficients from a Hyperbola in its local frame.
 */
template <typename T, std::size_t N>
std::array<T, 6> toConicCoeffs(const Hyperbola<T, N>& hyperbola);

/**
 * @brief Extracts general conic coefficients from a Parabola in its local frame.
 */
template <typename T, std::size_t N>
std::array<T, 6> toConicCoeffs(const Parabola<T, N>& parabola);

/**
 * @brief Extracts general conic coefficients from a CircleObj in its local frame.
 */
template <typename T, std::size_t N>
std::array<T, 6> toConicCoeffs(const CircleObj<T, N>& circle);

} // namespace GeometryLib
```

### 2.2 Static Intersection Functions

#### Target Location
- `include/GeometryLib/builders/intersections/LinearConic.hpp` (new file)
- `include/GeometryLib/builders/intersections/CircleConic.hpp` (new file)
- `include/GeometryLib/builders/intersections/ConicConic.hpp` (new file)
- `include/GeometryLib/builders/intersections/PolygonConic.hpp` (new file)

Each file provides `intersect()` free-function overloads following the existing pattern.

#### Signatures

```cpp
namespace GeometryLib {

// --- Linear ↔ Conic-section intersections ---

// Line ↔ Ellipse
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Line<T, N>& L, const Ellipse<T, N>& E);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& E, const Line<T, N>& L);

// Line ↔ Hyperbola
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Line<T, N>& L, const Hyperbola<T, N>& H);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& H, const Line<T, N>& L);

// Line ↔ Parabola
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Line<T, N>& L, const Parabola<T, N>& P);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Parabola<T, N>& P, const Line<T, N>& L);

// Line ↔ Conic
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Line<T, N>& L, const Conic<T, N>& C);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Conic<T, N>& C, const Line<T, N>& L);

// Ray and Segment overloads follow the same pattern:
// intersect(Ray/Segment, ConicObj) and intersect(ConicObj, Ray/Segment)
// Implementation: compute Line intersection, then filter by Ray/Segment bounds.

// --- Circle ↔ Conic-section intersections ---

template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const CircleObj<T, N>& C, const Ellipse<T, N>& E);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const CircleObj<T, N>& C, const Hyperbola<T, N>& H);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const CircleObj<T, N>& C, const Parabola<T, N>& P);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const CircleObj<T, N>& C, const Conic<T, N>& K);
// Plus symmetric overloads

// --- Conic ↔ Conic intersections ---

template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& E1, const Ellipse<T, N>& E2);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& E, const Hyperbola<T, N>& H);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& E, const Parabola<T, N>& P);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Ellipse<T, N>& E, const Conic<T, N>& C);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& H1, const Hyperbola<T, N>& H2);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& H, const Parabola<T, N>& P);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Hyperbola<T, N>& H, const Conic<T, N>& C);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Parabola<T, N>& P1, const Parabola<T, N>& P2);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Parabola<T, N>& P, const Conic<T, N>& C);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Conic<T, N>& C1, const Conic<T, N>& C2);
// Plus all symmetric overloads

// --- Polygon/Triangle ↔ Conic-section intersections ---

template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Triangle<T, N>& Tri, const Ellipse<T, N>& E);
template <typename T, std::size_t N>
std::vector<Vector<T, N>> intersect(const Triangle<T, N>& Tri, const Hyperbola<T, N>& H);
// ... etc. for all Polygon/Triangle ↔ conic combinations
// Plus symmetric overloads

} // namespace GeometryLib
```

### 2.3 Dynamic Version

Extend the existing `DIntersectPoint<T, N>` class (in `include/GeometryLib/dynamic/DIntersectPoint.hpp`) with new constructors that accept dynamic conic-section objects. Alternatively, create new specialized dynamic intersection classes.

#### Approach: Extend `DIntersectPoint`

Add new constructor overloads and corresponding `update*()` methods:

```cpp
// New constructors in DIntersectPoint (or a new class DConicIntersectPoint)

// Linear ↔ Ellipse
DIntersectPoint(DLinearObj<T, N>* line, DEllipse<T, N>* ellipse, int index = 0);

// Linear ↔ Hyperbola
DIntersectPoint(DLinearObj<T, N>* line, DHyperbola<T, N>* hyperbola, int index = 0);

// Linear ↔ Parabola
DIntersectPoint(DLinearObj<T, N>* line, DParabola<T, N>* parabola, int index = 0);

// Circle ↔ Ellipse
DIntersectPoint(DCircleObj<T, N>* circle, DEllipse<T, N>* ellipse, int index = 0);

// Conic ↔ Conic (general)
DIntersectPoint(DConic2D<T, N>* conic1, DConic2D<T, N>* conic2, int index = 0);

// etc.
```

Each `update()` variant follows the existing pattern:
1. Check `exists()` on all dependencies.
2. Call the static `intersect()` function inside a try/catch.
3. Select the point by `_index`, set `exists_ = true`.
4. On exception, set `exists_ = false`.

### 2.4 Update to Intersection.hpp

Add the new intersection headers to the umbrella include file:

```cpp
// include/GeometryLib/builders/Intersection.hpp
#pragma once

#include "intersections/LinearLinear.hpp"
#include "intersections/CircleCircle.hpp"
#include "intersections/LinearCircle.hpp"
#include "intersections/PlaneLine.hpp"
#include "intersections/PlanePlane.hpp"
#include "intersections/ConicUtils.hpp"      // NEW
#include "intersections/LinearConic.hpp"     // NEW
#include "intersections/CircleConic.hpp"     // NEW
#include "intersections/ConicConic.hpp"      // NEW
#include "intersections/PolygonConic.hpp"    // NEW
```

---

## 3. Implementation Strategy

### 3.1 Core Algorithm: Plane Check and Dispatch

Every intersection function should follow this pattern:

```
function intersect(ObjectA, ObjectB):
    planeA = extractPlane(ObjectA)
    planeB = extractPlane(ObjectB)
    
    if planeA == planeB:
        // Same plane: convert to local 2D, solve, convert back
        localA = toLocal2D(ObjectA, plane)
        localB = toLocal2D(ObjectB, plane)
        localResults = solve2D(localA, localB)
        return toWorld(localResults, plane)
    else:
        // Different planes: find intersection line
        try:
            intersectionLine = intersect(planeA, planeB)
        catch PlanesParallel:
            throw NoIntersectionException
        
        // Intersect the line with each object
        ptsA = intersect(intersectionLine, ObjectA)
        ptsB = intersect(intersectionLine, ObjectB)
        
        // Find common points
        return findCommon(ptsA, ptsB)
```

### 3.2 Polynomial Solver

For Conic ↔ Conic intersections, a polynomial solver for degree ≤ 4 is required. Options:
1. Use the existing `solvers/` infrastructure (check `include/GeometryLib/solvers/`).
2. Implement a quartic solver using Ferrari's method or a numerical root-finder (e.g., companion matrix eigenvalue method or Newton-Raphson with deflation).
3. A simple approach: use the companion matrix + eigenvalue method which is robust for degree ≤ 4.

#### Target Location
- `include/GeometryLib/solvers/PolynomialSolver.hpp` (new file, if not existing)

### 3.3 Extracting the Plane from Objects

Each object needs a way to provide its embedding plane:
- `Ellipse<T, N>`: Plane from `getCenter()`, `getE1()`, `getE2()`.
- `Hyperbola<T, N>`: Plane from `getCenter()`, `getE1()`, `getE2()`.
- `Parabola<T, N>`: Plane from `getVertex()`, `getE1()`, `getE2()`.
- `Conic<T, N>`: Plane from `getCenter()`, `getE1()`, `getE2()`.
- `CircleObj<T, N>`: Plane from `getCenter()`, `getE1()`, `getE2()`.
- `Line<T, N>` (for cross-plane cases): the line itself is 1D, handle via `PlaneLine` intersection.

---

## 4. Corner Cases & Validations

1. **No intersection:** Throw `NoIntersectionException` when objects don't intersect.
2. **Same object:** Throw `AreSameObject` when both objects represent the same geometric entity (e.g., two identical ellipses).
3. **Tangent intersection:** Return a single intersection point when objects are tangent.
4. **Point not on plane:** When checking cross-plane intersections, use `PointNotOnThePlaneException` for validation.
5. **Degenerate conics:** When a `Conic` is `ConicType::Degenerate`, handle specially (it may represent a pair of lines, a single point, or empty set).
6. **Unbounded objects:** Hyperbola and Parabola are unbounded — intersection with a line may yield 0, 1, or 2 points. Intersection with another unbounded conic may yield up to 4 points.
7. **Polygon edge decomposition:** For Polygon/Triangle ↔ Conic, decompose into segments and collect all intersection points. Remove duplicates at polygon vertices.
8. **Parallel planes:** When objects live on parallel but distinct planes, throw `NoIntersectionException`.

---

## 5. Testing Plan

Add test files in `tests/builders/intersections/`:

### Static Tests

#### `LinearConicTests.cpp`
- **Line ↔ Ellipse:** Secant (2 pts), tangent (1 pt), miss (exception).
- **Ray ↔ Ellipse:** Ray hits ellipse, ray misses, ray tangent.
- **Segment ↔ Ellipse:** Segment fully inside, crossing, outside.
- **Line ↔ Hyperbola:** Hits one branch, hits both branches, through center, parallel to asymptote.
- **Line ↔ Parabola:** Secant, tangent, miss, parallel to axis.
- **Line ↔ Conic:** Test with each conic type.
- **Different planes:** Line not on conic's plane — verify plane-intersection-based approach.

#### `CircleConicTests.cpp`
- **Circle ↔ Ellipse:** 0, 1, 2, 3, 4 intersection points.
- **Circle ↔ Hyperbola:** Various configurations.
- **Circle ↔ Parabola:** Various configurations.
- **Different planes:** Cross-plane intersection tests.

#### `ConicConicTests.cpp`
- **Ellipse ↔ Ellipse:** 0, 1, 2, 3, 4 intersection points.
- **Ellipse ↔ Hyperbola:** Various configurations.
- **Parabola ↔ Parabola:** Various configurations.
- **Conic ↔ Conic:** General cases.
- **Same object detection:** Two identical conics → `AreSameObject`.

#### `PolygonConicTests.cpp`
- **Triangle ↔ Ellipse:** Edge crossing, vertex touching, no intersection.
- **Polygon ↔ Hyperbola:** Various configurations.

### Dynamic Tests
- Verify `DIntersectPoint` (or `DConicIntersectPoint`) updates correctly when conic or line dependencies change.
- Verify `exists()` returns false when intersection disappears after a dependency move.
- Verify index-based point selection for multi-point intersections.
- Verify cross-plane dynamic intersection behavior.

Use `tools/testGenerator.py` for generating reference intersection points.

---

## 6. Requirement Prompt to Create a Plan

```markdown
Role: C++ Geometry Library Expert

Task: Create a detailed, step-by-step implementation plan to add intersection calculations between all conic-section objects (Ellipse, Hyperbola, Parabola, Conic) and all existing geometric objects (Line, Ray, Segment, Circle, Polygon, Triangle), including inter-conic intersections, in both static and dynamic versions.

Instructions:
1. Create `include/GeometryLib/builders/intersections/ConicUtils.hpp` with utilities for converting between world Rn coordinates and local 2D plane coordinates, and for extracting general conic coefficients from Ellipse, Hyperbola, Parabola, CircleObj.
2. Implement a polynomial solver (degree ≤ 4) in `include/GeometryLib/solvers/PolynomialSolver.hpp` for the resultant method used in Conic ↔ Conic intersections.
3. Create `LinearConic.hpp` with `intersect()` overloads for Line/Ray/Segment ↔ Ellipse/Hyperbola/Parabola/Conic. Use the substitution-into-quadratic method in local 2D coordinates.
4. Create `CircleConic.hpp` with `intersect()` overloads for CircleObj ↔ all conic types. Convert CircleObj to general conic form and use the Conic ↔ Conic solver.
5. Create `ConicConic.hpp` with `intersect()` overloads for all pairs of conic types. Use the Sylvester resultant method to reduce to a degree-4 polynomial.
6. Create `PolygonConic.hpp` with `intersect()` overloads for Polygon/Triangle ↔ all conic types by decomposing into edge segments.
7. For every intersection function: first check if objects share the same plane. If same plane, solve in local 2D and convert back. If different planes, find the plane intersection line, intersect the line with each object, and find common points.
8. Update `include/GeometryLib/builders/Intersection.hpp` to include all new headers.
9. Extend `DIntersectPoint<T, N>` in `include/GeometryLib/dynamic/DIntersectPoint.hpp` (or create `DConicIntersectPoint`) with constructors for all new intersection combinations, following the existing try/catch + exists_ pattern.
10. Use the existing exceptions (`NoIntersectionException`, `AreSameObject`, `PointNotOnThePlaneException`) for error cases.
11. Plan comprehensive unit tests covering secant, tangent, miss, cross-plane, degenerate, and dynamic update scenarios for every object combination.
12. Adhere to the 5-lines principle and SOLID principles throughout.
```
