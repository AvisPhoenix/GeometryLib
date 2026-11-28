# Implementation Plan: Barycentric Coordinates of a Point on a Triangle

> **Requirement:** [1_barycentric_coordinates.md](./1_barycentric_coordinates.md)  
> **Priority:** High  
> **Estimated Complexity:** Medium

---

## Overview

Add barycentric coordinate computation to the library in two forms:
1. A **static method** `getBarycentricCoordinates()` on the existing `Triangle<T, N>` class.
2. A **dynamic class** `DBarycentricCoordinates<T, N>` that reacts to changes in dynamic dependencies.

---

## Phase 1 — Codebase Reconnaissance

- [ ] **1.1** Read `include/GeometryLib/2-M/Triangle.hpp` — understand existing members, private fields, and any helper utilities already available (e.g., edge vectors, existing validation logic).
- [ ] **1.2** Read `include/GeometryLib/2-M/dynamic/DTriangle.hpp` — understand how `DTriangle<T, N>` is structured and what interface it exposes.
- [ ] **1.3** Read `include/GeometryLib/dynamic/DVector.hpp` — understand `DVector<T, 3>` inheritance pattern to mirror for `DBarycentricCoordinates`.
- [ ] **1.4** Read `include/GeometryLib/dynamic/DynamicObj.hpp` and `DynamicLogic.hpp` — understand the `exists_` pattern and how `update()` should integrate.
- [ ] **1.5** Read `include/GeometryLib/Exceptions.hpp` — confirm `PointNotOnThePlaneException` exists and understand the degenerate exception type to use.
- [ ] **1.6** Read `include/GeometryLib/dynamic/Point.hpp` — confirm the `Point<T, N>` type used as dependency pointer.
- [ ] **1.7** Scan `tests/2-M/PolygonTests.cpp` — understand test structure, fixtures, and naming conventions used for other Triangle tests.

---

## Phase 2 — Math Implementation Design

The computation uses the **normal equations** to solve the N-dimensional least-squares system:

```
e1 = v1 - v0,  e2 = v2 - v0,  v = P - v0
A = [e1 | e2]  (N×2 matrix)
A^T A λ = A^T v  →  solve 2×2 system via Cramer's rule
```

Scalars to compute:
| Symbol | Expression |
|--------|------------|
| `a` | `e1 · e1` |
| `b` | `e1 · e2` |
| `c` | `e2 · e2` |
| `d` | `e1 · v` |
| `e` | `e2 · v` |
| `D` | `a*c - b*b` |
| `λ1` | `(d*c - b*e) / D` |
| `λ2` | `(a*e - b*d) / D` |
| `λ0` | `1 - λ1 - λ2` |

**Plane validation:** After computing `λ`, reconstruct `P' = λ0*v0 + λ1*v1 + λ2*v2` and verify `‖P - P'‖ < epsilon`.

---

## Phase 3 — Static Method (`Triangle<T, N>`)

### File: `include/GeometryLib/2-M/Triangle.hpp`

- [ ] **3.1** Add the public method declaration:
  ```cpp
  Vector<T, 3> getBarycentricCoordinates(const Vector<T, N>& point, T epsilon = T{1e-9}) const;
  ```
- [ ] **3.2** Implement the method (respecting the 5-lines rule — extract private helpers):
  - [ ] **3.2.1** Private helper `computeGramMatrix()` → returns `{a, b, c}` (dot products of edges).
  - [ ] **3.2.2** Private helper `solveCramer(a, b, c, d, e, D)` → returns `{λ1, λ2}` or throws on degenerate `D`.
  - [ ] **3.2.3** Private helper `validateOnPlane(P, coords, epsilon)` → throws `PointNotOnThePlaneException` if residual is too large.
  - [ ] **3.2.4** The main method body orchestrates helpers and returns `Vector<T, 3>{λ0, λ1, λ2}`.
- [ ] **3.3** Degenerate case: If `|D| < epsilon`, throw the appropriate degenerate exception (check `Exceptions.hpp` for the right type, e.g., `std::runtime_error` with a descriptive message, or a dedicated `DegenerateTriangleException` if it exists).

---

## Phase 4 — Dynamic Class (`DBarycentricCoordinates<T, N>`)

### New file: `include/GeometryLib/2-M/dynamic/DBarycentricCoordinates.hpp`

- [ ] **4.1** Create the file from scratch following the template pattern of existing dynamic classes (e.g., `DPlane.hpp`, `DCircle.hpp`).
- [ ] **4.2** Class skeleton:
  ```cpp
  #pragma once
  #include <GeometryLib/2-M/dynamic/DTriangle.hpp>
  #include <GeometryLib/dynamic/DVector.hpp>
  #include <GeometryLib/dynamic/Point.hpp>

  template <typename T, std::size_t N>
  class DBarycentricCoordinates : public DVector<T, 3> {
  public:
      DBarycentricCoordinates(DTriangle<T, N>* triangle, Point<T, N>* point);
      void update() override;
  private:
      DTriangle<T, N>* _triangle;
      Point<T, N>*     _point;
  };
  ```
- [ ] **4.3** Implement `update()` following the 5-lines rule with extracted helpers:
  - [ ] Guard: if `!_triangle->exists() || !_point->exists()` → `exists_ = false; return;`
  - [ ] Call `_triangle->getBarycentricCoordinates(*_point, epsilon)` inside a try/catch.
  - [ ] On success: store the result and set `exists_ = true`.
  - [ ] On exception (plane mismatch or degeneracy): set `exists_ = false`.
- [ ] **4.4** Constructor: store the two pointers and register `this` as an observer of both dependencies (follow the pattern in `DPlane.hpp` or similar).

---

## Phase 5 — Unit Tests

### File: `tests/2-M/PolygonTests.cpp`

#### Static Tests

- [ ] **5.1** **Vertex point v0:** Construct triangle, query `v0`. Expect `(1, 0, 0)`.
- [ ] **5.2** **Vertex point v1:** Query `v1`. Expect `(0, 1, 0)`.
- [ ] **5.3** **Vertex point v2:** Query `v2`. Expect `(0, 0, 1)`.
- [ ] **5.4** **Edge midpoint (v0+v1)/2:** Expect `(0.5, 0.5, 0.0)`.
- [ ] **5.5** **Centroid (v0+v1+v2)/3:** Expect `(1/3, 1/3, 1/3)`.
- [ ] **5.6** **Exterior point:** Pick a point outside the triangle; verify at least one coordinate is negative; verify the coordinates still sum to 1.
- [ ] **5.7** **Point not on plane (3D):** Use a 3D triangle and a point with a Z-offset. Verify `PointNotOnThePlaneException` is thrown.
- [ ] **5.8** **Point not on plane (4D):** Repeat for a 4D triangle.
- [ ] **5.9** **Degenerate triangle (collinear vertices):** Construct a triangle where v0, v1, v2 are collinear. Verify an exception is thrown.

#### Dynamic Tests

- [ ] **5.10** Construct `DBarycentricCoordinates` with a live `DTriangle` and `Point`. Verify initial values match static computation.
- [ ] **5.11** Move the query point to a vertex → verify coordinates update to `(1, 0, 0)`.
- [ ] **5.12** Verify `exists()` is `false` when the query `Point` does not exist.
- [ ] **5.13** Verify `exists()` is `false` when the `DTriangle` does not exist.
- [ ] **5.14** Move the query point off the triangle's plane → verify `exists()` becomes `false`.
- [ ] **5.15** Move a triangle vertex to make the triangle collinear → verify `exists()` becomes `false`.

---

## Phase 6 — Integration & Validation

- [ ] **6.1** Run the full test suite (`./compile.sh && cd build && ctest`) and confirm **zero regressions**.
- [ ] **6.2** Specifically run `PolygonTests` and ensure all new tests pass.
- [ ] **6.3** Use `tools/testGenerator.py` to cross-validate numerical results for centroid, edge midpoint, and exterior point coordinates.
- [ ] **6.4** Check build warnings for the new files — ensure no implicit conversions or missing includes.

---

## File Change Summary

| Action | File |
|--------|------|
| **Modify** | `include/GeometryLib/2-M/Triangle.hpp` |
| **Create** | `include/GeometryLib/2-M/dynamic/DBarycentricCoordinates.hpp` |
| **Modify** | `tests/2-M/PolygonTests.cpp` |

---

## Key Constraints (from AGENT.md)

- All method bodies must remain **≤ 5 lines**; extract helpers as private methods.
- Run existing tests before committing any change to detect regressions early.
- `DBarycentricCoordinates` must support the `DynamicObj` interface (`exists_`, `update()`).
