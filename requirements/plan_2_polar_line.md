# Implementation Plan: Polar Line of a Circle and a Point

> **Requirement:** [2_polar_line.md](./2_polar_line.md)  
> **Priority:** High  
> **Estimated Complexity:** Medium

---

## Overview

Add polar line computation to the library in two forms:
1. A **static builder class** `PolarLineFromCircleBuilder<T, N>` given a `CircleObj<T, N>` class and `Vector<T, N>` to build a `Line<T, N>`.
2. A **dynamic class** `DPolarLine<T, N>` that updates reactively when its circle or point dependencies change.

---

## Phase 1 — Codebase Reconnaissance

- [ ] **1.1** Read `include/GeometryLib/2-M/CircleObj.hpp` — understand existing members, plane basis vectors `e1`/`e2`, center, and radius fields. Identify any existing plane-check utilities.
- [ ] **1.2** Read `include/GeometryLib/builders/Linear.hpp` — Understand where to add a builder class.
- [ ] **1.3** Read `include/GeometryLib/2-M/dynamic/DCircleObj.hpp` — understand the interface exposed by the dynamic circle wrapper.
- [ ] **1.4** Read `include/GeometryLib/1-M/` directory to locate the `Line<T, N>` class and its constructor signature (start point + end point, or direction-based).
- [ ] **1.5** Read `include/GeometryLib/1-M/dynamic/DLine.hpp` — understand the `DLine<T, N>` class to use as the base for `DPolarLine`.
- [ ] **1.6** Read `include/GeometryLib/dynamic/Point.hpp` — confirm the `Point<T, N>` type used as a dependency pointer.
- [ ] **1.7** Read `include/GeometryLib/Exceptions.hpp` — confirm `PointNotOnThePlaneException` and understand how it is constructed and thrown.
- [ ] **1.8** Scan `tests/builders/LinearTests.cpp` — understand test fixtures, naming conventions, and existing builders test structure.

---

## Phase 2 — Math Implementation Design

The polar line formula for a circle with center `O`, basis vectors `e1, e2`, and radius `R`:

```
v      = P - O                       // vector from center to query point
x      = v · e1                      // local coordinate along e1
y      = v · e2                      // local coordinate along e2
Q      = O + (R² / ‖v‖²) * v        // closest point on polar line to center
u_dir  = -y * e1 + x * e2           // perpendicular direction in the plane
u      = u_dir / ‖u_dir‖            // normalized direction (‖u_dir‖ = ‖v‖)
Line   = Line<T, N>(Q, Q + u)       // polar line object
```

**Plane validation:** Check that the components of `v` outside the plane spanned by `e1, e2` are negligible (i.e., `v - x*e1 - y*e2` has magnitude < epsilon).

---

## Phase 3 — Static Builder Class (`PolarLineFromCircleBuilder<T, N>`)

### File: `include/GeometryLib/builders/Linear.hpp`

- [ ] **3.1** Add the class skeleton:
  ```cpp
  #pragma once
  #include <GeometryLib/1-M/Line.hpp>
  #include <GeometryLib/2-M/CircleObj.hpp>
  #include <GeometryLib/Vector.hpp>

  template <typename T, std::size_t N>
  class PolarLineFromCircleBuilder {
  public:
      PolarLineFromCircleBuilder(const CircleObj<T, N>& circle, const Vector<T, N>& point, T epsilon = T{1e-9});
      Line<T,N> build() const;
  private:
      CircleObj<T, N>* _circle;
      Vector<T, N>* _point;
  };
  ```
- [ ] **3.2** Implement constructor
- [ ] **3.3** Implement respecting the 5-lines rule — extract private helpers:
  - [ ] **3.3.1** Private helper `validatePointOnPlane(v, epsilon)` → extracts `x, y`, computes residual, throws `PointNotOnThePlaneException` if `‖v - x*e1 - y*e2‖ > epsilon`.
  - [ ] **3.3.2** Private helper `computePolarPoint(v)` → returns `Q = O + (R²/‖v‖²)*v`.
  - [ ] **3.3.3** Private helper `computePolarDirection(x, y)` → returns normalized `u = (-y*e1 + x*e2) / ‖v‖`.
  - [ ] **3.3.4** The main method body: validates, computes `Q` and `u`, returns `Line<T, N>(Q, Q + u)`.
- [ ] **3.4** Center coincidence: if `‖v‖ < epsilon`, throw `std::invalid_argument` ("Point is at the center of the circle; polar line is undefined.").

---

## Phase 4 — Dynamic Class (`DPolarLine<T, N>`)

### New file: `include/GeometryLib/1-M/dynamic/DPolarLine.hpp`

- [ ] **4.1** Create the file following the pattern of existing dynamic 2-M classes (e.g., `DCircle.hpp`, `DPlane.hpp`).
- [ ] **4.2** Class skeleton:
  ```cpp
  #pragma once
  #include <GeometryLib/1-M/dynamic/DLine.hpp>
  #include <GeometryLib/2-M/dynamic/DCircleObj.hpp>
  #include <GeometryLib/dynamic/Point.hpp>

  template <typename T, std::size_t N>
  class DPolarLine : public DLine<T, N> {
  public:
      DPolarLine(DCircleObj<T, N>* circle, Point<T, N>* point);
      void update() override;
  private:
      DCircleObj<T, N>* _circle;
      Point<T, N>*      _point;
  };
  ```
- [ ] **4.3** Implement `update()` following the 5-lines rule:
  - [ ] Guard: if `!_circle->exists() || !_point->exists()` → `exists_ = false; return;`
  - [ ] Compute `v = *_point - _circle->getCenter()`.
  - [ ] Guard: if `‖v‖ < epsilon` → `exists_ = false; return;`
  - [ ] Compute local coords, check plane alignment (set `exists_ = false` if off-plane).
  - [ ] On success: update internal `DLine` state and set `exists_ = true`.
- [ ] **4.4** Constructor: store pointers and register as observer of both `_circle` and `_point`.

---

## Phase 5 — Unit Tests

#### Static Tests

### File: `tests/builders/LinearTests.cpp`

- [ ] **5.1** **Point on perimeter:** Pick `P` on the circle at angle 0 (i.e., `P = O + R*e1`). Verify the returned polar line is tangent to the circle at `P` (i.e., `Q == P` and the line is perpendicular to `O→P`).
- [ ] **5.2** **Point outside circle:** Pick an exterior point. Verify the polar line is a secant — the two tangent lines from `P` touch the circle at points that lie on the polar line.
- [ ] **5.3** **Point inside circle:** Pick an interior point. Verify the polar line is outside the circle (distance from center to line > R).
- [ ] **5.4** **Point at center:** Verify `std::invalid_argument` is thrown.
- [ ] **5.5** **Point not on plane:** For a circle in 3D, offset the query point along the normal direction. Verify `PointNotOnThePlaneException` is thrown.
- [ ] **5.6** **N-Dimensional circle (3D):** Construct a circle in a 3D plane and verify the polar line lies correctly in that plane.
- [ ] **5.7** **Geometric duality check:** Verify that if `P` is the pole, then the polar line of any point `Q` on the polar line passes through `P` (pole-polar duality).

#### Dynamic Tests

### File: `tests/1-M/dynamic/DPolarLineTests.cpp`

- [ ] **5.8** Construct `DPolarLine` and verify initial values match static computation.
- [ ] **5.9** Move the query point along the circle plane → verify the polar line updates correctly.
- [ ] **5.10** Verify `exists()` is `false` when the query `Point` does not exist.
- [ ] **5.11** Verify `exists()` is `false` when the `DCircleObj` does not exist.
- [ ] **5.12** Move the query point to the center → verify `exists()` becomes `false`.
- [ ] **5.13** Move the query point off the circle's plane → verify `exists()` becomes `false`.

---

## Phase 6 — Integration & Validation

- [ ] **6.1** Run the full test suite and confirm **zero regressions**.
- [ ] **6.2** Run `CircleTests` specifically and ensure all new tests pass.
- [ ] **6.3** Use `tools/testGenerator.py` to verify the pole-polar duality property numerically.
- [ ] **6.4** Check that the returned `Line<T, N>` is well-formed: its direction vector has unit length and `Q` satisfies the polar formula.

---

## File Change Summary

| Action | File |
|--------|------|
| **Modify** | `include/GeometryLib/builders/Linear.hpp` |
| **Create** | `include/GeometryLib/1-M/dynamic/DPolarLine.hpp` |
| **Modify** | `tests/builders/LinearTests.cpp` |
| **Create** | `tests/1-M/dynamic/DPolarLineTests.cpp` |

---

## Key Constraints (from AGENT.md)

- All method bodies must remain **≤ 5 lines**; extract helpers as private methods.
- Run existing tests before and after changes.
- `DPolarLine` must support the full `DynamicObj` interface.
- Verify that `u_dir` normalization is correct (`‖u_dir‖ = ‖v‖`) and handle near-zero `‖v‖` safely.
