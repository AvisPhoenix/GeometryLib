# Implementation Plan: 2D Ellipse Class and Builder

> **Requirement:** [3_ellipse.md](./3_ellipse.md)  
> **Priority:** High  
> **Estimated Complexity:** High

---

## Overview

Add a complete ellipse implementation to the library:
1. **`Ellipse<T, N>`** — core N-dimensional static class.
2. **`Ellipse2D<T>`** — 2D specialization (N=2) with automatic plane basis.
3. **`DEllipse<T, N>`** and **`DEllipse2D<T>`** — reactive dynamic variants.
4. **`EllipseBuilder`** — factory function `createEllipseFromThreePoints`.

---

## Phase 1 — Codebase Reconnaissance

- [ ] **1.1** Read `include/GeometryLib/2-M/CircleObj.hpp` — understand how an existing 2D-object-in-N-space class stores `e1`, `e2`, center, radius; use as a structural template for `Ellipse<T, N>`.
- [ ] **1.2** Read `include/GeometryLib/2-M/dynamic/DCircle.hpp` — understand how the dynamic circle wraps `CircleObj` and integrates with `DynamicObj`; mirror this pattern for `DEllipse`.
- [ ] **1.3** Read `include/GeometryLib/2-M/2D/` directory — inspect an existing 2D specialization (e.g., `Circle2D.hpp`) to understand the pattern for `Ellipse2D<T>`.
- [ ] **1.4** Read `include/GeometryLib/dynamic/DNumber.hpp` — understand the `DNumber<T>` type used for `_sumDistance`.
- [ ] **1.5** Read `include/GeometryLib/dynamic/DynamicObj.hpp` — review the `exists_` pattern and observer registration.
- [ ] **1.6** Read `include/GeometryLib/Exceptions.hpp` — verify `PointNotOnThePlaneException` and identify what exception to use for `ItIsALineException`.
- [ ] **1.7** Read `include/GeometryLib/builders/Circle.hpp` — review the existing Circle builder as a structural model for `EllipseBuilder`.
- [ ] **1.8** Read `include/GeometryLib/Config.hpp` — check the `Real` concept/type constraint used in templates.
- [ ] **1.9** Look at `tests/2-M/` for any existing test file to use as a template for the new `EllipseTests.cpp`.

---

## Phase 2 — Math Implementation Design

### Key formulas

| Parameter | Formula |
|-----------|---------|
| Center `C` | `(F1 + F2) / 2` |
| `c` (linear eccentricity) | `‖F2 - F1‖ / 2` |
| `a` (semi-major) | `sumDistance / 2` |
| `b` (semi-minor) | `√(a² - c²)` |
| Eccentricity `e` | `c / a` |
| `e1` (major axis direction) | `(F2 - F1) / ‖F2 - F1‖` (or arbitrary if `F1 == F2`) |
| `e2` (minor axis direction) | Perpendicular to `e1` in the plane |
| Point at angle `θ` | `C + a·cos(θ)·e1 + b·sin(θ)·e2` |
| Area | `π·a·b` |
| Perimeter (Ramanujan 2) | `π[3(a+b) - √((3a+b)(a+3b))]` |

**Containment check (N-dim):** For point `P`, verify it is on the plane, then compute local coords `(u, v) = (P-C)·e1, (P-C)·e2`. The point is inside if `(u/a)² + (v/b)² < 1` (strictly), on perimeter if `≈ 1`, outside if `> 1`.

---

## Phase 3 — Static Class `Ellipse<T, N>`

### New file: `include/GeometryLib/2-M/Ellipse.hpp`

- [ ] **3.1** Create file with `#pragma once` and required includes (`Vector.hpp`, `Config.hpp`, `Exceptions.hpp`).
- [ ] **3.2** Implement constructor `Ellipse(f1, f2, sumDistance, e1, e2)`:
  - [ ] Validate `sumDistance > ‖F2 - F1‖`; throw `std::invalid_argument` otherwise.
  - [ ] Compute and store `a`, `b`, `center`, `f1`, `f2`, `e1`, `e2`.
- [ ] **3.3** Implement accessors: `getCenter()`, `getFoci()`, `getSemiMajorAxis()`, `getSemiMinorAxis()`, `getEccentricity()`, `getConstantSum()`.
- [ ] **3.4** Implement `getPoint(T theta)` — returns `C + a*cos(θ)*e1 + b*sin(θ)*e2` (keep ≤ 5 lines).
- [ ] **3.5** Implement `getArea()` — returns `π*a*b`.
- [ ] **3.6** Implement `getPerimeter()` — Ramanujan's second approximation. Extract the `h` and root terms as local variables.
- [ ] **3.7** Implement `isOnPerimeter(P, epsilon)` — check plane, compute local coords, return `||(u/a)²+(v/b)²-1| < epsilon`.
- [ ] **3.8** Implement `isInside(P, epsilon)` — check plane, return `(u/a)²+(v/b)² < 1 - epsilon`.
- [ ] **3.9** Implement `contains(P, epsilon)` — delegates to `isOnPerimeter || isInside`.
- [ ] **3.10** Add private helper `getLocalCoords(P)` → `{u, v}` used by containment methods (reduce duplication).
- [ ] **3.11** Add private helper `validateOnPlane(P, epsilon)` → throws `PointNotOnThePlaneException` if point is off-plane.

---

## Phase 4 — Specialization `Ellipse2D<T>`

### New file: `include/GeometryLib/2-M/2D/Ellipse2D.hpp`

- [ ] **4.1** Create file; `Ellipse2D<T>` inherits from `Ellipse<T, 2>`.
- [ ] **4.2** Constructor `Ellipse2D(f1, f2, sumDistance)`:
  - Auto-compute `e1` from `(F2 - F1)` direction (or a default for coincident foci).
  - Auto-compute `e2` as the 2D perpendicular of `e1`: `e2 = {-e1[1], e1[0]}`.
  - Delegate to `Ellipse<T, 2>(f1, f2, sumDistance, e1, e2)`.

---

## Phase 5 — Dynamic Classes

### New file: `include/GeometryLib/2-M/dynamic/DEllipse.hpp`

- [ ] **5.1** `DEllipse<T, N>` inherits from `Ellipse<T, N>` and `DynamicObj`.
- [ ] **5.2** Constructor stores `_f1`, `_f2`, `_sumDistance`, optional `_planePoint` and registers as observer.
- [ ] **5.3** `update()` — guard all dependencies with `exists()` checks; if any fail, `exists_ = false; return;`.
- [ ] **5.4** Recompute ellipse parameters (e1, e2 from foci, a, b, c) and call a protected `reInit()` method or re-assign the base fields.
- [ ] **5.5** If `sumDistance ≤ ‖F2-F1‖`, set `exists_ = false`.

### New file: `include/GeometryLib/2-M/dynamic/DEllipse2D.hpp`

- [ ] **5.6** `DEllipse2D<T>` inherits from `Ellipse2D<T>` and `DynamicObj` (or mirrors `DEllipse` for N=2).
- [ ] **5.7** Constructor stores `_f1`, `_f2`, `_sumDistance` and registers as observer.
- [ ] **5.8** `update()` mirrors `DEllipse<T, N>` logic but without `_planePoint`.

---

## Phase 6 — Builder

### New file: `include/GeometryLib/builders/EllipseBuilder.hpp`

- [ ] **6.1** Implement `createEllipseFromThreePoints<T, N>(f1, f2, pOnEllipse)`:
  - Compute `sumDistance = ‖pOnEllipse - f1‖ + ‖pOnEllipse - f2‖`.
  - Validate: if `pOnEllipse` lies on the line segment `F1F2` → throw `std::invalid_argument` (degenerate / line segment).
  - Compute `e1` from `F1→F2`, `e2` as a perpendicular in the plane defined by `{f1, f2, pOnEllipse}`.
  - Return `Ellipse<T, N>(f1, f2, sumDistance, e1, e2)`.

---

## Phase 7 — Unit Tests

### New file: `tests/2-M/EllipseTests.cpp`

#### Static Tests

- [ ] **7.1** **Standard Ellipse:** Construct with `f1=(-3,0)`, `f2=(3,0)`, `2a=10`. Verify `center=(0,0)`, `a=5`, `b=4`, `c=3`.
- [ ] **7.2** **Area:** Verify `getArea() ≈ π*5*4`.
- [ ] **7.3** **Perimeter:** Verify `getPerimeter()` is close to a known reference value.
- [ ] **7.4** **Vertex on perimeter:** `getPoint(0) = (5, 0)` → `isOnPerimeter` returns `true`.
- [ ] **7.5** **Co-vertex on perimeter:** `getPoint(π/2) = (0, 4)` → `isOnPerimeter` returns `true`.
- [ ] **7.6** **Interior point:** `(0, 0)` (center) → `isInside` returns `true`.
- [ ] **7.7** **Exterior point:** `(6, 0)` → neither `isInside` nor `isOnPerimeter`.
- [ ] **7.8** **Builder:** `createEllipseFromThreePoints` with vertex `(5, 0)` → verify same ellipse as test 7.1.
- [ ] **7.9** **Exception: 2a < dist(f1, f2):** Verify `std::invalid_argument`.
- [ ] **7.10** **Circle equivalence:** Construct with `f1 = f2 = (0,0)`, `sumDistance = 2*R`. Verify `b == a == R`, area = `π*R²`.
- [ ] **7.11** **N-dimensional (3D):** Construct in a 3D plane; verify points lie in the plane.

#### Dynamic Tests

- [ ] **7.12** Construct `DEllipse2D`, verify matches static.
- [ ] **7.13** Move a focal point → verify center, `a`, `b` update.
- [ ] **7.14** Change `_sumDistance` to below focal distance → verify `exists()` becomes `false`.
- [ ] **7.15** Restore valid `_sumDistance` → verify `exists()` returns `true` and values re-compute.

---

## Phase 8 — Integration & Validation

- [ ] **8.1** Run full test suite — zero regressions.
- [ ] **8.2** Run `EllipseTests` — all pass.
- [ ] **8.3** Use `tools/testGenerator.py` to generate ellipse points and cross-validate `isOnPerimeter`.
- [ ] **8.4** Check for build warnings — no implicit conversions; templates instantiate cleanly.

---

## File Change Summary

| Action | File |
|--------|------|
| **Create** | `include/GeometryLib/2-M/Ellipse.hpp` |
| **Create** | `include/GeometryLib/2-M/2D/Ellipse2D.hpp` |
| **Create** | `include/GeometryLib/2-M/dynamic/DEllipse.hpp` |
| **Create** | `include/GeometryLib/2-M/dynamic/DEllipse2D.hpp` |
| **Create** | `include/GeometryLib/builders/EllipseBuilder.hpp` |
| **Create** | `tests/2-M/EllipseTests.cpp` |
| **Modify** | `CMakeLists.txt` (add `EllipseTests.cpp` to test target) |

---

## Key Constraints (from AGENT.md)

- All method bodies **≤ 5 lines**; use private helpers aggressively.
- The `DynamicObj` pattern (`exists_`, observer registration) must be correctly applied.
- Ramanujan's perimeter approximation is required (not the standard elliptic integral).
- Template parameter `T` is constrained by `Real` concept (see `Config.hpp`).
