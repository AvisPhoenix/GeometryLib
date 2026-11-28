# Implementation Plan: 2D Hyperbola Class and Builder

> **Requirement:** [4_hyperbola.md](./4_hyperbola.md)  
> **Priority:** High  
> **Estimated Complexity:** High

---

## Overview

Add a complete hyperbola implementation to the library:
1. **`Hyperbola<T, N>`** — core N-dimensional static class.
2. **`Hyperbola2D<T>`** — 2D specialization with automatic plane basis.
3. **`DHyperbola<T, N>`** and **`DHyperbola2D<T>`** — reactive dynamic variants.
4. **`HyperbolaBuilder`** — factory function `createHyperbolaFromThreePoints`.

---

## Phase 1 — Codebase Reconnaissance

- [ ] **1.1** Read `include/GeometryLib/2-M/Ellipse.hpp` (if already implemented) — use the newly created Ellipse as the direct structural template for Hyperbola; the storage layout is nearly identical.
- [ ] **1.2** Read `include/GeometryLib/2-M/CircleObj.hpp` — verify how `e1`/`e2` plane basis is stored and used for plane-membership checks (same mechanism needed here).
- [ ] **1.3** Read `include/GeometryLib/2-M/dynamic/DEllipse.hpp` (if created) — mirror the dynamic pattern for `DHyperbola`.
- [ ] **1.4** Read `include/GeometryLib/dynamic/DNumber.hpp` — confirm the `DNumber<T>` API for `_diffDistance`.
- [ ] **1.5** Read `include/GeometryLib/Exceptions.hpp` — confirm available exception types (especially for coincident foci).
- [ ] **1.6** Read `include/GeometryLib/Config.hpp` — confirm `Real` concept.
- [ ] **1.7** Scan `tests/2-M/` for test file templates.

---

## Phase 2 — Math Implementation Design

### Key formulas

| Parameter | Formula |
|-----------|---------|
| Center `C` | `(F1 + F2) / 2` |
| `c` (linear eccentricity) | `‖F2 - F1‖ / 2` |
| `a` (semi-real axis) | `diffDistance / 2` |
| `b` (semi-imaginary axis) | `√(c² - a²)` |
| Eccentricity `e` | `c / a` (always > 1) |
| `e1` (focal axis direction) | `(F2 - F1) / ‖F2 - F1‖` |
| `e2` (conjugate axis direction) | Perpendicular to `e1` in the plane |

### Parametric equations

| Branch | Equation |
|--------|---------|
| Branch 1 (toward F1) | `P1(t) = C - a·cosh(t)·e1 + b·sinh(t)·e2` |
| Branch 2 (toward F2) | `P2(t) = C + a·cosh(t)·e1 + b·sinh(t)·e2` |

### Asymptotes (in local coordinates)

```
y = ±(b/a) x    →   global: C ± t(a·e1 + b·e2) and C ± t(a·e1 - b·e2)
```

### Containment (interior = regions containing foci)

```
|d(P, F1) - d(P, F2)| > 2a   →   isInside (in focal regions)
|d(P, F1) - d(P, F2)| ≈ 2a   →   isOnHyperbola
```

---

## Phase 3 — Static Class `Hyperbola<T, N>`

### New file: `include/GeometryLib/2-M/Hyperbola.hpp`

- [ ] **3.1** Create file with `#pragma once` and required includes.
- [ ] **3.2** Define `enum class Branch { Branch1, Branch2 };` inside the class.
- [ ] **3.3** Implement constructor `Hyperbola(f1, f2, diffDistance, e1, e2)`:
  - [ ] Validate `F1 ≠ F2`: if `‖F2-F1‖ < epsilon`, throw `std::invalid_argument`.
  - [ ] Validate `diffDistance < ‖F2-F1‖`: if `2a ≥ 2c`, throw `std::invalid_argument`.
  - [ ] Compute and store `a`, `b`, `center`, `f1`, `f2`, `e1`, `e2`.
- [ ] **3.4** Implement accessors: `getCenter()`, `getFoci()`, `getSemiMajorAxis()`, `getSemiMinorAxis()`, `getEccentricity()`, `getConstantDiff()`.
- [ ] **3.5** Implement `getPoint(T t, Branch branch)`:
  - Branch1: `C - a*cosh(t)*e1 + b*sinh(t)*e2`
  - Branch2: `C + a*cosh(t)*e1 + b*sinh(t)*e2`
  (keep ≤ 5 lines, use a sign multiplier `sign = (branch == Branch1) ? T{-1} : T{1}`).
- [ ] **3.6** Implement `isOnHyperbola(P, epsilon)`:
  - Check plane membership.
  - Return `|‖P-f1‖ - ‖P-f2‖ - 2a| < epsilon`.
- [ ] **3.7** Implement `isInside(P, epsilon)`:
  - Check plane membership.
  - Return `|‖P-f1‖ - ‖P-f2‖| > 2a + epsilon`.
- [ ] **3.8** Private helper `validateOnPlane(P, epsilon)` — same pattern as Ellipse.
- [ ] **3.9** Private helper `computeDiffDistance(P)` → `‖P-f1‖ - ‖P-f2‖`.

---

## Phase 4 — Specialization `Hyperbola2D<T>`

### New file: `include/GeometryLib/2-M/2D/Hyperbola2D.hpp`

- [ ] **4.1** `Hyperbola2D<T>` inherits from `Hyperbola<T, 2>`.
- [ ] **4.2** Constructor `Hyperbola2D(f1, f2, diffDistance)`:
  - Compute `e1 = (F2 - F1) / ‖F2 - F1‖`.
  - Compute `e2 = {-e1[1], e1[0]}` (2D perpendicular).
  - Delegate to `Hyperbola<T, 2>(f1, f2, diffDistance, e1, e2)`.

---

## Phase 5 — Dynamic Classes

### New file: `include/GeometryLib/2-M/dynamic/DHyperbola.hpp`

- [ ] **5.1** `DHyperbola<T, N>` inherits from `Hyperbola<T, N>` and `DynamicObj`.
- [ ] **5.2** Constructor stores `_f1`, `_f2`, `_diffDistance`, optional `_planePoint` and registers observers.
- [ ] **5.3** `update()`:
  - [ ] Guard all `exists()` checks; on failure `exists_ = false; return;`.
  - [ ] Guard `‖*_f2 - *_f1‖ < epsilon` → `exists_ = false`.
  - [ ] Guard `diffDistance ≥ ‖*_f2 - *_f1‖` → `exists_ = false`.
  - [ ] Recompute `e1`, `e2`, `a`, `b`, `c`, `center` and call a protected `reInit()`.
  - [ ] Set `exists_ = true`.

### New file: `include/GeometryLib/2-M/dynamic/DHyperbola2D.hpp`

- [ ] **5.4** `DHyperbola2D<T>` inherits from `Hyperbola2D<T>` and `DynamicObj`.
- [ ] **5.5** Constructor stores `_f1`, `_f2`, `_diffDistance` and registers observers.
- [ ] **5.6** `update()` mirrors `DHyperbola` without `_planePoint`.

---

## Phase 6 — Builder

### New file: `include/GeometryLib/builders/HyperbolaBuilder.hpp`

- [ ] **6.1** Implement `createHyperbolaFromThreePoints<T, N>(f1, f2, pOnHyperbola)`:
  - Compute `diffDistance = |‖pOnHyperbola - f1‖ - ‖pOnHyperbola - f2‖|`.
  - Validate: if `pOnHyperbola` is collinear with `f1, f2` → throw `std::invalid_argument`.
  - Compute `e1` from `F1→F2`, `e2` perpendicular in the `{f1, f2, pOnHyperbola}` plane.
  - Return `Hyperbola<T, N>(f1, f2, diffDistance, e1, e2)`.

---

## Phase 7 — Unit Tests

### New file: `tests/2-M/HyperbolaTests.cpp`

#### Static Tests

- [ ] **7.1** **Standard Hyperbola properties:** `f1=(-5,0)`, `f2=(5,0)`, `2a=6`. Verify `center=(0,0)`, `a=3`, `b=4`, `c=5`, eccentricity `≈ 5/3`.
- [ ] **7.2** **Point evaluation (Branch 2):** `getPoint(0, Branch2)` = `(3, 0)`. Verify `isOnHyperbola` is `true`.
- [ ] **7.3** **Point evaluation (Branch 1):** `getPoint(0, Branch1)` = `(-3, 0)`. Verify `isOnHyperbola` is `true`.
- [ ] **7.4** **`sinh`/`cosh` parametric verification:** For several `t` values, verify `|‖P-f1‖ - ‖P-f2‖| ≈ 6`.
- [ ] **7.5** **Containment (inside / focal regions):** Point `(6, 0)` (outside beyond vertex) → `isInside` true. Point `(0, 3)` (center region) → `isInside` false.
- [ ] **7.6** **Builder validation:** `createHyperbolaFromThreePoints` with vertex `(3, 0)` → same hyperbola as 7.1.
- [ ] **7.7** **Exception: F1 = F2:** Verify `std::invalid_argument`.
- [ ] **7.8** **Exception: 2a ≥ ‖F2-F1‖:** Verify `std::invalid_argument`.
- [ ] **7.9** **Exception: collinear builder point:** Verify `std::invalid_argument`.

#### Dynamic Tests

- [ ] **7.10** Construct `DHyperbola2D`, verify initial values match static.
- [ ] **7.11** Move a focal point → verify `a`, `b`, `center`, eccentricity update.
- [ ] **7.12** Set `_diffDistance ≥ ‖F2-F1‖` → verify `exists()` = `false`.
- [ ] **7.13** Move foci to coincide → verify `exists()` = `false`.
- [ ] **7.14** Verify `exists()` = `false` when any dependency does not exist.

---

## Phase 8 — Integration & Validation

- [ ] **8.1** Run full test suite — zero regressions.
- [ ] **8.2** Run `HyperbolaTests` — all pass.
- [ ] **8.3** Use `tools/testGenerator.py` to generate hyperbola points at various `t` and cross-validate the difference-distance property.
- [ ] **8.4** Ensure `cosh`/`sinh` from `<cmath>` are used correctly (no overflow for large `t`).

---

## File Change Summary

| Action | File |
|--------|------|
| **Create** | `include/GeometryLib/2-M/Hyperbola.hpp` |
| **Create** | `include/GeometryLib/2-M/2D/Hyperbola2D.hpp` |
| **Create** | `include/GeometryLib/2-M/dynamic/DHyperbola.hpp` |
| **Create** | `include/GeometryLib/2-M/dynamic/DHyperbola2D.hpp` |
| **Create** | `include/GeometryLib/builders/HyperbolaBuilder.hpp` |
| **Create** | `tests/2-M/HyperbolaTests.cpp` |
| **Modify** | `CMakeLists.txt` (add `HyperbolaTests.cpp` to test target) |

---

## Key Constraints (from AGENT.md)

- All method bodies **≤ 5 lines**.
- Validate `F1 ≠ F2` AND `2a < 2c` — both conditions must hold.
- Note the structural similarity with `Ellipse`: `b = √(c²-a²)` vs `√(a²-c²)`. Be precise.
- `DHyperbola`/`DHyperbola2D` must fully implement the `DynamicObj` pattern.
- **Building and Compiling**:
  - Use `compile.sh` (Unix) or `compile.ps1` (Windows) for a full rebuild (cleans the `build` directory and runs CMake).
  - Use `compile --update` (or `./compile.sh --update`) to quickly update changes without cleaning the build directory.
  - Add `D` (e.g., `./compile.sh D`) to build in **Debug** mode (defaults to Release).
