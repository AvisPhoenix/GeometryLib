# Implementation Plan: 2D Parabola Class

> **Requirement:** [5_parabola.md](./5_parabola.md)  
> **Priority:** High  
> **Estimated Complexity:** Medium-High

---

## Overview

Add a complete parabola implementation to the library:
1. **`Parabola<T, N>`** — core N-dimensional static class (focus + directrix).
2. **`Parabola2D<T>`** — 2D specialization (thin wrapper, no extra logic needed).
3. **`DParabola<T, N>`** and **`DParabola2D<T>`** — reactive dynamic variants.

---

## Phase 1 — Codebase Reconnaissance

- [ ] **1.1** Read `include/GeometryLib/1-M/` — locate `Line<T, N>` class and understand: constructor, `getProjection(point)` method, and direction/point representation.
- [ ] **1.2** Read `include/GeometryLib/1-M/dynamic/DLine.hpp` — understand `DLine<T, N>` used as `_directrix` in `DParabola`.
- [ ] **1.3** Read `include/GeometryLib/2-M/CircleObj.hpp` — review how plane basis `e1`/`e2` and plane-membership checks are structured; mirror for `Parabola`.
- [ ] **1.4** Read `include/GeometryLib/dynamic/Point.hpp` — confirm `Point<T, N>` API for `_focus` pointer.
- [ ] **1.5** Read `include/GeometryLib/dynamic/DynamicObj.hpp` — confirm `exists_` and observer registration pattern.
- [ ] **1.6** Read `include/GeometryLib/Exceptions.hpp` — check for `PointNotOnThePlaneException` and any existing degenerate exception type.
- [ ] **1.7** Read `include/GeometryLib/Config.hpp` — confirm the `Real` concept constraint.
- [ ] **1.8** Scan `tests/2-M/` for a test file template for `ParabolaTests.cpp`.

---

## Phase 2 — Math Implementation Design

### Key formulas

```
Vp  = L.getProjection(F)         // projection of focus onto directrix
V   = (F + Vp) / 2              // vertex (midpoint)
p   = ‖F - Vp‖                  // focal parameter (focus-to-directrix distance)
e1  = (F - Vp) / p              // axis-of-symmetry unit vector
e2  = L.getDirection()          // directrix direction (already a unit vector)
```

**Parametric point** (parameter `t` = displacement along directrix direction):
```
P(t) = V + (t²/2p)·e1 + t·e2
```

**Membership check:** `d(P, F) = d(P, L)`
```
d(P, F) = ‖P - F‖
d(P, L) = ‖P - L.getProjection(P)‖
|d(P, F) - d(P, L)| < epsilon  →  isOnParabola
```

**Interior check:** Point is "inside" (in the region containing the focus) if:
```
d(P, F) < d(P, L)
```

---

## Phase 3 — Static Class `Parabola<T, N>`

### New file: `include/GeometryLib/2-M/Parabola.hpp`

- [ ] **3.1** Create file with `#pragma once` and required includes (`Vector.hpp`, `Line.hpp` from 1-M, `Config.hpp`, `Exceptions.hpp`).
- [ ] **3.2** Implement constructor `Parabola(const Vector<T,N>& focus, const Line<T,N>& directrix)`:
  - [ ] Compute `Vp = directrix.getProjection(focus)`.
  - [ ] Compute `p = ‖focus - Vp‖`; if `p < epsilon`, throw `std::invalid_argument` ("Focus lies on the directrix; parabola is degenerate.").
  - [ ] Compute `vertex = (focus + Vp) / 2`.
  - [ ] Compute `e1 = (focus - Vp) / p` and `e2 = directrix.getDirection()`.
  - [ ] Store `focus`, `directrix`, `vertex`, `p`, `e1`, `e2`.
- [ ] **3.3** Implement `getFocus()`, `getDirectrix()`, `getVertex()`, `getFocalParameter()` — simple returns.
- [ ] **3.4** Implement `getPoint(T t)`:
  ```cpp
  return vertex + (t*t / (2*p)) * e1 + t * e2;
  ```
- [ ] **3.5** Implement `isOnParabola(P, epsilon)`:
  - [ ] Private helper `distToDirectrix(P)` → `‖P - directrix.getProjection(P)‖`.
  - [ ] Return `|‖P - focus‖ - distToDirectrix(P)| < epsilon`.
- [ ] **3.6** Implement `isInside(P, epsilon)`:
  - [ ] Return `‖P - focus‖ + epsilon < distToDirectrix(P)`.
- [ ] **3.7** Add private helper `validateOnPlane(P, epsilon)` — verify point lies in the plane spanned by `e1`, `e2` through `vertex`; return `false` (or throw) if not.

> **Note:** For N-dimensional `isOnParabola`/`isInside`, no plane-membership throw is required — simply return `false` for off-plane points per the requirement.

---

## Phase 4 — Specialization `Parabola2D<T>`

### New file: `include/GeometryLib/2-M/2D/Parabola2D.hpp`

- [ ] **4.1** `Parabola2D<T>` inherits from `Parabola<T, 2>`.
- [ ] **4.2** Constructor is a one-liner delegation:
  ```cpp
  Parabola2D(const Vector<T, 2>& focus, const Line<T, 2>& directrix)
      : Parabola<T, 2>(focus, directrix) {}
  ```
  (This matches the requirement exactly — no extra logic needed.)

---

## Phase 5 — Dynamic Classes

### New file: `include/GeometryLib/2-M/dynamic/DParabola.hpp`

- [ ] **5.1** `DParabola<T, N>` inherits from `Parabola<T, N>` and `DynamicObj`.
- [ ] **5.2** Constructor stores `_focus` (`Point<T, N>*`) and `_directrix` (`DLine<T, N>*`), registers observers.
- [ ] **5.3** `update()`:
  - [ ] Guard: `!_focus->exists() || !_directrix->exists()` → `exists_ = false; return;`
  - [ ] Try to recompute: `Vp = _directrix->getProjection(*_focus)`, `p = ‖*_focus - Vp‖`.
  - [ ] If `p < epsilon` → `exists_ = false; return;`
  - [ ] Recompute `vertex`, `e1`, `e2` and update base class fields via a protected `reInit()`.
  - [ ] Set `exists_ = true`.

### New file: `include/GeometryLib/2-M/dynamic/DParabola2D.hpp`

- [ ] **5.4** `DParabola2D<T>` inherits from `Parabola2D<T>` and `DynamicObj`.
- [ ] **5.5** Constructor stores `_focus` (`Point<T, 2>*`) and `_directrix` (`DLine<T, 2>*`), registers observers.
- [ ] **5.6** `update()` is identical in logic to `DParabola<T, N>::update()`.

---

## Phase 6 — Unit Tests

### New file: `tests/2-M/ParabolaTests.cpp`

#### Static Tests

- [ ] **6.1** **Properties:** Focus `(0, 1)`, directrix `y = -1` (i.e., `Line` along X-axis at `y=-1`). Verify `vertex=(0,0)`, `p=2`, `e1=(0,1)`, `e2=(1,0)`.
- [ ] **6.2** **`getPoint(t)` parametric:** `getPoint(2)` should be `(2, 1)`. Verify `d(P, F) = d(P, L) = 2`.
- [ ] **6.3** **`isOnParabola` for generated points:** Generate 5 points via `getPoint(t)` for various `t`; all should return `true`.
- [ ] **6.4** **Focus is inside:** `isInside(focus)` returns `true` (distance to focus is 0 < distance to directrix = p).
- [ ] **6.5** **Point on directrix is outside:** Pick `P` with `y = -1` → `isInside` returns `false`.
- [ ] **6.6** **Degeneracy exception:** Focus on directrix → `std::invalid_argument` thrown.
- [ ] **6.7** **N-dimensional (3D):** Construct a 3D parabola in a tilted plane; verify generated points satisfy `d(P,F) = d(P,L)`.

#### Dynamic Tests

- [ ] **6.8** Construct `DParabola2D`, verify initial values match static.
- [ ] **6.9** Move the focus point → verify vertex, `p`, `e1` update correctly.
- [ ] **6.10** Move the directrix → verify vertex and `e2` update correctly.
- [ ] **6.11** Move focus onto the directrix → verify `exists()` becomes `false`.
- [ ] **6.12** Verify `exists()` = `false` when `_focus` does not exist.
- [ ] **6.13** Verify `exists()` = `false` when `_directrix` does not exist.

---

## Phase 7 — Integration & Validation

- [ ] **7.1** Run full test suite — zero regressions.
- [ ] **7.2** Run `ParabolaTests` — all pass.
- [ ] **7.3** Use `tools/testGenerator.py` to generate parabola points and cross-validate `d(P,F) = d(P,L)` numerically.
- [ ] **7.4** Confirm `Line<T, N>::getProjection()` is the right method name (check the Line class API during Phase 1).

---

## File Change Summary

| Action | File |
|--------|------|
| **Create** | `include/GeometryLib/2-M/Parabola.hpp` |
| **Create** | `include/GeometryLib/2-M/2D/Parabola2D.hpp` |
| **Create** | `include/GeometryLib/2-M/dynamic/DParabola.hpp` |
| **Create** | `include/GeometryLib/2-M/dynamic/DParabola2D.hpp` |
| **Create** | `tests/2-M/ParabolaTests.cpp` |
| **Modify** | `CMakeLists.txt` (add `ParabolaTests.cpp` to test target) |

---

## Key Constraints (from AGENT.md)

- All method bodies **≤ 5 lines**; extract private helpers.
- The degenerate case (focus on directrix) **must** throw for static, **must** set `exists_ = false` for dynamic.
- For N-dimensional containment checks, return `false` for off-plane points (no throw).
- `e2` is always the directrix direction vector — confirm it is already normalized via the `Line<T,N>` class contract.
- **Building and Compiling**:
  - Use `compile.sh` (Unix) or `compile.ps1` (Windows) for a full rebuild (cleans the `build` directory and runs CMake).
  - Use `compile --update` (or `./compile.sh --update`) to quickly update changes without cleaning the build directory.
  - Add `D` (e.g., `./compile.sh D`) to build in **Debug** mode (defaults to Release).
