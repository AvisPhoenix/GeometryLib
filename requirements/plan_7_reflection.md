# Implementation Plan: Point Reflection Builder

> **Requirement:** [7_reflection.md](./7_reflection.md)  
> **Priority:** Medium  
> **Estimated Complexity:** Medium

---

## Overview

Add three reflection operations to the library:
1. **Static overloads** of `reflect()` in `include/GeometryLib/builders/Point.hpp` — for line, point, and circle reflections.
2. **`DCentralReflectionPoint<T, N>`** — dynamic class for reflection across a dynamic center point.
3. **`DCircleReflectionPoint<T, N>`** — dynamic class for circular inversion across a dynamic circle.

> **Note:** `DReflectionPoint<T, N>` (reflection across a **line**) already exists at `include/GeometryLib/dynamic/DReflectionPoint.hpp`. Do **not** recreate it — only verify and potentially reuse its implementation pattern.

---

## Phase 1 — Codebase Reconnaissance

- [x] **1.1** Read `include/GeometryLib/dynamic/DReflectionPoint.hpp` — understand the existing line-reflection dynamic class; note: how it stores the line pointer, validates existence, and calls `update()`. Use this as the canonical pattern for new dynamic classes.
- [x] **1.2** Read `include/GeometryLib/builders/Point.hpp` — find the current `reflect()` overloads (if any). Understand what is already there and plan the additions without breaking existing signatures.
- [x] **1.3** Read `include/GeometryLib/1-M/` — locate `Line<T, N>` and confirm the `getProjection(Vector<T,N>)` method signature used in line-reflection math.
- [x] **1.4** Read `include/GeometryLib/2-M/CircleObj.hpp` — understand the `CircleObj<T, N>` interface: center accessor, radius accessor, plane basis vectors `e1`/`e2`.
- [x] **1.5** Read `include/GeometryLib/2-M/dynamic/DCircleObj.hpp` — confirm `DCircleObj<T, N>` exists and its interface for the dynamic circle inversion class.
- [x] **1.6** Read `include/GeometryLib/dynamic/Point.hpp` — confirm `Point<T, N>` API (position, `exists()`).
- [x] **1.7** Read `include/GeometryLib/dynamic/DynamicObj.hpp` — confirm `exists_`, `update()`, and observer registration pattern.
- [x] **1.8** Read `include/GeometryLib/Exceptions.hpp` — confirm `PointNotOnThePlaneException` signature.
- [x] **1.9** Scan `tests/builders/` — find existing builder tests to understand the test file conventions for `ReflectionTests.cpp`.

---

## Phase 2 — Math Implementation Design

### Reflection by a Line

```
proj = L.getProjection(A)
A'   = 2 * proj - A
```

### Reflection by a Point (Central Reflection)

```
A' = 2 * C - A
```
> Edge case: if `A == C`, then `A' == C`. This is valid — no exception needed.

### Reflection by a Circle (Circular Inversion)

```
v  = A - O                       // O = circle center
A' = O + (R² / ‖v‖²) * v
```
> - If `‖v‖ < epsilon`: undefined (point at center) → throw / `exists_ = false`.
> - If `A` is not in the circle's plane → throw `PointNotOnThePlaneException` / `exists_ = false`.

---

## Phase 3 — Static Overloads

### File: `include/GeometryLib/builders/Point.hpp`

- [x] **3.1** Verify the existing `reflect()` overload for a `Line` is already present. If so, do **not** modify it.
- [x] **3.2** Add the **central reflection** overload:
  ```cpp
  template <typename T, std::size_t N>
  Vector<T, N> reflect(const Vector<T, N>& A, const Vector<T, N>& C);
  ```
  Implementation: `return T{2} * C - A;`

- [x] **3.3** Add the **circular inversion** overload:
  ```cpp
  template <typename T, std::size_t N>
  Vector<T, N> reflect(const Vector<T, N>& A, const CircleObj<T, N>& circle,
                        T epsilon = T{1e-9});
  ```
  Implementation (respecting 5-lines rule):
  - [x] Private helper `validateCircleReflection(A, circle, epsilon)` → checks plane membership (throw `PointNotOnThePlaneException` if off-plane) and center coincidence (throw `std::invalid_argument` if `‖v‖ < epsilon`).
  - [x] Main body: call validate, compute `v`, return `circle.getCenter() + (circle.getRadius()² / v.squaredNorm()) * v`.

> **Note:** Since `reflect()` is a free function (not a method), the helper cannot be a private method. Instead, use an anonymous namespace or a `detail::` namespace for the helper.

---

## Phase 4 — Dynamic Class `DCentralReflectionPoint<T, N>`

### New file: `include/GeometryLib/dynamic/DCentralReflectionPoint.hpp`

- [x] **4.1** Create file following the pattern of `DReflectionPoint.hpp`.
- [x] **4.2** `DCentralReflectionPoint<T, N>` inherits from `Point<T, N>`.
- [x] **4.3** Constructor stores `_A` (`Point<T, N>*`) and `_C` (`Point<T, N>*`), registers as observer for both.
- [x] **4.4** `update()`:
  - [x] Guard: `!_A->exists() || !_C->exists()` → `exists_ = false; return;`
  - [x] Compute `position = T{2} * (*_C) - (*_A)` and store as the point's value.
  - [x] Set `exists_ = true`.

---

## Phase 5 — Dynamic Class `DCircleReflectionPoint<T, N>`

### New file: `include/GeometryLib/dynamic/DCircleReflectionPoint.hpp`

- [x] **5.1** Create file following the pattern of `DReflectionPoint.hpp` and `DCentralReflectionPoint.hpp`.
- [x] **5.2** `DCircleReflectionPoint<T, N>` inherits from `Point<T, N>`.
- [x] **5.3** Constructor stores `_A` (`Point<T, N>*`) and `_circle` (`DCircleObj<T, N>*`), registers as observer for both.
- [x] **5.4** `update()` (strictly ≤ 5 lines per rule — use helpers):
  - [x] Helper `checkDependenciesExist()` → returns `false` if either dependency is missing.
  - [x] Helper `computeInversion()` → computes `v = *_A - _circle->getCenter()`, checks plane and `‖v‖`, returns `optional<Vector>`.
  - [x] Main: guard exists; compute; on failure set `exists_ = false`; on success store position and set `exists_ = true`.

---

## Phase 6 — Unit Tests

### New file: `tests/builders/ReflectionTests.cpp`

#### Static Tests — Line Reflection (existing, verify no regression)

- [x] **6.1** Check that the existing `reflect(A, L)` passes for a horizontal line, vertical line, and 45° diagonal.

#### Static Tests — Central Reflection

- [x] **6.2** `reflect((3, 4), (0, 0))` → `(-3, -4)`.
- [x] **6.3** `reflect((1, 2), (5, 5))` → `(9, 8)`.
- [x] **6.4** `reflect(A, A)` → `A` (coincident point, should succeed).
- [x] **6.5** N-dimensional: `reflect<T, 4>` — verify formula holds.

#### Static Tests — Circle Reflection (Inversion)

- [x] **6.6** **Boundary invariance:** Point on the circle boundary → reflected point equals itself.
- [x] **6.7** **Interior → exterior:** Point at `(r/2, 0)` inside circle of radius `r` centered at origin → reflected to `(2r, 0)`.
- [x] **6.8** **Exterior → interior:** Point at `(2r, 0)` → reflected to `(r/2, 0)`.
- [x] **6.9** **Exception: point at center:** `reflect(O, circle)` → `std::invalid_argument`.
- [x] **6.10** **Exception: off-plane point (3D circle):** → `PointNotOnThePlaneException`.
- [x] **6.11** **N-dimensional circle:** 3D circle in a tilted plane → verify inversion maps the point correctly within the plane.

#### Dynamic Tests — `DCentralReflectionPoint`

- [x] **6.12** Construct with `A` at `(1, 0)` and `C` at `(0, 0)`. Initial position should be `(-1, 0)`.
- [x] **6.13** Move `A` to `(3, 0)` → verify position updates to `(-3, 0)`.
- [x] **6.14** Move `C` to `(2, 0)` (with `A` at `(1, 0)`) → verify position is `(3, 0)`.
- [x] **6.15** Verify `exists()` = `false` when `_A` does not exist.
- [x] **6.16** Verify `exists()` = `false` when `_C` does not exist.

#### Dynamic Tests — `DCircleReflectionPoint`

- [x] **6.17** Construct with `A` on circle boundary → position equals `A`.
- [x] **6.18** Move `A` inside the circle → verify position jumps outside.
- [x] **6.19** Move `A` to the circle center → verify `exists()` becomes `false`.
- [x] **6.20** Move `A` off the circle's plane (for 3D circle) → verify `exists()` becomes `false`.
- [x] **6.21** Verify `exists()` = `false` when `_A` does not exist.
- [x] **6.22** Verify `exists()` = `false` when `_circle` does not exist.

---

## Phase 7 — Integration & Validation

- [x] **7.1** Run full test suite — zero regressions (including existing `DReflectionPoint` tests).
- [x] **7.2** Run `ReflectionTests` — all pass.
- [x] **7.3** Verify that the three static `reflect()` overloads are unambiguous (no template argument deduction conflicts).
- [x] **7.4** Use `tools/testGenerator.py` to verify circular inversion numerically (check `‖O-A‖ * ‖O-A'‖ = R²`).

---

## File Change Summary

| Action | File |
|--------|------|
| **Modify** | `include/GeometryLib/builders/Point.hpp` (add 2 new `reflect()` overloads) |
| **Create** | `include/GeometryLib/dynamic/DCentralReflectionPoint.hpp` |
| **Create** | `include/GeometryLib/dynamic/DCircleReflectionPoint.hpp` |
| **Create** | `tests/builders/ReflectionTests.cpp` |
| **Modify** | `CMakeLists.txt` (add `ReflectionTests.cpp` to test target) |

---

## Key Constraints (from AGENT.md)

- All method bodies **≤ 5 lines**; use `detail::` namespace helpers for free-function validation.
- `DReflectionPoint` already exists — do **not** recreate or duplicate it.
- Central reflection of `A == C` is **not** an error — the result is `C`.
- Circular inversion for `A == O` (center) is undefined → always throw / `exists_ = false`.
- Both new dynamic classes must follow the full `DynamicObj` observer pattern.
- **Building and Compiling**:
  - Use `compile.sh` (Unix) or `compile.ps1` (Windows) for a full rebuild (cleans the `build` directory and runs CMake).
  - Use `compile --update` (or `./compile.sh --update`) to quickly update changes without cleaning the build directory.
  - Add `D` (e.g., `./compile.sh D`) to build in **Debug** mode (defaults to Release).
