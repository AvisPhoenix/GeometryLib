# Implementation Plan: 2D Conic Class and Builder from 5 Points

> **Requirement:** [6_conic.md](./6_conic.md)  
> **Priority:** Medium-High  
> **Estimated Complexity:** High

---

## Overview

Add a general conic section implementation to the library:
1. **`Conic<T, N>`** — core N-dimensional class storing 6 algebraic coefficients plus plane basis.
2. **`Conic2D<T>`** — 2D specialization (standard Cartesian plane).
3. **`DConic2D<T>`** — reactive dynamic variant driven by 5 control points.
4. **`ConicBuilder`** — factory function `createConicFromFivePoints` using SVD.

---

## Phase 1 — Codebase Reconnaissance

- [ ] **1.1** Read `include/GeometryLib/solvers/SVDSolver.hpp` — understand the SVD interface: what matrix type it accepts, how to retrieve the null-space vector (right singular vector for smallest singular value), and what tolerance checking is available.
- [ ] **1.2** Read `include/GeometryLib/Matrix.hpp` — understand the `Matrix<T, Rows, Cols>` template and available operations (construction from rows, column access, etc.). This is the type used to feed into `SVDSolver`.
- [ ] **1.3** Read `include/GeometryLib/2-M/CircleObj.hpp` — understand plane basis `e1/e2` storage and plane-membership check pattern.
- [ ] **1.4** Read `include/GeometryLib/2-M/dynamic/DCircle.hpp` — understand the dynamic base-class pattern for the `DConic2D` class.
- [ ] **1.5** Read `include/GeometryLib/dynamic/DynamicObj.hpp` — confirm `exists_` and observer pattern.
- [ ] **1.6** Read `include/GeometryLib/dynamic/Point.hpp` — confirm `Point<T, 2>` API for the 5 control points.
- [ ] **1.7** Read `include/GeometryLib/Config.hpp` — confirm `Real` concept.
- [ ] **1.8** Scan `tests/2-M/` for test template structure.
- [ ] **1.9** Inspect existing usage of `SVDSolver` elsewhere in the codebase (e.g., `grep -r "SVDSolver"`) to understand the calling convention.

---

## Phase 2 — Math Implementation Design

### Building the 5×6 Matrix M

For each point `Pi = (xi, yi)` in the plane's local coordinate system:
```
row_i = [xi², xi·yi, yi², xi, yi, 1]
M = stack of 5 rows  →  5×6 matrix
```
**Local coordinates**: `xi = (Pi - center) · e1`, `yi = (Pi - center) · e2`.

### Solving for Coefficients

```
SVD(M) → U, S, V^T
c = last column of V  (null space, smallest singular value)
[A, B, C, D, E, F] = c
```
Rank check: if the second-smallest singular value < epsilon, the conic is not unique (throw or `exists_ = false`).

### Conic Classification

```
J = A·C - B²/4
det(A_conic):  |A    B/2  D/2|
               |B/2  C    E/2|
               |D/2  E/2  F  |

|Δ| < epsilon                →  Degenerate
|Δ| ≥ epsilon AND J > 0     →  Ellipse (Circle if A≈C and B≈0)
|Δ| ≥ epsilon AND |J| < epsilon →  Parabola
|Δ| ≥ epsilon AND J < 0     →  Hyperbola
```

### Point Evaluation

For a query point `P` with local coords `(x, y)`:
```
A·x² + B·x·y + C·y² + D·x + E·y + F ≈ 0   →   isOnConic
```

---

## Phase 3 — Static Class `Conic<T, N>`

### New file: `include/GeometryLib/2-M/Conic.hpp`

- [ ] **3.1** Create file; define `enum class ConicType { Ellipse, Circle, Parabola, Hyperbola, Degenerate, Undefined };`.
- [ ] **3.2** Constructor `Conic(A, B, C, D, E, F, center, e1, e2)`:
  - Store all 6 coefficients and plane basis.
  - No validation in the constructor (coefficients are considered pre-validated by the builder).
- [ ] **3.3** Implement `getCoefficients()` → `std::array<T, 6>{A, B, C, D, E, F}`.
- [ ] **3.4** Implement `getType(epsilon)`:
  - [ ] Compute `Δ = det(A_conic)` (3×3 determinant formula, extracted to private helper).
  - [ ] Compute `J = A*C - B*B/4`.
  - [ ] Return the appropriate `ConicType` based on the classification rules above.
- [ ] **3.5** Implement `isOnConic(P, epsilon)`:
  - [ ] Private helper `getLocalCoords(P)` → `{x, y}` (same pattern as Ellipse/Hyperbola).
  - [ ] Private helper `evalQuadratic(x, y)` → `A*x² + B*x*y + C*y² + D*x + E*y + F`.
  - [ ] Return `|evalQuadratic(x, y)| < epsilon`.
- [ ] **3.6** Private helper `computeDelta()` → 3×3 determinant of the conic matrix (keep ≤ 5 lines).

---

## Phase 4 — Specialization `Conic2D<T>`

### New file: `include/GeometryLib/2-M/2D/Conic2D.hpp`

- [ ] **4.1** `Conic2D<T>` inherits from `Conic<T, 2>`.
- [ ] **4.2** Constructor uses standard 2D plane basis:
  ```cpp
  Conic2D(T A, T B, T C, T D, T E, T F)
      : Conic<T, 2>(A, B, C, D, E, F,
                    Vector<T,2>{0,0}, Vector<T,2>{1,0}, Vector<T,2>{0,1}) {}
  ```

---

## Phase 5 — Builder

### New file: `include/GeometryLib/builders/ConicBuilder.hpp`

- [ ] **5.1** Implement `createConicFromFivePoints<T>(points, epsilon)`:
  - [ ] **5.1.1** Build the 5×6 matrix `M` from the 5 points.
  - [ ] **5.1.2** Call `SVDSolver<T, 5, 6>::solve(M)` (adjust template arguments to match the solver API).
  - [ ] **5.1.3** Extract the null-space vector (column of `V` for smallest singular value).
  - [ ] **5.1.4** Rank check: if the **second smallest** singular value < epsilon, the null space is not 1-dimensional → throw `std::invalid_argument` ("Points do not define a unique conic.").
  - [ ] **5.1.5** Extract `[A, B, C, D, E, F]` from the null-space vector.
  - [ ] **5.1.6** Return `Conic2D<T>(A, B, C, D, E, F)`.

> **Note:** The exact SVD interface must be confirmed in Phase 1.1. Adapt the call accordingly.

---

## Phase 6 — Dynamic Class `DConic2D<T>`

### New file: `include/GeometryLib/2-M/dynamic/DConic2D.hpp`

- [ ] **6.1** `DConic2D<T>` inherits from `Conic2D<T>` and `DynamicObj`.
- [ ] **6.2** Constructor stores `_points` (`std::array<Point<T,2>*, 5>`) and registers as observer for each.
- [ ] **6.3** `update()`:
  - [ ] Guard: if any `_points[i]->exists()` is `false` → `exists_ = false; return;`
  - [ ] Build matrix `M` from the 5 current point positions.
  - [ ] Run SVD; if rank check fails → `exists_ = false; return;`
  - [ ] Extract coefficients and reinitialize base class fields.
  - [ ] Set `exists_ = true`.

---

## Phase 7 — Unit Tests

### New file: `tests/2-M/ConicTests.cpp`

#### Static Tests

- [ ] **7.1** **Circle from 5 Points:** 5 points on circle `x²+y²=25`. Verify `getType()` = `Circle` (A≈C, B≈0, D≈0, E≈0).
- [ ] **7.2** **Ellipse from 5 Points:** 5 points on `x²/9 + y²/4 = 1`. Verify `getType()` = `Ellipse`.
- [ ] **7.3** **Hyperbola from 5 Points:** 5 points on `x²/9 - y²/4 = 1`. Verify `getType()` = `Hyperbola`.
- [ ] **7.4** **Parabola from 5 Points:** 5 points on `y = x²`. Verify `getType()` = `Parabola`.
- [ ] **7.5** **Degenerate: collinear points:** 5 collinear points → `std::invalid_argument` thrown.
- [ ] **7.6** **isOnConic:** For each of the 5 input points, verify `isOnConic(Pi)` returns `true`.
- [ ] **7.7** **Classification tolerance:** Slightly perturbed circle (near-circular ellipse) still classifies as `Ellipse`, not `Circle`.

#### Dynamic Tests

- [ ] **7.8** Construct `DConic2D` with 5 points on a circle; verify `getType()` = `Circle`.
- [ ] **7.9** Move points to lie on an ellipse → verify `getType()` changes to `Ellipse`.
- [ ] **7.10** Make 3 points collinear → verify `exists()` = `false`.
- [ ] **7.11** Verify `exists()` = `false` when any of the 5 points does not exist.
- [ ] **7.12** Restore valid configuration → verify `exists()` becomes `true` again.

---

## Phase 8 — Integration & Validation

- [ ] **8.1** Run full test suite — zero regressions.
- [ ] **8.2** Run `ConicTests` — all pass.
- [ ] **8.3** Use `tools/testGenerator.py` to generate reference points for each conic type and cross-validate the algebraic equation.
- [ ] **8.4** Verify SVD numerical stability: test with poorly-conditioned point sets (nearly collinear) and ensure graceful failure.
- [ ] **8.5** Check that coefficient normalization is consistent (e.g., scale so that `A²+B²+C²+D²+E²+F²=1` if the SVD returns a unit vector).

---

## File Change Summary

| Action | File |
|--------|------|
| **Create** | `include/GeometryLib/2-M/Conic.hpp` |
| **Create** | `include/GeometryLib/2-M/2D/Conic2D.hpp` |
| **Create** | `include/GeometryLib/2-M/dynamic/DConic2D.hpp` |
| **Create** | `include/GeometryLib/builders/ConicBuilder.hpp` |
| **Create** | `tests/2-M/ConicTests.cpp` |
| **Modify** | `CMakeLists.txt` (add `ConicTests.cpp` to test target) |

---

## Key Constraints (from AGENT.md)

- All method bodies **≤ 5 lines**; the SVD call and matrix building must be split into helpers.
- The SVD solver (`SVDSolver.hpp`) is already in the library — **do not implement a custom SVD**.
- The classification logic must use the standard discriminant `J = AC - B²/4` and `Δ = det(A_conic)`.
- The `DConic2D` update must rerun SVD on every change — verify performance is acceptable.
- **Building and Compiling**:
  - Use `compile.sh` (Unix) or `compile.ps1` (Windows) for a full rebuild (cleans the `build` directory and runs CMake).
  - Use `compile --update` (or `./compile.sh --update`) to quickly update changes without cleaning the build directory.
  - Add `D` (e.g., `./compile.sh D`) to build in **Debug** mode (defaults to Release).
