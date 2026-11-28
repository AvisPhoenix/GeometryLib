# Implementation Plan 14 - Chunk 3: 1-M Linear Primitives Documentation

**Parent Requirement:** [requirements/14_code_documentation_and_sourcey_docs.md](14_code_documentation_and_sourcey_docs.md)  
**Master Plan:** [requirements/plan_14_code_documentation_and_sourcey_docs.md](plan_14_code_documentation_and_sourcey_docs.md)  
**Chunk:** 3 of 12  
**Estimated Complexity:** Low  
**Target:** Static 1-manifold linear geometric primitives  

---

## 1. Objectives

Document all static 1-manifold linear primitives in `include/GeometryLib/1-M/` using Doxygen tags, LaTeX mathematical parameterizations, and module grouping under `@defgroup LinearObjects`.

---

## 2. Files to Document

| Header File | Module Group | Key Classes / Entities |
| :--- | :--- | :--- |
| `include/GeometryLib/1-M/LinearObj.hpp` | `@ingroup LinearObjects` | `LinearObj<T, N>` (abstract base interface for 1-M linear objects) |
| `include/GeometryLib/1-M/Line.hpp` | `@ingroup LinearObjects` | `Line<T, N>` (infinite affine line parameterized by \f$ L(t) = P + t \mathbf{d} \f$) |
| `include/GeometryLib/1-M/Ray.hpp` | `@ingroup LinearObjects` | `Ray<T, N>` (half-line parameterized by \f$ t \ge 0 \f$) |
| `include/GeometryLib/1-M/Segment.hpp` | `@ingroup LinearObjects` | `Segment<T, N>` (bounded line segment parameterized by \f$ t \in [0, 1] \f$) |

---

## 3. Documentation Standards & Guidelines

1. **Mathematical Definitions:**
   - Define affine representations: origin/point \f$ P_0 \f$ and direction unit vector \f$ \mathbf{d} \f$.
   - Specify parameter domain \f$ t \f$ for `Line` (\f$ t \in \mathbb{R} \f$), `Ray` (\f$ t \in [0, \infty) \f$), and `Segment` (\f$ t \in [0, 1] \f$).
2. **Member Functions:**
   - Point evaluation: `getPoint(T t) const`.
   - Length / distance functions: `length()`, `distanceTo(const Vector<T, N>&) const`.
   - Direction & Origin accessors: `getDirection()`, `getOrigin()`.
   - Closest point projection: `projectPoint(...)`.
3. **Template Constraints:**
   - Scalar type `T` satisfying `Real`.
   - Dimension `N >= 1` (or `N >= 2`).

---

## 4. Verification & Acceptance Criteria

1. **Doxygen Validation:**
   ```bash
   doxygen docs/Doxyfile 2>&1 | grep "1-M/" | grep -v "dynamic"
   ```
   Zero warnings reported for `LinearObj.hpp`, `Line.hpp`, `Ray.hpp`, and `Segment.hpp`.
2. **C++ Compilation:** Clean build with `cmake --build build`.
