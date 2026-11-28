# Implementation Plan 14 - Chunk 11: Intersection Solvers & Algorithms Documentation

**Parent Requirement:** [requirements/14_code_documentation_and_sourcey_docs.md](14_code_documentation_and_sourcey_docs.md)  
**Master Plan:** [requirements/plan_14_code_documentation_and_sourcey_docs.md](plan_14_code_documentation_and_sourcey_docs.md)  
**Chunk:** 11 of 12  
**Estimated Complexity:** Medium  
**Target:** Intersection solvers between linear, planar, circular, conic, and polygonal objects  

---

## 1. Objectives

Document all analytical and numerical intersection algorithms in `include/GeometryLib/builders/intersections/` and `include/GeometryLib/detail/PlaneProjection.hpp` under `@defgroup Builders` / `@defgroup Solvers`.

---

## 2. Files to Document

| Header File | Module Group | Key Intersection Solvers |
| :--- | :--- | :--- |
| `include/GeometryLib/builders/intersections/LinearLinear.hpp` | `@ingroup Builders` | Line-Line, Line-Ray, Ray-Segment, Segment-Segment intersections |
| `include/GeometryLib/builders/intersections/LinearCircle.hpp` | `@ingroup Builders` | Line/Ray/Segment with Circle intersection |
| `include/GeometryLib/builders/intersections/LinearConic.hpp` | `@ingroup Builders` | Line/Ray/Segment with general Conic/Ellipse/Hyperbola/Parabola |
| `include/GeometryLib/builders/intersections/LinearPolygon.hpp`| `@ingroup Builders` | Linear primitives intersecting polygon boundaries |
| `include/GeometryLib/builders/intersections/LinearTriangle.hpp`| `@ingroup Builders`| Linear primitives intersecting triangle boundaries/interiors |
| `include/GeometryLib/builders/intersections/PlaneLine.hpp` | `@ingroup Builders` | Hyperplane-Line intersection and incidence |
| `include/GeometryLib/builders/intersections/PlanePlane.hpp` | `@ingroup Builders` | Plane-Plane intersection line in 3D / subspace in N-D |
| `include/GeometryLib/builders/intersections/CircleCircle.hpp` | `@ingroup Builders` | Circle-Circle radical axis and intersection points |
| `include/GeometryLib/builders/intersections/CircleConic.hpp` | `@ingroup Builders` | Circle-Conic 4th degree polynomial intersection solver |
| `include/GeometryLib/builders/intersections/ConicConic.hpp` | `@ingroup Builders` | General Conic-Conic pencil degenerate solver |
| `include/GeometryLib/builders/intersections/PolygonConic.hpp` | `@ingroup Builders` | Polygon edge intersections with conics |
| `include/GeometryLib/builders/intersections/ConicUtils.hpp` | `@ingroup Solvers` | Degenerate pencil eigenvalues and conic reduction helpers |
| `include/GeometryLib/builders/intersections/3Dutils.hpp` | `@ingroup Solvers` | 3D coordinate frame transformations and projections |
| `include/GeometryLib/detail/PlaneProjection.hpp` | `@ingroup Core` | Orthogonal projection utilities onto planar bases |

---

## 3. Documentation Standards & Guidelines

1. **Mathematical Algorithmic Details:**
   - Reference algebraic techniques (quadratic formula, Bezout's theorem, degree 4 polynomial solutions, conic pencil determinants \f$ \det(C_1 + \lambda C_2) = 0 \f$).
   - Explicitly document return structures (`IntersectionResult`, number of real roots: 0, 1, 2, 4, or infinite/coincident).
2. **Tolerance & Stability:**
   - Document epsilon tolerances for tangency vs transverse intersection.
   - Document handling of parallel and degenerate geometries.

---

## 4. Verification & Acceptance Criteria

1. **Doxygen Validation:**
   ```bash
   doxygen docs/Doxyfile 2>&1 | grep -E "builders/intersections/|PlaneProjection\.hpp"
   ```
   Zero warnings reported for these 14 headers.
2. **C++ Compilation:** Clean build with `cmake --build build`.
