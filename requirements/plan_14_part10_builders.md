# Implementation Plan 14 - Chunk 10: Construction & Utility Builders Documentation

**Parent Requirement:** [requirements/14_code_documentation_and_sourcey_docs.md](14_code_documentation_and_sourcey_docs.md)  
**Master Plan:** [requirements/plan_14_code_documentation_and_sourcey_docs.md](plan_14_code_documentation_and_sourcey_docs.md)  
**Chunk:** 10 of 12  
**Estimated Complexity:** Low to Medium  
**Target:** Geometric builders, factories, boundary point builders, and containment query builders  

---

## 1. Objectives

Document all builder classes located in `include/GeometryLib/builders/` under `@defgroup Builders`. These classes provide fluent, decoupled creation pipelines for geometric primitives and query execution.

---

## 2. Files to Document

| Header File | Module Group | Key Classes / Entities |
| :--- | :--- | :--- |
| `include/GeometryLib/builders/Point.hpp` | `@ingroup Builders` | Point builders & factory helpers |
| `include/GeometryLib/builders/Linear.hpp` | `@ingroup Builders` | Line, Ray, and Segment construction helpers |
| `include/GeometryLib/builders/Plane.hpp` | `@ingroup Builders` | Hyperplane builders (from points, normal + distance) |
| `include/GeometryLib/builders/Circle.hpp` | `@ingroup Builders` | Circle builder (center + radius, 3 points, planar embedding) |
| `include/GeometryLib/builders/EllipseBuilder.hpp` | `@ingroup Builders` | Ellipse construction by foci, semi-axes, or 5 points |
| `include/GeometryLib/builders/HyperbolaBuilder.hpp`| `@ingroup Builders` | Hyperbola construction by foci, vertices, or asymptotes |
| `include/GeometryLib/builders/ConicBuilder.hpp` | `@ingroup Builders` | General conic builder from 5 points or matrix coefficients |
| `include/GeometryLib/builders/PolygonBuilder.hpp` | `@ingroup Builders` | Regular and triangulated polygon builders |
| `include/GeometryLib/builders/FreePolygonBuilder.hpp`| `@ingroup Builders`| Arbitrary polygonal chain builder |
| `include/GeometryLib/builders/BoundaryPointBuilder.hpp`| `@ingroup Builders`| Builder for attaching constrained points to 1-M/2-M boundaries |
| `include/GeometryLib/builders/PointInFigure.hpp` | `@ingroup Builders` | Static point containment query builder |
| `include/GeometryLib/builders/Identity.hpp` | `@ingroup Builders` | Identity coordinate mappings |
| `include/GeometryLib/builders/Constant.hpp` | `@ingroup Builders` | Constant coordinate / value generator |
| `include/GeometryLib/builders/Random.hpp` | `@ingroup Builders` | Random point/scalar generator within domains |
| `include/GeometryLib/builders/Intersection.hpp` | `@ingroup Builders` | Dispatch interface for general intersection queries |

---

## 3. Documentation Standards & Guidelines

1. **Fluent Interface & Factory Methods:**
   - Document method chaining semantics where applicable.
   - Explain validation rules before construction (e.g. non-collinear points for circles and planes).
2. **Exception Handling:**
   - Document any exceptions thrown if builder invariants are violated (e.g. `DegenerateGeometryException`).

---

## 4. Verification & Acceptance Criteria

1. **Doxygen Validation:**
   ```bash
   doxygen docs/Doxyfile 2>&1 | grep "builders/" | grep -v "intersections"
   ```
   Zero warnings reported for builder headers.
2. **C++ Compilation:** Clean build with `cmake --build build`.
