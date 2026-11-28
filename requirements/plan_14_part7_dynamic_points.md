# Implementation Plan 14 - Chunk 7: Dynamic Boundary, Reflection & Intersection Points Documentation

**Parent Requirement:** [requirements/14_code_documentation_and_sourcey_docs.md](14_code_documentation_and_sourcey_docs.md)  
**Master Plan:** [requirements/plan_14_code_documentation_and_sourcey_docs.md](plan_14_code_documentation_and_sourcey_docs.md)  
**Chunk:** 7 of 12  
**Estimated Complexity:** Low to Medium  
**Target:** Dependent dynamic point types (constrained boundary points, reflections, intersections, and distances)  

---

## 1. Objectives

Document all dependent dynamic point classes in `include/GeometryLib/dynamic/` under `@defgroup DynamicObjects`. These classes represent points constrained to geometric boundaries, reflection points, dynamic intersections, or distance-offset points.

---

## 2. Files to Document

| Header File | Module Group | Key Classes / Entities |
| :--- | :--- | :--- |
| `include/GeometryLib/dynamic/DBoundaryPoint.hpp` | `@ingroup DynamicObjects` | Abstract base class `DBoundaryPoint<T, N>` for boundary-constrained points |
| `include/GeometryLib/dynamic/DLinearBoundaryPoint.hpp` | `@ingroup DynamicObjects` | Point constrained to a 1-M object with parameter \f$ t \f$ |
| `include/GeometryLib/dynamic/DCurveBoundaryPoint.hpp` | `@ingroup DynamicObjects` | Point constrained to a curve / conic boundary |
| `include/GeometryLib/dynamic/DPolygonBoundaryPoint.hpp`| `@ingroup DynamicObjects` | Point constrained to traverse polygon boundary edges |
| `include/GeometryLib/dynamic/DReflectionPoint.hpp` | `@ingroup DynamicObjects` | Dynamic point reflected across a linear object or hyperplane |
| `include/GeometryLib/dynamic/DCentralReflectionPoint.hpp`| `@ingroup DynamicObjects`| Point reflected across a central point |
| `include/GeometryLib/dynamic/DCircleReflectionPoint.hpp` | `@ingroup DynamicObjects`| Point inverted/reflected with respect to a circle |
| `include/GeometryLib/dynamic/DIntersectPoint.hpp` | `@ingroup DynamicObjects` | Point defined as dynamic intersection of two dynamic geometries |
| `include/GeometryLib/dynamic/DDistancePoint.hpp` | `@ingroup DynamicObjects` | Point at fixed signed distance along or offset from a base |

---

## 3. Documentation Standards & Guidelines

1. **Dependency Invariants:**
   - Clearly specify parent dependencies registered in the DAG for each point type.
   - For `DIntersectPoint`: Document branch selection (e.g., primary vs secondary intersection root index) and behavior when objects do not intersect (e.g. state invalidation or fallback).
2. **Mathematical Formulations:**
   - Reflection formula: \f$ P' = P - 2 (\mathbf{n} \cdot (P - P_0)) \mathbf{n} \f$.
   - Circle inversion: \f$ OP \cdot OP' = R^2 \f$.

---

## 4. Verification & Acceptance Criteria

1. **Doxygen Validation:**
   ```bash
   doxygen docs/Doxyfile 2>&1 | grep -E "DBoundaryPoint|DLinearBoundaryPoint|DCurveBoundaryPoint|DPolygonBoundaryPoint|DReflectionPoint|DCentralReflectionPoint|DCircleReflectionPoint|DIntersectPoint|DDistancePoint"
   ```
   Zero warnings reported for these 9 headers.
2. **C++ Compilation:** Clean build with `cmake --build build`.
