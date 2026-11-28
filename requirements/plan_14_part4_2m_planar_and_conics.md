# Implementation Plan 14 - Chunk 4: 2-M Planar & Conic Primitives Documentation

**Parent Requirement:** [requirements/14_code_documentation_and_sourcey_docs.md](14_code_documentation_and_sourcey_docs.md)  
**Master Plan:** [requirements/plan_14_code_documentation_and_sourcey_docs.md](plan_14_code_documentation_and_sourcey_docs.md)  
**Chunk:** 4 of 12  
**Estimated Complexity:** Medium  
**Target:** Static 2-manifold planar surfaces, circles, and conic section primitives (N-D and 3D)  

---

## 1. Objectives

Document all static 2-manifold planar and quadric/conic primitives located in `include/GeometryLib/2-M/` under module `@defgroup PlanarObjects`.

---

## 2. Files to Document

| Header File | Module Group | Key Classes / Entities |
| :--- | :--- | :--- |
| `include/GeometryLib/2-M/Plane.hpp` | `@ingroup PlanarObjects` | `Plane<T, N>` (hyperplane representation in N-D, normal form & point-normal) |
| `include/GeometryLib/2-M/3D/Plane3D.hpp` | `@ingroup PlanarObjects` | Specialized 3D plane representations and orthonormal frames |
| `include/GeometryLib/2-M/CircleObj.hpp` | `@ingroup PlanarObjects` | Abstract base class `CircleObj<T, N>` for circles and circular arcs |
| `include/GeometryLib/2-M/Circle.hpp` | `@ingroup PlanarObjects` | `Circle<T, N>` (circle embedded in N-dimensional space) |
| `include/GeometryLib/2-M/Arc.hpp` | `@ingroup PlanarObjects` | `Arc<T, N>` (circular arc with angular range) |
| `include/GeometryLib/2-M/Ellipse.hpp` | `@ingroup PlanarObjects` | `Ellipse<T, N>` (semi-major/minor axes, center, orientation) |
| `include/GeometryLib/2-M/Hyperbola.hpp` | `@ingroup PlanarObjects` | `Hyperbola<T, N>` (foci, asymptotes, parametric branches) |
| `include/GeometryLib/2-M/Parabola.hpp` | `@ingroup PlanarObjects` | `Parabola<T, N>` (focus, directrix, vertex, focal parameter) |
| `include/GeometryLib/2-M/Conic.hpp` | `@ingroup PlanarObjects` | `Conic<T, N>` (general quadric/conic algebraic representation) |
| `include/GeometryLib/2-M/CircleConstructionUtils.hpp` | `@ingroup PlanarObjects` | Circle fitting and geometric construction helpers |

---

## 3. Documentation Standards & Guidelines

1. **Mathematical Parameterizations:**
   - Hyperplane: \f$ \mathbf{n} \cdot (\mathbf{x} - \mathbf{p}_0) = 0 \f$ or \f$ \mathbf{n} \cdot \mathbf{x} + d = 0 \f$.
   - Conic algebraic form: \f$ A x^2 + B xy + C y^2 + D x + E y + F = 0 \f$ (or matrix quadratic form \f$ \mathbf{x}^T Q \mathbf{x} = 0 \f$).
   - Parametric forms for ellipses, hyperbolas, and parabolas.
2. **Accessors & Predicates:**
   - Document center, radii, axes, eccentricity, foci, normal vectors, and evaluation methods.
   - Clarify degenerate cases and throw specifications (e.g. `DegenerateGeometryException` when radius <= 0).

---

## 4. Verification & Acceptance Criteria

1. **Doxygen Validation:**
   ```bash
   doxygen docs/Doxyfile 2>&1 | grep -E "Plane\.hpp|Plane3D\.hpp|CircleObj\.hpp|Circle\.hpp|Arc\.hpp|Ellipse\.hpp|Hyperbola\.hpp|Parabola\.hpp|Conic\.hpp"
   ```
   Zero warnings reported for these files.
2. **C++ Compilation:** Clean build with `cmake --build build`.
