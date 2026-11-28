# Implementation Plan 14 - Chunk 2: Core Infrastructure & Solvers Documentation

**Parent Requirement:** [requirements/14_code_documentation_and_sourcey_docs.md](14_code_documentation_and_sourcey_docs.md)  
**Master Plan:** [requirements/plan_14_code_documentation_and_sourcey_docs.md](plan_14_code_documentation_and_sourcey_docs.md)  
**Chunk:** 2 of 12  
**Estimated Complexity:** Low to Medium  
**Target:** Core utilities, concepts, vector/matrix classes, and numerical solvers  

---

## 1. Objectives

Document the core foundations and numerical solver classes using standard Doxygen Javadoc tags (`@file`, `@defgroup`, `@ingroup`, `@brief`, `@tparam`, `@param`, `@return`, `@throws`, LaTeX formulas).

Categorize headers under `@defgroup Core` and `@defgroup Solvers`.

---

## 2. Files to Document

| Header File | Module Group | Key Classes / Entities |
| :--- | :--- | :--- |
| `include/GeometryLib/Config.hpp` | `@ingroup Core` | `Real` concept, macro export definitions |
| `include/GeometryLib/Exceptions.hpp` | `@ingroup Core` | Custom geometric exceptions (`GeometryException`, `DimensionMismatchException`, `DegenerateGeometryException`, etc.) |
| `include/GeometryLib/Vector.hpp` | `@ingroup Core` | `Vector<T, N>`, vector arithmetic, dot/cross products, normalization, norms |
| `include/GeometryLib/Matrix.hpp` | `@ingroup Core` | `Matrix<T, R, C>`, matrix multiplication, transpose, determinants, transformations |
| `include/GeometryLib/solvers/SVDSolver.hpp` | `@ingroup Solvers` | `SVDSolver<T, Rows, Cols>`, singular value decomposition, pseudo-inverse, nullspace |
| `include/GeometryLib/solvers/PolynomialSolver.hpp` | `@ingroup Solvers` | `PolynomialSolver<T>`, quadratic, cubic, and quartic real root finding |

---

## 3. Documentation Standards & Guidelines

1. **Header `@file` & `@ingroup` Block:**
   ```cpp
   /**
    * @file Vector.hpp
    * @brief High-performance N-dimensional geometric vector representation.
    * @ingroup Core
    */
   ```
2. **Mathematical Explanations:**
   - Include LaTeX equations for operations like dot product:
     \f$ \mathbf{u} \cdot \mathbf{v} = \sum_{i=0}^{N-1} u_i v_i \f$
   - Include root-finding formulations and stability notes for solvers.
3. **Template Constraints:**
   - Document `@tparam T` with `Real` concept requirement.
   - Document dimension parameters `@tparam N`, `@tparam R`, `@tparam C`.
4. **Member Documentation:**
   - Every public method, operator, constructor, and type alias must have `@brief`, `@param`, and `@return` (if applicable).

---

## 4. Verification & Acceptance Criteria

1. **Zero Warnings on Core Headers:**
   Run:
   ```bash
   doxygen docs/Doxyfile 2>&1 | grep -E "Config.hpp|Exceptions.hpp|Vector.hpp|Matrix.hpp|SVDSolver.hpp|PolynomialSolver.hpp"
   ```
   No warnings or missing parameter docs reported for these 6 files.
2. **C++ Compilation:** Clean build with `cmake --build build`.
