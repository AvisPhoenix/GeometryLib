# Requirement 14: Comprehensive Code Documentation & Sourcey Docs Integration

This document defines the requirements, standards, toolchain, and implementation roadmap for establishing unified, high-quality code documentation across the `GeometryLib` codebase. It establishes **Doxygen** as the in-code documentation standard and integrates **[Sourcey](https://sourcey.com/docs)** as the modern static documentation engine for publishing an interactive, searchable portal intended for **GitHub Pages**.

---

## 1. Problem Statement & Motivation

### 1.1 Current State
- `GeometryLib` contains extensive mathematical algorithms, linear and planar primitives ($1\text{-M}$ and $2\text{-M}$), solvers (SVD, Polynomial), dynamic dependency graphs, and builder patterns.
- Existing headers in `include/GeometryLib/` have inconsistent or minimal inline documentation.
- Existing design and mathematical notes are isolated in standalone Markdown/PDF files inside `docs/` and `requirements/`, separate from API references.
- There is currently no automated, browsable, or searchable developer documentation portal.
- Git and remote CI/CD are not yet initialized, but the documentation pipeline must be ready to deploy seamlessly to GitHub Pages once git is configured.

### 1.2 Objectives
1. **Standardized In-Code Documentation:** Adopt rigorous, standardized Doxygen comments across all public headers (`include/GeometryLib/**`).
2. **Modern Documentation Site with Sourcey:** Instead of legacy Doxygen HTML output, leverage **Sourcey Docs Engine** (`https://sourcey.com/docs`) to generate a modern static site that combines:
   - Auto-generated C++ API references (parsed from Doxygen XML).
   - Hand-written guides and mathematical documentation (from `docs/`).
   - Full-text offline fuzzy search ($\text{Cmd+K}$).
   - Native dark mode and responsive design.
   - Built-in `llms.txt` and machine-readable context for AI coding assistants.
3. **GitHub Pages Readiness:** Define the local build toolchain and an automated GitHub Actions deployment workflow for GitHub Pages, designed to function out-of-the-box once git version control is initialized.

---

## 2. In-Code Documentation Standards (Doxygen Format)

All code comments intended for API documentation must conform to Doxygen standards using Javadoc-style comment blocks `/** ... */` or inline trailing comments `///<`.

### 2.1 Comment Block Syntax

| Scope | Comment Style | Example |
| :--- | :--- | :--- |
| **Files & Headers** | Javadoc block at top | `/** @file Vector.hpp @brief ... */` |
| **Classes & Structs** | Javadoc block preceding declaration | `/** @brief ... @tparam ... */` |
| **Functions & Methods** | Javadoc block preceding declaration | `/** @brief ... @param ... @return ... */` |
| **Enum & Struct Fields**| Preceding or trailing Javadoc | `Type field; ///< Description of field` |

### 2.2 Standard Tag Requirements

Every documented entity must include relevant Doxygen tags:

- `@brief`: A mandatory, single-sentence overview of the class, method, or function.
- `@details`: Optional extended explanation detailing geometric concepts, numerical considerations, or algorithms.
- `@tparam <Name>`: Mandatory for all template parameters:
  - Document concept constraints (e.g., `T` satisfying `Real`).
  - Document dimension constraints (e.g., `N >= 1`, `N == 2`, `N == 3`).
- `@param[in]`, `@param[out]`, `@param[in,out]`: Mandatory for all function parameters:
  - Specify whether the parameter is strictly input, output, or modified in place.
- `@return`: Mandatory for non-`void` functions describing return semantics.
- `@throws <ExceptionClass>`: Mandatory if the function can throw exceptions (e.g., `DegenerateGeometryException`, `DimensionMismatchException`).
- `@note`: Implementation specifics, performance considerations (e.g., adherence to the 5-lines principle, zero allocations).
- `@warning`: Numerical stability cautions (e.g., behavior near singularities or epsilon thresholds).
- `@see`: Cross-references to related static or dynamic classes (e.g., linking `Line` and `DLine`).

### 2.3 Mathematical Expressions in Comments
Mathematical formulas must be written in standard LaTeX notation:
- Inline formulas: `\f$ \lambda_0 + \lambda_1 + \lambda_2 = 1 \f$` or `$ \lambda_0 + \lambda_1 + \lambda_2 = 1 $`
- Display / Block formulas:
  ```latex
  \f[
  P = \lambda_0 v_0 + \lambda_1 v_1 + \lambda_2 v_2
  \f]
  ```

### 2.4 Modular Grouping (`@defgroup` & `@ingroup`)
To provide structured navigation in Sourcey and Doxygen, headers must be categorized into logical Doxygen modules:

- `@defgroup Core Core Types & Utilities` (`Vector`, `Matrix`, `Config`, `Exceptions`)
- `@defgroup Solvers Numerical & Algebraic Solvers` (`SVDSolver`, `PolynomialSolver`)
- `@defgroup LinearObjects 1-M Linear Primitives` (`Line`, `Ray`, `Segment`, `LinearObj`)
- `@defgroup PlanarObjects 2-M Planar & Conic Primitives` (`Plane`, `Circle`, `Ellipse`, `Hyperbola`, `Parabola`, `Conic`, `Polygon`)
- `@defgroup DynamicObjects Dynamic Reactive Objects` (`DynamicObj`, `DependencyGraph`, `DLine`, `DCircle`, `DIntersectPoint`, etc.)
- `@defgroup Builders Geometric Builders & Intersections` (`builders/`)

### 2.5 Code Example

```cpp
/**
 * @file Vector.hpp
 * @brief High-performance N-dimensional vector representation.
 * @ingroup Core
 */

namespace GeometryLib {

/**
 * @brief Represents a fixed-size N-dimensional geometric vector.
 * @details Implemented as a contiguous, stack-allocated array supporting standard
 *          vector space operations, normalization, and inner products.
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (must be non-zero).
 */
template <Real T, std::size_t N>
class GeometryLib_API Vector {
public:
    /**
     * @brief Normalizes the vector in-place to unit length.
     * @details If the Euclidean norm is zero (\f$\|v\|_2 = 0\f$), the vector remains unchanged.
     * @note Operates in \f$O(N)\f$ time without dynamic memory allocation.
     * @see norm2()
     */
    void normalize();

    /**
     * @brief Computes the Euclidean norm (\f$L_2\f$ norm) of the vector.
     * @return The scalar length \f$\sqrt{\sum_{i=1}^N v_i^2}\f$.
     */
    T norm2() const;
};

} // namespace GeometryLib
```

---

## 3. Architecture & Toolchain: Doxygen + Sourcey

### 3.1 Why Sourcey?
Standard Doxygen HTML generation produces legacy, 1990s-style static web pages that lack modern developer experience. **Sourcey** (`https://sourcey.com/docs`):
- Accepts **Doxygen XML** directly as a first-class API data source (`doxygen({ xml: "..." })`).
- Merges auto-extracted C++ APIs with rich Markdown narrative guides.
- Emits ultra-fast, static, zero-runtime HTML.
- Provides instant client-side fuzzy search ($\text{Cmd+K}$).
- Generates `llms.txt` and structured context for AI agents.
- Delivers responsive modern layouts with light and dark themes.

### 3.2 Pipeline Flow

```mermaid
flowchart LR
    subgraph Sources["Source Files"]
        CPP["C++ Headers<br/>(include/GeometryLib/**/*.hpp)"]
        DOCS["Markdown Guides<br/>(docs/*.md)"]
    end

    subgraph DoxygenEngine["Doxygen Tool"]
        DOXY["Doxygen Parser<br/>(Doxyfile)"]
        XML["XML Output<br/>(build/docs/xml/)"]
    end

    subgraph SourceyEngine["Sourcey Engine"]
        CONF["sourcey.config.ts"]
        BUILD["npx sourcey build"]
        SITE["Static Site<br/>(dist/docs/)"]
    end

    subgraph Hosting["Deployment Target"]
        GHPAGES["GitHub Pages<br/>(gh-pages)"]
    end

    CPP -->|doxygen Doxyfile| DOXY
    DOXY --> XML
    XML -->|doxygen source| CONF
    DOCS -->|markdown source| CONF
    CONF --> BUILD
    BUILD --> SITE
    SITE -->|GitHub Actions| GHPAGES
```

---

## 4. Configuration & Project Integration

### 4.1 Doxygen Configuration (`Doxyfile`)
A dedicated `Doxyfile` (or `docs/Doxyfile`) configured specifically for XML emission:

```ini
# Project information
PROJECT_NAME           = "GeometryLib"
PROJECT_BRIEF          = "High-Performance Multi-Dimensional C++ Geometry Library"
OUTPUT_DIRECTORY       = "build/docs"

# Input configuration
INPUT                  = include/GeometryLib docs
RECURSIVE              = YES
FILE_PATTERNS          = *.hpp *.h *.md
EXCLUDE_PATTERNS       = */build/* */tests/* */benchmarks/*

# Output formats: XML only, disable legacy HTML
GENERATE_HTML          = NO
GENERATE_LATEX         = NO
GENERATE_XML           = YES
XML_OUTPUT             = xml
XML_PROGRAMLISTING     = NO

# Extraction settings
EXTRACT_ALL            = YES
EXTRACT_STATIC         = YES
HIDE_UNDOC_MEMBERS     = NO
WARN_IF_UNDOCUMENTED   = YES
WARN_NO_PARAMDOC       = YES

# Preprocessor handling for macros
ENABLE_PREPROCESSING   = YES
MACRO_EXPANSION        = YES
PREDEFINED             = GeometryLib_API=
```

### 4.2 Sourcey Configuration (`sourcey.config.ts`)
The root configuration file defines theme, site metadata, navigation tabs, and inputs:

```typescript
import { defineConfig, doxygen, markdown } from "sourcey";

export default defineConfig({
  name: "GeometryLib",
  description: "High-Performance C++ Multi-Dimensional Computational Geometry Library",
  theme: {
    preset: "default",
    colors: {
      primary: "#2563eb",
      accent: "#3b82f6",
    },
    dark: true,
  },
  navigation: {
    tabs: [
      {
        tab: "Guides & Math",
        slug: "",
        source: markdown({
          groups: [
            {
              group: "Getting Started",
              pages: ["getting-started", "architecture", "coding-standards"],
            },
            {
              group: "Mathematical Formulations",
              pages: [
                "CircleIntersectionMath",
                "LineCircleIntersectionMath",
                "PlaneLineIntersection",
                "PlanePlaneIntersectionMath",
              ],
            },
          ],
        }),
      },
      {
        tab: "API Reference",
        slug: "api",
        source: doxygen({
          xml: "./build/docs/xml",
          language: "cpp",
          groups: true,
        }),
      },
    ],
  },
});
```

### 4.3 Node.js & Script Tooling (`package.json`)
Manage Sourcey scripts easily:

```json
{
  "name": "geometrylib-docs",
  "private": true,
  "scripts": {
    "docs:doxygen": "doxygen docs/Doxyfile",
    "docs:dev": "npm run docs:doxygen && sourcey dev",
    "docs:build": "npm run docs:doxygen && sourcey build",
    "docs:preview": "sourcey preview"
  },
  "devDependencies": {
    "sourcey": "latest"
  }
}
```

### 4.4 CMake Integration
Add an optional `docs` target to `CMakeLists.txt`:

```cmake
find_package(Doxygen QUIET)
if(DOXYGEN_FOUND)
    add_custom_target(doxygen_xml
        COMMAND ${DOXYGEN_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/docs/Doxyfile
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        COMMENT "Generating Doxygen XML documentation"
        VERBATIM
    )
endif()
```

---

## 5. Deployment Strategy: GitHub Pages

> [!NOTE]
> Git is currently not initialized on this local workspace. The workflow below is designed to be fully compatible as soon as `git init`, remotes, and repository hosting on GitHub are set up.

### 5.1 GitHub Actions Workflow (`.github/workflows/deploy-docs.yml`)
Once git is configured, an automated GitHub Actions workflow will build the Doxygen XML, execute `sourcey build`, and deploy the resulting static output to GitHub Pages:

```yaml
name: Deploy Documentation to GitHub Pages

on:
  push:
    branches: [ main, master ]
  workflow_dispatch:

permissions:
  contents: read
  pages: write
  id-token: write

concurrency:
  group: "pages"
  cancel-in-progress: false

jobs:
  build-and-deploy:
    environment:
      name: github-pages
      url: ${{ steps.deployment.outputs.page_url }}
    runs-on: ubuntu-latest
    steps:
      - name: Checkout Repository
        uses: actions/checkout@v4

      - name: Install Doxygen & Graphviz
        run: |
          sudo apt-get update
          sudo apt-get install -y doxygen graphviz

      - name: Set up Node.js
        uses: actions/setup-node@v4
        with:
          node-version: 22
          cache: 'npm'

      - name: Install Node Dependencies
        run: npm ci || npm install

      - name: Build Docs (Doxygen + Sourcey)
        run: npm run docs:build

      - name: Setup Pages
        uses: actions/configure-pages@v5

      - name: Upload Pages Artifact
        uses: actions/upload-pages-artifact@v3
        with:
          path: 'dist/'

      - name: Deploy to GitHub Pages
        id: deployment
        uses: actions/deploy-pages@v4
```

---

## 6. Implementation & Migration Plan

### Phase 1: Infrastructure Setup
- [ ] Create `docs/Doxyfile` configured for XML generation.
- [ ] Initialize `package.json` with `sourcey` dependency.
- [ ] Create `sourcey.config.ts` mapping the Doxygen XML and existing `docs/*.md` guides.
- [ ] Prepare `.github/workflows/deploy-docs.yml` (ready for when git is configured).

### Phase 2: Core & Utility Headers Documentation
- [ ] `include/GeometryLib/Config.hpp`
- [ ] `include/GeometryLib/Exceptions.hpp`
- [ ] `include/GeometryLib/Vector.hpp`
- [ ] `include/GeometryLib/Matrix.hpp`
- [ ] `include/GeometryLib/solvers/SVDSolver.hpp`
- [ ] `include/GeometryLib/solvers/PolynomialSolver.hpp`

### Phase 3: Static Geometry Primitives ($1\text{-M}$ & $2\text{-M}$)
- [ ] `1-M/`: `LinearObj.hpp`, `Line.hpp`, `Ray.hpp`, `Segment.hpp`
- [ ] `2-M/`: `Plane.hpp`, `Circle.hpp`, `Ellipse.hpp`, `Hyperbola.hpp`, `Parabola.hpp`, `Conic.hpp`, `Triangle.hpp`, `FreePolygon.hpp`
- [ ] `2-M/2D/`: Specialized 2D primitives (`Circle2D`, `Conic2D`, etc.)

### Phase 4: Dynamic Geometric Objects & Graph
- [ ] `dynamic/DynamicObj.hpp`, `dynamic/DependencyGraph.hpp`
- [ ] `dynamic/Point.hpp`, `dynamic/Point2D.hpp`, `dynamic/DVector.hpp`, `dynamic/DNumber.hpp`
- [ ] `1-M/dynamic/`: `DLine.hpp`, `DRay.hpp`, `DSegment.hpp`, `DParallelLine.hpp`, `DOrthogonalLine.hpp`
- [ ] `2-M/dynamic/`: `DCircle.hpp`, `DPlane.hpp`, `DTriangle.hpp`, `DFreePolygon.hpp`
- [ ] Dynamic boundary and reflection points.

### Phase 5: Builders & Intersection Algorithms
- [ ] `builders/`: Construction utilities (`Point.hpp`, `Circle.hpp`, `Linear.hpp`, `Plane.hpp`, etc.)
- [ ] `builders/intersections/`: All intersection algorithms (`LinearLinear`, `LinearCircle`, `LinearConic`, `PlaneLine`, `PlanePlane`, etc.)

---

## 7. Quality Assurance & Verification Criteria

1. **Zero Undocumented Public APIs:** Every public class, struct, method, function, and template parameter in `include/GeometryLib/` must have valid Doxygen descriptions.
2. **Clean Doxygen Execution:** Running `doxygen docs/Doxyfile` must produce zero unresolved cross-reference or missing parameter warnings.
3. **Successful Sourcey Static Build:** Running `npx sourcey build` must succeed with exit code `0`, outputting the static bundle to `dist/` containing all search indexes and `llms.txt`.
4. **Formatting & Visual Integrity:** Ensure mathematical equations render cleanly in markdown guides and API pages in both light and dark themes.
