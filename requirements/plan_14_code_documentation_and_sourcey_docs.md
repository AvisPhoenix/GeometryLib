# Master Plan: Comprehensive Code Documentation & Sourcey Docs Integration

**Target Requirement:** [requirements/14_code_documentation_and_sourcey_docs.md](14_code_documentation_and_sourcey_docs.md)  
**Status:** Approved for Implementation (Chunked for Free-Tier Execution)  
**Overall Complexity:** Medium  
**Toolchain:** Doxygen (XML) + Sourcey Docs Engine (TypeScript / Node.js 22+) + GitHub Pages  

---

## 1. Executive Summary & Phased Strategy

Due to the comprehensive scope of documenting the entire GeometryLib public API (~100 C++ headers) alongside configuring Doxygen, Sourcey Docs, and CI/CD, the implementation is partitioned into **12 focused, bite-sized execution chunks**.

Each chunk is designed to fit comfortably within single-session AI context limits (free-tier friendly), with unambiguous file targets, verification commands, and independent milestones.

---

## 2. Architecture & Pipeline

```mermaid
flowchart LR
    subgraph Sources["Source Artifacts"]
        CPP["C++ Public Headers<br/>(include/GeometryLib/**/*.hpp)"]
        GUIDES["Markdown Guides<br/>(docs/*.md)"]
    end

    subgraph Parser["Extraction Step"]
        DOXY["Doxygen Engine<br/>(docs/Doxyfile)"]
        XML["XML AST Output<br/>(build/docs/xml/)"]
    end

    subgraph StaticEngine["Sourcey Portal Generator"]
        CONF["sourcey.config.ts<br/>& package.json"]
        BUILD["npx sourcey build"]
        DIST["Static Output<br/>(dist/) with llms.txt & search index"]
    end

    subgraph Deployment["Hosting"]
        GHP["GitHub Pages<br/>(gh-pages)"]
    end

    CPP -->|doxygen docs/Doxyfile| DOXY
    DOXY --> XML
    XML -->|doxygen plugin| CONF
    GUIDES -->|markdown plugin| CONF
    CONF --> BUILD
    BUILD --> DIST
    DIST -->|GitHub Actions| GHP
```

---

## 3. Documentation Standards & Taxonomy

### 3.1 Doxygen Tag Standards
Every public class, struct, function, and template in `include/GeometryLib/` must conform to:

```cpp
/**
 * @file Line.hpp
 * @brief Representation of an infinite affine line in N-dimensional space.
 * @ingroup LinearObjects
 */

namespace GeometryLib {

/**
 * @brief Represents an infinite directed line in R^N passing through a point along a direction.
 * @details Defined parametrically by \f$ L(t) = P_0 + t \cdot \mathbf{d} \f$ for \f$ t \in \mathbb{R} \f$.
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 1).
 */
template <Real T, std::size_t N>
class GeometryLib_API Line : virtual public LinearObj<T, N> {
public:
    /**
     * @brief Evaluates the line at parameter t.
     * @param[in] t Real parameter value along the line direction.
     * @return Point on the line corresponding to parameter t.
     * @note Guarantees O(N) evaluation time with zero heap allocations.
     */
    Vector<T, N> getPoint(T t) const;
};

} // namespace GeometryLib
```

### 3.2 Doxygen Module Taxonomy (`@defgroup`)

| Group Identifier | Group Title | Scope |
| :--- | :--- | :--- |
| `@defgroup Core` | Core Types & Utilities | `Config.hpp`, `Exceptions.hpp`, `Vector.hpp`, `Matrix.hpp`, `PlaneProjection.hpp` |
| `@defgroup Solvers` | Numerical Solvers | `SVDSolver.hpp`, `PolynomialSolver.hpp`, `ConicUtils.hpp`, `3Dutils.hpp` |
| `@defgroup LinearObjects` | 1-M Linear Primitives | `LinearObj.hpp`, `Line.hpp`, `Ray.hpp`, `Segment.hpp` |
| `@defgroup PlanarObjects` | 2-M Planar & Conic Primitives | `Plane.hpp`, `CircleObj.hpp`, `Circle.hpp`, `Arc.hpp`, `Ellipse.hpp`, `Hyperbola.hpp`, `Parabola.hpp`, `Conic.hpp`, `PolygonObj.hpp`, `Triangle.hpp`, `RegularPolygon.hpp`, `TriangulatedPolygon.hpp`, `FreePolygon.hpp`, `2D/*` |
| `@defgroup DynamicObjects` | Dynamic Reactive System | `DynamicObj.hpp`, `DependencyGraph.hpp`, `DynamicHandle.hpp`, `DynamicPool.hpp`, `DynamicRef.hpp`, `Point.hpp`, `Point2D.hpp`, `DAngle.hpp`, `DBoundaryPoint.hpp`, `DIntersectPoint.hpp`, `1-M/dynamic/*`, `2-M/dynamic/*` |
| `@defgroup Builders` | Construction & Intersections | `builders/Point.hpp`, `builders/Linear.hpp`, `builders/Plane.hpp`, `builders/Circle.hpp`, `builders/EllipseBuilder.hpp`, `builders/Intersection.hpp`, `builders/intersections/*` |

---

## 4. Chunk Execution Roadmap

Execute the chunks sequentially to maintain continuous progress without exhausting context:

```mermaid
flowchart TD
    C1["Chunk 1: Toolchain & CI Setup"] --> C2["Chunk 2: Core & Solvers"]
    C2 --> C3["Chunk 3: 1-M Linear Primitives"]
    C3 --> C4["Chunk 4: 2-M Planar & Conics (N-D/3D)"]
    C4 --> C5["Chunk 5: 2-M Polygons & 2D Specializations"]
    C5 --> C6["Chunk 6: Dynamic Framework Core & Points"]
    C6 --> C7["Chunk 7: Dynamic Boundary & Intersect Points"]
    C7 --> C8["Chunk 8: Dynamic 1-M Primitives"]
    C8 --> C9["Chunk 9: Dynamic 2-M Primitives & Polygons"]
    C9 --> C10["Chunk 10: Construction Builders"]
    C10 --> C11["Chunk 11: Intersection Solvers"]
    C11 --> C12["Chunk 12: Guides, Static Build & Verification"]
```

### Chunk Index & Progress Tracker

- [ ] **Chunk 1:** [requirements/plan_14_part1_toolchain_and_ci.md](plan_14_part1_toolchain_and_ci.md)  
  *Toolchain configuration (`Doxyfile`, `package.json`, `sourcey.config.ts`, `.github/workflows/deploy-docs.yml`, `CMakeLists.txt`, `getting-started.md`).*
- [ ] **Chunk 2:** [requirements/plan_14_part2_core_and_solvers.md](plan_14_part2_core_and_solvers.md)  
  *Core foundation (`Config.hpp`, `Exceptions.hpp`, `Vector.hpp`, `Matrix.hpp`, `SVDSolver.hpp`, `PolynomialSolver.hpp`).*
- [ ] **Chunk 3:** [requirements/plan_14_part3_1m_linear_primitives.md](plan_14_part3_1m_linear_primitives.md)  
  *Static 1-M linear primitives (`LinearObj.hpp`, `Line.hpp`, `Ray.hpp`, `Segment.hpp`).*
- [ ] **Chunk 4:** [requirements/plan_14_part4_2m_planar_and_conics.md](plan_14_part4_2m_planar_and_conics.md)  
  *Static 2-M planar & quadric primitives (`Plane.hpp`, `Plane3D.hpp`, `CircleObj.hpp`, `Circle.hpp`, `Arc.hpp`, `Ellipse.hpp`, `Hyperbola.hpp`, `Parabola.hpp`, `Conic.hpp`).*
- [ ] **Chunk 5:** [requirements/plan_14_part5_2m_polygons_and_2d.md](plan_14_part5_2m_polygons_and_2d.md)  
  *Static polygons & explicit 2D specializations (`PolygonObj.hpp`, `Triangle.hpp`, `RegularPolygon.hpp`, `Circle2D.hpp`, `Ellipse2D.hpp`, `Conic2D.hpp`, etc.).*
- [ ] **Chunk 6:** [requirements/plan_14_part6_dynamic_core.md](plan_14_part6_dynamic_core.md)  
  *Core dynamic DAG & lifecycle (`DynamicObj.hpp`, `DependencyGraph.hpp`, `DynamicPool.hpp`, `DynamicHandle.hpp`, `Point.hpp`, `DAngle.hpp`, etc.).*
- [ ] **Chunk 7:** [requirements/plan_14_part7_dynamic_points.md](plan_14_part7_dynamic_points.md)  
  *Dynamic boundary, reflection, and intersection points (`DBoundaryPoint.hpp`, `DLinearBoundaryPoint.hpp`, `DReflectionPoint.hpp`, `DIntersectPoint.hpp`, etc.).*
- [x] **Chunk 8:** [requirements/plan_14_part8_dynamic_1m_primitives.md](plan_14_part8_dynamic_1m_primitives.md)  
  *Dynamic 1-M objects (`DLine.hpp`, `DRay.hpp`, `DSegment.hpp`, `DParallelLine.hpp`, `DOrthogonalLine.hpp`, `DPolarLine.hpp`, `DBisectorLine.hpp`, etc.).*
- [ ] **Chunk 9:** [requirements/plan_14_part9_dynamic_2m_primitives.md](plan_14_part9_dynamic_2m_primitives.md)  
  *Dynamic 2-M objects & containment (`DPlane.hpp`, `DCircle.hpp`, `DEllipse.hpp`, `DTriangle.hpp`, `DRegularPolygon.hpp`, `DBarycentricCoordinates.hpp`, `DPointInFigure.hpp`, etc.).*
- [x] **Chunk 10:** [requirements/plan_14_part10_builders.md](plan_14_part10_builders.md)  
  *Geometric builders & factories (`Point.hpp`, `Linear.hpp`, `Plane.hpp`, `Circle.hpp`, `EllipseBuilder.hpp`, `ConicBuilder.hpp`, `PolygonBuilder.hpp`, `Intersection.hpp`, etc.).*
- [ ] **Chunk 11:** [requirements/plan_14_part11_intersections.md](plan_14_part11_intersections.md)  
  *Intersection solvers & algorithms (`LinearLinear.hpp`, `LinearCircle.hpp`, `LinearConic.hpp`, `PlaneLine.hpp`, `CircleCircle.hpp`, `ConicConic.hpp`, `PlaneProjection.hpp`, etc.).*
- [ ] **Chunk 12:** [requirements/plan_14_part12_guides_and_verification.md](plan_14_part12_guides_and_verification.md)  
  *Mathematical guides review, static build generation (`npm run docs:build`), search bundle, `llms.txt`, and full zero-warning Doxygen verification.*

---

## 5. How to Execute

To make progress within free-tier limits, prompt the assistant with one chunk at a time, for example:
> *"Please execute [requirements/plan_14_part1_toolchain_and_ci.md](plan_14_part1_toolchain_and_ci.md)."*

Once verified, update the checkbox in this master tracker and proceed to the next chunk.
