# Implementation Plan 14 - Chunk 12: Guides, Static Build & Final Verification

**Parent Requirement:** [requirements/14_code_documentation_and_sourcey_docs.md](14_code_documentation_and_sourcey_docs.md)  
**Master Plan:** [requirements/plan_14_code_documentation_and_sourcey_docs.md](plan_14_code_documentation_and_sourcey_docs.md)  
**Chunk:** 12 of 12  
**Estimated Complexity:** Low to Medium  
**Target:** Markdown guide curation, full site compilation, search bundle verification, and GitHub Pages check  

---

## 1. Objectives

1. Review, polish, and cross-link existing mathematical markdown guides in `docs/`:
   - `docs/CircleIntersectionMath.md`
   - `docs/LineCircleIntersectionMath.md`
   - `docs/PlaneLineIntersection.md`
   - `docs/PlanePlaneIntersectionMath.md`
   - `docs/getting-started.md`
2. Run end-to-end Doxygen XML generation on the complete codebase with zero warnings.
3. Build the Sourcey static site bundle (`npm run docs:build`) producing static assets, search index, and `dist/llms.txt`.
4. Validate offline local preview (`npm run docs:preview`).

---

## 2. Tasks & Deliverables

| Deliverable | Description | Verification Method |
| :--- | :--- | :--- |
| **Markdown Guides Review** | Ensure valid markdown formatting, LaTeX math blocks (`$$...$$`), and correct navigation links. | Manual check / markdown lint |
| **`sourcey.config.ts` Finalization** | Verify all guide routes and API groups match the generated structure. | `npm run docs:build` |
| **Full Doxygen Run** | Execute clean Doxygen pass across all ~100 headers. | `doxygen docs/Doxyfile 2>&1 \| grep -i warning` returns empty |
| **Sourcey Static Output** | Generate static distribution bundle. | `dist/` contains `index.html`, `llms.txt`, and search index |
| **CI Dry-Run Check** | Check `.github/workflows/deploy-docs.yml` compatibility. | YAML syntax validation |

---

## 3. Verification & Acceptance Criteria

1. **Zero Global Doxygen Warnings:**
   ```bash
   doxygen docs/Doxyfile 2>&1 | grep -i warning
   ```
   Outputs nothing.
2. **Build Success:**
   ```bash
   npm run docs:build
   ```
   Exits with status code 0.
3. **Artifacts Present:**
   - `dist/index.html` exists.
   - `dist/llms.txt` exists.
   - Full-text search index bundle is created in `dist/`.
4. **All C++ Tests Pass:**
   ```bash
   cmake --build build && ctest --test-dir build --output-on-failure
   ```
   Everything passes cleanly.
