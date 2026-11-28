# Implementation Plan 14 - Chunk 1: Documentation Toolchain & CI Setup

**Parent Requirement:** [requirements/14_code_documentation_and_sourcey_docs.md](14_code_documentation_and_sourcey_docs.md)  
**Master Plan:** [requirements/plan_14_code_documentation_and_sourcey_docs.md](plan_14_code_documentation_and_sourcey_docs.md)  
**Chunk:** 1 of 12  
**Estimated Complexity:** Low  
**Target:** Toolchain configuration files, build scripts, CI workflow, and introductory guide  

---

## 1. Objectives

1. Configure `docs/Doxyfile` to output XML format only (`GENERATE_XML = YES`, `XML_OUTPUT = xml`, `GENERATE_HTML = NO`), process all public headers in `include/GeometryLib/`, expand API macros (`GeometryLib_API`), and warn on missing documentation (`WARN_IF_UNDOCUMENTED = YES`).
2. Finalize `package.json` scripts (`docs:doxygen`, `docs:dev`, `docs:build`, `docs:preview`) with `sourcey`.
3. Configure `sourcey.config.ts` to ingest Doxygen XML and markdown guides, configure light/dark appearance, and set up sidebar navigation.
4. Establish `.github/workflows/deploy-docs.yml` to automatically build Doxygen XML, build the Sourcey static site, and deploy to GitHub Pages upon push.
5. Integrate an optional `doxygen_xml` target into root `CMakeLists.txt`.
6. Provide an introductory user guide in `docs/getting-started.md`.

---

## 2. Files to Create / Modify

| File | Status | Description |
| :--- | :--- | :--- |
| `docs/Doxyfile` | Update/Verify | Configured for XML generation and warning enforcements. |
| `package.json` | Update/Verify | Scripts for Sourcey doc generation and preview. |
| `sourcey.config.ts` | Update/Verify | Sourcey portal configuration, sidebar, and theme. |
| `.github/workflows/deploy-docs.yml` | Update/Verify | CI/CD GitHub Pages deployment workflow. |
| `CMakeLists.txt` | Modify | Add `find_package(Doxygen QUIET)` and target `doxygen_xml`. |
| `docs/getting-started.md` | Create | Getting started and library integration guide. |

---

## 3. Implementation Steps

1. **Review and Update `docs/Doxyfile`:**
   - Ensure the following flags are set:
     ```ini
     PROJECT_NAME           = "GeometryLib"
     OUTPUT_DIRECTORY       = build/docs
     INPUT                  = include/GeometryLib docs
     RECURSIVE              = YES
     GENERATE_HTML          = NO
     GENERATE_LATEX         = NO
     GENERATE_XML           = YES
     XML_OUTPUT             = xml
     XML_PROGRAMLISTING     = NO
     ENABLE_PREPROCESSING   = YES
     MACRO_EXPANSION        = YES
     EXPAND_ONLY_PREDEF     = YES
     PREDEFINED             = GeometryLib_API=
     WARN_IF_UNDOCUMENTED   = YES
     WARN_NO_PARAMDOC       = YES
     ```
2. **Review and Finalize `package.json` & `sourcey.config.ts`:**
   - Ensure clean scripts for `npm run docs:doxygen`, `npm run docs:dev`, `npm run docs:build`, `npm run docs:preview`.
   - Verify `sourcey.config.ts` references `/guides/` and `/api/` cleanly.
3. **Update `CMakeLists.txt`:**
   - Add target `doxygen_xml`:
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
4. **Create `docs/getting-started.md`:**
   - Write clear quick-start instructions for CMake FetchContent / find_package and a simple C++ code snippet.
5. **Verify GitHub Actions Workflow:**
   - Ensure `.github/workflows/deploy-docs.yml` specifies checkout, setup Doxygen, setup Node.js 22, `npm ci`, `npm run docs:build`, and `actions/deploy-pages`.

---

## 4. Verification & Acceptance Criteria

1. **CMake Target:** `cmake -B build` completes without error, and `cmake --build build --target doxygen_xml` (if doxygen installed) triggers generation.
2. **Doxygen XML Output:** Running `doxygen docs/Doxyfile` successfully generates `build/docs/xml/index.xml`.
3. **Build Integrity:** Existing C++ test suite continues to build cleanly (`cmake --build build`).
