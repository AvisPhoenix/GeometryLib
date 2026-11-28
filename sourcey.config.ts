import { defineConfig, doxygen, markdown } from "sourcey";

export default defineConfig({
  name: "GeometryLib",
  /*description:
    "A modern C++20 header-only library for N-dimensional geometry, dynamic reactive objects, and generational lifecycle management.",*/
  baseUrl: "/GeometryLib/",
  favicon: "assets/Icon.svg",
  logo: "assets/Icon.svg",

  // Navigation tabs — each tab must declare exactly one source (v3.6+)
  navigation: {
    tabs: [
      // Home tab: landing overview from docs/introduction.md
      {
        tab: "Home",
        slug: "",
        source: markdown({
          groups: [
            {
              group: "Overview",
              pages: ["docs/introduction.md"],
            },
          ],
        }),
      },

      // Guides & Math tab: all markdown guides under docs/
      {
        tab: "Guides & Math",
        slug: "guides",
        source: markdown({
          groups: [
            {
              group: "Getting Started",
              pages: ["docs/getting-started.md"],
            },
            {
              group: "Dynamic Geometry & Lifecycle",
              pages: ["docs/dynamic-objects-guide.md"],
            },
            {
              group: "Mathematical Foundations",
              pages: [
                "docs/CircleIntersectionMath.md",
                "docs/LineCircleIntersectionMath.md",
                "docs/PlaneLineIntersection.md",
                "docs/PlanePlaneIntersectionMath.md",
              ],
            },
          ],
        }),
      },

      // API Reference tab: Doxygen XML
      {
        tab: "API Reference",
        slug: "api",
        source: doxygen({
          xml: "build/docs/xml",
          language: "cpp",
          groups: true,
          index: "structured",
          // Render LaTeX math via KaTeX
        }),
      },
    ],
  },

  // LLM-friendly output
  llms: {
    generate: true,
    title: "GeometryLib API for AI pair programming",
    description:
      "Full API reference for GeometryLib — a C++20 N-dimensional geometry library with dynamic reactive objects and generational lifecycle management.",
  },

  // Output directory
  outDir: "dist",
});
