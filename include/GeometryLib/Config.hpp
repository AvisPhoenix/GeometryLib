/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Config.hpp
 * @brief Core configuration, export macros, and basic mathematical concepts.
 * @ingroup Core
 */

/**
 * @defgroup Core Core Types & Utilities
 * @brief Foundational data structures, linear algebra types, concepts, and exceptions.
 * @details The Core module provides essential primitives for GeometryLib:
 *          - Dimension-parameterized @ref GeometryLib::Vector "Vector" and @ref GeometryLib::Matrix "Matrix" structures.
 *          - Concept definitions such as @ref GeometryLib::Real "Real".
 *          - Domain exception hierarchies for robust geometric error reporting.
 */

/**
 * @defgroup Solvers Numerical & Algebraic Solvers
 * @brief High-precision numerical methods for singular value decomposition and polynomial root finding.
 * @details The Solvers module provides:
 *          - @ref GeometryLib::solvers::SVDSolver "SVDSolver": Jacobi SVD for rank, pseudo-inverse, and nullspace.
 *          - Real root solvers for quadratic, cubic, and quartic polynomials.
 */

/**
 * @defgroup LinearObjects 1-M Linear Primitives
 * @brief Representation of one-dimensional static linear entities in N-dimensional space.
 * @details The LinearObjects module provides representations for:
 *          - @ref GeometryLib::LinearObj "LinearObj": Abstract base interface for 1-manifold linear geometry.
 *          - @ref GeometryLib::Line "Line": Infinite affine line defined by origin and direction.
 *          - @ref GeometryLib::Ray "Ray": Semi-infinite ray originating from a point.
 *          - @ref GeometryLib::Segment "Segment": Finite line segment between two endpoints.
 */

/**
 * @defgroup PlanarObjects 2-M Planar & Conic Primitives
 * @brief Static two-manifold planar surfaces, circles, polygons, and conic section primitives in N-D and 2D/3D.
 * @details The PlanarObjects module provides:
 *          - @ref GeometryLib::Plane "Plane": Hyperplane representations in N dimensions.
 *          - @ref GeometryLib::CircleObj "CircleObj", @ref GeometryLib::Circle "Circle", @ref GeometryLib::Arc "Arc": Circular geometry.
 *          - @ref GeometryLib::Ellipse "Ellipse", @ref GeometryLib::Hyperbola "Hyperbola", @ref GeometryLib::Parabola "Parabola", @ref GeometryLib::Conic "Conic": Quadric and conic sections.
 *          - Polygons, triangulations, and 2D specializations.
 */

/**
 * @defgroup DynamicObjects Dynamic Reactive Framework
 * @brief Reactive dependency graph, generational lifecycle pool, handles, and dynamic geometric entities.
 * @details The DynamicObjects module provides:
 *          - @ref GeometryLib::DynamicObj "DynamicObj": Abstract base class for reactive objects with dependency propagation.
 *          - @ref GeometryLib::DependencyGraph "DependencyGraph": DAG tracking dependencies, cycle validation, and topological updates.
 *          - @ref GeometryLib::DynamicHandle "DynamicHandle", @ref GeometryLib::DynamicPool "DynamicPool", @ref GeometryLib::DynamicRef "DynamicRef": Generational slot-map memory container and safe handles.
 *          - Dynamic scalar and vector variables (@ref GeometryLib::DNumber "DNumber", @ref GeometryLib::DSimpleNumber "DSimpleNumber", @ref GeometryLib::DVector "DVector").
 *          - Dynamic points, angles, and higher-order reactive geometric primitives.
 */

/**
 * @defgroup Builders Construction & Intersections
 * @brief Fluent builders, geometric factories, coordinate mappings, and intersection dispatchers.
 * @details The Builders module provides decoupled construction pipelines and factory interfaces:
 *          - Fluent point and linear builders (@ref GeometryLib::PolarLineFromCircleBuilder "PolarLineFromCircleBuilder", linear factories).
 *          - Planar, conic, and polynomial builders (@ref GeometryLib::ConicBuilder "ConicBuilder", @ref GeometryLib::FreePolygonBuilder "FreePolygonBuilder").
 *          - Boundary projection and closest-point queries (@ref GeometryLib::BoundaryProjectionResult "BoundaryProjectionResult", @ref GeometryLib::projectToBoundary "projectToBoundary").
 *          - Point-in-figure containment query builders (@ref GeometryLib::isInsideFigure "isInsideFigure", @ref GeometryLib::containsFigure "containsFigure").
 *          - Coordinate and matrix generators (@ref GeometryLib::identityMatrix "identityMatrix", @ref GeometryLib::constantVector "constantVector", @ref GeometryLib::randomVector "randomVector").
 *          - Unified intersection dispatch umbrella.
 */

#if defined(_WIN32) || defined(__CYGWIN__)
    #ifdef GeometryLib_EXPORTS
        #define GeometryLib_API __declspec(dllexport)
    #else
        #define GeometryLib_API __declspec(dllimport)
    #endif
#else
    #if __GNUC__ >= 4
        #define GeometryLib_API __attribute__ ((visibility ("default")))
    #else
        #define GeometryLib_API
    #endif
#endif

#include <concepts>
#include <type_traits>

namespace GeometryLib {
    /**
     * @brief Concept constraining template types to real-valued arithmetic scalars.
     * @details Constrains scalar type @p T to arithmetic types (floating-point or integral),
     *          satisfying @c std::is_arithmetic_v<T>. Typically used with @c float or @c double.
     * @tparam T Arithmetic scalar type.
     * @ingroup Core
     */
    template <typename T>
    concept Real = std::is_arithmetic_v<T>;
}
