/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Exceptions.hpp
 * @brief Custom geometric exception definitions for domain-specific error handling.
 * @ingroup Core
 */

#include "Config.hpp"
#include <stdexcept>
#include <string>

namespace GeometryLib {

    /**
     * @brief Exception thrown when no geometric intersection exists between two primitives.
     * @details Raised by intersection routines when elements are parallel, disjoint, or
     *          do not satisfy geometric proximity constraints.
     * @ingroup Core
     */
    class GeometryLib_API NoIntersectionException : public std::runtime_error {
    public:
        /**
         * @brief Constructs a new NoIntersectionException with a default message.
         */
        NoIntersectionException() : std::runtime_error("No intersection exists between the geometric objects.") {}
    };

    /**
     * @brief Exception thrown when linear objects overlap or are collinear.
     * @details Raised when two linear objects (e.g., lines, segments, rays) are collinear
     *          and share infinitely many points or segments, preventing a single intersection point.
     * @ingroup Core
     */
    class GeometryLib_API OverlappingLinearObjectsException : public std::runtime_error {
    public:
        /**
         * @brief Constructs a new OverlappingLinearObjectsException with a default message.
         */
        OverlappingLinearObjectsException() : std::runtime_error("The linear objects are collinear and overlap/are part of the same line.") {}
    };

    /**
     * @brief Exception thrown when a point is expected to lie on the perimeter of a circular or conic object but does not.
     * @details Raised during operations that require boundary point validation (e.g. tangent construction).
     * @ingroup Core
     */
    class GeometryLib_API PointNotOnPerimeterException : public std::runtime_error {
    public:
        /**
         * @brief Constructs a new PointNotOnPerimeterException with a default message.
         */
        PointNotOnPerimeterException() : std::runtime_error("The point is not on the perimeter of the circular object.") {}
    };

    /**
     * @brief Exception thrown when a point is strictly inside a circular or conic object.
     * @details Raised when constructing tangents or polar lines from an interior point where real tangents do not exist.
     * @ingroup Core
     */
    class GeometryLib_API PointInsideException : public std::runtime_error {
    public:
        /**
         * @brief Constructs a new PointInsideException with a default message.
         */
        PointInsideException() : std::runtime_error("The point is inside the circular object.") {}
    };

    /**
     * @brief Exception thrown when a point is not located on the embedding plane of a planar primitive.
     * @details Raised when a 3D or N-D planar primitive requires coplanar coordinates for an operation.
     * @ingroup Core
     */
    class GeometryLib_API PointNotOnThePlaneException : public std::runtime_error {
    public:
        /**
         * @brief Constructs a new PointNotOnThePlaneException with a default message.
         */
        PointNotOnThePlaneException() : std::runtime_error("The point is not on the plane of the circular object.") {}
    };

    /**
     * @brief Exception thrown when points intended to construct a circle or non-degenerate planar object are collinear.
     * @details Three collinear points define a line rather than a unique circle.
     * @ingroup Core
     */
    class GeometryLib_API ItIsALineException : public std::runtime_error {
    public:
        /**
         * @brief Constructs a new ItIsALineException with a default message.
         */
        ItIsALineException() : std::runtime_error("The points do not form a circle. Are collinear.") {}
    };

    /**
     * @brief Exception thrown when points defining a geometric primitive are duplicate or coincident.
     * @ingroup Core
     */
    class GeometryLib_API RepeatedPointsException : public std::runtime_error {
    public:
        /**
         * @brief Constructs a RepeatedPointsException with string point identifiers.
         * @param[in] p1Name Name or identifier of the first point.
         * @param[in] p2Name Name or identifier of the duplicate point.
         */
        RepeatedPointsException(const std::string& p1Name, const std::string& p2Name)
            : std::runtime_error("The points " + p1Name + " and " + p2Name + " are repeated.") {}

        /**
         * @brief Constructs a RepeatedPointsException with character point identifiers.
         * @param[in] p1Name Character label of the first point.
         * @param[in] p2Name Character label of the duplicate point.
         */
        RepeatedPointsException(char p1Name, char p2Name)
            : std::runtime_error("The points " + std::string(1, p1Name) + " and " + std::string(1, p2Name) + " are repeated.") {}
    };

    /**
     * @brief Exception thrown when two objects are determined to be the same when they should be distinct.
     * @ingroup Core
     */
    class GeometryLib_API AreSameObject : public std::runtime_error {
    public:
        /**
         * @brief Constructs an AreSameObject exception with a default message.
         */
        AreSameObject() : std::runtime_error("The objects are the same.") {}

        /**
         * @brief Constructs an AreSameObject exception with a custom descriptive message.
         * @param[in] message Explanatory string describing the duplicate object error.
         */
        explicit AreSameObject(const std::string& message) : std::runtime_error(message) {}
    };

    /**
     * @brief Exception thrown when a line is contained entirely within a plane during intersection testing.
     * @details Indicates coplanar containment resulting in an infinite number of intersection points.
     * @ingroup Core
     */
    class GeometryLib_API LineInPlaneException : public std::runtime_error {
    public:
        /**
         * @brief Constructs a new LineInPlaneException with a default message.
         */
        LineInPlaneException() : std::runtime_error("The line is part of the plane.") {}
    };

    /**
     * @brief Exception thrown when an unexpected internal error or invalid state is encountered.
     * @ingroup Core
     */
    class GeometryLib_API UnexpectedException : public std::runtime_error {
    public:
        /**
         * @brief Constructs an UnexpectedException with an error message.
         * @param[in] msg Diagnostic message details.
         */
        explicit UnexpectedException(std::string msg) : std::runtime_error("Something went wrong unexpectedly: " + msg) {}
    };

    /**
     * @brief Exception thrown when an operation is performed on an empty polygon.
     * @ingroup Core
     */
    class GeometryLib_API EmptyPolygonException : public std::runtime_error {
    public:
        /**
         * @brief Constructs a new EmptyPolygonException with a default message.
         */
        EmptyPolygonException() : std::runtime_error("The polygon is empty.") {}
    };

    /**
     * @brief Exception thrown when a triangle is degenerate (collinear or coincident vertices).
     * @ingroup Core
     */
    class GeometryLib_API DegenerateTriangleException : public std::runtime_error {
    public:
        /**
         * @brief Constructs a DegenerateTriangleException with a default message.
         */
        DegenerateTriangleException() : std::runtime_error("Degenerate triangle: vertices are collinear.") {}

        /**
         * @brief Constructs a DegenerateTriangleException with a custom message.
         * @param[in] message Explanatory error message.
         */
        explicit DegenerateTriangleException(const std::string& message) : std::runtime_error(message) {}
    };

} // namespace GeometryLib
