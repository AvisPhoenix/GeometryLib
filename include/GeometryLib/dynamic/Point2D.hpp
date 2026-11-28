/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Point2D.hpp
 * @brief Explicit 2D dynamic free point specialization with named coordinate accessors.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/dynamic/Point.hpp>

namespace GeometryLib {

/**
 * @brief Explicit two-dimensional dynamic free point specialization.
 * @details Specializes @ref Point for 2D Euclidean space (\f$ \mathbb{R}^2 \f$).
 *          Provides convenient named coordinate accessors `x()` and `y()` while
 *          retaining reactive notification capabilities via @ref Point::setPosition
 *          and DAG registration.
 *
 * @tparam T Floating-point scalar type.
 * @ingroup DynamicObjects
 */
template <typename T>
class GeometryLib_API Point2D : public Point<T, 2> {
public:
    using Point<T, 2>::Point; ///< Inherit constructors from Point<T, 2>.

    /**
     * @brief Default constructor initializing a 2D point at (0, 0).
     */
    Point2D() : Point<T, 2>() {}

    /**
     * @brief Constructs a 2D point from explicit x and y coordinates.
     * @param[in] x Initial x-coordinate value.
     * @param[in] y Initial y-coordinate value.
     */
    Point2D(T x, T y) : Point<T, 2>({x, y}) {}

    /**
     * @brief Mutable reference to the x-coordinate.
     * @return Reference to the first coordinate element.
     */
    T& x() { return (*this)[0]; }

    /**
     * @brief Const reference to the x-coordinate.
     * @return Const reference to the first coordinate element.
     */
    const T& x() const { return (*this)[0]; }

    /**
     * @brief Mutable reference to the y-coordinate.
     * @return Reference to the second coordinate element.
     */
    T& y() { return (*this)[1]; }

    /**
     * @brief Const reference to the y-coordinate.
     * @return Const reference to the second coordinate element.
     */
    const T& y() const { return (*this)[1]; }

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~Point2D() = default;
};

} // namespace GeometryLib
