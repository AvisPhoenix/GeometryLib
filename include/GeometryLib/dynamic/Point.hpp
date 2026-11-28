/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Point.hpp
 * @brief Representation of an independent dynamic free point in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include <cstddef>
#include <type_traits>
#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/dynamic/DynamicObj.hpp>

namespace GeometryLib {

/**
 * @brief Represents an independent dynamic free point in N-dimensional space.
 * @details Models a dynamic point whose coordinates can be freely repositioned.
 *          Inherits from @ref DynamicObj (providing reactive notifications) and
 *          @ref Vector<T, N> (providing coordinate storage and vector math).
 *
 *          When @ref setPosition is called, the point updates its coordinates and automatically
 *          calls @ref DynamicObj::notifyChanged, triggering an eager topological update traversal
 *          across all dependent dynamic primitives (lines, angles, projections, figures) in the @ref DependencyGraph.
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N >= 1).
 * @ingroup DynamicObjects
 */
template <typename T, std::size_t N>
class GeometryLib_API Point : public DynamicObj, public Vector<T, N> {
public:
    using Vector<T, N>::Vector; ///< Inherit all constructors from Vector<T, N>.

    /**
     * @brief Default constructor initializing a point at the coordinate origin.
     */
    Point() : DynamicObj(), Vector<T, N>() {}

    /**
     * @brief Variadic coordinate constructor (e.g. `Point(x, y)` or `Point(x, y, z)`).
     * @tparam Args Argument types convertible to scalar type `T`.
     * @param[in] args Coordinate values matching dimension `N`.
     */
    template <typename... Args, typename = std::enable_if_t<(sizeof...(Args) > 1 && sizeof...(Args) <= N && (std::is_convertible_v<Args, T> && ...))>>
    Point(Args... args) : DynamicObj(), Vector<T, N>{static_cast<T>(args)...} {}

    /**
     * @brief Update implementation (no-op as this is an independent source entity).
     */
    void update() override {}

    /**
     * @brief Sets the position of the point and notifies all downstream dependent objects.
     * @param[in] newPos The new position vector in \f$ \mathbb{R}^N \f$.
     */
    void setPosition(const Vector<T, N>& newPos) {
        static_cast<Vector<T, N>&>(*this) = newPos;
        this->notifyChanged();
    }

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~Point() = default;
};

} // namespace GeometryLib
