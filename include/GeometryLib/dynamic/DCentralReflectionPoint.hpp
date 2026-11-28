/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DCentralReflectionPoint.hpp
 * @brief Dynamic point reflected across a central (pivot) point.
 * @ingroup DynamicObjects
 */

#include "Point.hpp"
#include "../Config.hpp"

namespace GeometryLib {

/**
 * @brief A dynamic point that tracks the central reflection (point symmetry) of a source point
 *        about a dynamic center.
 * @details Computes the central reflection of point \f$ A \f$ across pivot \f$ C \f$:
 *          \f[
 *              A' = 2C - A
 *          \f]
 *          This is equivalent to rotating \f$ A \f$ by \f$ 180° \f$ about \f$ C \f$.
 *
 *          ### DAG Dependencies
 *          | Dependency | Role |
 *          |---|---|
 *          | `A` | Dynamic source point to reflect |
 *          | `C` | Dynamic center (pivot) point |
 *
 *          If either `A` or `C` does not exist, `exists_` is set to `false`.
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N ≥ 1).
 * @ingroup DynamicObjects
 */
template <typename T, std::size_t N>
class GeometryLib_API DCentralReflectionPoint : public Point<T, N> {
public:
    /**
     * @brief Constructs the central reflection point.
     * @param[in] A Dynamic source point to reflect.
     * @param[in] C Dynamic center (pivot) point to reflect across.
     * @throws std::invalid_argument If `A` or `C` is `nullptr`.
     */
    DCentralReflectionPoint(Point<T, N>* A, Point<T, N>* C)
        : Point<T, N>(),
          _A(static_cast<Point<T, N>*>(DynamicObj::nullValidate(A))),
          _C(static_cast<Point<T, N>*>(DynamicObj::nullValidate(C)))
    {
        DependencyGraph::instance().addDependency(_A, this);
        DependencyGraph::instance().addDependency(_C, this);
        DCentralReflectionPoint::update();
    }

    /**
     * @brief Recomputes the reflected point from the current positions of \f$ A \f$ and \f$ C \f$.
     * @details Evaluates \f$ A' = 2C - A \f$ component-wise.
     *          Sets `exists_ = false` if either dependency does not exist.
     */
    void update() override {
        if (!_A->exists() || !_C->exists()) { this->exists_ = false; return; }
        Vector<T, N> result = (*_C) * T{2} - (*_A);
        for (std::size_t i = 0; i < N; ++i) (*this)[i] = result[i];
        this->exists_ = true;
    }

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~DCentralReflectionPoint() = default;

protected:
    Point<T, N>* _A; ///< Dynamic source point being reflected.
    Point<T, N>* _C; ///< Dynamic center (pivot) point.
};

} // namespace GeometryLib
