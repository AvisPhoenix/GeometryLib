/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DReflectionPoint.hpp
 * @brief Dynamic point reflected across a dynamic linear object (hyperplane mirror).
 * @ingroup DynamicObjects
 */

#include "Point.hpp"
#include <GeometryLib/1-M/dynamic/DLinearObj.hpp>
#include "../Config.hpp"

namespace GeometryLib {

/**
 * @brief A dynamic point that tracks the reflection of a point across a dynamic linear object.
 * @details Computes the orthogonal reflection of point \f$ P \f$ across the hyperplane (or
 *          line in 2D) defined by the dynamic linear object \f$ L \f$:
 *          \f[
 *              P' = P - 2 (\mathbf{n} \cdot (P - P_0))\,\mathbf{n}
 *          \f]
 *          where \f$ \mathbf{n} \f$ is the unit normal of \f$ L \f$ and \f$ P_0 \f$ is any
 *          point on \f$ L \f$. Internally this is computed equivalently as
 *          \f$ P' = 2B - P \f$, where \f$ B \f$ is the orthogonal projection of \f$ P \f$
 *          onto \f$ L \f$.
 *
 *          ### DAG Dependencies
 *          | Dependency | Role |
 *          |---|---|
 *          | `L` | Dynamic linear object (mirror axis/hyperplane) |
 *          | `P` | Dynamic point to reflect |
 *
 *          If either dependency does not exist, or the projection throws, `exists_` is set to
 *          `false`.
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N ≥ 1).
 * @ingroup DynamicObjects
 */
template <typename T, std::size_t N>
class GeometryLib_API DReflectionPoint : public Point<T, N> {
public:
    /**
     * @brief Constructs the reflection point from a dynamic linear object and a dynamic source point.
     * @param[in] L Dynamic linear object acting as the mirror axis or hyperplane.
     * @param[in] P Dynamic point to reflect across `L`.
     * @throws std::invalid_argument If `L` or `P` is `nullptr`.
     */
    DReflectionPoint(DLinearObj<T, N>* L, Point<T, N>* P)
        : Point<T, N>(),
          _L(static_cast<DLinearObj<T, N>*>(DynamicObj::nullValidate(L))),
          _P(static_cast<Point<T, N>*>(DynamicObj::nullValidate(P)))
    {
        DependencyGraph::instance().addDependency(_L, this);
        DependencyGraph::instance().addDependency(_P, this);
        DReflectionPoint::update();
    }

    /**
     * @brief Recomputes the reflected position from the current state of \f$ L \f$ and \f$ P \f$.
     * @details Evaluates \f$ B = L.\text{getProjection}(P) \f$ and sets
     *          \f$ P' = 2B - P \f$ component-wise.
     *          Sets `exists_ = false` if either dependency does not exist or an exception occurs.
     */
    void update() override {
        if (_L->exists() && _P->exists()) {
            try {
                Vector<T, N> B = _L->getProjection(*_P);
                
                for (std::size_t i = 0; i < N; ++i) {
                    (*this)[i] = B[i] * T{2} - (*_P)[i];
                }
                this->exists_ = true;
            } catch (...) {
                this->exists_ = false;
            }
        } else {
            this->exists_ = false;
        }
    }

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~DReflectionPoint() = default;

protected:
    DLinearObj<T, N>* _L; ///< Dynamic linear object used as the mirror axis/hyperplane.
    Point<T, N>* _P;      ///< Dynamic source point being reflected.
};

} // namespace GeometryLib
