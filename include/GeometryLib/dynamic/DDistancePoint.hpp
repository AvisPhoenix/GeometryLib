/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DDistancePoint.hpp
 * @brief Dynamic point located at a signed distance along a dynamic linear object.
 * @ingroup DynamicObjects
 */

#include "Point.hpp"
#include <GeometryLib/1-M/dynamic/DLinearObj.hpp>
#include "../Config.hpp"

namespace GeometryLib {

/**
 * @brief A dynamic point located at a fixed signed distance from the start of a dynamic linear object.
 * @details Maintains a point that always lies on the dynamic linear object \f$ L \f$ at a
 *          signed distance \f$ d \f$ from its start endpoint, measured along the direction
 *          \f$ \hat{u} = (E - S) / \|E - S\| \f$:
 *          \f[
 *              P = S + d \,\hat{u}
 *          \f]
 *          where \f$ S \f$ and \f$ E \f$ are the start and end target positions of \f$ L \f$.
 *
 *          If \f$ \|E - S\| \leq 10^{-12} \f$ (degenerate linear object with zero length), the
 *          point falls back to \f$ P = S \f$.
 *
 *          The distance value is read from an **external** pointer `distance` on every update;
 *          the caller is responsible for its lifetime.
 *
 *          ### DAG Dependencies
 *          | Dependency | Condition |
 *          |---|---|
 *          | `L` | Always registered |
 *
 *          Note: `distance` is a raw scalar pointer and is *not* registered as a DAG dependency.
 *          If the distance value changes externally, call @ref DynamicObj::notifyChanged manually
 *          or re-trigger an update on `L`.
 *
 *          Sets `exists_ = false` when `L` does not exist.
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N ≥ 1).
 * @ingroup DynamicObjects
 */
template <typename T, std::size_t N>
class GeometryLib_API DDistancePoint : public Point<T, N> {
public:
    /**
     * @brief Constructs the distance point.
     * @param[in] L        Dynamic linear object providing the direction and start position.
     * @param[in] distance Pointer to the signed distance value \f$ d \f$. The pointed-to value
     *                     is read on every @ref update call. Must remain valid for the lifetime
     *                     of this object.
     * @throws std::invalid_argument If `L` is `nullptr`.
     * @throws std::invalid_argument If `distance` is `nullptr`.
     */
    DDistancePoint(DLinearObj<T, N>* L, T* distance)
        : Point<T, N>(),
          _L(static_cast<DLinearObj<T, N>*>(DynamicObj::nullValidate(L))),
          _distance(distance)
    {
        if (distance == nullptr) throw std::invalid_argument("Distance pointer cannot be null.");
        DependencyGraph::instance().addDependency(_L, this);
        DDistancePoint::update();
    }

    /**
     * @brief Recomputes the point position from the current state of \f$ L \f$ and `*distance`.
     * @details Evaluates \f$ P = S + d \cdot \hat{u} \f$ where \f$ \hat{u} \f$ is the unit
     *          direction of `L` (computed in-place to avoid temporary allocations). If `L` does
     *          not exist, sets `exists_ = false`. If the linear object has zero length
     *          (\f$ \|E - S\| \leq 10^{-12} \f$), places \f$ P \f$ at \f$ S \f$.
     */
    void update() override {
        if (_L->exists()) {
            Vector<T, N> const& s = _L->getStartTarget();
            Vector<T, N> const& e = _L->getEndTarget();
            
            // Optimized update to avoid unnecessary temporal variables.
            // We calculate direction directly into this point's data.
            for (std::size_t i = 0; i < N; ++i) {
                (*this)[i] = e[i] - s[i];
            }
            
            T len = this->norm2();
            if (len > T{1e-12}) {
                T factor = (*_distance) / len;
                for (std::size_t i = 0; i < N; ++i) {
                    (*this)[i] = s[i] + (*this)[i] * factor;
                }
            } else {
                // If the object has no length, the point is at the start.
                for (std::size_t i = 0; i < N; ++i) {
                    (*this)[i] = s[i];
                }
            }
            this->exists_ = true;
        } else {
            this->exists_ = false;
        }
    }

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~DDistancePoint() = default;

protected:
    DLinearObj<T, N>* _L;  ///< Dynamic linear object providing direction and start position.
    T* _distance;           ///< External pointer to the signed distance scalar \f$ d \f$.
};

} // namespace GeometryLib
