/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DOrthogonalRay.hpp
 * @brief Dynamic reactive semi-infinite ray orthogonal to a reference linear primitive in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DRay.hpp"
#include <GeometryLib/dynamic/DynamicLogic.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic semi-infinite ray in \f$ \mathbb{R}^N \f$ rooted at an anchor point directed toward its orthogonal projection on a reference linear object.
     * @details Inherits from @ref DRay. Given an anchor point \f$ \mathbf{P} \f$ and a reference linear
     *          primitive \f$ \mathcal{L}_{\text{ref}} \f$ defined by start point \f$ \mathbf{s} \f$ and end point \f$ \mathbf{e} \f$,
     *          the direction vector of \f$ \mathcal{L}_{\text{ref}} \f$ is \f$ \mathbf{d} = \mathbf{e} - \mathbf{s} \f$.
     *
     *          The orthogonal projection of \f$ \mathbf{P} \f$ onto the line containing \f$ \mathcal{L}_{\text{ref}} \f$ is:
     *          \f[
     *              t = \frac{\mathbf{d} \cdot (\mathbf{P} - \mathbf{s})}{\|\mathbf{d}\|^2}, \quad \mathbf{P}_{\text{proj}} = \mathbf{s} + t \cdot \mathbf{d}
     *          \f]
     *          The orthogonal ray is rooted at \f$ \mathbf{start} = \mathbf{P} \f$ and emanates toward \f$ \mathbf{end} = \mathbf{P}_{\text{proj}} \f$:
     *          \f[
     *              R(u) = \mathbf{P} + u \cdot (\mathbf{P}_{\text{proj}} - \mathbf{P}), \quad u \ge 0
     *          \f]
     *
     *          ### DAG Relationships and Existence Handling
     *          - The base @ref DLinearObj constructor registers the anchor point `start` in the @ref DependencyGraph.
     *          - The reference linear primitive `L` is retained in @ref _refObj.
     *          - If either the anchor point or reference object does not exist (`exists() == false`),
     *            this ray marks its existence flag as `false`.
     *          - If \f$ \mathbf{P} \f$ lies on \f$ \mathcal{L}_{\text{ref}} \f$, \f$ \mathbf{P} = \mathbf{P}_{\text{proj}} \f$, resulting in a zero-length direction vector.
     *
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension (N >= 1).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DOrthogonalRay : public DRay<T, N> {
    public:
        /**
         * @brief Constructs a dynamic ray orthogonal to a reference linear object rooted at an anchor point.
         * @param[in] start Pointer to dynamic origin anchor point.
         * @param[in] L Pointer to reference dynamic linear object to which this ray is perpendicular.
         * @throws std::invalid_argument If either `start` or `L` is `nullptr`.
         */
        DOrthogonalRay(Point<T, N>* start, DLinearObj<T, N>* L) 
            : LinearObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(start)), 
                             *static_cast<Point<T, N>*>(DynamicObj::nullValidate(start))),
              DRay<T, N>(start, start), 
              _refObj(static_cast<DLinearObj<T, N>*>(DynamicObj::nullValidate(L)))
        {
            DOrthogonalRay::update();
        }

        /**
         * @brief Recomputes orthogonal ray endpoints and existence status.
         * @details Delegates to @ref DynamicLogic::updateOrthogonal using `_startPoint` and `_refObj`.
         */
        void update() override {
            DynamicLogic::updateOrthogonal(this->_startPoint, _refObj, this->start, this->end, this->exists_);
        }

        /**
         * @brief Virtual destructor for polymorphic cleanup.
         */
        virtual ~DOrthogonalRay() = default;

    protected:
        DLinearObj<T, N>* _refObj; ///< Reference dynamic linear primitive supplying baseline direction.
    };

} // namespace GeometryLib
