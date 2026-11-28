/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DParallelRay.hpp
 * @brief Dynamic reactive semi-infinite ray parallel to a reference linear primitive in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DRay.hpp"
#include <GeometryLib/dynamic/DynamicLogic.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic semi-infinite ray in \f$ \mathbb{R}^N \f$ rooted at an anchor point and directed parallel to a reference linear object.
     * @details Inherits from @ref DRay. Given an origin anchor point \f$ \mathbf{P}_{\text{start}} \f$
     *          and a reference linear primitive \f$ \mathcal{L}_{\text{ref}} \f$ with span vector
     *          \f$ \mathbf{d} = \mathbf{e}_{\text{ref}} - \mathbf{s}_{\text{ref}} \f$, the parallel ray
     *          is parametrically defined by:
     *          \f[
     *              R(t) = \mathbf{P}_{\text{start}} + t \cdot \mathbf{d}, \quad t \ge 0
     *          \f]
     *          Endpoints are updated reactively via @ref DynamicLogic::updateParallel :
     *          \f[
     *              \mathbf{start} = \mathbf{P}_{\text{start}}, \quad \mathbf{end} = \mathbf{P}_{\text{start}} + \mathbf{d}
     *          \f]
     *
     *          ### DAG Relationships and Existence Handling
     *          - The base @ref DLinearObj constructor registers the anchor point `start` in the @ref DependencyGraph.
     *          - The reference linear primitive `direction` is stored in @ref _directionObj.
     *          - If either the origin point or reference linear primitive does not exist (`exists() == false`),
     *            this ray marks its existence flag as `false`.
     *          - If the reference object becomes degenerate (\f$ \mathbf{d} = \mathbf{0} \f$), the ray direction
     *            vector collapses to zero.
     *
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension (N >= 1).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DParallelRay : public DRay<T, N> {
    public:
        /**
         * @brief Constructs a dynamic ray parallel to a reference linear object rooted at an anchor point.
         * @param[in] start Pointer to dynamic origin point from which the ray emanates.
         * @param[in] direction Pointer to reference dynamic linear object defining the parallel orientation.
         * @throws std::invalid_argument If either `start` or `direction` is `nullptr`.
         */
        DParallelRay(Point<T, N>* start, DLinearObj<T, N>* direction) 
            : LinearObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(start)), 
                             *static_cast<Point<T, N>*>(DynamicObj::nullValidate(start))),
              DRay<T, N>(start, start), 
              _directionObj(static_cast<DLinearObj<T, N>*>(DynamicObj::nullValidate(direction)))
        {
            DParallelRay::update();
        }

        /**
         * @brief Recomputes parallel ray endpoints and existence status.
         * @details Delegates to @ref DynamicLogic::updateParallel using `_startPoint` and `_directionObj`.
         */
        void update() override {
            DynamicLogic::updateParallel(this->_startPoint, _directionObj, this->start, this->end, this->exists_);
        }

        /**
         * @brief Virtual destructor for polymorphic cleanup.
         */
        virtual ~DParallelRay() = default;

    protected:
        DLinearObj<T, N>* _directionObj; ///< Reference dynamic linear primitive supplying parallel direction.
    };

} // namespace GeometryLib
