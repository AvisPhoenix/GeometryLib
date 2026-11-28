/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DParallelLine.hpp
 * @brief Dynamic reactive line parallel to a reference linear primitive in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DLine.hpp"
#include <GeometryLib/dynamic/DynamicLogic.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic line in \f$ \mathbb{R}^N \f$ constrained to pass through a dynamic anchor point and remain parallel to a reference linear object.
     * @details Inherits from @ref DLine. Given an anchor point \f$ \mathbf{P}_{\text{start}} \f$
     *          and a reference linear primitive \f$ \mathcal{L}_{\text{ref}} \f$ with span vector
     *          \f$ \mathbf{d} = \mathbf{e}_{\text{ref}} - \mathbf{s}_{\text{ref}} \f$, the parallel line
     *          is parametrically defined by:
     *          \f[
     *              L(t) = \mathbf{P}_{\text{start}} + t \cdot \mathbf{d}, \quad t \in \mathbb{R}
     *          \f]
     *          Endpoints are updated reactively via @ref DynamicLogic::updateParallel :
     *          \f[
     *              \mathbf{start} = \mathbf{P}_{\text{start}}, \quad \mathbf{end} = \mathbf{P}_{\text{start}} + \mathbf{d}
     *          \f]
     *
     *          ### DAG Relationships and Existence Handling
     *          - The base @ref DLinearObj constructor registers the anchor point `start` in the @ref DependencyGraph.
     *          - The reference linear primitive `direction` is stored in @ref _directionObj.
     *          - When updated, if either the anchor point or the reference linear object does not exist
     *            (`exists() == false`), this line marks its existence flag as `false`.
     *          - If the reference object becomes degenerate (\f$ \mathbf{d} = \mathbf{0} \f$), the parallel line
     *            degenerates to coincident endpoints.
     *
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension (N >= 1).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DParallelLine : public DLine<T, N> {
    public:
        /**
         * @brief Constructs a dynamic line parallel to a reference linear object passing through an anchor point.
         * @param[in] start Pointer to dynamic anchor point through which the parallel line passes.
         * @param[in] direction Pointer to reference dynamic linear object defining the parallel orientation.
         * @throws std::invalid_argument If either `start` or `direction` is `nullptr`.
         */
        DParallelLine(Point<T, N>* start, DLinearObj<T, N>* direction) 
            : LinearObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(start)), 
                             *static_cast<Point<T, N>*>(DynamicObj::nullValidate(start))),
              DLine<T, N>(start, start), 
              _directionObj(static_cast<DLinearObj<T, N>*>(DynamicObj::nullValidate(direction)))
        {
            DParallelLine::update();
        }

        /**
         * @brief Recomputes parallel line endpoints and existence status.
         * @details Delegates to @ref DynamicLogic::updateParallel using `_startPoint` and `_directionObj`.
         */
        void update() override {
            DynamicLogic::updateParallel(this->_startPoint, _directionObj, this->start, this->end, this->exists_);
        }

        /**
         * @brief Virtual destructor for polymorphic cleanup.
         */
        virtual ~DParallelLine() = default;

    protected:
        DLinearObj<T, N>* _directionObj; ///< Reference dynamic linear primitive supplying parallel direction.
    };

} // namespace GeometryLib
