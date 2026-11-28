/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DParallelSegment.hpp
 * @brief Dynamic reactive finite line segment parallel to a reference linear primitive in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DSegment.hpp"
#include <GeometryLib/dynamic/DynamicLogic.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic finite line segment in \f$ \mathbb{R}^N \f$ starting at an anchor point and extending parallel to a reference linear object.
     * @details Inherits from @ref DSegment. Given an anchor start point \f$ \mathbf{P}_{\text{start}} \f$
     *          and a reference linear primitive \f$ \mathcal{L}_{\text{ref}} \f$ with span vector
     *          \f$ \mathbf{d} = \mathbf{e}_{\text{ref}} - \mathbf{s}_{\text{ref}} \f$, the parallel segment
     *          is parametrically defined by:
     *          \f[
     *              S(t) = (1 - t) \mathbf{P}_{\text{start}} + t (\mathbf{P}_{\text{start}} + \mathbf{d}), \quad t \in [0, 1]
     *          \f]
     *          Endpoints are updated reactively via @ref DynamicLogic::updateParallel :
     *          \f[
     *              \mathbf{start} = \mathbf{P}_{\text{start}}, \quad \mathbf{end} = \mathbf{P}_{\text{start}} + \mathbf{d}
     *          \f]
     *          The segment length matches the length of the reference linear object:
     *          \f$ \|\mathbf{end} - \mathbf{start}\| = \|\mathbf{d}\| \f$.
     *
     *          ### DAG Relationships and Existence Handling
     *          - The base @ref DLinearObj constructor registers the anchor point `start` in the @ref DependencyGraph.
     *          - The reference linear primitive `direction` is stored in @ref _directionObj.
     *          - If either the anchor point or reference linear primitive does not exist (`exists() == false`),
     *            this segment marks its existence flag as `false`.
     *          - If the reference object becomes degenerate (\f$ \mathbf{d} = \mathbf{0} \f$), the segment
     *            degenerates into a single point.
     *
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension (N >= 1).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DParallelSegment : public DSegment<T, N> {
    public:
        /**
         * @brief Constructs a dynamic segment parallel to a reference linear object rooted at an anchor point.
         * @param[in] start Pointer to dynamic start anchor point.
         * @param[in] direction Pointer to reference dynamic linear object defining the parallel orientation and length.
         * @throws std::invalid_argument If either `start` or `direction` is `nullptr`.
         */
        DParallelSegment(Point<T, N>* start, DLinearObj<T, N>* direction) 
            : LinearObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(start)), 
                             *static_cast<Point<T, N>*>(DynamicObj::nullValidate(start))),
              DSegment<T, N>(start, start), 
              _directionObj(static_cast<DLinearObj<T, N>*>(DynamicObj::nullValidate(direction)))
        {
            DParallelSegment::update();
        }

        /**
         * @brief Recomputes parallel segment endpoints and existence status.
         * @details Delegates to @ref DynamicLogic::updateParallel using `_startPoint` and `_directionObj`.
         */
        void update() override {
            DynamicLogic::updateParallel(this->_startPoint, _directionObj, this->start, this->end, this->exists_);
        }

        /**
         * @brief Virtual destructor for polymorphic cleanup.
         */
        virtual ~DParallelSegment() = default;

    protected:
        DLinearObj<T, N>* _directionObj; ///< Reference dynamic linear primitive supplying parallel direction and span.
    };

} // namespace GeometryLib
