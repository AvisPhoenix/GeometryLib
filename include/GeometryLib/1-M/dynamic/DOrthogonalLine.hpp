/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DOrthogonalLine.hpp
 * @brief Dynamic reactive line orthogonal to a reference linear primitive in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DLine.hpp"
#include <GeometryLib/dynamic/DynamicLogic.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic infinite line in \f$ \mathbb{R}^N \f$ passing through an anchor point perpendicular to a reference linear object.
     * @details Inherits from @ref DLine. Given an anchor point \f$ \mathbf{P} \f$ and a reference linear
     *          primitive \f$ \mathcal{L}_{\text{ref}} \f$ defined by start point \f$ \mathbf{s} \f$ and end point \f$ \mathbf{e} \f$,
     *          the direction vector of \f$ \mathcal{L}_{\text{ref}} \f$ is \f$ \mathbf{d} = \mathbf{e} - \mathbf{s} \f$.
     *
     *          The orthogonal projection of \f$ \mathbf{P} \f$ onto the infinite line containing \f$ \mathcal{L}_{\text{ref}} \f$ is:
     *          \f[
     *              t = \frac{\mathbf{d} \cdot (\mathbf{P} - \mathbf{s})}{\|\mathbf{d}\|^2}, \quad \mathbf{P}_{\text{proj}} = \mathbf{s} + t \cdot \mathbf{d}
     *          \f]
     *          The orthogonal line connects \f$ \mathbf{start} = \mathbf{P} \f$ and \f$ \mathbf{end} = \mathbf{P}_{\text{proj}} \f$,
     *          yielding a direction vector perpendicular to \f$ \mathbf{d} \f$:
     *          \f[
     *              \mathbf{d} \cdot (\mathbf{P}_{\text{proj}} - \mathbf{P}) = 0
     *          \f]
     *
     *          ### DAG Relationships and Existence Handling
     *          - The base @ref DLinearObj constructor registers the anchor point `start` in the @ref DependencyGraph.
     *          - The reference linear primitive `L` is retained in @ref _refObj.
     *          - When updated, if either the anchor point or reference object does not exist (`exists() == false`),
     *            this line marks its existence flag as `false`.
     *          - If the anchor point lies on the reference line, \f$ \mathbf{P} = \mathbf{P}_{\text{proj}} \f$, yielding coincident endpoints.
     *
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension (N >= 1).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DOrthogonalLine : public DLine<T, N> {
    public:
        /**
         * @brief Constructs a dynamic line orthogonal to a reference linear object through an anchor point.
         * @param[in] start Pointer to dynamic anchor point through which the perpendicular line passes.
         * @param[in] L Pointer to reference dynamic linear object to which this line is orthogonal.
         * @throws std::invalid_argument If either `start` or `L` is `nullptr`.
         */
        DOrthogonalLine(Point<T, N>* start, DLinearObj<T, N>* L) 
            : LinearObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(start)), 
                             *static_cast<Point<T, N>*>(DynamicObj::nullValidate(start))),
              DLine<T, N>(start, start), 
              _refObj(static_cast<DLinearObj<T, N>*>(DynamicObj::nullValidate(L)))
        {
            DOrthogonalLine::update();
        }

        /**
         * @brief Recomputes orthogonal perpendicular projection endpoints and existence status.
         * @details Delegates to @ref DynamicLogic::updateOrthogonal using `_startPoint` and `_refObj`.
         */
        void update() override {
            DynamicLogic::updateOrthogonal(this->_startPoint, _refObj, this->start, this->end, this->exists_);
        }

        /**
         * @brief Virtual destructor for polymorphic cleanup.
         */
        virtual ~DOrthogonalLine() = default;

    protected:
        DLinearObj<T, N>* _refObj; ///< Reference dynamic linear primitive supplying baseline direction.
    };

} // namespace GeometryLib
