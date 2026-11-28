/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DBisectorSegment.hpp
 * @brief Dynamic reactive angle bisector segment defined by three dynamic points in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DSegment.hpp"
#include <GeometryLib/dynamic/DynamicLogic.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic finite segment bisecting the angle formed by three dynamic points \f$ (A, B, C) \f$ at vertex \f$ B \f$.
     * @details Inherits from @ref DSegment. Given three dynamic points \f$ \mathbf{A}, \mathbf{B}, \mathbf{C} \f$,
     *          the bisector segment connects vertex \f$ \mathbf{B} \f$ to the midpoint of the rhombus formed by
     *          the equalized arm vectors.
     *
     *          ### Mathematical Formulation
     *          Using the rhombus construction, a point along ray \f$ \mathbf{BC} \f$ at distance \f$ \|\mathbf{A} - \mathbf{B}\| \f$ is:
     *          \f[
     *              \mathbf{C}' = \mathbf{B} + \|\mathbf{A} - \mathbf{B}\| \frac{\mathbf{C} - \mathbf{B}}{\|\mathbf{C} - \mathbf{B}\|}
     *          \f]
     *          The bisector segment directly connects \f$ \mathbf{start} = \mathbf{B} \f$ and \f$ \mathbf{end} = \frac{1}{2}(\mathbf{A} + \mathbf{C}') \f$:
     *          \f[
     *              S(t) = (1 - t) \mathbf{B} + t \cdot \mathbf{end}, \quad t \in [0, 1]
     *          \f]
     *
     *          ### DAG Relationships and Degeneracy Handling
     *          - Base @ref DLinearObj constructor registers vertex point `b` and arm point `a` in the @ref DependencyGraph.
     *          - All three points `_pointA`, `_pointB`, and `_pointC` are verified during @ref update via @ref DynamicLogic::updateBisector.
     *          - If any of the three points ceases to exist (`exists() == false`), the bisector existence status becomes `false`.
     *          - If \f$ \mathbf{B} = \mathbf{C} \f$ or \f$ \mathbf{B} = \mathbf{A} \f$, vector normalization collapses, yielding degenerate endpoints.
     *
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension (N >= 1).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DBisectorSegment : public DSegment<T, N> {
    public:
        /**
         * @brief Constructs a dynamic angle bisector segment defined by three points.
         * @param[in] a Pointer to first dynamic arm point \f$ A \f$.
         * @param[in] b Pointer to dynamic vertex point \f$ B \f$.
         * @param[in] c Pointer to second dynamic arm point \f$ C \f$.
         * @throws std::invalid_argument If any pointer `a`, `b`, or `c` is `nullptr`.
         */
        DBisectorSegment(Point<T, N>* a, Point<T, N>* b, Point<T, N>* c) 
            : LinearObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(b)), 
                             *static_cast<Point<T, N>*>(DynamicObj::nullValidate(a))),
              DSegment<T, N>(b, a), 
              _pointA(static_cast<Point<T, N>*>(DynamicObj::nullValidate(a))),
              _pointB(static_cast<Point<T, N>*>(DynamicObj::nullValidate(b))),
              _pointC(static_cast<Point<T, N>*>(DynamicObj::nullValidate(c)))
        {
            DBisectorSegment::update();
        }

        /**
         * @brief Recomputes angle bisector endpoints and existence status.
         * @details Delegates to @ref DynamicLogic::updateBisector using `_pointA`, `_pointB`, and `_pointC`.
         */
        void update() override {
            DynamicLogic::updateBisector(_pointA, _pointB, _pointC, this->start, this->end, this->exists_);
        }

        /**
         * @brief Virtual destructor for polymorphic cleanup.
         */
        virtual ~DBisectorSegment() = default;

    protected:
        Point<T, N>* _pointA; ///< Pointer to first dynamic arm point \f$ A \f$.
        Point<T, N>* _pointB; ///< Pointer to vertex dynamic point \f$ B \f$.
        Point<T, N>* _pointC; ///< Pointer to second dynamic arm point \f$ C \f$.
    };

} // namespace GeometryLib
