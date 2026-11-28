/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DBisectorRay.hpp
 * @brief Dynamic reactive angle bisector ray defined by three dynamic points in N-dimensional space.
 * @ingroup DynamicObjects
 */

#include "DRay.hpp"
#include <GeometryLib/dynamic/DynamicLogic.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic semi-infinite ray bisecting the angle formed by three dynamic points \f$ (A, B, C) \f$ at vertex \f$ B \f$.
     * @details Inherits from @ref DRay. Given three dynamic points \f$ \mathbf{A}, \mathbf{B}, \mathbf{C} \f$,
     *          the bisector ray emanates from vertex \f$ \mathbf{B} \f$ into the interior angle between rays
     *          \f$ \mathbf{BA} \f$ and \f$ \mathbf{BC} \f$.
     *
     *          ### Mathematical Formulation
     *          Using the rhombus construction, a point along ray \f$ \mathbf{BC} \f$ at distance \f$ \|\mathbf{A} - \mathbf{B}\| \f$ is:
     *          \f[
     *              \mathbf{C}' = \mathbf{B} + \|\mathbf{A} - \mathbf{B}\| \frac{\mathbf{C} - \mathbf{B}}{\|\mathbf{C} - \mathbf{B}\|}
     *          \f]
     *          The bisector ray is rooted at \f$ \mathbf{start} = \mathbf{B} \f$ and directed toward \f$ \mathbf{end} = \frac{1}{2}(\mathbf{A} + \mathbf{C}') \f$:
     *          \f[
     *              R(t) = \mathbf{B} + t \cdot (\mathbf{end} - \mathbf{B}), \quad t \ge 0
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
    class GeometryLib_API DBisectorRay : public DRay<T, N> {
    public:
        /**
         * @brief Constructs a dynamic angle bisector ray defined by three points.
         * @param[in] a Pointer to first dynamic arm point \f$ A \f$.
         * @param[in] b Pointer to dynamic vertex point \f$ B \f$.
         * @param[in] c Pointer to second dynamic arm point \f$ C \f$.
         * @throws std::invalid_argument If any pointer `a`, `b`, or `c` is `nullptr`.
         */
        DBisectorRay(Point<T, N>* a, Point<T, N>* b, Point<T, N>* c) 
            : LinearObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(b)), 
                             *static_cast<Point<T, N>*>(DynamicObj::nullValidate(a))),
              DRay<T, N>(b, a), 
              _pointA(static_cast<Point<T, N>*>(DynamicObj::nullValidate(a))),
              _pointB(static_cast<Point<T, N>*>(DynamicObj::nullValidate(b))),
              _pointC(static_cast<Point<T, N>*>(DynamicObj::nullValidate(c)))
        {
            DBisectorRay::update();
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
        virtual ~DBisectorRay() = default;

    protected:
        Point<T, N>* _pointA; ///< Pointer to first dynamic arm point \f$ A \f$.
        Point<T, N>* _pointB; ///< Pointer to vertex dynamic point \f$ B \f$.
        Point<T, N>* _pointC; ///< Pointer to second dynamic arm point \f$ C \f$.
    };

} // namespace GeometryLib
