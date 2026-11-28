/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DynamicLogic.hpp
 * @brief Common static update routines and geometric evaluations for dynamic primitives.
 * @ingroup DynamicObjects
 */

#include <cstddef>
#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/1-M/dynamic/DLinearObj.hpp>

namespace GeometryLib {

/**
 * @brief Static utility struct containing shared geometric calculations for dynamic primitives.
 * @details Centralizes reactive update formulas for common geometric constructions:
 *          - Angle bisectors
 *          - Parallel line / ray / segment targets
 *          - Orthogonal perpendicular projections
 *
 * @ingroup DynamicObjects
 */
struct DynamicLogic {
    /**
     * @brief Computes endpoints and existence status for an angle bisector.
     * @details Evaluates the angle bisector originating at vertex \f$ B \f$ between rays \f$ BA \f$ and \f$ BC \f$:
     *          \f[
     *              \mathbf{start} = \mathbf{B}, \quad \mathbf{end} = \frac{1}{2}\left(\mathbf{A} + \mathbf{B} + \|\mathbf{A} - \mathbf{B}\| \frac{\mathbf{C} - \mathbf{B}}{\|\mathbf{C} - \mathbf{B}\|}\right)
     *          \f]
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension.
     * @param[in] a Pointer to first dynamic point \f$ A \f$.
     * @param[in] b Pointer to vertex dynamic point \f$ B \f$.
     * @param[in] c Pointer to third dynamic point \f$ C \f$.
     * @param[out] startTarget Reference receiving bisector start position vector.
     * @param[out] endTarget Reference receiving bisector target direction point vector.
     * @param[out] exists Reference receiving output existence boolean flag.
     */
    template <typename T, std::size_t N>
    static void updateBisector(Point<T, N>* a, Point<T, N>* b, Point<T, N>* c, 
                             Vector<T, N>& startTarget, Vector<T, N>& endTarget, bool& exists) {
        if (a->exists() && b->exists() && c->exists()) {
            startTarget = *b;
            T distAB = (*a - *b).norm2();
            endTarget = (*c - *b);
            endTarget.normalize();
            endTarget = *b + endTarget * distAB;
            endTarget = (*a + endTarget) * T{0.5};
            exists = true;
        } else {
            exists = false;
        }
    }

    /**
     * @brief Computes endpoints and existence status for a parallel linear object.
     * @details Sets the start anchor to \f$ \mathbf{p} \f$ and matches the direction vector of `directionObj`.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension.
     * @param[in] startPoint Pointer to anchor dynamic point.
     * @param[in] directionObj Pointer to reference dynamic linear primitive.
     * @param[out] startTarget Reference receiving parallel start position vector.
     * @param[out] endTarget Reference receiving parallel end position vector.
     * @param[out] exists Reference receiving output existence boolean flag.
     */
    template <typename T, std::size_t N>
    static void updateParallel(Point<T, N>* startPoint, DLinearObj<T, N>* directionObj,
                             Vector<T, N>& startTarget, Vector<T, N>& endTarget, bool& exists) {
        if (startPoint->exists() && directionObj->exists()) {
            startTarget = *startPoint;
            endTarget = startTarget + (directionObj->getEndTarget() - directionObj->getStartTarget());
            exists = true;
        } else {
            exists = false;
        }
    }

    /**
     * @brief Computes endpoints and existence status for an orthogonal perpendicular linear object.
     * @details Projects `startPoint` orthogonally onto the infinite line containing `refObj`.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension.
     * @param[in] startPoint Pointer to anchor dynamic point.
     * @param[in] refObj Pointer to reference dynamic linear primitive to be orthogonal to.
     * @param[out] startTarget Reference receiving orthogonal start position vector.
     * @param[out] endTarget Reference receiving projected foot point vector.
     * @param[out] exists Reference receiving output existence boolean flag.
     */
    template <typename T, std::size_t N>
    static void updateOrthogonal(Point<T, N>* startPoint, DLinearObj<T, N>* refObj,
                               Vector<T, N>& startTarget, Vector<T, N>& endTarget, bool& exists) {
        if (startPoint->exists() && refObj->exists()) {
            Vector<T, N> const& s = refObj->getStartTarget();
            Vector<T, N> const& e = refObj->getEndTarget();
            Vector<T, N> direction = e - s;
            Vector<T, N> point = *startPoint;
            
            T t = (direction * (point - s)) / direction.square();
            
            startTarget = point;
            endTarget = s + direction * t;
            exists = true;
        } else {
            exists = false;
        }
    }
};

} // namespace GeometryLib
