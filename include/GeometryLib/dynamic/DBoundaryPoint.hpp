/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DBoundaryPoint.hpp
 * @brief Abstract base for dynamic points constrained to geometric object boundaries.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {

/**
 * @brief Selects the strategy used to recompute a boundary-constrained point when its parent
 *        object changes.
 * @ingroup DynamicObjects
 */
enum class BoundaryTrackingMode {
    PositionGuided,   ///< Re-projects the external guide position onto the updated boundary.
    ParametricAnchor  ///< Preserves the intrinsic parameter \f$ t \f$ and re-evaluates the
                      ///<  boundary at that fixed parameter value.
};

/**
 * @brief Abstract base class for dynamic points constrained to geometric object boundaries.
 * @details A `DBoundaryPoint` is a reactive @ref Point whose position is always *on* the
 *          boundary of a parent geometric object (line, curve, or polygon). It supports two
 *          selectable at construction or at run time via @ref setTrackingMode():
 *
 *          - **PositionGuided** — On every parent update the point is recomputed as the
 *            closest boundary point to a *guide* position (either a dynamic @ref Point or a
 *            static @ref Vector). This preserves spatial proximity rather than a fixed
 *            parameter value.
 *
 *          - **ParametricAnchor** — The intrinsic boundary parameter \f$ t \f$ is kept fixed.
 *            Whenever the parent geometry changes shape or moves, the point follows the same
 *            parameter position on the new geometry.
 *
 *          Concrete subclasses register their parent object as a DAG dependency and override
 *          @ref DynamicObj::update to perform the actual projection or parametric evaluation.
 *          If either dependency does not exist, `exists_` is set to `false`.
 *
 * @tparam T Floating-point scalar type (e.g. `float`, `double`).
 * @tparam N Spatial dimension (N ≥ 1).
 * @ingroup DynamicObjects
 */
    template <typename T, std::size_t N>
    class GeometryLib_API DBoundaryPoint : public Point<T, N> {
    public:
        using Point<T, N>::Point;
        virtual ~DBoundaryPoint() = default;

        /**
         * @brief Returns the active tracking strategy for this boundary point.
         * @return @ref BoundaryTrackingMode::PositionGuided or
         *         @ref BoundaryTrackingMode::ParametricAnchor.
         */
        virtual BoundaryTrackingMode getTrackingMode() const = 0;

        /**
         * @brief Switches the tracking strategy.
         * @param[in] mode The new @ref BoundaryTrackingMode to apply.
         * @note Does not immediately re-evaluate the position; the next @ref update call will
         *       use the new mode.
         */
        virtual void setTrackingMode(BoundaryTrackingMode mode) = 0;

        /**
         * @brief Sets a new static guide position and immediately re-projects onto the boundary.
         * @details Switches effective behavior to @ref BoundaryTrackingMode::PositionGuided for
         *          the next projection but does *not* change the stored tracking mode enum.
         *          Calls @ref DynamicObj::notifyChanged after updating.
         * @param[in] guidePos The world-space position used as the projection source.
         */
        virtual void setGuidePosition(const Vector<T, N>& guidePos) = 0;

        /**
         * @brief Overrides the stored intrinsic boundary parameter and moves the point to the
         *        corresponding boundary location.
         * @details Useful when the caller needs precise parametric control regardless of the
         *          current tracking mode. Calls @ref DynamicObj::notifyChanged after updating.
         * @param[in] param The new intrinsic parameter value. Semantics depend on the concrete
         *                  subclass (arc-length fraction for circles, linear \f$ t \f$ for lines,
         *                  perimeter fraction for polygons).
         */
        virtual void setBoundaryParameter(T param) = 0;

        /**
         * @brief Returns the last computed intrinsic boundary parameter.
         * @return The boundary parameter \f$ t \f$ as stored by the concrete subclass.
         */
        virtual T getBoundaryParameter() const = 0;
    };

} // namespace GeometryLib
