/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DLinearBoundaryPoint.hpp
 * @brief Dynamic point constrained to the boundary of a 1-M (linear) geometric object.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/dynamic/DBoundaryPoint.hpp>
#include <GeometryLib/1-M/LinearObj.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/1-M/Ray.hpp>
#include <GeometryLib/1-M/Segment.hpp>
#include <GeometryLib/1-M/dynamic/DLinearObj.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <GeometryLib/1-M/dynamic/DRay.hpp>
#include <GeometryLib/1-M/dynamic/DSegment.hpp>
#include <GeometryLib/builders/BoundaryPointBuilder.hpp>

namespace GeometryLib {

/**
 * @brief A dynamic boundary point anchored to a dynamic 1-M (linear) geometric object.
 * @details Maintains a point that always lies on a dynamic @ref LinearObj (line, ray, or
 *          segment). Two tracking strategies are supported via @ref BoundaryTrackingMode :
 *
 *          - **PositionGuided** — The point is the closest boundary location to a *guide*
 *            position. The guide can be a live dynamic @ref Point or a static @ref Vector.
 *            The intrinsic linear parameter \f$ t \f$ is re-derived on every parent update.
 *
 *          - **ParametricAnchor** — The point is fixed at the stored linear parameter \f$ t \f$
 *            and is re-evaluated as `linearRef->getPoint(t)` on every parent update.
 *
 *          ### DAG Dependencies
 *          | Dependency | Condition |
 *          |---|---|
 *          | `dynamicLinear` | Always registered |
 *          | `guidePoint` | Only when constructed with a dynamic guide point |
 *
 *          If `dynamicLinear` or the dynamic guide point (when present) does not exist,
 *          `exists_` is set to `false`.
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N ≥ 1).
 * @ingroup DynamicObjects
 */
    template <typename T, std::size_t N>
    class GeometryLib_API DLinearBoundaryPoint : public DBoundaryPoint<T, N> {
    public:
        /**
         * @brief Constructs with a dynamic linear object and a dynamic guide point.
         * @details The tracking mode is set to @ref BoundaryTrackingMode::PositionGuided.
         *          The point position is recomputed as the projection of `guidePoint` onto the
         *          linear object on every dependency update. A DAG edge is added for both
         *          `dynamicLinear` and `guidePoint`.
         * @param[in] dynamicLinear Reactive wrapper that owns or wraps the linear object.
         * @param[in] linearRef     Read-only pointer to the underlying @ref LinearObj used for
         *                          projection queries.
         * @param[in] guidePoint    Dynamic point whose position drives the projection.
         * @throws std::invalid_argument If `dynamicLinear` or `guidePoint` is `nullptr`.
         */
        DLinearBoundaryPoint(
            DynamicObj* dynamicLinear,
            const LinearObj<T, N>* linearRef,
            Point<T, N>* guidePoint)
            : DBoundaryPoint<T, N>(),
              dynamicLinear_(static_cast<DynamicObj*>(DynamicObj::nullValidate(dynamicLinear))),
              linearRef_(linearRef),
              dynamicGuidePoint_(static_cast<Point<T, N>*>(DynamicObj::nullValidate(guidePoint))),
              mode_(BoundaryTrackingMode::PositionGuided)
        {
            DependencyGraph::instance().addDependency(dynamicLinear_, this);
            DependencyGraph::instance().addDependency(dynamicGuidePoint_, this);
            DLinearBoundaryPoint::update();
        }

        /**
         * @brief Constructs with a dynamic linear object and a static initial guide position.
         * @details The `mode` parameter controls the tracking strategy from construction:
         *          - @ref BoundaryTrackingMode::PositionGuided — Re-projects `initialGuidePos`
         *            on every parent update (position is stored as `staticGuidePos_`).
         *          - @ref BoundaryTrackingMode::ParametricAnchor — Projects `initialGuidePos`
         *            once to derive the initial \f$ t \f$, then anchors to that parameter.
         *          Only `dynamicLinear` is registered as a DAG dependency (no dynamic guide).
         * @param[in] dynamicLinear    Reactive wrapper owning the linear object.
         * @param[in] linearRef        Read-only pointer to the underlying @ref LinearObj.
         * @param[in] initialGuidePos  Static world-space position used for the initial projection.
         * @param[in] mode             Tracking strategy; defaults to PositionGuided.
         * @throws std::invalid_argument If `dynamicLinear` is `nullptr`.
         */
        DLinearBoundaryPoint(
            DynamicObj* dynamicLinear,
            const LinearObj<T, N>* linearRef,
            const Vector<T, N>& initialGuidePos,
            BoundaryTrackingMode mode = BoundaryTrackingMode::PositionGuided)
            : DBoundaryPoint<T, N>(),
              dynamicLinear_(static_cast<DynamicObj*>(DynamicObj::nullValidate(dynamicLinear))),
              linearRef_(linearRef),
              dynamicGuidePoint_(nullptr),
              staticGuidePos_(initialGuidePos),
              mode_(mode)
        {
            DependencyGraph::instance().addDependency(dynamicLinear_, this);
            if (linearRef_) {
                auto res = projectToBoundary(*linearRef_, initialGuidePos);
                linearParam_ = res.parameter;
            }
            DLinearBoundaryPoint::update();
        }

        /**
         * @brief Constructs with a dynamic linear object and a fixed intrinsic parameter.
         * @details Sets the tracking mode to @ref BoundaryTrackingMode::ParametricAnchor.
         *          The point position is always `linearRef->getPoint(parameter)`. Only
         *          `dynamicLinear` is registered as a DAG dependency.
         * @param[in] dynamicLinear Reactive wrapper owning the linear object.
         * @param[in] linearRef     Read-only pointer to the underlying @ref LinearObj.
         * @param[in] parameter     Fixed linear parameter \f$ t \f$ (semantics defined by the
         *                          concrete @ref LinearObj subtype).
         * @throws std::invalid_argument If `dynamicLinear` is `nullptr`.
         */
        DLinearBoundaryPoint(
            DynamicObj* dynamicLinear,
            const LinearObj<T, N>* linearRef,
            T parameter)
            : DBoundaryPoint<T, N>(),
              dynamicLinear_(static_cast<DynamicObj*>(DynamicObj::nullValidate(dynamicLinear))),
              linearRef_(linearRef),
              dynamicGuidePoint_(nullptr),
              linearParam_(parameter),
              mode_(BoundaryTrackingMode::ParametricAnchor)
        {
            DependencyGraph::instance().addDependency(dynamicLinear_, this);
            DLinearBoundaryPoint::update();
        }

        // Convenience overloads for DLinearObj
        /// @brief Convenience constructor: guides by dynamic point on a @ref DLinearObj.
        DLinearBoundaryPoint(DLinearObj<T, N>* linearObj, Point<T, N>* guidePoint)
            : DLinearBoundaryPoint(linearObj, linearObj, guidePoint) {}

        /// @brief Convenience constructor: guides by static position on a @ref DLinearObj.
        DLinearBoundaryPoint(DLinearObj<T, N>* linearObj, const Vector<T, N>& initialGuidePos, BoundaryTrackingMode mode = BoundaryTrackingMode::PositionGuided)
            : DLinearBoundaryPoint(linearObj, linearObj, initialGuidePos, mode) {}

        /// @brief Convenience constructor: fixed parameter on a @ref DLinearObj.
        DLinearBoundaryPoint(DLinearObj<T, N>* linearObj, T parameter)
            : DLinearBoundaryPoint(linearObj, linearObj, parameter) {}

        // Convenience overloads for DLine
        /// @brief Convenience constructor: guides by dynamic point on a @ref DLine.
        DLinearBoundaryPoint(DLine<T, N>* line, Point<T, N>* guidePoint)
            : DLinearBoundaryPoint(line, line, guidePoint) {}

        /// @brief Convenience constructor: guides by static position on a @ref DLine.
        DLinearBoundaryPoint(DLine<T, N>* line, const Vector<T, N>& initialGuidePos, BoundaryTrackingMode mode = BoundaryTrackingMode::PositionGuided)
            : DLinearBoundaryPoint(line, line, initialGuidePos, mode) {}

        /// @brief Convenience constructor: fixed parameter on a @ref DLine.
        DLinearBoundaryPoint(DLine<T, N>* line, T parameter)
            : DLinearBoundaryPoint(line, line, parameter) {}

        // Convenience overloads for DRay
        /// @brief Convenience constructor: guides by dynamic point on a @ref DRay.
        DLinearBoundaryPoint(DRay<T, N>* ray, Point<T, N>* guidePoint)
            : DLinearBoundaryPoint(ray, ray, guidePoint) {}

        /// @brief Convenience constructor: guides by static position on a @ref DRay.
        DLinearBoundaryPoint(DRay<T, N>* ray, const Vector<T, N>& initialGuidePos, BoundaryTrackingMode mode = BoundaryTrackingMode::PositionGuided)
            : DLinearBoundaryPoint(ray, ray, initialGuidePos, mode) {}

        /// @brief Convenience constructor: fixed parameter on a @ref DRay.
        DLinearBoundaryPoint(DRay<T, N>* ray, T parameter)
            : DLinearBoundaryPoint(ray, ray, parameter) {}

        // Convenience overloads for DSegment
        /// @brief Convenience constructor: guides by dynamic point on a @ref DSegment.
        DLinearBoundaryPoint(DSegment<T, N>* seg, Point<T, N>* guidePoint)
            : DLinearBoundaryPoint(seg, seg, guidePoint) {}

        /// @brief Convenience constructor: guides by static position on a @ref DSegment.
        DLinearBoundaryPoint(DSegment<T, N>* seg, const Vector<T, N>& initialGuidePos, BoundaryTrackingMode mode = BoundaryTrackingMode::PositionGuided)
            : DLinearBoundaryPoint(seg, seg, initialGuidePos, mode) {}

        /// @brief Convenience constructor: fixed parameter on a @ref DSegment.
        DLinearBoundaryPoint(DSegment<T, N>* seg, T parameter)
            : DLinearBoundaryPoint(seg, seg, parameter) {}

        virtual ~DLinearBoundaryPoint() = default;

        /**
         * @brief Recomputes the boundary point position based on the current linear object state.
         * @details Behavior depends on @ref getTrackingMode():
         *          - **PositionGuided** — projects the guide (dynamic or static) onto the
         *            boundary, updating `linearParam_` from the result.
         *          - **ParametricAnchor** — evaluates `linearRef_->getPoint(linearParam_)`.
         *
         *          Sets `exists_ = false` when:
         *          - `dynamicLinear_` does not exist.
         *          - The dynamic guide point (if set) does not exist.
         *          - `linearRef_` is `nullptr`.
         *          - Any arithmetic exception is thrown by the projection/evaluation.
         */
        void update() override {
            if (!dynamicLinear_ || !dynamicLinear_->exists()) {
                this->exists_ = false;
                return;
            }
            if (dynamicGuidePoint_ && !dynamicGuidePoint_->exists()) {
                this->exists_ = false;
                return;
            }
            if (!linearRef_) {
                this->exists_ = false;
                return;
            }

            try {
                if (mode_ == BoundaryTrackingMode::PositionGuided) {
                    Vector<T, N> guide = dynamicGuidePoint_ ? static_cast<Vector<T, N>>(*dynamicGuidePoint_) : staticGuidePos_;
                    auto res = projectToBoundary(*linearRef_, guide);
                    linearParam_ = res.parameter;
                    static_cast<Vector<T, N>&>(*this) = res.point;
                    this->exists_ = true;
                } else {
                    static_cast<Vector<T, N>&>(*this) = linearRef_->getPoint(linearParam_);
                    this->exists_ = true;
                }
            } catch (...) {
                this->exists_ = false;
            }
        }

        /// @copydoc DBoundaryPoint::getTrackingMode
        BoundaryTrackingMode getTrackingMode() const override { return mode_; }
        /// @copydoc DBoundaryPoint::setTrackingMode
        void setTrackingMode(BoundaryTrackingMode mode) override { mode_ = mode; }

        /**
         * @brief Sets a new static guide position, projects it onto the linear boundary, and
         *        notifies downstream dependents.
         * @param[in] guidePos World-space position to project onto the linear object.
         */
        void setGuidePosition(const Vector<T, N>& guidePos) override {
            staticGuidePos_ = guidePos;
            if (linearRef_) {
                auto res = projectToBoundary(*linearRef_, guidePos);
                linearParam_ = res.parameter;
                static_cast<Vector<T, N>&>(*this) = res.point;
                this->exists_ = true;
            }
            this->notifyChanged();
        }

        /**
         * @brief Overrides the stored linear parameter \f$ t \f$, evaluates the boundary point
         *        at that parameter, and notifies downstream dependents.
         * @param[in] param The new linear parameter (semantics depend on the @ref LinearObj subtype,
         *                  e.g. arc-length for a @ref Line, normalized \f$ [0,1] \f$ for a @ref Segment).
         */
        void setBoundaryParameter(T param) override {
            linearParam_ = param;
            if (linearRef_) {
                try {
                    static_cast<Vector<T, N>&>(*this) = linearRef_->getPoint(param);
                    this->exists_ = true;
                } catch (...) {
                    this->exists_ = false;
                }
            }
            this->notifyChanged();
        }

        /// @copydoc DBoundaryPoint::getBoundaryParameter
        T getBoundaryParameter() const override { return linearParam_; }

    private:
        DynamicObj* dynamicLinear_{nullptr};             ///< Reactive owner of the linear object.
        const LinearObj<T, N>* linearRef_{nullptr};      ///< Read-only view of the linear object for queries.
        Point<T, N>* dynamicGuidePoint_{nullptr};        ///< Optional live guide point (nullptr when static).
        Vector<T, N> staticGuidePos_{};                  ///< Cached static guide position used when no dynamic guide is set.
        T linearParam_{0};                               ///< Last known intrinsic linear parameter \f$ t \f$.
        BoundaryTrackingMode mode_{BoundaryTrackingMode::PositionGuided}; ///< Active tracking strategy.
    };

} // namespace GeometryLib
