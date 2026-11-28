/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DCurveBoundaryPoint.hpp
 * @brief Dynamic point constrained to the boundary of a 2-M (circle/curve) geometric object.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/dynamic/DBoundaryPoint.hpp>
#include <GeometryLib/2-M/CircleObj.hpp>
#include <GeometryLib/2-M/dynamic/DCircleObj.hpp>
#include <GeometryLib/2-M/dynamic/DCircle.hpp>
#include <GeometryLib/builders/BoundaryPointBuilder.hpp>

namespace GeometryLib {

/**
 * @brief A dynamic boundary point anchored to a dynamic circle or conic curve.
 * @details Maintains a point that always lies on the boundary of a dynamic @ref CircleObj.
 *          Supports two tracking strategies via @ref BoundaryTrackingMode :
 *
 *          - **PositionGuided** — The point is the closest boundary location to a guide
 *            position (dynamic @ref Point or static @ref Vector). The intrinsic normalized
 *            parameter \f$ \phi \in [0, 1) \f$ is re-derived on every parent update.
 *
 *          - **ParametricAnchor** — The stored normalized parameter \f$ \phi \f$ is kept
 *            fixed. The world-space position is re-evaluated as
 *            \f$ \text{circle}.\text{getPoint}(\phi \cdot 2\pi) \f$ on every parent update.
 *
 *          ### DAG Dependencies
 *          | Dependency | Condition |
 *          |---|---|
 *          | `dynamicCurve` | Always registered |
 *          | `guidePoint`   | Only when constructed with a dynamic guide point |
 *
 *          If either required dependency does not exist, `exists_` is set to `false`.
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N ≥ 2).
 * @ingroup DynamicObjects
 */
    template <typename T, std::size_t N>
    class GeometryLib_API DCurveBoundaryPoint : public DBoundaryPoint<T, N> {
    public:
        /**
         * @brief Constructs with a dynamic curve and a dynamic guide point.
         * @details Sets tracking mode to @ref BoundaryTrackingMode::PositionGuided.
         *          The point is the projection of `guidePoint` onto the curve boundary on every
         *          update. DAG edges are added for both `dynamicCurve` and `guidePoint`.
         * @param[in] dynamicCurve Reactive wrapper owning the circle/curve object.
         * @param[in] circleRef    Read-only pointer to the underlying @ref CircleObj.
         * @param[in] guidePoint   Dynamic point whose position drives the projection.
         * @throws std::invalid_argument If `dynamicCurve` or `guidePoint` is `nullptr`.
         */
        DCurveBoundaryPoint(
            DynamicObj* dynamicCurve,
            const CircleObj<T, N>* circleRef,
            Point<T, N>* guidePoint)
            : DBoundaryPoint<T, N>(),
              dynamicCurve_(static_cast<DynamicObj*>(DynamicObj::nullValidate(dynamicCurve))),
              circleRef_(circleRef),
              dynamicGuidePoint_(static_cast<Point<T, N>*>(DynamicObj::nullValidate(guidePoint))),
              mode_(BoundaryTrackingMode::PositionGuided)
        {
            DependencyGraph::instance().addDependency(dynamicCurve_, this);
            DependencyGraph::instance().addDependency(dynamicGuidePoint_, this);
            DCurveBoundaryPoint::update();
        }

        /**
         * @brief Constructs with a dynamic curve and a static initial guide position.
         * @details The `mode` parameter selects the tracking strategy. Under
         *          @ref BoundaryTrackingMode::PositionGuided, `initialGuidePos` is projected
         *          to derive \f$ \phi \f$ and re-projected on every parent update. Under
         *          @ref BoundaryTrackingMode::ParametricAnchor, \f$ \phi \f$ is fixed after
         *          the initial projection. Only `dynamicCurve` is registered as a DAG dependency.
         * @param[in] dynamicCurve    Reactive wrapper owning the circle/curve.
         * @param[in] circleRef       Read-only pointer to the underlying @ref CircleObj.
         * @param[in] initialGuidePos Static world-space position for the initial projection.
         * @param[in] mode            Tracking strategy; defaults to PositionGuided.
         * @throws std::invalid_argument If `dynamicCurve` is `nullptr`.
         */
        DCurveBoundaryPoint(
            DynamicObj* dynamicCurve,
            const CircleObj<T, N>* circleRef,
            const Vector<T, N>& initialGuidePos,
            BoundaryTrackingMode mode = BoundaryTrackingMode::PositionGuided)
            : DBoundaryPoint<T, N>(),
              dynamicCurve_(static_cast<DynamicObj*>(DynamicObj::nullValidate(dynamicCurve))),
              circleRef_(circleRef),
              dynamicGuidePoint_(nullptr),
              staticGuidePos_(initialGuidePos),
              mode_(mode)
        {
            DependencyGraph::instance().addDependency(dynamicCurve_, this);
            if (circleRef_) {
                auto res = projectToBoundary(*circleRef_, initialGuidePos);
                curveParam_ = res.parameter;
            }
            DCurveBoundaryPoint::update();
        }

        /**
         * @brief Constructs with a dynamic curve and a fixed normalized intrinsic parameter.
         * @details Sets the tracking mode to @ref BoundaryTrackingMode::ParametricAnchor.
         *          The point position is always
         *          \f$ \text{circle}.\text{getPoint}(\phi \cdot 2\pi) \f$.
         *          Only `dynamicCurve` is registered as a DAG dependency.
         * @param[in] dynamicCurve Reactive wrapper owning the circle/curve.
         * @param[in] circleRef    Read-only pointer to the underlying @ref CircleObj.
         * @param[in] parameter    Normalized arc parameter \f$ \phi \in [0, 1) \f$.
         * @throws std::invalid_argument If `dynamicCurve` is `nullptr`.
         */
        DCurveBoundaryPoint(
            DynamicObj* dynamicCurve,
            const CircleObj<T, N>* circleRef,
            T parameter)
            : DBoundaryPoint<T, N>(),
              dynamicCurve_(static_cast<DynamicObj*>(DynamicObj::nullValidate(dynamicCurve))),
              circleRef_(circleRef),
              dynamicGuidePoint_(nullptr),
              curveParam_(parameter),
              mode_(BoundaryTrackingMode::ParametricAnchor)
        {
            DependencyGraph::instance().addDependency(dynamicCurve_, this);
            DCurveBoundaryPoint::update();
        }

        // Convenience overloads for DCircleObj
        /// @brief Convenience constructor: guides by dynamic point on a @ref DCircleObj.
        DCurveBoundaryPoint(DCircleObj<T, N>* circle, Point<T, N>* guidePoint)
            : DCurveBoundaryPoint(circle, circle, guidePoint) {}

        /// @brief Convenience constructor: guides by static position on a @ref DCircleObj.
        DCurveBoundaryPoint(DCircleObj<T, N>* circle, const Vector<T, N>& initialGuidePos, BoundaryTrackingMode mode = BoundaryTrackingMode::PositionGuided)
            : DCurveBoundaryPoint(circle, circle, initialGuidePos, mode) {}

        /// @brief Convenience constructor: fixed parameter on a @ref DCircleObj.
        DCurveBoundaryPoint(DCircleObj<T, N>* circle, T parameter)
            : DCurveBoundaryPoint(circle, circle, parameter) {}

        // Convenience overloads for DCircle
        /// @brief Convenience constructor: guides by dynamic point on a @ref DCircle.
        DCurveBoundaryPoint(DCircle<T, N>* circle, Point<T, N>* guidePoint)
            : DCurveBoundaryPoint(circle, circle, guidePoint) {}

        /// @brief Convenience constructor: guides by static position on a @ref DCircle.
        DCurveBoundaryPoint(DCircle<T, N>* circle, const Vector<T, N>& initialGuidePos, BoundaryTrackingMode mode = BoundaryTrackingMode::PositionGuided)
            : DCurveBoundaryPoint(circle, circle, initialGuidePos, mode) {}

        /// @brief Convenience constructor: fixed parameter on a @ref DCircle.
        DCurveBoundaryPoint(DCircle<T, N>* circle, T parameter)
            : DCurveBoundaryPoint(circle, circle, parameter) {}

        virtual ~DCurveBoundaryPoint() = default;

        /**
         * @brief Recomputes the boundary point position based on the current curve state.
         * @details Behavior depends on @ref getTrackingMode():
         *          - **PositionGuided** — projects the guide (dynamic or static) onto the
         *            curve, updating `curveParam_` from the result.
         *          - **ParametricAnchor** — evaluates
         *            `circleRef_->getPoint(curveParam_ * 2π)`.
         *
         *          Sets `exists_ = false` when:
         *          - `dynamicCurve_` does not exist.
         *          - The dynamic guide point (if set) does not exist.
         *          - `circleRef_` is `nullptr`.
         *          - Any arithmetic exception is thrown.
         */
        void update() override {
            if (!dynamicCurve_ || !dynamicCurve_->exists()) {
                this->exists_ = false;
                return;
            }
            if (dynamicGuidePoint_ && !dynamicGuidePoint_->exists()) {
                this->exists_ = false;
                return;
            }
            if (!circleRef_) {
                this->exists_ = false;
                return;
            }

            try {
                if (mode_ == BoundaryTrackingMode::PositionGuided) {
                    Vector<T, N> guide = dynamicGuidePoint_ ? static_cast<Vector<T, N>>(*dynamicGuidePoint_) : staticGuidePos_;
                    auto res = projectToBoundary(*circleRef_, guide);
                    curveParam_ = res.parameter;
                    static_cast<Vector<T, N>&>(*this) = res.point;
                    this->exists_ = true;
                } else {
                    T angle = curveParam_ * static_cast<T>(2.0 * M_PI);
                    static_cast<Vector<T, N>&>(*this) = circleRef_->getPoint(angle);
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
         * @brief Sets a new static guide position, projects it onto the curve boundary, and
         *        notifies downstream dependents.
         * @param[in] guidePos World-space position to project onto the circle/curve.
         */
        void setGuidePosition(const Vector<T, N>& guidePos) override {
            staticGuidePos_ = guidePos;
            if (circleRef_) {
                auto res = projectToBoundary(*circleRef_, guidePos);
                curveParam_ = res.parameter;
                static_cast<Vector<T, N>&>(*this) = res.point;
                this->exists_ = true;
            }
            this->notifyChanged();
        }

        /**
         * @brief Overrides the stored normalized arc parameter \f$ \phi \f$, evaluates the
         *        curve position at \f$ \phi \cdot 2\pi \f$, and notifies downstream dependents.
         * @param[in] param Normalized arc parameter \f$ \phi \in [0, 1) \f$.
         */
        void setBoundaryParameter(T param) override {
            curveParam_ = param;
            if (circleRef_) {
                try {
                    T angle = param * static_cast<T>(2.0 * M_PI);
                    static_cast<Vector<T, N>&>(*this) = circleRef_->getPoint(angle);
                    this->exists_ = true;
                } catch (...) {
                    this->exists_ = false;
                }
            }
            this->notifyChanged();
        }

        /// @copydoc DBoundaryPoint::getBoundaryParameter
        T getBoundaryParameter() const override { return curveParam_; }

    private:
        DynamicObj* dynamicCurve_{nullptr};             ///< Reactive owner of the circle/curve.
        const CircleObj<T, N>* circleRef_{nullptr};     ///< Read-only view for projection and evaluation queries.
        Point<T, N>* dynamicGuidePoint_{nullptr};       ///< Optional live guide point (nullptr when static).
        Vector<T, N> staticGuidePos_{};                 ///< Cached static guide position.
        T curveParam_{0};                               ///< Last known normalized arc parameter \f$ \phi \in [0,1) \f$.
        BoundaryTrackingMode mode_{BoundaryTrackingMode::PositionGuided}; ///< Active tracking strategy.
    };

} // namespace GeometryLib
