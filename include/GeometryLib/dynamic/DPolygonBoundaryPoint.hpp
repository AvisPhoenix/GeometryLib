/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DPolygonBoundaryPoint.hpp
 * @brief Dynamic point constrained to traverse the boundary edges of a dynamic polygon.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/dynamic/DBoundaryPoint.hpp>
#include <GeometryLib/2-M/PolygonObj.hpp>
#include <GeometryLib/2-M/dynamic/DPolygonObj.hpp>
#include <GeometryLib/2-M/dynamic/DTriangle.hpp>
#include <GeometryLib/builders/BoundaryPointBuilder.hpp>

namespace GeometryLib {

/**
 * @brief A dynamic boundary point constrained to traverse the perimeter of a dynamic polygon.
 * @details Maintains a point that always lies on the boundary of a dynamic @ref PolygonObj
 *          (polygon or triangle). Two tracking strategies are supported:
 *
 *          - **PositionGuided** — The point is the closest edge-boundary location to a guide
 *            position. The normalized perimeter parameter \f$ s \in [0, 1) \f$ is updated from
 *            the projection result on every parent update.
 *
 *          - **ParametricAnchor** — The stored perimeter parameter \f$ s \f$ is kept fixed.
 *            The world-space position is re-evaluated as `polygonRef->getPoint(s)` whenever the
 *            polygon changes shape or moves.
 *
 *          The perimeter parameter \f$ s \f$ is normalized so that \f$ s = 0 \f$ and \f$ s = 1 \f$
 *          both map to the first vertex, and intermediate values traverse the edges in order.
 *
 *          ### DAG Dependencies
 *          | Dependency        | Condition |
 *          |---|---|
 *          | `dynamicPolygon`  | Always registered |
 *          | `guidePoint`      | Only when constructed with a dynamic guide point |
 *
 *          If `dynamicPolygon` does not exist, or the polygon has fewer than 2 vertices, or the
 *          dynamic guide point (when set) does not exist, `exists_` is set to `false`.
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N ≥ 2).
 * @ingroup DynamicObjects
 */
    template <typename T, std::size_t N>
    class GeometryLib_API DPolygonBoundaryPoint : public DBoundaryPoint<T, N> {
    public:
        /**
         * @brief Constructs with a dynamic polygon and a dynamic guide point.
         * @details Sets tracking mode to @ref BoundaryTrackingMode::PositionGuided. The point
         *          is recomputed as the nearest polygon boundary point to `guidePoint` on every
         *          update. DAG edges are added for both `dynamicPolygon` and `guidePoint`.
         * @param[in] dynamicPolygon Reactive wrapper owning the polygon object.
         * @param[in] polygonRef     Read-only pointer to the underlying @ref PolygonObj.
         * @param[in] guidePoint     Dynamic point whose position drives the nearest-edge search.
         * @throws std::invalid_argument If `dynamicPolygon` or `guidePoint` is `nullptr`.
         */
        DPolygonBoundaryPoint(
            DynamicObj* dynamicPolygon,
            const PolygonObj<T, N>* polygonRef,
            Point<T, N>* guidePoint)
            : DBoundaryPoint<T, N>(),
              dynamicPolygon_(static_cast<DynamicObj*>(DynamicObj::nullValidate(dynamicPolygon))),
              polygonRef_(polygonRef),
              dynamicGuidePoint_(static_cast<Point<T, N>*>(DynamicObj::nullValidate(guidePoint))),
              mode_(BoundaryTrackingMode::PositionGuided)
        {
            DependencyGraph::instance().addDependency(dynamicPolygon_, this);
            DependencyGraph::instance().addDependency(dynamicGuidePoint_, this);
            DPolygonBoundaryPoint::update();
        }

        /**
         * @brief Constructs with a dynamic polygon and a static initial guide position.
         * @details The `mode` parameter selects the tracking strategy. Under
         *          @ref BoundaryTrackingMode::PositionGuided, `initialGuidePos` is projected to
         *          derive \f$ s \f$ and re-projected on every parent update. Under
         *          @ref BoundaryTrackingMode::ParametricAnchor, \f$ s \f$ is fixed after the
         *          initial projection. The polygon must have at least 2 vertices for the initial
         *          projection to succeed. Only `dynamicPolygon` is registered as a DAG dependency.
         * @param[in] dynamicPolygon  Reactive wrapper owning the polygon.
         * @param[in] polygonRef      Read-only pointer to the underlying @ref PolygonObj.
         * @param[in] initialGuidePos Static world-space position for the initial nearest-edge search.
         * @param[in] mode            Tracking strategy; defaults to PositionGuided.
         * @throws std::invalid_argument If `dynamicPolygon` is `nullptr`.
         */
        DPolygonBoundaryPoint(
            DynamicObj* dynamicPolygon,
            const PolygonObj<T, N>* polygonRef,
            const Vector<T, N>& initialGuidePos,
            BoundaryTrackingMode mode = BoundaryTrackingMode::PositionGuided)
            : DBoundaryPoint<T, N>(),
              dynamicPolygon_(static_cast<DynamicObj*>(DynamicObj::nullValidate(dynamicPolygon))),
              polygonRef_(polygonRef),
              dynamicGuidePoint_(nullptr),
              staticGuidePos_(initialGuidePos),
              mode_(mode)
        {
            DependencyGraph::instance().addDependency(dynamicPolygon_, this);
            if (polygonRef_ && polygonRef_->getNumVertices() >= 2) {
                auto res = projectToBoundary(*polygonRef_, initialGuidePos);
                perimeterParam_ = res.parameter;
            }
            DPolygonBoundaryPoint::update();
        }

        /**
         * @brief Constructs with a dynamic polygon and a fixed normalized perimeter parameter.
         * @details Sets the tracking mode to @ref BoundaryTrackingMode::ParametricAnchor. The
         *          point position is always `polygonRef->getPoint(perimeterParameter)`. Only
         *          `dynamicPolygon` is registered as a DAG dependency.
         * @param[in] dynamicPolygon     Reactive wrapper owning the polygon.
         * @param[in] polygonRef         Read-only pointer to the underlying @ref PolygonObj.
         * @param[in] perimeterParameter Normalized perimeter parameter \f$ s \in [0, 1) \f$.
         * @throws std::invalid_argument If `dynamicPolygon` is `nullptr`.
         */
        DPolygonBoundaryPoint(
            DynamicObj* dynamicPolygon,
            const PolygonObj<T, N>* polygonRef,
            T perimeterParameter)
            : DBoundaryPoint<T, N>(),
              dynamicPolygon_(static_cast<DynamicObj*>(DynamicObj::nullValidate(dynamicPolygon))),
              polygonRef_(polygonRef),
              dynamicGuidePoint_(nullptr),
              perimeterParam_(perimeterParameter),
              mode_(BoundaryTrackingMode::ParametricAnchor)
        {
            DependencyGraph::instance().addDependency(dynamicPolygon_, this);
            DPolygonBoundaryPoint::update();
        }

        // Convenience overloads for DPolygonObj
        /// @brief Convenience constructor: guides by dynamic point on a @ref DPolygonObj.
        DPolygonBoundaryPoint(DPolygonObj<T, N>* poly, Point<T, N>* guidePoint)
            : DPolygonBoundaryPoint(poly, poly, guidePoint) {}

        /// @brief Convenience constructor: guides by static position on a @ref DPolygonObj.
        DPolygonBoundaryPoint(DPolygonObj<T, N>* poly, const Vector<T, N>& initialGuidePos, BoundaryTrackingMode mode = BoundaryTrackingMode::PositionGuided)
            : DPolygonBoundaryPoint(poly, poly, initialGuidePos, mode) {}

        /// @brief Convenience constructor: fixed perimeter parameter on a @ref DPolygonObj.
        DPolygonBoundaryPoint(DPolygonObj<T, N>* poly, T perimeterParameter)
            : DPolygonBoundaryPoint(poly, poly, perimeterParameter) {}

        // Convenience overloads for DTriangle
        /// @brief Convenience constructor: guides by dynamic point on a @ref DTriangle.
        DPolygonBoundaryPoint(DTriangle<T, N>* tri, Point<T, N>* guidePoint)
            : DPolygonBoundaryPoint(tri, tri, guidePoint) {}

        /// @brief Convenience constructor: guides by static position on a @ref DTriangle.
        DPolygonBoundaryPoint(DTriangle<T, N>* tri, const Vector<T, N>& initialGuidePos, BoundaryTrackingMode mode = BoundaryTrackingMode::PositionGuided)
            : DPolygonBoundaryPoint(tri, tri, initialGuidePos, mode) {}

        /// @brief Convenience constructor: fixed perimeter parameter on a @ref DTriangle.
        DPolygonBoundaryPoint(DTriangle<T, N>* tri, T perimeterParameter)
            : DPolygonBoundaryPoint(tri, tri, perimeterParameter) {}

        virtual ~DPolygonBoundaryPoint() = default;

        /**
         * @brief Recomputes the boundary point position based on the current polygon state.
         * @details Behavior depends on @ref getTrackingMode():
         *          - **PositionGuided** — finds the nearest polygon edge point to the guide
         *            (dynamic or static), updating `perimeterParam_` from the result.
         *          - **ParametricAnchor** — evaluates `polygonRef_->getPoint(perimeterParam_)`.
         *
         *          Sets `exists_ = false` when:
         *          - `dynamicPolygon_` does not exist.
         *          - The dynamic guide point (if set) does not exist.
         *          - `polygonRef_` has fewer than 2 vertices.
         *          - Any arithmetic exception is thrown.
         */
        void update() override {
            if (!dynamicPolygon_ || !dynamicPolygon_->exists()) {
                this->exists_ = false;
                return;
            }
            if (dynamicGuidePoint_ && !dynamicGuidePoint_->exists()) {
                this->exists_ = false;
                return;
            }
            if (!polygonRef_ || polygonRef_->getNumVertices() < 2) {
                this->exists_ = false;
                return;
            }

            try {
                if (mode_ == BoundaryTrackingMode::PositionGuided) {
                    Vector<T, N> guide = dynamicGuidePoint_ ? static_cast<Vector<T, N>>(*dynamicGuidePoint_) : staticGuidePos_;
                    auto res = projectToBoundary(*polygonRef_, guide);
                    perimeterParam_ = res.parameter;
                    static_cast<Vector<T, N>&>(*this) = res.point;
                    this->exists_ = true;
                } else {
                    static_cast<Vector<T, N>&>(*this) = polygonRef_->getPoint(perimeterParam_);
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
         * @brief Sets a new static guide position, finds the nearest polygon edge point, and
         *        notifies downstream dependents.
         * @param[in] guidePos World-space position to project onto the polygon boundary.
         */
        void setGuidePosition(const Vector<T, N>& guidePos) override {
            staticGuidePos_ = guidePos;
            if (polygonRef_ && polygonRef_->getNumVertices() >= 2) {
                auto res = projectToBoundary(*polygonRef_, guidePos);
                perimeterParam_ = res.parameter;
                static_cast<Vector<T, N>&>(*this) = res.point;
                this->exists_ = true;
            }
            this->notifyChanged();
        }

        /**
         * @brief Overrides the stored perimeter parameter \f$ s \f$, evaluates the polygon
         *        boundary at that parameter, and notifies downstream dependents.
         * @param[in] param Normalized perimeter parameter \f$ s \in [0, 1) \f$.
         */
        void setBoundaryParameter(T param) override {
            perimeterParam_ = param;
            if (polygonRef_ && polygonRef_->getNumVertices() >= 2) {
                try {
                    static_cast<Vector<T, N>&>(*this) = polygonRef_->getPoint(param);
                    this->exists_ = true;
                } catch (...) {
                    this->exists_ = false;
                }
            }
            this->notifyChanged();
        }

        /// @copydoc DBoundaryPoint::getBoundaryParameter
        T getBoundaryParameter() const override { return perimeterParam_; }

    private:
        DynamicObj* dynamicPolygon_{nullptr};            ///< Reactive owner of the polygon object.
        const PolygonObj<T, N>* polygonRef_{nullptr};    ///< Read-only view for projection and evaluation queries.
        Point<T, N>* dynamicGuidePoint_{nullptr};        ///< Optional live guide point (nullptr when static).
        Vector<T, N> staticGuidePos_{};                  ///< Cached static guide position.
        T perimeterParam_{0};                            ///< Last known normalized perimeter parameter \f$ s \in [0,1) \f$.
        BoundaryTrackingMode mode_{BoundaryTrackingMode::PositionGuided}; ///< Active tracking strategy.
    };

} // namespace GeometryLib
