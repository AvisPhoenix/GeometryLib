/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DIntersectPoint.hpp
 * @brief Dynamic point defined as a specific intersection of two dynamic geometric objects.
 * @ingroup DynamicObjects
 */

#include "Point.hpp"
#include <GeometryLib/1-M/dynamic/DLinearObj.hpp>
#include <GeometryLib/2-M/dynamic/DCircleObj.hpp>
#include <GeometryLib/2-M/dynamic/DEllipse.hpp>
#include <GeometryLib/2-M/dynamic/DHyperbola.hpp>
#include <GeometryLib/2-M/dynamic/DParabola.hpp>
#include <GeometryLib/2-M/dynamic/DConic2D.hpp>
#include <GeometryLib/2-M/dynamic/DPolygonObj.hpp>
#include <GeometryLib/2-M/dynamic/DTriangle.hpp>
#include <GeometryLib/builders/Intersection.hpp>
#include "../Config.hpp"
#include <functional>
#include <vector>

namespace GeometryLib {

/**
 * @brief A dynamic point that tracks a specific intersection of two dynamic geometric objects.
 * @details Monitors the intersection between any two supported dynamic geometry types and
 *          exposes one selected intersection point. The intersection is recomputed on every
 *          dependency update via a stored compute function.
 *
 *          ### Supported Intersections
 *          | Object 1 | Object 2 | Result count |
 *          |---|---|---|
 *          | `DLinearObj` | `DLinearObj` | 0 or 1 |
 *          | `DCircleObj` | `DCircleObj` | 0, 1, or 2 |
 *          | `DLinearObj` | Conic (non-circle) | 0, 1, or 2 |
 *          | `DCircleObj` | Conic (non-circle) | 0–4 |
 *          | Conic        | Conic | 0–4 |
 *          | `DLinearObj` | Dynamic `PolygonObj` | 0–N edges |
 *
 *          ### Branch Selection via `index`
 *          When multiple intersection points exist, `index` selects which one to expose.
 *          The index is applied **modulo** the number of returned points, so it never goes
 *          out-of-range. Use index `0` for the *primary* and index `1` for the *secondary*
 *          root (e.g. the two roots of a quadratic). For `DLinearObj`–`DLinearObj`, the result
 *          is always at most one point so `index` is ignored.
 *
 *          ### Non-existence Conditions
 *          `exists_` is set to `false` when:
 *          - Any registered dependency does not exist.
 *          - The intersection computation returns an empty set (e.g. parallel lines, no crossing).
 *          - The compute function throws any exception.
 *
 *          ### DAG Dependencies
 *          Both input objects are registered with @ref DependencyGraph at construction time.
 *          The dependency list is stored in `_deps` for existence checking.
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N ≥ 2).
 * @ingroup DynamicObjects
 */
    template <typename T, std::size_t N>
    class GeometryLib_API DIntersectPoint : public Point<T, N> {
    public:
        /**
         * @brief Constructs a line–line (linear–linear) intersection point.
         * @details The intersection result contains at most one point. `_index` is stored but
         *          effectively ignored since there is never more than one result. Sets
         *          `exists_ = false` if the lines are parallel or either dependency is absent.
         * @param[in] l1 First dynamic linear object.
         * @param[in] l2 Second dynamic linear object.
         * @throws std::invalid_argument If `l1` or `l2` is `nullptr`.
         */
        DIntersectPoint(DLinearObj<T, N>* l1, DLinearObj<T, N>* l2)
            : Point<T, N>(), _index(0)
        {
            initDependencies({l1, l2});
            _computeFn = [this, l1, l2]() -> std::vector<Vector<T, N>> {
                return {intersect(*l1, *l2)};
            };
            DIntersectPoint::update();
        }

        template <typename L1, typename L2,
                  typename std::enable_if_t<std::is_base_of_v<DLinearObj<T, N>, L1> &&
                                            std::is_base_of_v<DLinearObj<T, N>, L2> &&
                                            (!std::is_same_v<L1, DLinearObj<T, N>> || !std::is_same_v<L2, DLinearObj<T, N>>), int> = 0>
        DIntersectPoint(L1* l1, L2* l2)
            : DIntersectPoint(static_cast<DLinearObj<T, N>*>(l1), static_cast<DLinearObj<T, N>*>(l2)) {}

        /**
         * @brief Constructs a circle–circle intersection point.
         * @details Two circles can intersect in 0, 1, or 2 points. Use `index = 0` for the
         *          first intersection and `index = 1` for the second (when it exists). If only
         *          one point exists and `index = 1`, the single point is returned (modulo wrap).
         * @param[in] c1    First dynamic circle.
         * @param[in] c2    Second dynamic circle.
         * @param[in] index Zero-based branch selector (0 = primary, 1 = secondary). Default: 0.
         * @throws std::invalid_argument If `c1` or `c2` is `nullptr`.
         */
        DIntersectPoint(DCircleObj<T, N>* c1, DCircleObj<T, N>* c2, int index = 0)
            : Point<T, N>(), _index(index)
        {
            initDependencies({c1, c2});
            _computeFn = [this, c1, c2]() -> std::vector<Vector<T, N>> {
                return intersect(*c1, *c2);
            };
            DIntersectPoint::update();
        }

        template <typename C1, typename C2,
                  typename std::enable_if_t<std::is_base_of_v<DCircleObj<T, N>, C1> &&
                                            std::is_base_of_v<DCircleObj<T, N>, C2> &&
                                            (!std::is_same_v<C1, DCircleObj<T, N>> || !std::is_same_v<C2, DCircleObj<T, N>>), int> = 0>
        DIntersectPoint(C1* c1, C2* c2, int index = 0)
            : DIntersectPoint(static_cast<DCircleObj<T, N>*>(c1), static_cast<DCircleObj<T, N>*>(c2), index) {}

        /**
         * @brief Constructs a linear–conic (non-circle) intersection point.
         * @details A line and a conic can intersect in 0, 1, or 2 points. Use `index` to select
         *          the primary (0) or secondary (1) root.
         * @tparam ConicObjType A dynamic conic type that is not `DLinearObj`, `DCircleObj`, or
         *                      `PolygonObj` (e.g. `DEllipse`, `DHyperbola`, `DParabola`).
         * @param[in] l     Dynamic linear object.
         * @param[in] c     Dynamic conic object.
         * @param[in] index Zero-based branch selector. Default: 0.
         * @throws std::invalid_argument If `l` or `c` is `nullptr`.
         */
        template <typename ConicObjType,
                  typename std::enable_if_t<!std::is_base_of_v<DLinearObj<T, N>, ConicObjType> &&
                                            !std::is_base_of_v<DCircleObj<T, N>, ConicObjType> &&
                                            !std::is_base_of_v<PolygonObj<T, N>, ConicObjType>, int> = 0>
        DIntersectPoint(DLinearObj<T, N>* l, ConicObjType* c, int index = 0)
            : Point<T, N>(), _index(index)
        {
            initDependencies({l, c});
            _computeFn = [this, l, c]() -> std::vector<Vector<T, N>> {
                return intersect(*l, *c);
            };
            DIntersectPoint::update();
        }

        template <typename ConicObjType,
                  typename std::enable_if_t<!std::is_base_of_v<DLinearObj<T, N>, ConicObjType> &&
                                            !std::is_base_of_v<DCircleObj<T, N>, ConicObjType> &&
                                            !std::is_base_of_v<PolygonObj<T, N>, ConicObjType>, int> = 0>
        DIntersectPoint(ConicObjType* c, DLinearObj<T, N>* l, int index = 0)
            : DIntersectPoint(l, c, index) {}

        /**
         * @brief Constructs a circle–conic (non-circle) intersection point.
         * @details A circle and a conic can intersect in 0–4 points. Use `index` to select the
         *          desired branch. The index wraps modulo the actual result count.
         * @tparam ConicObjType A dynamic conic type that is not `DLinearObj`, `DCircleObj`, or
         *                      `PolygonObj`.
         * @param[in] cir   Dynamic circle object.
         * @param[in] c     Dynamic conic object.
         * @param[in] index Zero-based branch selector. Default: 0.
         * @throws std::invalid_argument If `cir` or `c` is `nullptr`.
         */
        template <typename ConicObjType,
                  typename std::enable_if_t<!std::is_base_of_v<DLinearObj<T, N>, ConicObjType> &&
                                            !std::is_base_of_v<DCircleObj<T, N>, ConicObjType> &&
                                            !std::is_base_of_v<PolygonObj<T, N>, ConicObjType>, int> = 0>
        DIntersectPoint(DCircleObj<T, N>* cir, ConicObjType* c, int index = 0)
            : Point<T, N>(), _index(index)
        {
            initDependencies({cir, c});
            _computeFn = [this, cir, c]() -> std::vector<Vector<T, N>> {
                return intersect(*cir, *c);
            };
            DIntersectPoint::update();
        }

        template <typename ConicObjType,
                  typename std::enable_if_t<!std::is_base_of_v<DLinearObj<T, N>, ConicObjType> &&
                                            !std::is_base_of_v<DCircleObj<T, N>, ConicObjType> &&
                                            !std::is_base_of_v<PolygonObj<T, N>, ConicObjType>, int> = 0>
        DIntersectPoint(ConicObjType* c, DCircleObj<T, N>* cir, int index = 0)
            : DIntersectPoint(cir, c, index) {}

        /**
         * @brief Constructs a conic–conic intersection point.
         * @details Two conics can intersect in 0–4 points (Bézout's theorem). Use `index` to
         *          select the desired branch. The index wraps modulo the actual result count.
         * @tparam ConicObj1 First dynamic conic type (not linear, circle, or polygon).
         * @tparam ConicObj2 Second dynamic conic type (not linear, circle, or polygon).
         * @param[in] c1    First dynamic conic object.
         * @param[in] c2    Second dynamic conic object.
         * @param[in] index Zero-based branch selector. Default: 0.
         * @throws std::invalid_argument If `c1` or `c2` is `nullptr`.
         */
        template <typename ConicObj1, typename ConicObj2,
                  typename std::enable_if_t<!std::is_base_of_v<DLinearObj<T, N>, ConicObj1> &&
                                            !std::is_base_of_v<DCircleObj<T, N>, ConicObj1> &&
                                            !std::is_base_of_v<PolygonObj<T, N>, ConicObj1> &&
                                            !std::is_base_of_v<DLinearObj<T, N>, ConicObj2> &&
                                            !std::is_base_of_v<DCircleObj<T, N>, ConicObj2> &&
                                            !std::is_base_of_v<PolygonObj<T, N>, ConicObj2>, int> = 0>
        DIntersectPoint(ConicObj1* c1, ConicObj2* c2, int index = 0)
            : Point<T, N>(), _index(index)
        {
            initDependencies({c1, c2});
            _computeFn = [this, c1, c2]() -> std::vector<Vector<T, N>> {
                return intersect(*c1, *c2);
            };
            DIntersectPoint::update();
        }

        /**
         * @brief Constructs a linear–polygon intersection point.
         * @details Computes all intersections of a line with the polygon's edges and selects
         *          the `index`-th result (modulo the result count). Sets `exists_ = false`
         *          if there are no crossings.
         * @tparam PolyType A dynamic polygon type derived from both `PolygonObj<T,N>` and
         *                  `DynamicObj` (e.g. `DPolygonObj`, `DTriangle`).
         * @param[in] l     Dynamic linear object.
         * @param[in] p     Dynamic polygon object.
         * @param[in] index Zero-based branch selector. Default: 0.
         * @throws std::invalid_argument If `l` or `p` is `nullptr`.
         */
        template <typename PolyType,
                  typename std::enable_if_t<std::is_base_of_v<PolygonObj<T, N>, PolyType> &&
                                            std::is_base_of_v<DynamicObj, PolyType>, int> = 0>
        DIntersectPoint(DLinearObj<T, N>* l, PolyType* p, int index = 0)
            : Point<T, N>(), _index(index)
        {
            initDependencies({l, p});
            _computeFn = [this, l, p]() -> std::vector<Vector<T, N>> {
                return intersect(*l, *p);
            };
            DIntersectPoint::update();
        }

        template <typename PolyType,
                  typename std::enable_if_t<std::is_base_of_v<PolygonObj<T, N>, PolyType> &&
                                            std::is_base_of_v<DynamicObj, PolyType>, int> = 0>
        DIntersectPoint(PolyType* p, DLinearObj<T, N>* l, int index = 0)
            : DIntersectPoint(l, p, index) {}

        template <typename LinType, typename PolyType,
                  typename std::enable_if_t<std::is_base_of_v<DLinearObj<T, N>, LinType> &&
                                            !std::is_same_v<LinType, DLinearObj<T, N>> &&
                                            std::is_base_of_v<PolygonObj<T, N>, PolyType> &&
                                            std::is_base_of_v<DynamicObj, PolyType>, int> = 0>
        DIntersectPoint(LinType* l, PolyType* p, int index = 0)
            : DIntersectPoint(static_cast<DLinearObj<T, N>*>(l), p, index) {}

        template <typename PolyType, typename LinType,
                  typename std::enable_if_t<std::is_base_of_v<DLinearObj<T, N>, LinType> &&
                                            !std::is_same_v<LinType, DLinearObj<T, N>> &&
                                            std::is_base_of_v<PolygonObj<T, N>, PolyType> &&
                                            std::is_base_of_v<DynamicObj, PolyType>, int> = 0>
        DIntersectPoint(PolyType* p, LinType* l, int index = 0)
            : DIntersectPoint(static_cast<DLinearObj<T, N>*>(l), p, index) {}

        virtual ~DIntersectPoint() = default;

        /**
         * @brief Recomputes the intersection point from current dependency states.
         * @details Calls @ref checkDependencies first; if any dependency is absent, sets
         *          `exists_ = false` without invoking the compute function. Otherwise invokes
         *          `_computeFn()` and delegates result selection to @ref applyPointByIndex.
         *          Any exception thrown by the compute function also sets `exists_ = false`.
         */
        void update() override {
            if (!checkDependencies()) {
                this->exists_ = false;
                return;
            }
            try {
                auto pts = _computeFn();
                applyPointByIndex(pts);
            } catch (...) {
                this->exists_ = false;
            }
        }

    protected:
        /**
         * @brief Validates and registers each dependency with the @ref DependencyGraph.
         * @param[in] deps List of raw `DynamicObj*` pointers to register as upstream dependencies.
         * @throws std::invalid_argument If any pointer in `deps` is `nullptr`.
         */
        void initDependencies(std::initializer_list<DynamicObj*> deps) {
            for (auto* d : deps) {
                auto* valid = static_cast<DynamicObj*>(DynamicObj::nullValidate(d));
                _deps.push_back(valid);
                DependencyGraph::instance().addDependency(valid, this);
            }
        }

        /**
         * @brief Returns `true` if every registered dependency currently exists.
         */
        bool checkDependencies() const {
            for (auto* d : _deps) {
                if (!d->exists()) return false;
            }
            return true;
        }

        /**
         * @brief Selects the `_index`-th point from `pts` (modulo the result count) and
         *        writes it into this object's coordinate storage.
         * @details Sets `exists_ = false` when `pts` is empty.
         * @param[in] pts Ordered list of intersection points returned by the compute function.
         */
        void applyPointByIndex(const std::vector<Vector<T, N>>& pts) {
            if (pts.empty()) {
                this->exists_ = false;
            } else {
                std::size_t idx = (_index >= 0) ? (static_cast<std::size_t>(_index) % pts.size()) : 0;
                static_cast<Vector<T, N>&>(*this) = pts[idx];
                this->exists_ = true;
            }
        }

        std::vector<DynamicObj*> _deps; ///< Registered upstream dependency objects.
        std::function<std::vector<Vector<T, N>>()> _computeFn; ///< Intersection compute function bound at construction.
        int _index; ///< Zero-based branch selector; applied modulo the result count.
    };

} // namespace GeometryLib
