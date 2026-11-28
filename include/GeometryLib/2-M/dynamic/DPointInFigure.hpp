/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DPointInFigure.hpp
 * @brief Dynamic reactive point-in-figure containment predicates and boundary tolerance queries.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DependencyGraph.hpp>
#include <GeometryLib/2-M/PolygonObj.hpp>
#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/2-M/CircleObj.hpp>
#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/2-M/Conic.hpp>
#include <GeometryLib/builders/PointInFigure.hpp>
#include <functional>

namespace GeometryLib {

    /**
     * @brief Dynamic reactive boolean containment indicator evaluating whether a point is within a figure in \f$ \mathbb{R}^N \f$.
     * @details Implements @ref DynamicObj to track and re-evaluate containment predicates whenever
     *          either the query point or the target 2-manifold figure moves or changes shape.
     *          Supports polygons, circles, ellipses, hyperbolas, parabolas, and general conics.
     *
     *          ### Boundary Tolerance & Predicates
     *          - **Strict Interior (@ref isInside):** Evaluates whether \f$ \mathbf{p} \f$ lies strictly in the interior
     *            of the geometric figure (excluding the \f$ \varepsilon \f$-boundary neighborhood).
     *          - **Boundary Inclusion (@ref contains):** Evaluates whether \f$ \mathbf{p} \f$ lies in the interior or
     *            within a numerical tolerance \f$ \varepsilon > 0 \f$ of the figure's perimeter boundary:
     *            \f[
     *                \operatorname{dist}(\mathbf{p}, \partial \Omega) \le \varepsilon
     *            \f]
     *
     *          ### Dependency Tracking
     *          - Automatically registers dependencies on both `queryPoint` and `figureDyn` with @ref DependencyGraph.
     *          - Removes registered dependencies cleanly upon destruction.
     *          - Returns `false` for both containment queries if either dependency does not exist.
     *
     * @tparam T Floating-point coordinate scalar type satisfying @ref Real.
     * @tparam N Spatial dimension (N >= 2).
     * @ingroup DynamicObjects
     */
    template <Real T, std::size_t N>
    class DPointInFigure : public DynamicObj {
    public:
        /**
         * @brief Constructs a containment indicator for a dynamic polygon.
         * @param[in] queryPoint Pointer to the dynamic query point.
         * @param[in] polygonDyn Dynamic node of the target polygon for graph tracking.
         * @param[in] polygonFig Pointer to the static polygon geometric interface.
         * @param[in] epsilon Numerical boundary tolerance (defaults to \f$ 10^{-9} \f$).
         * @throws std::invalid_argument If any pointer is `nullptr`.
         */
        DPointInFigure(Point<T, N>* queryPoint,
                       DynamicObj* polygonDyn,
                       const PolygonObj<T, N>* polygonFig,
                       T epsilon = T{1e-9})
            : queryPoint_(static_cast<Point<T, N>*>(DynamicObj::nullValidate(queryPoint))),
              figureDyn_(DynamicObj::nullValidate(polygonDyn)),
              epsilon_(epsilon),
              insideFn_([polygonFig](const Vector<T, N>& p, T eps) {
                  return isInsideFigure(*polygonFig, p, eps);
              }),
              containsFn_([polygonFig](const Vector<T, N>& p, T eps) {
                  return containsFigure(*polygonFig, p, eps);
              })
        {
            if (polygonFig == nullptr) {
                throw std::invalid_argument("Figure geometry pointer cannot be null.");
            }
            DependencyGraph::instance().addDependency(queryPoint_, this);
            DependencyGraph::instance().addDependency(figureDyn_, this);
            update();
        }

        /**
         * @brief Constructs a containment indicator for a dynamic ellipse.
         * @param[in] queryPoint Pointer to the dynamic query point.
         * @param[in] conicDyn Dynamic node of the target ellipse for graph tracking.
         * @param[in] conicFig Pointer to the ellipse geometric interface.
         * @param[in] epsilon Numerical boundary tolerance (defaults to \f$ 10^{-9} \f$).
         * @throws std::invalid_argument If any pointer is `nullptr`.
         */
        DPointInFigure(Point<T, N>* queryPoint,
                       DynamicObj* conicDyn,
                       const Ellipse<T, N>* conicFig,
                       T epsilon = T{1e-9})
            : queryPoint_(static_cast<Point<T, N>*>(DynamicObj::nullValidate(queryPoint))),
              figureDyn_(DynamicObj::nullValidate(conicDyn)),
              epsilon_(epsilon),
              insideFn_([conicFig](const Vector<T, N>& p, T eps) {
                  return isInsideFigure(*conicFig, p, eps);
              }),
              containsFn_([conicFig](const Vector<T, N>& p, T eps) {
                  return containsFigure(*conicFig, p, eps);
              })
        {
            if (conicFig == nullptr) {
                throw std::invalid_argument("Figure geometry pointer cannot be null.");
            }
            DependencyGraph::instance().addDependency(queryPoint_, this);
            DependencyGraph::instance().addDependency(figureDyn_, this);
            update();
        }

        /**
         * @brief Constructs a containment indicator for a dynamic circular object.
         * @param[in] queryPoint Pointer to the dynamic query point.
         * @param[in] circleDyn Dynamic node of the circular object.
         * @param[in] circleFig Pointer to the circle geometric interface.
         * @param[in] epsilon Numerical boundary tolerance (defaults to \f$ 10^{-9} \f$).
         * @throws std::invalid_argument If any pointer is `nullptr`.
         */
        DPointInFigure(Point<T, N>* queryPoint,
                       DynamicObj* circleDyn,
                       const CircleObj<T, N>* circleFig,
                       T epsilon = T{1e-9})
            : queryPoint_(static_cast<Point<T, N>*>(DynamicObj::nullValidate(queryPoint))),
              figureDyn_(DynamicObj::nullValidate(circleDyn)),
              epsilon_(epsilon),
              insideFn_([circleFig](const Vector<T, N>& p, T eps) {
                  return isInsideFigure(*circleFig, p, eps);
              }),
              containsFn_([circleFig](const Vector<T, N>& p, T eps) {
                  return containsFigure(*circleFig, p, eps);
              })
        {
            if (circleFig == nullptr) {
                throw std::invalid_argument("Figure geometry pointer cannot be null.");
            }
            DependencyGraph::instance().addDependency(queryPoint_, this);
            DependencyGraph::instance().addDependency(figureDyn_, this);
            update();
        }

        /**
         * @brief Constructs a containment indicator for a dynamic hyperbola.
         * @param[in] queryPoint Pointer to the dynamic query point.
         * @param[in] hyperbolaDyn Dynamic node of the target hyperbola.
         * @param[in] hyperbolaFig Pointer to the hyperbola geometric interface.
         * @param[in] epsilon Numerical boundary tolerance (defaults to \f$ 10^{-9} \f$).
         * @throws std::invalid_argument If any pointer is `nullptr`.
         */
        DPointInFigure(Point<T, N>* queryPoint,
                       DynamicObj* hyperbolaDyn,
                       const Hyperbola<T, N>* hyperbolaFig,
                       T epsilon = T{1e-9})
            : queryPoint_(static_cast<Point<T, N>*>(DynamicObj::nullValidate(queryPoint))),
              figureDyn_(DynamicObj::nullValidate(hyperbolaDyn)),
              epsilon_(epsilon),
              insideFn_([hyperbolaFig](const Vector<T, N>& p, T eps) {
                  return isInsideFigure(*hyperbolaFig, p, eps);
              }),
              containsFn_([hyperbolaFig](const Vector<T, N>& p, T eps) {
                  return containsFigure(*hyperbolaFig, p, eps);
              })
        {
            if (hyperbolaFig == nullptr) {
                throw std::invalid_argument("Figure geometry pointer cannot be null.");
            }
            DependencyGraph::instance().addDependency(queryPoint_, this);
            DependencyGraph::instance().addDependency(figureDyn_, this);
            update();
        }

        /**
         * @brief Constructs a containment indicator for a dynamic parabola.
         * @param[in] queryPoint Pointer to the dynamic query point.
         * @param[in] parabolaDyn Dynamic node of the target parabola.
         * @param[in] parabolaFig Pointer to the parabola geometric interface.
         * @param[in] epsilon Numerical boundary tolerance (defaults to \f$ 10^{-9} \f$).
         * @throws std::invalid_argument If any pointer is `nullptr`.
         */
        DPointInFigure(Point<T, N>* queryPoint,
                       DynamicObj* parabolaDyn,
                       const Parabola<T, N>* parabolaFig,
                       T epsilon = T{1e-9})
            : queryPoint_(static_cast<Point<T, N>*>(DynamicObj::nullValidate(queryPoint))),
              figureDyn_(DynamicObj::nullValidate(parabolaDyn)),
              epsilon_(epsilon),
              insideFn_([parabolaFig](const Vector<T, N>& p, T eps) {
                  return isInsideFigure(*parabolaFig, p, eps);
              }),
              containsFn_([parabolaFig](const Vector<T, N>& p, T eps) {
                  return containsFigure(*parabolaFig, p, eps);
              })
        {
            if (parabolaFig == nullptr) {
                throw std::invalid_argument("Figure geometry pointer cannot be null.");
            }
            DependencyGraph::instance().addDependency(queryPoint_, this);
            DependencyGraph::instance().addDependency(figureDyn_, this);
            update();
        }

        /**
         * @brief Constructs a containment indicator for a dynamic general conic.
         * @param[in] queryPoint Pointer to the dynamic query point.
         * @param[in] conicDyn Dynamic node of the target conic.
         * @param[in] conicFig Pointer to the general conic geometric interface.
         * @param[in] epsilon Numerical boundary tolerance (defaults to \f$ 10^{-9} \f$).
         * @throws std::invalid_argument If any pointer is `nullptr`.
         */
        DPointInFigure(Point<T, N>* queryPoint,
                       DynamicObj* conicDyn,
                       const Conic<T, N>* conicFig,
                       T epsilon = T{1e-9})
            : queryPoint_(static_cast<Point<T, N>*>(DynamicObj::nullValidate(queryPoint))),
              figureDyn_(DynamicObj::nullValidate(conicDyn)),
              epsilon_(epsilon),
              insideFn_([conicFig](const Vector<T, N>& p, T eps) {
                  return isInsideFigure(*conicFig, p, eps);
              }),
              containsFn_([conicFig](const Vector<T, N>& p, T eps) {
                  return containsFigure(*conicFig, p, eps);
              })
        {
            if (conicFig == nullptr) {
                throw std::invalid_argument("Figure geometry pointer cannot be null.");
            }
            DependencyGraph::instance().addDependency(queryPoint_, this);
            DependencyGraph::instance().addDependency(figureDyn_, this);
            update();
        }

        /**
         * @brief Destructor unregistering dependencies from @ref DependencyGraph.
         */
        virtual ~DPointInFigure() {
            if (queryPoint_) DependencyGraph::instance().removeDependency(queryPoint_, this);
            if (figureDyn_) DependencyGraph::instance().removeDependency(figureDyn_, this);
        }

        /**
         * @brief Evaluates whether the tracked point is strictly inside the figure.
         * @return `true` if strictly interior; `false` otherwise or if dependencies do not exist.
         */
        bool isInside() const {
            if (!queryPoint_ || !figureDyn_ || !queryPoint_->exists() || !figureDyn_->exists()) {
                return false;
            }
            return inside_;
        }

        /**
         * @brief Evaluates whether the tracked point is inside or on the boundary within tolerance.
         * @return `true` if interior or boundary within \f$ \varepsilon \f$; `false` otherwise.
         */
        bool contains() const {
            if (!queryPoint_ || !figureDyn_ || !queryPoint_->exists() || !figureDyn_->exists()) {
                return false;
            }
            return containsVal_;
        }

        /**
         * @brief Recomputes inside and contains boolean predicates from current dependency states.
         */
        void update() override {
            this->exists_ = true;
            if (!queryPoint_ || !figureDyn_ || !queryPoint_->exists() || !figureDyn_->exists()) {
                inside_ = false;
                containsVal_ = false;
                return;
            }

            try {
                inside_ = insideFn_(*queryPoint_, epsilon_);
                containsVal_ = containsFn_(*queryPoint_, epsilon_);
            } catch (...) {
                inside_ = false;
                containsVal_ = false;
            }
        }

    private:
        Point<T, N>* queryPoint_{nullptr};   ///< Pointer to dynamic query point.
        DynamicObj*  figureDyn_{nullptr};    ///< Pointer to dynamic figure node.
        T            epsilon_{T{1e-9}};      ///< Numerical boundary tolerance distance.

        std::function<bool(const Vector<T, N>&, T)> insideFn_;     ///< Functor evaluating strict interior.
        std::function<bool(const Vector<T, N>&, T)> containsFn_;   ///< Functor evaluating boundary-inclusive containment.

        bool inside_{false};         ///< Cached interior query result.
        bool containsVal_{false};    ///< Cached boundary-inclusive containment query result.
    };

} // namespace GeometryLib
