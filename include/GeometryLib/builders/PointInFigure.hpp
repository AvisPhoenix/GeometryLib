/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file PointInFigure.hpp
 * @brief Static containment query functions (isInsideFigure, containsFigure) for polygons and conics.
 * @ingroup Builders
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/2-M/PolygonObj.hpp>
#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/2-M/CircleObj.hpp>
#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/2-M/Conic.hpp>
#include <GeometryLib/detail/PlaneProjection.hpp>
#include <cmath>

namespace GeometryLib {

    // ==========================================
    // Polygons: Virtual Dispatch Delegation
    // ==========================================

    /**
     * @brief Tests whether a point lies strictly in the interior of a polygonal figure.
     * @details Dispatches dynamically to the polymorphic polygon's virtual `isInsideFigure()` implementation.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] poly The polygon figure.
     * @param[in] P The query point in R^N.
     * @param[in] epsilon Numerical tolerance for edge and coplanarity checks.
     * @return true if @p P is strictly inside the polygon, false otherwise.
     */
    template <typename T, std::size_t N>
    inline bool isInsideFigure(const PolygonObj<T, N>& poly,
                               const Vector<T, N>& P,
                               T epsilon = T{1e-9}) {
        return poly.isInsideFigure(P, epsilon);
    }

    /**
     * @brief Tests whether a point lies inside or on the boundary of a polygonal figure.
     * @details Dispatches dynamically to the polymorphic polygon's virtual `containsFigure()` implementation.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] poly The polygon figure.
     * @param[in] P The query point in R^N.
     * @param[in] epsilon Numerical tolerance for boundary checks.
     * @return true if @p P is inside or on the boundary of the polygon, false otherwise.
     */
    template <typename T, std::size_t N>
    inline bool containsFigure(const PolygonObj<T, N>& poly,
                               const Vector<T, N>& P,
                               T epsilon = T{1e-9}) {
        return poly.containsFigure(P, epsilon);
    }

    // ==========================================
    // Ellipse
    // ==========================================

    /**
     * @brief Tests whether a point lies strictly inside an Ellipse figure.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] conic The ellipse figure.
     * @param[in] P The query point in R^N.
     * @param[in] epsilon Numerical tolerance for focal distance comparisons.
     * @return true if @p P lies in the ellipse plane and satisfies \f$ d(P, f_1) + d(P, f_2) < 2a - \epsilon \f$.
     */
    template <typename T, std::size_t N>
    inline bool isInsideFigure(const Ellipse<T, N>& conic,
                               const Vector<T, N>& P,
                               T epsilon = T{1e-9}) {
        try {
            return conic.isInside(P, epsilon);
        } catch (const PointNotOnThePlaneException&) {
            return false;
        }
    }

    /**
     * @brief Tests whether a point lies inside or on the boundary of an Ellipse figure.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] conic The ellipse figure.
     * @param[in] P The query point in R^N.
     * @param[in] epsilon Numerical tolerance for focal distance comparisons.
     * @return true if @p P lies in the ellipse plane and satisfies \f$ d(P, f_1) + d(P, f_2) \le 2a + \epsilon \f$.
     */
    template <typename T, std::size_t N>
    inline bool containsFigure(const Ellipse<T, N>& conic,
                               const Vector<T, N>& P,
                               T epsilon = T{1e-9}) {
        try {
            return conic.contains(P, epsilon);
        } catch (const PointNotOnThePlaneException&) {
            return false;
        }
    }

    // ==========================================
    // CircleObj
    // ==========================================

    /**
     * @brief Tests whether a point lies strictly inside a circular figure.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] circle The circle object.
     * @param[in] P The query point in R^N.
     * @param[in] epsilon Numerical tolerance (unused, preserved for generic signature compatibility).
     * @return true if @p P lies in the circle's plane and distance from center is strictly less than radius.
     */
    template <typename T, std::size_t N>
    inline bool isInsideFigure(const CircleObj<T, N>& circle,
                               const Vector<T, N>& P,
                               T epsilon = T{1e-9}) {
        (void)epsilon;
        try {
            return circle.isInside(P);
        } catch (const PointNotOnThePlaneException&) {
            return false;
        }
    }

    /**
     * @brief Tests whether a point lies inside or on the circumference of a circular figure.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] circle The circle object.
     * @param[in] P The query point in R^N.
     * @param[in] epsilon Numerical tolerance (unused, preserved for generic signature compatibility).
     * @return true if @p P lies in the circle's plane and distance from center is less than or equal to radius.
     */
    template <typename T, std::size_t N>
    inline bool containsFigure(const CircleObj<T, N>& circle,
                               const Vector<T, N>& P,
                               T epsilon = T{1e-9}) {
        (void)epsilon;
        try {
            return circle.contains(P);
        } catch (const PointNotOnThePlaneException&) {
            return false;
        }
    }

    // ==========================================
    // Hyperbola
    // ==========================================

    /**
     * @brief Tests whether a point lies strictly in the interior region of a hyperbola figure.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] hyp The hyperbola figure.
     * @param[in] P The query point in R^N.
     * @param[in] epsilon Numerical tolerance.
     * @return true if @p P lies in the hyperbola plane and inside its focal regions.
     */
    template <typename T, std::size_t N>
    inline bool isInsideFigure(const Hyperbola<T, N>& hyp,
                               const Vector<T, N>& P,
                               T epsilon = T{1e-9}) {
        try {
            return hyp.isInside(P, epsilon);
        } catch (const PointNotOnThePlaneException&) {
            return false;
        }
    }

    /**
     * @brief Tests whether a point lies inside or on the branches of a hyperbola figure.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] hyp The hyperbola figure.
     * @param[in] P The query point in R^N.
     * @param[in] epsilon Numerical tolerance.
     * @return true if @p P is on the hyperbola or inside its interior region.
     */
    template <typename T, std::size_t N>
    inline bool containsFigure(const Hyperbola<T, N>& hyp,
                               const Vector<T, N>& P,
                               T epsilon = T{1e-9}) {
        try {
            return hyp.isOnHyperbola(P, epsilon) || hyp.isInside(P, epsilon);
        } catch (const PointNotOnThePlaneException&) {
            return false;
        }
    }

    // ==========================================
    // Parabola
    // ==========================================

    /**
     * @brief Tests whether a point lies strictly in the interior region of a parabola figure.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] par The parabola figure.
     * @param[in] P The query point in R^N.
     * @param[in] epsilon Numerical tolerance.
     * @return true if @p P lies in the parabola plane and on the focus side of the curve.
     */
    template <typename T, std::size_t N>
    inline bool isInsideFigure(const Parabola<T, N>& par,
                               const Vector<T, N>& P,
                               T epsilon = T{1e-9}) {
        try {
            return par.isInside(P, epsilon);
        } catch (const PointNotOnThePlaneException&) {
            return false;
        }
    }

    /**
     * @brief Tests whether a point lies inside or on the curve of a parabola figure.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] par The parabola figure.
     * @param[in] P The query point in R^N.
     * @param[in] epsilon Numerical tolerance.
     * @return true if @p P is on the parabola or in its interior.
     */
    template <typename T, std::size_t N>
    inline bool containsFigure(const Parabola<T, N>& par,
                               const Vector<T, N>& P,
                               T epsilon = T{1e-9}) {
        try {
            return par.isOnParabola(P, epsilon) || par.isInside(P, epsilon);
        } catch (const PointNotOnThePlaneException&) {
            return false;
        }
    }

    // ==========================================
    // Conic (General implicit conic via Ray-Conic Even-Odd)
    // ==========================================

    /**
     * @brief Tests whether a point lies strictly inside a general implicit Conic section.
     * @details Evaluates coplanarity and uses the even-odd ray casting test in local planar coordinates.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] conic The general conic section primitive.
     * @param[in] P The query point in R^N.
     * @param[in] epsilon Numerical tolerance for degeneracy and boundary classification.
     * @return true if @p P lies strictly inside the bounded interior of the conic.
     */
    template <typename T, std::size_t N>
    inline bool isInsideFigure(const Conic<T, N>& conic,
                               const Vector<T, N>& P,
                               T epsilon = T{1e-9}) {
        if (conic.getType(epsilon) == ConicType::Degenerate) {
            return false;
        }
        if (conic.isOnConic(P, epsilon)) {
            return false;
        }

        bool onPlane = false;
        auto [u0, v0] = detail::projectToPlane(P, conic.getCenter(), conic.getE1(), conic.getE2(), epsilon, onPlane);
        if (!onPlane) {
            return false;
        }

        auto coeffs = conic.getCoefficients();
        return detail::conicRayEvenOdd(coeffs[0], coeffs[1], coeffs[2], coeffs[3], coeffs[4], coeffs[5], u0, v0, epsilon);
    }

    /**
     * @brief Tests whether a point lies inside or on the boundary of a general implicit Conic section.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
     * @param[in] conic The general conic section primitive.
     * @param[in] P The query point in R^N.
     * @param[in] epsilon Numerical tolerance.
     * @return true if @p P lies on the conic curve or in its interior.
     */
    template <typename T, std::size_t N>
    inline bool containsFigure(const Conic<T, N>& conic,
                               const Vector<T, N>& P,
                               T epsilon = T{1e-9}) {
        if (conic.getType(epsilon) == ConicType::Degenerate) {
            return false;
        }
        if (conic.isOnConic(P, epsilon)) {
            return true;
        }
        return isInsideFigure(conic, P, epsilon);
    }

} // namespace GeometryLib
