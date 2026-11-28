/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Arc.hpp
 * @brief Representation of a circular arc with bounded angular sweep in N-dimensional space.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/2-M/CircleObj.hpp>
#include <numbers>

namespace GeometryLib {

/**
 * @brief Represents a bounded circular arc in N-dimensional space (\f$ \mathbb{R}^N \f$).
 * @details Defined by start point \f$ \mathbf{a} \f$, intermediate passing point \f$ \mathbf{b} \f$,
 *          and endpoint \f$ \mathbf{c} \f$. The sweep angle \f$ \Delta\theta \in (0, 2\pi) \f$
 *          and planar orientation are determined such that the arc traverses from \f$ \mathbf{a} \f$
 *          through \f$ \mathbf{b} \f$ to \f$ \mathbf{c} \f$.
 *          Points along the arc are parameterized by:
 *          \f[
 *              A(\theta) = \mathbf{c}_{\text{center}} + r \cos\theta \mathbf{e}_1 + r \sin\theta \mathbf{e}_2, \quad \theta \in [0, \Delta\theta]
 *          \f]
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API Arc : virtual public CircleObj<T, N> {
public:
    /** @brief Numerical angular tolerance for boundary angle inclusion checks. */
    static constexpr T ANGLE_TOLERANCE = T{1e-10};
    /** @brief Numerical distance tolerance for radial distance checks. */
    static constexpr T DIST_TOLERANCE = T{1e-8};

    /**
     * @brief Constructs a circular arc passing through three non-collinear boundary points.
     * @details The arc begins at @p a, passes through @p b, and terminates at @p c.
     * @param[in] a Starting endpoint of the arc.
     * @param[in] b Intermediate point defining the direction of traversal along the circle.
     * @param[in] c Terminating endpoint of the arc.
     * @throws RepeatedPointsException If any two points coincide.
     * @throws ItIsALineException If the three points are collinear.
     */
    Arc(const Vector<T, N>& a, const Vector<T, N>& b, const Vector<T, N>& c) 
        : CircleObj<T, N>(CircleConstructionUtils::computeFromThreePoints(a, b, c)), 
          pStart(a), pEnd(c) {
        initializeArcParameters(b);
    }

    /**
     * @brief Finds the closest point on the arc to an arbitrary query point in space.
     * @details If the projected point falls within the angular sweep \f$ [0, \Delta\theta] \f$,
     *          it is projected onto the circular perimeter; otherwise, the closer endpoint (@p pStart or @p pEnd) is returned.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @return Closest point lying on the arc.
     */
    Vector<T, N> getClosestPoint(const Vector<T, N>& P) const override {
        Vector<T, N> rel = P - this->center;
        T angle = getNormalizedAngle(rel);
        
        if (isAngleInRange(angle)) {
            return projectToPerimeter(rel);
        }
        return getClosestEndPoint(P);
    }

    /**
     * @brief Tests whether a query point lies strictly inside the sector interior bounded by this arc.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @return @c true if point lies on the arc's plane, within radius, and within angular sweep.
     */
    bool isInside(const Vector<T, N>& P) const override {
        if (!this->isOnPlane(P)) return false;
        Vector<T, N> rel = P - this->center;
        T r_in = this->radius - DIST_TOLERANCE;
        if (r_in <= T{0} || rel.square() >= r_in * r_in) return false;
        return isAngleInRange(getNormalizedAngle(rel), ANGLE_TOLERANCE);
    }

    /**
     * @brief Tests whether a query point lies on the arc curve within numerical tolerance.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @return @c true if point lies on the circular arc perimeter, @c false otherwise.
     */
    bool isOnPerimeter(const Vector<T, N>& P) const override {
        if (!this->isOnPlane(P)) return false;
        Vector<T, N> rel = P - this->center;
        T dist_sq = rel.square();
        T r_min = (this->radius > DIST_TOLERANCE) ? (this->radius - DIST_TOLERANCE) : T{0};
        T r_max = this->radius + DIST_TOLERANCE;
        if (dist_sq < r_min * r_min || dist_sq > r_max * r_max) return false;
        return isAngleInRange(getNormalizedAngle(rel), ANGLE_TOLERANCE);
    }

    /**
     * @brief Computes the arc curve length.
     * @details Evaluates \f$ L = r \cdot \Delta\theta \f$.
     * @return Arc length scalar value.
     */
    T getLength() const override { return this->radius * sweep_angle; }

    /**
     * @brief Computes the area of the circular sector bounded by this arc.
     * @details Evaluates \f$ A = \frac{1}{2} r^2 \Delta\theta \f$.
     * @return Sector area scalar value.
     */
    T getArea() const override { return T{0.5} * this->radius * this->radius * sweep_angle; }

protected:
    /**
     * @brief Computes sweep angle and adjusts planar orientation so intermediate point @p pMid lies on the arc.
     * @param[in] pMid Intermediate reference point.
     */
    void initializeArcParameters(const Vector<T, N>& pMid) {
        sweep_angle = calculateAngle(this->pEnd);
        T angle_mid = calculateAngle(pMid);
        if (angle_mid > sweep_angle + ANGLE_TOLERANCE) {
            this->e2 = this->e2 * T{-1};
            sweep_angle = T{2} * std::numbers::pi_v<T> - sweep_angle;
        }
    }

    /**
     * @brief Computes polar angle in radians of a point relative to center in the basis \f$ \{\mathbf{e}_1, \mathbf{e}_2\} \f$.
     * @param[in] P Point in \f$ \mathbb{R}^N \f$.
     * @return Polar angle in \f$ [0, 2\pi) \f$.
     */
    T calculateAngle(const Vector<T, N>& P) const {
        Vector<T, N> e = P - this->center;
        return getNormalizedAngle(e);
    }

    /**
     * @brief Computes normalized angle in \f$ [0, 2\pi) \f$ from in-plane relative displacement.
     * @param[in] rel Relative displacement vector \f$ \mathbf{x} - \mathbf{c} \f$.
     * @return Normalized angle in radians.
     */
    T getNormalizedAngle(const Vector<T, N>& rel) const {
        T angle = std::atan2(rel * this->e2, rel * this->e1);
        if (angle < -ANGLE_TOLERANCE) angle += T{2} * std::numbers::pi_v<T>;
        return (angle < 0) ? T{0} : angle;
    }

    /**
     * @brief Tests if a given polar angle falls within the sweep interval \f$ [0, \Delta\theta + \text{tol}] \f$.
     * @param[in] angle Angle in radians.
     * @param[in] tol Angular tolerance threshold.
     * @return @c true if angle lies in range, @c false otherwise.
     */
    bool isAngleInRange(T angle, T tol = ANGLE_TOLERANCE) const {
        return angle <= sweep_angle + tol;
    }

    /**
     * @brief Projects relative displacement onto the circular perimeter curve.
     * @param[in] rel Relative displacement vector.
     * @return Point on circular perimeter.
     */
    Vector<T, N> projectToPerimeter(const Vector<T, N>& rel) const {
        T proj1 = rel * this->e1;
        T proj2 = rel * this->e2;
        Vector<T, N> plane_rel = this->e1 * proj1 + this->e2 * proj2;
        T dist_in_plane = plane_rel.norm2();
        if (dist_in_plane < T{1e-12}) return this->pStart;
        return this->center + plane_rel * (this->radius / dist_in_plane);
    }

    /**
     * @brief Finds the closer of the two arc endpoints to a query point.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @return Either @p pStart or @p pEnd.
     */
    Vector<T, N> getClosestEndPoint(const Vector<T, N>& P) const {
        T dist_start = (P - this->pStart).square();
        T dist_end = (P - this->pEnd).square();
        return (dist_start < dist_end) ? this->pStart : this->pEnd;
    }

    /** @brief Arc starting endpoint \f$ \mathbf{a} \f$. */
    Vector<T, N> pStart;
    /** @brief Arc terminating endpoint \f$ \mathbf{c} \f$. */
    Vector<T, N> pEnd;
    /** @brief Total angular sweep \f$ \Delta\theta \in (0, 2\pi) \f$ in radians. */
    T sweep_angle;
};

} // namespace GeometryLib
