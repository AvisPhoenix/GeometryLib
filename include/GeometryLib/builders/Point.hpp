/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Point.hpp
 * @brief Point construction helpers, reflections, circular inversion, and angular measurements.
 * @ingroup Builders
 */

#include <GeometryLib/1-M/LinearObj.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/2-M/CircleObj.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/builders/BoundaryPointBuilder.hpp>
#include "../Config.hpp"
#include <cmath>
#include <stdexcept>

namespace GeometryLib {

/**
 * @brief Evaluates a point along a linear object at a specified distance from its starting point.
 * @details Computes \f$ P = P_0 + \mathbf{d} \cdot \frac{\mathrm{distance}}{\|\mathbf{d}\|} \f$.
 *          If the object's length is degenerate (< 1e-12), the start point is returned.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] obj The linear reference object (Line, Ray, or Segment).
 * @param[in] distance Distance from the start point along the object's propagation direction.
 * @return Vector<T, N> The computed coordinates of the evaluated point.
 */
template <typename T, std::size_t N>
GeometryLib_API Vector<T, N> pointAtDistance(const LinearObj<T, N>& obj, T distance) {
    Vector<T, N> start = obj.getStart();
    Vector<T, N> direction = obj.getDirection();
    T length = obj.getLength();
    
    if (length < T{1e-12}) {
        return start;
    }
    
    return start + direction * (distance / length);
}

/**
 * @brief Returns the reflection of a point A across an infinite line L.
 * @details Computes \f$ A' = 2 \cdot \mathrm{proj}_L(A) - A \f$.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] L The line axis across which to reflect.
 * @param[in] A The point to reflect.
 * @return Vector<T, N> The reflected point coordinates.
 */
template <typename T, std::size_t N>
GeometryLib_API Vector<T, N> pointReflection(const Line<T, N>& L, const Vector<T, N>& A) {
    Vector<T, N> B = L.getProjection(A);
    return B * T{2} - A;
}

/**
 * @brief Returns the central (point) inversion/reflection of A across center C.
 * @details Computes \f$ A' = 2 \cdot C - A \f$. If \f$ A = C \f$, returns \f$ C \f$.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] A The point to reflect.
 * @param[in] C The center of symmetry.
 * @return Vector<T, N> The reflected point coordinates.
 */
template <typename T, std::size_t N>
GeometryLib_API Vector<T, N> reflect(const Vector<T, N>& A, const Vector<T, N>& C) {
    return C * T{2} - A;
}

namespace detail {
    /**
     * @brief Validates that point A is in the circle's plane and not at its center.
     * @throws PointNotOnThePlaneException if A is not on the circle's plane.
     * @throws std::invalid_argument if A coincides with the circle center.
     */
    template <typename T, std::size_t N>
    void validateCircleReflection(const Vector<T, N>& A, const CircleObj<T, N>& circle, T epsilon) {
        Vector<T, N> v = A - circle.getCenter();
        T vSq = v.square();
        T p1 = v * circle.getE1();
        T p2 = v * circle.getE2();
        if (std::abs(static_cast<double>(vSq - (p1*p1 + p2*p2))) > static_cast<double>(epsilon))
            throw PointNotOnThePlaneException();
        if (vSq < epsilon)
            throw std::invalid_argument("Point coincides with the circle center; circular inversion is undefined.");
    }

    template <typename T, std::size_t N>
    void validateAnglePoints(const Vector<T, N>& A, const Vector<T, N>& B,
                             const Vector<T, N>& C, T epsilon) {
        Vector<T, N> BA = A - B;
        Vector<T, N> BC = C - B;
        if (BA.square() < epsilon) throw std::invalid_argument("Cannot compute angle: vertex coincides with point A.");
        if (BC.square() < epsilon) throw std::invalid_argument("Cannot compute angle: vertex coincides with point C.");
    }

    template <typename T>
    T computeAngle2D(const Vector<T, 2>& BA, const Vector<T, 2>& BC) {
        T dot = BA[0] * BC[0] + BA[1] * BC[1];
        T cross_2d = BA[0] * BC[1] - BA[1] * BC[0];
        T theta = std::atan2(cross_2d, dot);
        return std::fmod(theta + static_cast<T>(2 * M_PI), static_cast<T>(2 * M_PI));
    }

    template <typename T, std::size_t N>
    T computeAngleUnoriented(const Vector<T, N>& BA, const Vector<T, N>& BC) {
        T dot = BA * BC;
        T cross_mag_sq = (BA.square() * BC.square()) - (dot * dot);
        T cross_mag = std::sqrt(std::max(T{0}, cross_mag_sq));
        return std::atan2(cross_mag, dot);
    }

    template <typename T, std::size_t N>
    T computeOrientation(const Vector<T, N>& BA, const Vector<T, N>& BC,
                         const Vector<T, N>& normal) {
        Vector<T, N> U1 = BA / static_cast<T>(BA.norm2());
        T proj = BC * U1;
        Vector<T, N> V2 = BC - (U1 * proj);
        return normal * V2;
    }

    template <typename T, std::size_t N>
    T computeAngleOriented(const Vector<T, N>& BA, const Vector<T, N>& BC,
                           const Vector<T, N>& normal) {
        T theta_abs = computeAngleUnoriented(BA, BC);
        T orientation = computeOrientation(BA, BC, normal);
        T theta = (orientation < T{0}) ? (static_cast<T>(2 * M_PI) - theta_abs) : theta_abs;
        return std::fmod(theta + static_cast<T>(2 * M_PI), static_cast<T>(2 * M_PI));
    }

    template <typename T>
    T toGrad(T radians) {
        return radians * (T{180} / static_cast<T>(M_PI));
    }

    template <typename T>
    T toRad(T degrees) {
        return degrees * (static_cast<T>(M_PI) / T{180});
    }

    template <Real T>
    T computeOrthonormalFrame2D(const Vector<T, 2>& A, const Vector<T, 2>& B,
                                Vector<T, 2>& u1, Vector<T, 2>& u2,
                                T epsilon = T{1e-9}) {
        Vector<T, 2> v = B - A;
        T r = static_cast<T>(v.norm2());
        if (r < epsilon) {
            throw std::invalid_argument("Cannot calculate point from angle: reference point B coincides with center point A.");
        }
        u1 = v / r;
        u2 = Vector<T, 2>{ -u1[1], u1[0] };
        return r;
    }

    template <Real T, std::size_t N>
    void computePlaneBasisOrthonormal(const Plane<T, N>& plane,
                                      Vector<T, N>& e1_hat, Vector<T, N>& e2_hat,
                                      T epsilon = T{1e-9}) {
        e1_hat = plane.getBasisE1();
        T len1 = static_cast<T>(e1_hat.norm2());
        if (len1 < epsilon) throw std::invalid_argument("Plane basis vector e1 is degenerate.");
        e1_hat = e1_hat / len1;

        Vector<T, N> e2 = plane.getBasisE2();
        Vector<T, N> w2 = e2 - e1_hat * (e2 * e1_hat);
        T len2 = static_cast<T>(w2.norm2());
        if (len2 < epsilon) throw std::invalid_argument("Plane basis vectors are collinear.");
        e2_hat = w2 / len2;
    }

    template <Real T, std::size_t N>
    T computeOrthonormalFrameND(const Vector<T, N>& A, const Vector<T, N>& B,
                                const Plane<T, N>& plane,
                                Vector<T, N>& u1, Vector<T, N>& u2,
                                T epsilon = T{1e-9}) {
        if (!plane.isInside(A, epsilon) || !plane.isInside(B, epsilon)) {
            throw PointNotOnThePlaneException();
        }
        Vector<T, N> v = B - A;
        T r = static_cast<T>(v.norm2());
        if (r < epsilon) {
            throw std::invalid_argument("Cannot calculate point from angle: reference point B coincides with center point A.");
        }
        u1 = v / r;

        Vector<T, N> e1_hat, e2_hat;
        computePlaneBasisOrthonormal(plane, e1_hat, e2_hat, epsilon);

        T c1 = u1 * e1_hat;
        T c2 = u1 * e2_hat;
        u2 = (e2_hat * c1) - (e1_hat * c2);
        return r;
    }
} // namespace detail

/**
 * @brief Returns the circular inversion (reflection by a circle) of point A.
 *
 * A' = O + (R² / ‖v‖²) * v, where v = A - O.
 *
 * @tparam T The element type.
 * @tparam N The dimension.
 * @param A       The point to invert.
 * @param circle  The circle to invert across.
 * @param epsilon Threshold for center-coincidence and plane-membership checks.
 * @return Vector<T, N> The inverted point.
 * @throws PointNotOnThePlaneException  if A is not in the circle's plane.
 * @throws std::invalid_argument        if A coincides with the circle center.
 */
template <typename T, std::size_t N>
GeometryLib_API Vector<T, N> reflect(const Vector<T, N>& A, const CircleObj<T, N>& circle,
                                      T epsilon = T{1e-9}) {
    detail::validateCircleReflection(A, circle, epsilon);
    Vector<T, N> v = A - circle.getCenter();
    T r = circle.getRadius();
    return circle.getCenter() + v * (r * r / v.square());
}

/**
 * @brief Calculates the angle at vertex B formed by points A, B, C.
 * 
 * For N = 2, the oriented angle is calculated in [0, 2π) (or [0, 360) degrees) using the coordinate system.
 * For N > 2, the unoriented angle is calculated in [0, π] (or [0, 180] degrees).
 * 
 * @tparam T The scalar type (e.g., double, float).
 * @tparam N The dimension.
 * @param A First point.
 * @param B Vertex point (the angle is measured here).
 * @param C Third point.
 * @param grad Whether to return the angle in degrees (grads).
 * @param epsilon Tolerance for degenerate checks.
 * @return T The angle in radians or degrees.
 * @throws std::invalid_argument if A == B or C == B (within epsilon).
 */
template <typename T, std::size_t N>
GeometryLib_API T angle(const Vector<T, N>& A, const Vector<T, N>& B,
                        const Vector<T, N>& C, bool grad = false, T epsilon = T{1e-9}) {
    detail::validateAnglePoints(A, B, C, epsilon);
    T theta;
    if constexpr (N == 2) {
        theta = detail::computeAngle2D(A - B, C - B);
    } else {
        theta = detail::computeAngleUnoriented(A - B, C - B);
    }
    return grad ? detail::toGrad(theta) : theta;
}

/**
 * @brief Calculates the oriented angle at vertex B formed by points A, B, C relative to normal.
 * 
 * @tparam T The scalar type (e.g., double, float).
 * @tparam N The dimension.
 * @param A First point.
 * @param B Vertex point (the angle is measured here).
 * @param C Third point.
 * @param normal Orientation normal vector.
 * @param grad Whether to return the angle in degrees (grads).
 * @param epsilon Tolerance for degenerate checks.
 * @return T The oriented angle in radians [0, 2π) or degrees [0, 360).
 * @throws std::invalid_argument if A == B or C == B (within epsilon).
 */
template <typename T, std::size_t N>
GeometryLib_API T angle(const Vector<T, N>& A, const Vector<T, N>& B,
                        const Vector<T, N>& C, const Vector<T, N>& normal,
                        bool grad = false, T epsilon = T{1e-9}) {
    detail::validateAnglePoints(A, B, C, epsilon);
    T theta = detail::computeAngleOriented(A - B, C - B, normal);
    return grad ? detail::toGrad(theta) : theta;
}

/**
 * @brief Calculates a point in 2D space given a center point A, a baseline reference point B, and an angle.
 * @details Evaluates \f$ P = A + (r \cos \alpha)\mathbf{u}_1 + (r \sin \alpha)\mathbf{u}_2 \f$ where \f$ r = \|B - A\| \f$,
 *          \f$ \mathbf{u}_1 = (B - A) / r \f$, and \f$ \mathbf{u}_2 = (-u_{1,y}, u_{1,x})^T \f$.
 * @tparam T Arithmetic scalar conforming to @ref Real.
 * @param[in] A Center (pivot) point.
 * @param[in] B Reference point defining the baseline direction and radius.
 * @param[in] angle Rotation angle (radians by default, degrees if @p inDegrees is true).
 * @param[in] inDegrees If @c true, converts @p angle from degrees to radians.
 * @param[in] epsilon Numerical tolerance for degenerate distance.
 * @return Vector<T, 2> The computed rotated point coordinates.
 * @throws std::invalid_argument If \f$ \|B - A\| < \epsilon \f$.
 * @ingroup Builders
 */
template <Real T>
GeometryLib_API Vector<T, 2> pointFromAngle(
    const Vector<T, 2>& A,
    const Vector<T, 2>& B,
    T angle,
    bool inDegrees = false,
    T epsilon = T{1e-9}) {
    Vector<T, 2> u1, u2;
    T r = detail::computeOrthonormalFrame2D(A, B, u1, u2, epsilon);
    T rad = inDegrees ? detail::toRad(angle) : angle;
    return A + u1 * (r * std::cos(rad)) + u2 * (r * std::sin(rad));
}

/**
 * @brief Calculates a point on an affine plane in N-D space given center point A, reference point B, and an angle.
 * @details Evaluates \f$ P = A + (r \cos \alpha)\mathbf{u}_1 + (r \sin \alpha)\mathbf{u}_2 \f$ on the given @p plane.
 * @tparam T Arithmetic scalar conforming to @ref Real.
 * @tparam N Spatial dimension (\f$ N \ge 2 \f$).
 * @param[in] A Center point lying on @p plane.
 * @param[in] B Reference point lying on @p plane.
 * @param[in] plane Supporting affine plane.
 * @param[in] angle Rotation angle (radians or degrees).
 * @param[in] inDegrees If @c true, converts @p angle from degrees to radians.
 * @param[in] epsilon Numerical tolerance for planarity and coincidence checks.
 * @return Vector<T, N> The computed rotated point coordinates on the plane.
 * @throws std::invalid_argument If \f$ \|B - A\| < \epsilon \f$.
 * @throws PointNotOnThePlaneException If @p A or @p B is not on @p plane.
 * @ingroup Builders
 */
template <Real T, std::size_t N>
GeometryLib_API Vector<T, N> pointFromAngle(
    const Vector<T, N>& A,
    const Vector<T, N>& B,
    const Plane<T, N>& plane,
    T angle,
    bool inDegrees = false,
    T epsilon = T{1e-9}) {
    Vector<T, N> u1, u2;
    T r = detail::computeOrthonormalFrameND(A, B, plane, u1, u2, epsilon);
    T rad = inDegrees ? detail::toRad(angle) : angle;
    return A + u1 * (r * std::cos(rad)) + u2 * (r * std::sin(rad));
}

} // namespace GeometryLib
