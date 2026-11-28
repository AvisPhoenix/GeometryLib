/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Ellipse.hpp
 * @brief Representation of an ellipse in N-dimensional space.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <cmath>
#include <numbers>
#include <utility>
#include <stdexcept>

namespace GeometryLib {

/**
 * @brief Represents a static 2-manifold ellipse embedded in N-dimensional space (\f$ \mathbb{R}^N \f$).
 * @details Defined by two focal points \f$ F_1, F_2 \in \mathbb{R}^N \f$, constant distance sum
 *          \f$ 2a = d(P, F_1) + d(P, F_2) \f$ (with \f$ 2a > \|F_2 - F_1\|_2 \f$), and orthonormal
 *          planar basis vectors \f$ \{\mathbf{e}_1, \mathbf{e}_2\} \f$.
 *          Points on the boundary are parameterized by angle \f$ \theta \in [0, 2\pi) \f$:
 *          \f[
 *              E(\theta) = \mathbf{c} + a \cos(\theta) \mathbf{e}_1 + b \sin(\theta) \mathbf{e}_2
 *          \f]
 *          where \f$ \mathbf{c} = \frac{1}{2}(F_1 + F_2) \f$ is the center, \f$ a \f$ is the semi-major axis,
 *          \f$ c = \frac{1}{2}\|F_2 - F_1\|_2 \f$ is linear eccentricity, and \f$ b = \sqrt{a^2 - c^2} \f$ is the semi-minor axis.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API Ellipse {
public:
    /**
     * @brief Constructs an ellipse from foci, focal distance sum, and orthonormal planar basis vectors.
     * @param[in] f1 First focal point \f$ F_1 \in \mathbb{R}^N \f$.
     * @param[in] f2 Second focal point \f$ F_2 \in \mathbb{R}^N \f$.
     * @param[in] sumDistance Constant distance sum \f$ 2a \f$ (must be strictly greater than \f$ \|F_2 - F_1\| \f$).
     * @param[in] e1 Orthonormal major-axis direction unit vector \f$ \mathbf{e}_1 \f$.
     * @param[in] e2 Orthonormal minor-axis direction unit vector \f$ \mathbf{e}_2 \f$.
     * @throws std::invalid_argument If @p sumDistance is less than or equal to the distance between foci.
     */
    Ellipse(const Vector<T, N>& f1, const Vector<T, N>& f2, T sumDistance, const Vector<T, N>& e1, const Vector<T, N>& e2)
        : f1(f1), f2(f2), e1(e1), e2(e2) {
        initAxes(sumDistance);
    }

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~Ellipse() = default;

    /**
     * @brief Computes the center point of the ellipse midpoint between foci.
     * @return Center coordinate vector \f$ \mathbf{c} = \frac{1}{2}(F_1 + F_2) \f$.
     */
    Vector<T, N> getCenter() const { return (f1 + f2) * T{0.5}; }

    /**
     * @brief Retrieves both focal points \f$ (F_1, F_2) \f$.
     * @return Pair of coordinate vectors representing the foci.
     */
    std::pair<Vector<T, N>, Vector<T, N>> getFoci() const { return {f1, f2}; }

    /**
     * @brief Retrieves the constant distance sum \f$ 2a \f$.
     * @return Major axis length \f$ 2a \f$.
     */
    T getConstantSum() const { return T{2} * a; }

    /**
     * @brief Retrieves the semi-major axis length \f$ a \f$.
     * @return Semi-major axis scalar value.
     */
    T getSemiMajorAxis() const { return a; }

    /**
     * @brief Retrieves the semi-minor axis length \f$ b = \sqrt{a^2 - c^2} \f$.
     * @return Semi-minor axis scalar value.
     */
    T getSemiMinorAxis() const { return b; }

    /**
     * @brief Computes the numerical eccentricity \f$ e = c / a \in [0, 1) \f$.
     * @return Dimensionless eccentricity scalar value.
     */
    T getEccentricity() const { return c / a; }

    /**
     * @brief Retrieves the primary major-axis basis vector.
     * @return Const reference to basis vector \f$ \mathbf{e}_1 \f$.
     */
    Vector<T, N> const& getE1() const { return e1; }

    /**
     * @brief Retrieves the secondary minor-axis basis vector.
     * @return Const reference to basis vector \f$ \mathbf{e}_2 \f$.
     */
    Vector<T, N> const& getE2() const { return e2; }

    /**
     * @brief Evaluates a point on the ellipse perimeter at parametric angle \f$ \theta \f$.
     * @param[in] theta Parametric eccentric anomaly angle \f$ \theta \f$ in radians.
     * @return Coordinate vector \f$ \mathbf{c} + a \cos(\theta) \mathbf{e}_1 + b \sin(\theta) \mathbf{e}_2 \f$.
     */
    Vector<T, N> getPoint(T theta) const {
        return getCenter() + (e1 * (a * std::cos(theta))) + (e2 * (b * std::sin(theta)));
    }

    /**
     * @brief Tests whether a query point lies on the ellipse boundary perimeter within tolerance.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance threshold.
     * @return @c true if point lies on the ellipse perimeter, @c false otherwise.
     * @throws PointNotOnThePlaneException If @p P does not lie in the ellipse plane.
     */
    bool isOnPerimeter(const Vector<T, N>& P, T epsilon = T{1e-8}) const {
        validateOnPlane(P, epsilon);
        auto [u, v] = getLocalCoords(P);
        T val = ((u * u) / (a * a)) + ((v * v) / (b * b));
        return std::abs(val - T{1}) < epsilon;
    }

    /**
     * @brief Tests whether a query point lies strictly inside the ellipse interior disk.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance threshold.
     * @return @c true if point lies strictly inside the ellipse, @c false otherwise.
     * @throws PointNotOnThePlaneException If @p P does not lie in the ellipse plane.
     */
    bool isInside(const Vector<T, N>& P, T epsilon = T{1e-8}) const {
        validateOnPlane(P, epsilon);
        auto [u, v] = getLocalCoords(P);
        T val = ((u * u) / (a * a)) + ((v * v) / (b * b));
        return val < T{1} - epsilon;
    }

    /**
     * @brief Tests whether a query point is contained within the closed ellipse figure (boundary or interior).
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance threshold.
     * @return @c true if point is contained, @c false otherwise.
     * @throws PointNotOnThePlaneException If @p P does not lie in the ellipse plane.
     */
    bool contains(const Vector<T, N>& P, T epsilon = T{1e-8}) const {
        return isOnPerimeter(P, epsilon) || isInside(P, epsilon);
    }

    /**
     * @brief Computes the enclosed area of the ellipse.
     * @details Evaluates \f$ A = \pi a b \f$.
     * @return Enclosed area scalar value.
     */
    T getArea() const {
        return std::numbers::pi_v<T> * a * b;
    }

    /**
     * @brief Computes the perimeter length of the ellipse using Ramanujan's high-precision second approximation.
     * @details Evaluates:
     *          \f[
     *              C \approx \pi \left[ 3(a+b) - \sqrt{(3a+b)(a+3b)} \right]
     *          \f]
     * @return Approximate perimeter length scalar value.
     */
    T getPerimeter() const {
        T sum_ab = a + b;
        T diff_ab = a - b;
        T h = (diff_ab * diff_ab) / (sum_ab * sum_ab);
        (void)h;
        T term1 = T{3} * sum_ab;
        T term2 = std::sqrt(((T{3} * a) + b) * (a + (T{3} * b)));
        return std::numbers::pi_v<T> * (term1 - term2);
    }

    /**
     * @brief Alias for @ref getPerimeter returning boundary circumference length.
     * @return Perimeter length scalar value.
     */
    T getLength() const { return getPerimeter(); }

protected:
    /** @brief First focal point \f$ F_1 \f$. */
    Vector<T, N> f1;
    /** @brief Second focal point \f$ F_2 \f$. */
    Vector<T, N> f2;
    /** @brief Semi-major axis length \f$ a \f$. */
    T a;
    /** @brief Semi-minor axis length \f$ b \f$. */
    T b;
    /** @brief Linear focal eccentricity \f$ c = \frac{1}{2}\|F_2 - F_1\| \f$. */
    T c;
    /** @brief Major-axis basis vector \f$ \mathbf{e}_1 \f$. */
    Vector<T, N> e1;
    /** @brief Minor-axis basis vector \f$ \mathbf{e}_2 \f$. */
    Vector<T, N> e2;

    /**
     * @brief Initializes axis dimensions \f$ a, b, c \f$ from focal distance and total sum distance.
     * @param[in] sumDistance Focal distance sum \f$ 2a \f$.
     * @throws std::invalid_argument If @p sumDistance is less than or equal to distance between foci.
     */
    void initAxes(T sumDistance) {
        T focalDist = (f2 - f1).norm2();
        if (sumDistance <= focalDist) {
            throw std::invalid_argument("sumDistance must be strictly greater than distance between foci.");
        }
        a = sumDistance * T{0.5};
        c = focalDist * T{0.5};
        b = std::sqrt(a * a - c * c);
    }

    /**
     * @brief Projects point @p P into in-plane local coordinates relative to center \f$ (u, v) = ((P-\mathbf{c})\cdot\mathbf{e}_1, (P-\mathbf{c})\cdot\mathbf{e}_2) \f$.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @return Pair \f$ (u, v) \f$.
     */
    std::pair<T, T> getLocalCoords(const Vector<T, N>& P) const {
        Vector<T, N> rel = P - getCenter();
        return {rel * e1, rel * e2};
    }

    /**
     * @brief Validates that point @p P lies in the affine plane spanned by \f$ \{\mathbf{e}_1, \mathbf{e}_2\} \f$.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Coplanarity tolerance threshold.
     * @throws PointNotOnThePlaneException If @p P is not coplanar.
     */
    void validateOnPlane(const Vector<T, N>& P, T epsilon) const {
        Vector<T, N> rel = P - getCenter();
        T relSq = rel.square();
        if (relSq < epsilon) return;
        T u = rel * e1;
        T v = rel * e2;
        if (std::abs(relSq - (u * u + v * v)) >= epsilon) {
            throw PointNotOnThePlaneException();
        }
    }
};

} // namespace GeometryLib
