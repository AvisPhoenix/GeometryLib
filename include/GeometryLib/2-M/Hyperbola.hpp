/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Hyperbola.hpp
 * @brief Representation of a hyperbola with two parametric branches in N-dimensional space.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <cmath>
#include <utility>
#include <stdexcept>

namespace GeometryLib {

/**
 * @brief Represents a static 2-manifold hyperbola embedded in N-dimensional space (\f$ \mathbb{R}^N \f$).
 * @details Defined by two focal points \f$ F_1, F_2 \in \mathbb{R}^N \f$, constant focal distance difference
 *          \f$ 2a = |d(P, F_1) - d(P, F_2)| \f$ with \f$ 0 < 2a < \|F_2 - F_1\|_2 \f$, and orthonormal
 *          planar basis vectors \f$ \{\mathbf{e}_1, \mathbf{e}_2\} \f$.
 *          Points on the two branches are parameterized by hyperbolic parameter \f$ t \in \mathbb{R} \f$:
 *          \f[
 *              H_{\pm}(t) = \mathbf{c} \pm a \cosh(t) \mathbf{e}_1 + b \sinh(t) \mathbf{e}_2
 *          \f]
 *          where \f$ \mathbf{c} = \frac{1}{2}(F_1 + F_2) \f$ is the center, \f$ a \f$ is the semi-major (real) axis,
 *          \f$ c = \frac{1}{2}\|F_2 - F_1\|_2 \f$ is linear eccentricity, and \f$ b = \sqrt{c^2 - a^2} \f$ is the semi-minor (imaginary) axis.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API Hyperbola {
public:
    /**
     * @brief Identifies the specific branch of the hyperbola.
     */
    enum class Branch {
        Branch1, ///< Branch closer to focus \f$ F_1 \f$ (negative sign on major axis: \f$ -a \cosh(t) \f$)
        Branch2  ///< Branch closer to focus \f$ F_2 \f$ (positive sign on major axis: \f$ +a \cosh(t) \f$)
    };

    /**
     * @brief Constructs a hyperbola from foci, focal distance difference, and orthonormal planar basis vectors.
     * @param[in] f1 First focal point \f$ F_1 \in \mathbb{R}^N \f$.
     * @param[in] f2 Second focal point \f$ F_2 \in \mathbb{R}^N \f$.
     * @param[in] diffDistance Constant difference \f$ 2a \f$ (must satisfy \f$ 0 < \text{diffDistance} < \|F_2 - F_1\| \f$).
     * @param[in] e1 Orthonormal major-axis direction unit vector \f$ \mathbf{e}_1 \f$.
     * @param[in] e2 Orthonormal minor-axis direction unit vector \f$ \mathbf{e}_2 \f$.
     * @throws std::invalid_argument If foci are coincident or @p diffDistance is not strictly between 0 and focal distance.
     */
    Hyperbola(const Vector<T, N>& f1, const Vector<T, N>& f2, T diffDistance, const Vector<T, N>& e1, const Vector<T, N>& e2)
        : f1(f1), f2(f2), e1(e1), e2(e2) {
        initAxes(diffDistance);
    }

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~Hyperbola() = default;

    /**
     * @brief Computes the center point of the hyperbola midpoint between foci.
     * @return Center coordinate vector \f$ \mathbf{c} = \frac{1}{2}(F_1 + F_2) \f$.
     */
    Vector<T, N> getCenter() const { return (f1 + f2) * T{0.5}; }

    /**
     * @brief Retrieves both focal points \f$ (F_1, F_2) \f$.
     * @return Pair of coordinate vectors representing the foci.
     */
    std::pair<Vector<T, N>, Vector<T, N>> getFoci() const { return {f1, f2}; }

    /**
     * @brief Retrieves the constant distance difference \f$ 2a \f$.
     * @return Focal distance difference \f$ 2a \f$.
     */
    T getConstantDiff() const { return T{2} * a; }

    /**
     * @brief Retrieves the semi-major (real) axis length \f$ a \f$.
     * @return Semi-major axis scalar value.
     */
    T getSemiMajorAxis() const { return a; }

    /**
     * @brief Retrieves the semi-minor (imaginary) axis length \f$ b = \sqrt{c^2 - a^2} \f$.
     * @return Semi-minor axis scalar value.
     */
    T getSemiMinorAxis() const { return b; }

    /**
     * @brief Computes the numerical eccentricity \f$ e = c / a > 1 \f$.
     * @return Dimensionless eccentricity scalar value.
     */
    T getEccentricity() const { return c / a; }

    /**
     * @brief Retrieves the primary major-axis basis vector.
     * @return Const reference to basis vector \f$ \mathbf{e}_1 \f$.
     */
    Vector<T, N> const& getE1() const { return e1; }

    /**
     * @brief Retrieves the secondary conjugate-axis basis vector.
     * @return Const reference to basis vector \f$ \mathbf{e}_2 \f$.
     */
    Vector<T, N> const& getE2() const { return e2; }

    /**
     * @brief Evaluates a point on the specified branch of the hyperbola at parameter @p t.
     * @param[in] t Hyperbolic parameter \f$ t \in \mathbb{R} \f$.
     * @param[in] branch Which branch to evaluate (@ref Branch::Branch1 or @ref Branch::Branch2).
     * @return Coordinate vector on the hyperbola.
     */
    Vector<T, N> getPoint(T t, Branch branch) const {
        T sign = (branch == Branch::Branch1) ? T{-1} : T{1};
        return getCenter() + e1 * (sign * a * std::cosh(t)) + e2 * (b * std::sinh(t));
    }

    /**
     * @brief Tests whether a query point lies on either branch of the hyperbola within tolerance.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance threshold.
     * @return @c true if \f$ ||P - F_1\| - \|P - F_2|| \approx 2a \f$, @c false otherwise.
     * @throws PointNotOnThePlaneException If @p P does not lie in the hyperbola plane.
     */
    bool isOnHyperbola(const Vector<T, N>& P, T epsilon = T{1e-8}) const {
        validateOnPlane(P, epsilon);
        T d1 = (P - f1).norm2();
        T d2 = (P - f2).norm2();
        T diff = std::abs(d1 - d2);
        return std::abs(diff - T{2} * a) < epsilon;
    }

    /**
     * @brief Tests whether a query point lies inside the region between the focal branches.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance threshold.
     * @return @c true if point lies inside the hyperbola's interior focal region, @c false otherwise.
     * @throws PointNotOnThePlaneException If @p P does not lie in the hyperbola plane.
     */
    bool isInside(const Vector<T, N>& P, T epsilon = T{1e-8}) const {
        validateOnPlane(P, epsilon);
        T d1 = (P - f1).norm2();
        T d2 = (P - f2).norm2();
        T diff = std::abs(d1 - d2);
        return diff > T{2} * a + epsilon;
    }

protected:
    /** @brief First focal point \f$ F_1 \f$. */
    Vector<T, N> f1;
    /** @brief Second focal point \f$ F_2 \f$. */
    Vector<T, N> f2;
    /** @brief Semi-major (transverse) axis length \f$ a \f$. */
    T a;
    /** @brief Semi-minor (conjugate) axis length \f$ b \f$. */
    T b;
    /** @brief Linear focal eccentricity \f$ c = \frac{1}{2}\|F_2 - F_1\| \f$. */
    T c;
    /** @brief Transverse-axis basis vector \f$ \mathbf{e}_1 \f$. */
    Vector<T, N> e1;
    /** @brief Conjugate-axis basis vector \f$ \mathbf{e}_2 \f$. */
    Vector<T, N> e2;

    /**
     * @brief Initializes axis dimensions \f$ a, b, c \f$ from focal distance and focal difference.
     * @param[in] diffDistance Focal distance difference \f$ 2a \f$.
     * @throws std::invalid_argument If foci are coincident or @p diffDistance is invalid.
     */
    void initAxes(T diffDistance) {
        T focalDist = (f2 - f1).norm2();
        if (focalDist < T{1e-12}) {
            throw std::invalid_argument("Foci must be distinct for a hyperbola.");
        }
        if (diffDistance <= T{0} || diffDistance >= focalDist) {
            throw std::invalid_argument("diffDistance must be strictly between 0 and focal distance.");
        }
        a = diffDistance * T{0.5};
        c = focalDist * T{0.5};
        b = std::sqrt(c * c - a * a);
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
