/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Parabola.hpp
 * @brief Representation of a parabola in N-dimensional space defined by focus and directrix.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <cmath>
#include <stdexcept>

namespace GeometryLib {

/**
 * @brief Represents a static 2-manifold parabola embedded in N-dimensional space (\f$ \mathbb{R}^N \f$).
 * @details Defined by a focal point \f$ F \in \mathbb{R}^N \f$ and a directrix line \f$ \mathcal{D} \f$.
 *          Points \f$ P \f$ on the parabola satisfy the equidistant locus condition:
 *          \f[
 *              \|P - F\|_2 = \text{dist}(P, \mathcal{D})
 *          \f]
 *          The focal parameter \f$ p = \text{dist}(F, \mathcal{D}) > 0 \f$ represents the distance from focus
 *          to directrix, and the vertex is located at \f$ \mathbf{v} = \frac{1}{2}(F + \text{proj}_{\mathcal{D}}(F)) \f$.
 *          Parametric representation along the directrix coordinate \f$ t \in \mathbb{R} \f$:
 *          \f[
 *              \Pi(t) = \mathbf{v} + \frac{t^2}{2p} \mathbf{e}_1 + t \mathbf{e}_2
 *          \f]
 *          where \f$ \mathbf{e}_1 \f$ is the unit vector along the axis of symmetry pointing towards the focus,
 *          and \f$ \mathbf{e}_2 \f$ is the unit tangent along the directrix line.
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API Parabola {
public:
    /**
     * @brief Constructs a parabola from a focal point and a directrix line.
     * @param[in] focus Focal point \f$ F \in \mathbb{R}^N \f$.
     * @param[in] directrix Coplanar directrix line \f$ \mathcal{D} \f$.
     * @throws std::invalid_argument If the focus lies on the directrix (degenerate parabola).
     */
    Parabola(const Vector<T, N>& focus, const Line<T, N>& directrix)
        : focus(focus), directrix(directrix) {
        initFromFocusDirectrix();
    }

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~Parabola() = default;

    /**
     * @brief Retrieves the focal point of the parabola.
     * @return Focal coordinate vector \f$ F \f$.
     */
    Vector<T, N> getFocus() const { return focus; }

    /**
     * @brief Retrieves the directrix line of the parabola.
     * @return Directrix line \f$ \mathcal{D} \f$.
     */
    Line<T, N> getDirectrix() const { return directrix; }

    /**
     * @brief Computes the vertex point of the parabola.
     * @return Vertex coordinate vector \f$ \mathbf{v} \f$.
     */
    Vector<T, N> getVertex() const { return vertex; }

    /**
     * @brief Retrieves the focal parameter \f$ p \f$ (distance between focus and directrix).
     * @return Focal parameter scalar value \f$ p > 0 \f$.
     */
    T getFocalParameter() const { return p; }

    /**
     * @brief Retrieves the symmetry-axis unit vector \f$ \mathbf{e}_1 \f$.
     * @return Const reference to basis vector \f$ \mathbf{e}_1 \f$.
     */
    Vector<T, N> const& getE1() const { return e1; }

    /**
     * @brief Retrieves the directrix-parallel unit vector \f$ \mathbf{e}_2 \f$.
     * @return Const reference to basis vector \f$ \mathbf{e}_2 \f$.
     */
    Vector<T, N> const& getE2() const { return e2; }

    /**
     * @brief Evaluates a point on the parabola at parameter @p t.
     * @param[in] t Linear displacement parameter \f$ t \in \mathbb{R} \f$ along \f$ \mathbf{e}_2 \f$.
     * @return Coordinate vector \f$ \mathbf{v} + \frac{t^2}{2p} \mathbf{e}_1 + t \mathbf{e}_2 \f$.
     */
    Vector<T, N> getPoint(T t) const {
        return vertex + e1 * (t * t / (T{2} * p)) + e2 * t;
    }

    /**
     * @brief Tests whether a query point lies on the parabola curve within tolerance.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance threshold.
     * @return @c true if \f$ |\|P - F\| - \text{dist}(P, \mathcal{D})| < \epsilon \f$, @c false otherwise.
     */
    bool isOnParabola(const Vector<T, N>& P, T epsilon = T{1e-8}) const {
        if (!isOnPlane(P, epsilon)) return false;
        return std::abs((P - focus).norm2() - distToDirectrix(P)) < epsilon;
    }

    /**
     * @brief Tests whether a query point lies in the focal interior region of the parabola.
     * @param[in] P Query point in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance threshold.
     * @return @c true if point lies inside the parabola's concave interior, @c false otherwise.
     */
    bool isInside(const Vector<T, N>& P, T epsilon = T{1e-8}) const {
        if (!isOnPlane(P, epsilon)) return false;
        return (P - focus).norm2() + epsilon < distToDirectrix(P);
    }

protected:
    /** @brief Focal point \f$ F \f$. */
    Vector<T, N> focus;
    /** @brief Directrix carrier line \f$ \mathcal{D} \f$. */
    Line<T, N> directrix;
    /** @brief Parabola vertex point \f$ \mathbf{v} \f$. */
    Vector<T, N> vertex;
    /** @brief Focal parameter distance \f$ p = \text{dist}(F, \mathcal{D}) \f$. */
    T p;
    /** @brief Symmetry-axis unit vector pointing towards focus \f$ \mathbf{e}_1 \f$. */
    Vector<T, N> e1;
    /** @brief Directrix direction unit vector \f$ \mathbf{e}_2 \f$. */
    Vector<T, N> e2;

    /**
     * @brief Initializes vertex, focal parameter, and orthonormal planar frame from focus and directrix.
     * @throws std::invalid_argument If the focus lies on the directrix line.
     */
    void initFromFocusDirectrix() {
        Vector<T, N> Vp = directrix.getProjection(focus);
        Vector<T, N> diff = focus - Vp;
        p = diff.norm2();
        if (p < T{1e-12}) {
            throw std::invalid_argument("Focus lies on the directrix; parabola is degenerate.");
        }
        vertex = (focus + Vp) * T{0.5};
        e1 = diff * (T{1} / p);
        Vector<T, N> dir = directrix.getDirection();
        e2 = dir * (T{1} / dir.norm2());
    }

private:
    T distToDirectrix(const Vector<T, N>& P) const {
        return (P - directrix.getProjection(P)).norm2();
    }

    bool isOnPlane(const Vector<T, N>& P, T epsilon) const {
        Vector<T, N> rel = P - vertex;
        T relSq = rel.square();
        if (relSq < epsilon) return true;
        T u = rel * e1;
        T v = rel * e2;
        return std::abs(relSq - (u * u + v * v)) < epsilon;
    }
};

} // namespace GeometryLib
