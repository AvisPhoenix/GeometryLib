/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file ConicUtils.hpp
 * @brief Coordinate transformation and algebraic representation utilities for conic sections.
 * @ingroup Solvers
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/2-M/Ellipse.hpp>
#include <GeometryLib/2-M/Hyperbola.hpp>
#include <GeometryLib/2-M/Parabola.hpp>
#include <GeometryLib/2-M/CircleObj.hpp>
#include <GeometryLib/2-M/Conic.hpp>
#include <array>
#include <utility>

namespace GeometryLib {

    /**
     * @brief Projects a point in \f$ \mathbb{R}^N \f$ onto the 2D coordinate frame of a supporting plane.
     * @details Computes relative offset \f$ \mathbf{d} = \mathrm{point} - \mathrm{origin} \f$ and projects:
     *          \f[
     *              u = \mathbf{d} \cdot \mathbf{e}_1, \quad v = \mathbf{d} \cdot \mathbf{e}_2
     *          \f]
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] point Query point in ambient space \f$ \mathbb{R}^N \f$.
     * @param[in] origin Supporting plane origin anchor point.
     * @param[in] e1 First orthonormal planar basis vector.
     * @param[in] e2 Second orthonormal planar basis vector.
     * @return Vector<T, 2> Local 2D coordinates \f$ (u, v) \f$.
     */
    template <Real T, std::size_t N>
    inline Vector<T, 2> toLocal2D(const Vector<T, N>& point, const Vector<T, N>& origin, const Vector<T, N>& e1, const Vector<T, N>& e2) {
        Vector<T, N> diff = point - origin;
        return Vector<T, 2>{diff * e1, diff * e2};
    }

    /**
     * @brief Lifts 2D local planar coordinates \f$ (u, v) \f$ into ambient space \f$ \mathbb{R}^N \f$.
     * @details Computes ambient point:
     *          \f[
     *              P = \mathrm{origin} + u \cdot \mathbf{e}_1 + v \cdot \mathbf{e}_2
     *          \f]
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] uv Local coordinates \f$ (u, v) \f$ in the plane frame.
     * @param[in] origin Supporting plane origin anchor point.
     * @param[in] e1 First orthonormal planar basis vector.
     * @param[in] e2 Second orthonormal planar basis vector.
     * @return Vector<T, N> Reconstructed point in \f$ \mathbb{R}^N \f$.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> toWorld(const Vector<T, 2>& uv, const Vector<T, N>& origin, const Vector<T, N>& e1, const Vector<T, N>& e2) {
        return origin + e1 * uv[0] + e2 * uv[1];
    }

    /**
     * @brief Retrieves the geometric center/anchor point of an ellipse.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] e Ellipse primitive.
     * @return Vector<T, N> Center of the ellipse.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> getConicOrigin(const Ellipse<T, N>& e) { return e.getCenter(); }

    /**
     * @brief Retrieves the geometric center/anchor point of a hyperbola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] h Hyperbola primitive.
     * @return Vector<T, N> Center of the hyperbola.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> getConicOrigin(const Hyperbola<T, N>& h) { return h.getCenter(); }

    /**
     * @brief Retrieves the principal vertex anchor point of a parabola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] p Parabola primitive.
     * @return Vector<T, N> Vertex of the parabola.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> getConicOrigin(const Parabola<T, N>& p) { return p.getVertex(); }

    /**
     * @brief Retrieves the center anchor point of a circle.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c Circle object.
     * @return Vector<T, N> Center of the circle.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> getConicOrigin(const CircleObj<T, N>& c) { return c.getCenter(); }

    /**
     * @brief Retrieves the center/anchor point of a general conic.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c General conic primitive.
     * @return Vector<T, N> Center of the conic.
     */
    template <Real T, std::size_t N>
    inline Vector<T, N> getConicOrigin(const Conic<T, N>& c) { return c.getCenter(); }

    /**
     * @brief Extracts the 2D supporting affine plane containing an ellipse.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] e Ellipse primitive.
     * @return Plane<T, N> Plane defined by center and principal axes \f$ (\mathbf{e}_1, \mathbf{e}_2) \f$.
     */
    template <Real T, std::size_t N>
    inline Plane<T, N> extractPlane(const Ellipse<T, N>& e) {
        return Plane<T, N>(e.getCenter(), e.getE1(), e.getE2());
    }

    /**
     * @brief Extracts the 2D supporting affine plane containing a hyperbola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] h Hyperbola primitive.
     * @return Plane<T, N> Plane defined by center and principal axes \f$ (\mathbf{e}_1, \mathbf{e}_2) \f$.
     */
    template <Real T, std::size_t N>
    inline Plane<T, N> extractPlane(const Hyperbola<T, N>& h) {
        return Plane<T, N>(h.getCenter(), h.getE1(), h.getE2());
    }

    /**
     * @brief Extracts the 2D supporting affine plane containing a parabola.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] p Parabola primitive.
     * @return Plane<T, N> Plane defined by vertex and orientation axes \f$ (\mathbf{e}_1, \mathbf{e}_2) \f$.
     */
    template <Real T, std::size_t N>
    inline Plane<T, N> extractPlane(const Parabola<T, N>& p) {
        return Plane<T, N>(p.getVertex(), p.getE1(), p.getE2());
    }

    /**
     * @brief Extracts the 2D supporting affine plane containing a circle.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c Circle object.
     * @return Plane<T, N> Plane defined by center and basis vectors \f$ (\mathbf{e}_1, \mathbf{e}_2) \f$.
     */
    template <Real T, std::size_t N>
    inline Plane<T, N> extractPlane(const CircleObj<T, N>& c) {
        return Plane<T, N>(c.getCenter(), c.getE1(), c.getE2());
    }

    /**
     * @brief Extracts the 2D supporting affine plane containing a general conic.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c General conic primitive.
     * @return Plane<T, N> Plane defined by center and planar basis vectors \f$ (\mathbf{e}_1, \mathbf{e}_2) \f$.
     */
    template <Real T, std::size_t N>
    inline Plane<T, N> extractPlane(const Conic<T, N>& c) {
        return Plane<T, N>(c.getCenter(), c.getE1(), c.getE2());
    }

    /**
     * @brief Extracts the canonical algebraic coefficients \f$ [A, B, C, D, E, F] \f$ for an ellipse in its local frame.
     * @details Equation in local coordinates:
     *          \f[
     *              \frac{u^2}{a^2} + \frac{v^2}{b^2} - 1 = 0 \implies A = \frac{1}{a^2}, \; B = 0, \; C = \frac{1}{b^2}, \; D = 0, \; E = 0, \; F = -1
     *          \f]
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] e Ellipse primitive.
     * @return std::array<T, 6> Coefficients \f$ [A, B, C, D, E, F] \f$.
     */
    template <Real T, std::size_t N>
    inline std::array<T, 6> toConicCoeffs(const Ellipse<T, N>& e) {
        T a = e.getSemiMajorAxis();
        T b = e.getSemiMinorAxis();
        return {T{1} / (a * a), T{0}, T{1} / (b * b), T{0}, T{0}, T{-1}};
    }

    /**
     * @brief Extracts canonical algebraic coefficients \f$ [A, B, C, D, E, F] \f$ for a hyperbola in its local frame.
     * @details Equation in local coordinates:
     *          \f[
     *              \frac{u^2}{a^2} - \frac{v^2}{b^2} - 1 = 0 \implies A = \frac{1}{a^2}, \; B = 0, \; C = -\frac{1}{b^2}, \; D = 0, \; E = 0, \; F = -1
     *          \f]
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] h Hyperbola primitive.
     * @return std::array<T, 6> Coefficients \f$ [A, B, C, D, E, F] \f$.
     */
    template <Real T, std::size_t N>
    inline std::array<T, 6> toConicCoeffs(const Hyperbola<T, N>& h) {
        T a = h.getSemiMajorAxis();
        T b = h.getSemiMinorAxis();
        return {T{1} / (a * a), T{0}, T{-1} / (b * b), T{0}, T{0}, T{-1}};
    }

    /**
     * @brief Extracts canonical algebraic coefficients \f$ [A, B, C, D, E, F] \f$ for a parabola in its local frame.
     * @details Canonical standard equation \f$ v^2 = 2 p u \iff v^2 - 2 p u = 0 \f$:
     *          \f[
     *              A = 0, \; B = 0, \; C = 1, \; D = -2p, \; E = 0, \; F = 0
     *          \f]
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] p Parabola primitive.
     * @return std::array<T, 6> Coefficients \f$ [A, B, C, D, E, F] \f$.
     */
    template <Real T, std::size_t N>
    inline std::array<T, 6> toConicCoeffs(const Parabola<T, N>& p) {
        T p_param = p.getFocalParameter();
        return {T{0}, T{0}, T{1}, T{-2} * p_param, T{0}, T{0}};
    }

    /**
     * @brief Extracts canonical algebraic coefficients \f$ [A, B, C, D, E, F] \f$ for a circle in its local frame.
     * @details Equation in local coordinates:
     *          \f[
     *              u^2 + v^2 - r^2 = 0 \implies A = 1, \; B = 0, \; C = 1, \; D = 0, \; E = 0, \; F = -r^2
     *          \f]
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c Circle object.
     * @return std::array<T, 6> Coefficients \f$ [A, B, C, D, E, F] \f$.
     */
    template <Real T, std::size_t N>
    inline std::array<T, 6> toConicCoeffs(const CircleObj<T, N>& c) {
        T r = c.getRadius();
        return {T{1}, T{0}, T{1}, T{0}, T{0}, -r * r};
    }

    /**
     * @brief Extracts algebraic coefficients \f$ [A, B, C, D, E, F] \f$ for a general conic.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c General conic primitive.
     * @return std::array<T, 6> Coefficients \f$ [A, B, C, D, E, F] \f$.
     */
    template <Real T, std::size_t N>
    inline std::array<T, 6> toConicCoeffs(const Conic<T, N>& c) {
        return c.getCoefficients();
    }

    /**
     * @brief Transforms general implicit conic polynomial coefficients from a source planar frame to a destination frame.
     * @details Let a point in the destination frame be \f$ \mathbf{x}_{\mathrm{dst}} = (x, y)^T \f$. Its coordinates
     *          in the source frame are given by the 2D rigid transform:
     *          \f[
     *              \begin{pmatrix} u \\ v \end{pmatrix} =
     *              \begin{pmatrix} m_{00} & m_{01} \\ m_{10} & m_{11} \end{pmatrix}
     *              \begin{pmatrix} x \\ y \end{pmatrix} +
     *              \begin{pmatrix} t_x \\ t_y \end{pmatrix}
     *          \f]
     *          where \f$ m_{ij} = \mathbf{e}_{j+1,\mathrm{dst}} \cdot \mathbf{e}_{i+1,\mathrm{src}} \f$ and
     *          \f$ \mathbf{t} = (\mathbf{c}_{\mathrm{dst}} - \mathbf{c}_{\mathrm{src}}) \cdot \mathbf{e}_{\mathrm{src}} \f$.
     *          Substituting \f$ u(x, y) \f$ and \f$ v(x, y) \f$ into \f$ A u^2 + B u v + C v^2 + D u + E v + F = 0 \f$
     *          yields the transformed coefficients \f$ [A', B', C', D', E', F'] \f$ in the destination frame.
     * @tparam T Coordinate scalar type conforming to @ref Real.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] src Original conic coefficients \f$ [A, B, C, D, E, F] \f$ in the source frame.
     * @param[in] cSrc Origin of the source plane.
     * @param[in] e1Src First basis vector of the source plane.
     * @param[in] e2Src Second basis vector of the source plane.
     * @param[in] cDst Origin of the destination plane.
     * @param[in] e1Dst First basis vector of the destination plane.
     * @param[in] e2Dst Second basis vector of the destination plane.
     * @return std::array<T, 6> Transformed conic coefficients \f$ [A', B', C', D', E', F'] \f$ in the destination frame.
     */
    template <Real T, std::size_t N>
    inline std::array<T, 6> transformConicToFrame(const std::array<T, 6>& src,
                                                  const Vector<T, N>& cSrc, const Vector<T, N>& e1Src, const Vector<T, N>& e2Src,
                                                  const Vector<T, N>& cDst, const Vector<T, N>& e1Dst, const Vector<T, N>& e2Dst) {
        Vector<T, N> cDiff = cDst - cSrc;
        T m00 = e1Dst * e1Src;
        T m01 = e2Dst * e1Src;
        T m10 = e1Dst * e2Src;
        T m11 = e2Dst * e2Src;
        T tx = cDiff * e1Src;
        T ty = cDiff * e2Src;

        T A = src[0], B = src[1], C = src[2], D = src[3], E = src[4], F = src[5];

        T A_new = A*m00*m00 + B*m00*m10 + C*m10*m10;
        T B_new = T{2}*A*m00*m01 + B*(m00*m11 + m01*m10) + T{2}*C*m10*m11;
        T C_new = A*m01*m01 + B*m01*m11 + C*m11*m11;
        T D_new = T{2}*A*m00*tx + B*(m00*ty + m10*tx) + T{2}*C*m10*ty + D*m00 + E*m10;
        T E_new = T{2}*A*m01*tx + B*(m01*ty + m11*tx) + T{2}*C*m11*ty + D*m01 + E*m11;
        T F_new = A*tx*tx + B*tx*ty + C*ty*ty + D*tx + E*ty + F;

        return {A_new, B_new, C_new, D_new, E_new, F_new};
    }

} // namespace GeometryLib
