/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Triangle.hpp
 * @brief Representation of a triangle (3-gon) primitive embedded in N-dimensional space.
 * @ingroup PlanarObjects
 */

#include <GeometryLib/Config.hpp>
#include <GeometryLib/2-M/PolygonObj.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace GeometryLib {

/**
 * @brief Represents a static triangle (3-gon) defined by three vertices in N-dimensional space.
 * @details A fundamental 2-simplex embedded in \f$ \mathbb{R}^N \f$ (\f$ N \ge 2 \f$), defined by vertices
 *          \f$ \mathbf{v}_0, \mathbf{v}_1, \mathbf{v}_2 \f$.
 *
 *          ### Area Calculation
 *          Evaluates surface area via the Gram determinant of edge vectors
 *          \f$ \mathbf{u} = \mathbf{v}_1 - \mathbf{v}_0 \f$ and \f$ \mathbf{w} = \mathbf{v}_2 - \mathbf{v}_0 \f$,
 *          which remains valid across arbitrary ambient dimensions \f$ N \f$:
 *          \f[
 *              \text{Area} = \frac{1}{2} \sqrt{(\mathbf{u} \cdot \mathbf{u})(\mathbf{w} \cdot \mathbf{w}) - (\mathbf{u} \cdot \mathbf{w})^2}
 *          \f]
 *          This requires only one square root, offering optimal performance and numerical stability.
 *
 *          ### Barycentric Coordinates
 *          Given edge vectors \f$ \mathbf{e}_1 = \mathbf{v}_1 - \mathbf{v}_0 \f$ and
 *          \f$ \mathbf{e}_2 = \mathbf{v}_2 - \mathbf{v}_0 \f$, any point on the affine plane of the triangle
 *          can be expressed as:
 *          \f[
 *              \mathbf{p} = \mathbf{v}_0 + \lambda_1 \mathbf{e}_1 + \lambda_2 \mathbf{e}_2 = \lambda_0 \mathbf{v}_0 + \lambda_1 \mathbf{v}_1 + \lambda_2 \mathbf{v}_2
 *          \f]
 *          with \f$ \lambda_0 = 1 - \lambda_1 - \lambda_2 \f$. The coordinates \f$ (\lambda_1, \lambda_2) \f$ are computed
 *          by solving the symmetric \f$ 2 \times 2 \f$ Gram normal system via Cramer's rule:
 *          \f[
 *              \begin{pmatrix} \mathbf{e}_1 \cdot \mathbf{e}_1 & \mathbf{e}_1 \cdot \mathbf{e}_2 \\ \mathbf{e}_2 \cdot \mathbf{e}_1 & \mathbf{e}_2 \cdot \mathbf{e}_2 \end{pmatrix}
 *              \begin{pmatrix} \lambda_1 \\ \lambda_2 \end{pmatrix}
 *              =
 *              \begin{pmatrix} \mathbf{e}_1 \cdot (\mathbf{p} - \mathbf{v}_0) \\ \mathbf{e}_2 \cdot (\mathbf{p} - \mathbf{v}_0) \end{pmatrix}
 *          \f]
 *
 * @tparam T Floating-point scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup PlanarObjects
 */
template <Real T, std::size_t N>
class GeometryLib_API Triangle : virtual public PolygonObj<T, N> {
public:
    /**
     * @brief Constructs a triangle from three vertex coordinate vectors.
     * @param[in] v1 First vertex coordinate vector \f$ \mathbf{v}_0 \f$.
     * @param[in] v2 Second vertex coordinate vector \f$ \mathbf{v}_1 \f$.
     * @param[in] v3 Third vertex coordinate vector \f$ \mathbf{v}_2 \f$.
     */
    Triangle(const Vector<T, N>& v1, const Vector<T, N>& v2, const Vector<T, N>& v3) 
        : PolygonObj<T, N>({v1, v2, v3}) {}

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~Triangle() = default;

    /**
     * @brief Calculates the surface area of the triangle using the Gram determinant.
     * @return Positive scalar area in units squared. Returns 0 if fewer than 3 vertices exist or degenerate.
     */
    T getArea() const override {
        const auto& v = this->vertices;
        if (v.size() < 3) return T{0};
        
        const auto u = v[1] - v[0];
        const auto w = v[2] - v[0];
        T uu = static_cast<T>(u * u);
        T ww = static_cast<T>(w * w);
        T uw = static_cast<T>(u * w);
        T det = uu * ww - uw * uw;
        return (det <= T{0}) ? T{0} : T{0.5} * std::sqrt(det);
    }

    /**
     * @brief Computes the centroid (arithmetic mean of the 3 vertices).
     * @details Evaluates \f$ \frac{\mathbf{v}_0 + \mathbf{v}_1 + \mathbf{v}_2}{3} \f$.
     * @return Centroid coordinate vector in \f$ \mathbb{R}^N \f$.
     */
    Vector<T, N> getCentroid() const override {
        const auto& v = this->vertices;
        if (v.size() < 3) return Vector<T, N>();
        return (v[0] + v[1] + v[2]) * (T{1} / T{3});
    }

    /**
     * @brief Computes the barycentric coordinates \f$ (\lambda_0, \lambda_1, \lambda_2) \f$ of a query point.
     * @details Solves the Gram normal system via Cramer's rule and validates that the reconstructed
     *          point matches the query point within tolerance `epsilon`.
     * @param[in] point Query point coordinate vector \f$ \mathbf{p} \in \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance for degeneracy and affine plane coplanarity checks.
     * @return 3D coordinate vector containing \f$ (\lambda_0, \lambda_1, \lambda_2) \f$ such that \f$ \sum \lambda_i = 1 \f$.
     * @throws DegenerateTriangleException If the triangle is collinear or degenerate (|D| < epsilon).
     * @throws PointNotOnThePlaneException If the query point does not lie in the triangle's affine plane.
     */
    Vector<T, 3> getBarycentricCoordinates(const Vector<T, N>& point, T epsilon = T{1e-9}) const {
        const auto& v = this->vertices;
        const auto e1 = v[1] - v[0];
        const auto e2 = v[2] - v[0];
        const auto pv = point - v[0];
        auto [lam1, lam2] = solveForLambdas(e1, e2, pv, epsilon);
        validateOnPlane(point, v[0], v[1], v[2], lam1, lam2, epsilon);
        return Vector<T, 3>{T{1} - lam1 - lam2, lam1, lam2};
    }

    /**
     * @brief Determines whether a query point is strictly inside the triangle interior.
     * @details Requires all three barycentric coordinates to be strictly positive:
     *          \f$ \lambda_i > \epsilon \quad \forall i \in \{0, 1, 2\} \f$.
     * @param[in] P Query point coordinate vector in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance for barycentric thresholding and plane membership.
     * @return `true` if \f$ P \f$ is strictly contained in the interior.
     */
    bool isInsideFigure(const Vector<T, N>& P, T epsilon = T{1e-9}) const override {
        try {
            auto bary = getBarycentricCoordinates(P, epsilon);
            return bary[0] > epsilon && bary[1] > epsilon && bary[2] > epsilon;
        } catch (const PointNotOnThePlaneException&) {
            return false;
        } catch (const DegenerateTriangleException&) {
            return false;
        } catch (const std::runtime_error&) {
            return false;
        }
    }

    /**
     * @brief Determines whether a query point is contained within the triangle (interior or boundary).
     * @details Checks that barycentric coordinates are non-negative (\f$ \lambda_i \ge -\epsilon \f$)
     *          or falls back to boundary edge distance check.
     * @param[in] P Query point coordinate vector in \f$ \mathbb{R}^N \f$.
     * @param[in] epsilon Numerical tolerance for barycentric coordinates and boundary proximity.
     * @return `true` if \f$ P \f$ is inside or on the triangle edges.
     */
    bool containsFigure(const Vector<T, N>& P, T epsilon = T{1e-9}) const override {
        try {
            auto bary = getBarycentricCoordinates(P, epsilon);
            bool nonNegative = (bary[0] >= -epsilon) && (bary[1] >= -epsilon) && (bary[2] >= -epsilon);
            T sum = bary[0] + bary[1] + bary[2];
            if (nonNegative && std::abs(sum - T{1}) <= epsilon) {
                return true;
            }
        } catch (const PointNotOnThePlaneException&) {
            return false;
        } catch (const DegenerateTriangleException&) {
            return false;
        } catch (const std::runtime_error&) {
            return false;
        }
        return this->isOnPerimeter(P, epsilon);
    }

private:
    /**
     * @brief Computes Gram matrix components: {e1·e1, e1·e2, e2·e2, e1·pv, e2·pv}.
     * @param[in] e1 First edge vector.
     * @param[in] e2 Second edge vector.
     * @param[in] pv Vector from v0 to query point.
     * @return 5-element array of scalar dot products.
     */
    static std::array<T, 5> computeGramComponents(
        const Vector<T, N>& e1, const Vector<T, N>& e2, const Vector<T, N>& pv)
    {
        return { static_cast<T>(e1 * e1),
                 static_cast<T>(e1 * e2),
                 static_cast<T>(e2 * e2),
                 static_cast<T>(e1 * pv),
                 static_cast<T>(e2 * pv) };
    }

    /**
     * @brief Solves the 2x2 Gram normal system via Cramer's rule.
     * @param[in] a Component \f$ \mathbf{e}_1 \cdot \mathbf{e}_1 \f$.
     * @param[in] b Component \f$ \mathbf{e}_1 \cdot \mathbf{e}_2 \f$.
     * @param[in] c Component \f$ \mathbf{e}_2 \cdot \mathbf{e}_2 \f$.
     * @param[in] d Component \f$ \mathbf{e}_1 \cdot \mathbf{pv} \f$.
     * @param[in] e Component \f$ \mathbf{e}_2 \cdot \mathbf{pv} \f$.
     * @param[in] epsilon Minimum determinant magnitude threshold.
     * @return Pair \f$ (\lambda_1, \lambda_2) \f$.
     * @throws DegenerateTriangleException If \f$ |D| < \epsilon \f$.
     */
    static std::pair<T, T> solveCramer(
        T a, T b, T c, T d, T e, T epsilon)
    {
        const T D = a * c - b * b;
        if (std::abs(static_cast<double>(D)) < static_cast<double>(epsilon))
            throw DegenerateTriangleException();
        return { (d * c - b * e) / D, (a * e - b * d) / D };
    }

    /**
     * @brief Solves for barycentric lambdas \f$ (\lambda_1, \lambda_2) \f$.
     * @param[in] e1 First edge vector.
     * @param[in] e2 Second edge vector.
     * @param[in] pv Vector from v0 to query point.
     * @param[in] epsilon Numerical tolerance.
     * @return Pair \f$ (\lambda_1, \lambda_2) \f$.
     */
    static std::pair<T, T> solveForLambdas(
        const Vector<T, N>& e1, const Vector<T, N>& e2,
        const Vector<T, N>& pv, T epsilon)
    {
        const auto [a, b, c, d, e] = computeGramComponents(e1, e2, pv);
        return solveCramer(a, b, c, d, e, epsilon);
    }

    /**
     * @brief Validates that the query point lies on the affine plane spanned by the triangle.
     * @param[in] P Query point.
     * @param[in] v0 First triangle vertex.
     * @param[in] v1 Second triangle vertex.
     * @param[in] v2 Third triangle vertex.
     * @param[in] lam1 Barycentric coordinate \f$ \lambda_1 \f$.
     * @param[in] lam2 Barycentric coordinate \f$ \lambda_2 \f$.
     * @param[in] epsilon Distance tolerance for coplanarity.
     * @throws PointNotOnThePlaneException If \f$ \|P - P'\| \ge \epsilon \f$.
     */
    static void validateOnPlane(
        const Vector<T, N>& P,
        const Vector<T, N>& v0, const Vector<T, N>& v1, const Vector<T, N>& v2,
        T lam1, T lam2, T epsilon)
    {
        const T lam0 = T{1} - lam1 - lam2;
        const auto reconstructed = v0 * lam0 + v1 * lam1 + v2 * lam2;
        if ((P - reconstructed).norm2() >= static_cast<double>(epsilon))
            throw PointNotOnThePlaneException();
    }
};

} // namespace GeometryLib
