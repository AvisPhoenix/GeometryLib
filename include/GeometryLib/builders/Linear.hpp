/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Linear.hpp
 * @brief Construction helpers for linear primitives (Line, Ray, Segment) and polar line builder.
 * @ingroup Builders
 */

#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/1-M/Ray.hpp>
#include <GeometryLib/1-M/Segment.hpp>
#include "../Config.hpp"

namespace GeometryLib {

template <Real T, std::size_t N>
class CircleObj;

/**
 * @brief Creates a Line given an initial anchor point and a direction vector.
 * @details Constructs an infinite line parameterized as \f$ L(t) = \mathrm{start} + t \cdot \mathrm{direction} \f$.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space (\f$ N \ge 1 \f$).
 * @param[in] start Anchor starting point on the line.
 * @param[in] direction Direction displacement vector defining the line trajectory.
 * @return Line<T, N> The constructed infinite line.
 */
template <typename T, std::size_t N>
GeometryLib_API Line<T, N> lineFromPointDirection(Vector<T, N> const& start, Vector<T, N> const& direction) {
    return Line<T, N>(start, start + direction);
}

/**
 * @brief Creates a Ray given an origin point and a propagation direction vector.
 * @details Constructs a semi-infinite ray starting at @p start and extending along @p direction.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space (\f$ N \ge 1 \f$).
 * @param[in] start Origin point of the ray (\f$ t = 0 \f$).
 * @param[in] direction Direction vector of emission.
 * @return Ray<T, N> The constructed semi-infinite ray.
 */
template <typename T, std::size_t N>
GeometryLib_API Ray<T, N> rayFromPointDirection(Vector<T, N> const& start, Vector<T, N> const& direction) {
    return Ray<T, N>(start, start + direction);
}

/**
 * @brief Creates a Segment given a starting point and a displacement direction vector.
 * @details Constructs a finite segment extending from @p start to \f$ \mathrm{start} + \mathrm{direction} \f$.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space (\f$ N \ge 1 \f$).
 * @param[in] start Start endpoint of the segment.
 * @param[in] direction Vector offset defining the segment termination endpoint.
 * @return Segment<T, N> The constructed finite line segment.
 */
template <typename T, std::size_t N>
GeometryLib_API Segment<T, N> segmentFromPointDirection(Vector<T, N> const& start, Vector<T, N> const& direction) {
    return Segment<T, N>(start, start + direction);
}

/**
 * @brief Helper to calculate an auxiliary endpoint for the angle bisector formed by (a, b, c).
 * @details Normalizes the vectors \f$ \vec{ba} \f$ and \f$ \vec{bc} \f$ to construct an equidistant point along the bisecting ray.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] a Point on the first ray of the angle.
 * @param[in] b Vertex of the angle.
 * @param[in] c Point on the second ray of the angle.
 * @return Vector<T, N> Auxiliary endpoint defining the bisector direction from vertex @p b.
 */
template <typename T, std::size_t N>
static Vector<T, N> calculateBisectorEndpoint(Vector<T, N> const& a, Vector<T, N> const& b, Vector<T, N> const& c) {
    T distAB = (a - b).norm2();
    Vector<T, N> dirBC = c - b;
    dirBC.normalize();
    return (a + (b + dirBC * distAB)) * T{0.5};
}

/**
 * @brief Creates an infinite Line that bisects the angle formed by three points a, b, c.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] a First ray point.
 * @param[in] b Vertex of the angle.
 * @param[in] c Second ray point.
 * @return Line<T, N> The infinite angle bisector line.
 */
template <typename T, std::size_t N>
GeometryLib_API Line<T, N> lineBisector(Vector<T, N> const& a, Vector<T, N> const& b, Vector<T, N> const& c) {
    return Line<T, N>(b, calculateBisectorEndpoint(a, b, c));
}

/**
 * @brief Creates a Ray that bisects the angle formed by three points a, b, c originating at vertex b.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] a First ray point.
 * @param[in] b Vertex of the angle.
 * @param[in] c Second ray point.
 * @return Ray<T, N> The bisector ray originating at vertex @p b.
 */
template <typename T, std::size_t N>
GeometryLib_API Ray<T, N> rayBisector(Vector<T, N> const& a, Vector<T, N> const& b, Vector<T, N> const& c) {
    return Ray<T, N>(b, calculateBisectorEndpoint(a, b, c));
}

/**
 * @brief Creates a Segment that bisects the angle formed by three points a, b, c starting at vertex b.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] a First ray point.
 * @param[in] b Vertex of the angle.
 * @param[in] c Second ray point.
 * @return Segment<T, N> The bisector segment terminating at the equidistant midpoint.
 */
template <typename T, std::size_t N>
GeometryLib_API Segment<T, N> segmentBisector(Vector<T, N> const& a, Vector<T, N> const& b, Vector<T, N> const& c) {
    return Segment<T, N>(b, calculateBisectorEndpoint(a, b, c));
}

/**
 * @brief Creates a Line parallel to an existing LinearObj passing through a designated point.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] L Reference linear entity whose direction is inherited.
 * @param[in] A Anchor point for the parallel line.
 * @return Line<T, N> The parallel line passing through @p A.
 */
template <typename T, std::size_t N>
GeometryLib_API Line<T, N> lineParallel(LinearObj<T, N> const& L, Vector<T, N> const& A) {
    return lineFromPointDirection(A, L.getDirection());
}

/**
 * @brief Creates a Ray parallel to an existing LinearObj originating from a designated point.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] L Reference linear entity whose direction is inherited.
 * @param[in] A Origin point for the parallel ray.
 * @return Ray<T, N> The parallel ray originating from @p A.
 */
template <typename T, std::size_t N>
GeometryLib_API Ray<T, N> rayParallel(LinearObj<T, N> const& L, Vector<T, N> const& A) {
    return rayFromPointDirection(A, L.getDirection());
}

/**
 * @brief Creates a Segment parallel to an existing LinearObj starting at a designated point.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] L Reference linear entity whose displacement is inherited.
 * @param[in] A Start endpoint for the parallel segment.
 * @return Segment<T, N> The parallel segment starting at @p A.
 */
template <typename T, std::size_t N>
GeometryLib_API Segment<T, N> segmentParallel(LinearObj<T, N> const& L, Vector<T, N> const& A) {
    return segmentFromPointDirection(A, L.getDirection());
}

/**
 * @brief Creates a Line orthogonal to an existing LinearObj passing through a designated point.
 * @details Orthogonal projection of @p A onto @p L determines the normal direction.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] L Reference linear entity.
 * @param[in] A Point through which the orthogonal line passes.
 * @return Line<T, N> The orthogonal line.
 */
template <typename T, std::size_t N>
GeometryLib_API Line<T, N> lineOrthogonal(LinearObj<T, N> const& L, Vector<T, N> const& A) {
    return Line<T, N>(A, L.getProjection(A));
}

/**
 * @brief Creates a Ray orthogonal to an existing LinearObj originating at a designated point.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] L Reference linear entity.
 * @param[in] A Origin point for the orthogonal ray.
 * @return Ray<T, N> The orthogonal ray starting at @p A and pointing towards the line projection.
 */
template <typename T, std::size_t N>
GeometryLib_API Ray<T, N> rayOrthogonal(LinearObj<T, N> const& L, Vector<T, N> const& A) {
    Line<T, N> temp(L.getStart(), L.getEnd());
    return Ray<T, N>(A, temp.getProjection(A));
}

/**
 * @brief Creates a Segment orthogonal to an existing LinearObj starting at a designated point and ending at its projection.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space.
 * @param[in] L Reference linear entity.
 * @param[in] A Start point of the orthogonal segment.
 * @return Segment<T, N> The orthogonal line segment connecting @p A to its projection on @p L.
 */
template <typename T, std::size_t N>
GeometryLib_API Segment<T, N> segmentOrthogonal(LinearObj<T, N> const& L, Vector<T, N> const& A) {
    Line<T, N> temp(L.getStart(), L.getEnd());
    return Segment<T, N>(A, temp.getProjection(A));
}

/**
 * @brief Builder class for computing the polar line of a pole point with respect to a circle.
 * @details For a circle with center \f$ O \f$ and radius \f$ R \f$, the polar line of a pole \f$ P \f$
 *          is perpendicular to \f$ \vec{OP} \f$ and passes through the point
 *          \f$ Q = O + \vec{OP} \cdot \frac{R^2}{\|\vec{OP}\|^2} \f$.
 * @tparam T Coordinate scalar type conforming to @ref Real.
 * @tparam N Spatial dimension of the ambient space (\f$ N \ge 2 \f$).
 */
template <typename T, std::size_t N>
class PolarLineFromCircleBuilder {
public:
    /**
     * @brief Constructs the polar line builder for a given circle and pole point.
     * @param[in] circle Reference to the circle object defining the conic metric.
     * @param[in] point The pole point in R^N.
     * @param[in] epsilon Numerical tolerance for singularity checks (center coincidence, plane co-membership).
     */
    PolarLineFromCircleBuilder(const CircleObj<T, N>& circle, const Vector<T, N>& point, T epsilon = T{1e-9})
        : _circle(&circle), _point(&point), _epsilon(epsilon) {}

    /**
     * @brief Constructs the polar line.
     * @return Line<T, N> The calculated polar line in R^N.
     * @throws std::invalid_argument If the pole point coincides with the center of the circle.
     * @throws PointNotOnThePlaneException If the pole point does not lie in the plane of the circle.
     */
    Line<T, N> build() const {
        Vector<T, N> v = *_point - _circle->getCenter();
        T vNorm = v.norm2();
        if (vNorm < _epsilon) {
            throw std::invalid_argument("Point is at the center of the circle; polar line is undefined.");
        }
        T x = v * _circle->getE1();
        T y = v * _circle->getE2();
        validatePointOnPlane(v, x, y);
        Vector<T, N> Q = computePolarPoint(v, vNorm);
        Vector<T, N> u = computePolarDirection(x, y, vNorm);
        return Line<T, N>(Q, Q + u);
    }

private:
    void validatePointOnPlane(const Vector<T, N>& v, T x, T y) const {
        Vector<T, N> residual = v - ((_circle->getE1() * x) + (_circle->getE2() * y));
        if (residual.norm2() > _epsilon) {
            throw PointNotOnThePlaneException();
        }
    }

    Vector<T, N> computePolarPoint(const Vector<T, N>& v, T vNorm) const {
        T R = _circle->getRadius();
        return _circle->getCenter() + (v * ((R * R) / (vNorm * vNorm)));
    }

    Vector<T, N> computePolarDirection(T x, T y, T vNorm) const {
        Vector<T, N> u_dir = (_circle->getE2() * x) - (_circle->getE1() * y);
        return u_dir * (T{1} / vNorm);
    }

    const CircleObj<T, N>* _circle;
    const Vector<T, N>* _point;
    T _epsilon;
};

} // namespace GeometryLib
