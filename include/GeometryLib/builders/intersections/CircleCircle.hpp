/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file CircleCircle.hpp
 * @brief Radical axis and circle-circle intersection solvers in coplanar and 3D/N-D spatial configurations.
 * @ingroup Builders
 */

#include <GeometryLib/2-M/CircleObj.hpp>
#include <GeometryLib/2-M/Arc.hpp>

#include <GeometryLib/Vector.hpp>
#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/builders/intersections/PlaneLine.hpp>
#include <GeometryLib/builders/intersections/PlanePlane.hpp>
#include <GeometryLib/builders/intersections/LinearCircle.hpp>

#include <vector>
#include <cmath>
#include <algorithm>
#include <GeometryLib/Exceptions.hpp>

namespace GeometryLib {

    /**
     * @brief Analytical solver class for computing intersections between two circular objects.
     * @details Implements radical chord decomposition in 2D and plane-plane radical line intersection in 3D/N-D:
     *          - Checks spherical distance bounds \f$ |r_1 - r_2| \le d \le r_1 + r_2 \f$ where \f$ d = \|\mathbf{c}_2 - \mathbf{c}_1\| \f$.
     *          - Detects internal and external tangency producing a single contact point.
     *          - For coplanar circles, computes radical chord distance:
     *            \f[
     *                a = \frac{r_1^2 - r_2^2 + d^2}{2d}, \quad h = \sqrt{\max(0, r_1^2 - a^2)}
     *            \f]
     *            and offsets perpendicular to the line of centers: \f$ \mathbf{p} = \mathbf{c}_1 + \frac{a}{d}(\mathbf{c}_2 - \mathbf{c}_1) \pm h \mathbf{v}_{\perp} \f$.
     *          - For spatial non-coplanar circles, finds the intersection line of their supporting planes and solves linear-circle incidence.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     */
    template <typename T, std::size_t N>
    class CircleCircleIntersection {
    public:
        /**
         * @brief Solves for all real intersection points between two circles.
         * @param[in] c1 First circle.
         * @param[in] c2 Second circle.
         * @return std::vector<Vector<T, N>> List of 1 or 2 intersection points.
         * @throws NoIntersectionException If circles are disjoint (too far or nested).
         * @throws AreSameObject If circles are coincident and coplanar.
         */
        static std::vector<Vector<T, N>> intersection(const CircleObj<T, N>& c1, const CircleObj<T, N>& c2) {
            T d = (c2.getCenter() - c1.getCenter()).norm2();
            if (checkSpheresIntersect(d, c1.getRadius(), c2.getRadius())) {
                return filterResults(c1, c2, handleTangents(d, c1, c2));
            }
            return solveIntersection(c1, c2);
        }

    private:

        static std::vector<Vector<T, N>> handleTangents(const T& d, const CircleObj<T, N>& c1, const CircleObj<T, N>& c2) {
            if (sphere1TangentInside2(d, c1.getRadius(), c2.getRadius()) || spheresExternalTangent(d, c1.getRadius(), c2.getRadius()) ) 
                return calcCircleTangent(d, c1.getRadius(), c1.getCenter(), c2.getCenter() - c1.getCenter());
            if (sphere1TangentInside2(d, c2.getRadius(), c1.getRadius()))
                return calcCircleTangent(d, -c1.getRadius(), c1.getCenter(), c2.getCenter() - c1.getCenter());
            return {};
        }

        static std::vector<Vector<T, N>> solveIntersection(const CircleObj<T, N>& c1, const CircleObj<T, N>& c2) {
            Plane<T, N> P1(c1.getCenter(), c1.getE1(), c1.getE2());
            Plane<T, N> P2(c2.getCenter(), c2.getE1(), c2.getE2());
            if (P1 != P2) return calcIntersectionOnSpace(P1, P2, c1, c2);
            return filterResults(c1, c2, calcIntersectionOnSamePlane(c1, c2));
        }
        
        static bool checkSpheresIntersect(const T &d, const T &r1, const T &r2) {
            if (spheresTooFar(d,r1,r2) || sphereInside(d,r1,r2)) throw NoIntersectionException();
            return sphere1TangentInside2(d, r1, r2) || spheresExternalTangent(d, r1, r2) || sphere1TangentInside2(d, r2, r1);
        }

        static std::vector<Vector<T, N>> calcCircleTangent(const T &d, const T &r, const Vector<T, N> &center, const Vector<T, N> &d_vec) {
            Vector<T, N> p = center + d_vec * (r / d);
            return {p};
        }

        static std::vector<Vector<T, N>> calcIntersectionOnSpace(const Plane<T, N> &P1, const Plane<T, N> &P2, const CircleObj<T, N> &c1, const CircleObj<T, N> &c2) {
            std::vector<Vector<T, N>> result;
            for (const auto& p : intersect(c1, intersect(P1, P2))) if (c1.isOnPerimeter(p) && c2.isOnPerimeter(p)) result.push_back(p);
            if (result.empty()) throw NoIntersectionException();
            return result;
        }

        static std::vector<Vector<T, N>> calcIntersectionOnSamePlane(const CircleObj<T, N> &c1, const CircleObj<T, N> &c2) {
            T d = (c2.getCenter() - c1.getCenter()).norm2();
            if (std::abs(c1.getRadius() - c2.getRadius()) < 1e-12 && d < 1e-12) throw AreSameObject();
            return generatePointsOnSamePlane(c1, c2, d);
        }

        static std::vector<Vector<T, N>> generatePointsOnSamePlane(const CircleObj<T, N> &c1, const CircleObj<T, N> &c2, const T &d) {
            T a = (c1.getRadius() * c1.getRadius() - c2.getRadius() * c2.getRadius() + d * d) / (T{2} * d);
            T h = std::sqrt(std::max(0.0, static_cast<double>(c1.getRadius() * c1.getRadius() - a * a)));
            Vector<T, N> p2 = c1.getCenter() + (c2.getCenter() - c1.getCenter()) * (a / d);
            Vector<T, N> v_perp = calculatePerp(c1, c2.getCenter() - c1.getCenter());
            return h > 1e-12 ? std::vector<Vector<T, N>>{p2 + v_perp * h, p2 - v_perp * h} : std::vector<Vector<T, N>>{p2};
        }

        static Vector<T, N> calculatePerp(const CircleObj<T, N> &c1, const Vector<T, N> &d_vec) {
            Vector<T, N> v_perp = c1.getE2() * (d_vec * c1.getE1()) - c1.getE1() * (d_vec * c1.getE2());
            if (v_perp.square() < 1e-18) throw UnexpectedException("Circle Tangent calculation zero length");
            v_perp.normalize();
            return v_perp;
        }

        static std::vector<Vector<T, N>> filterResults(const CircleObj<T, N> &c1, const CircleObj<T, N> &c2, const std::vector<Vector<T, N>> &pts) {
            std::vector<Vector<T, N>> result;
            for (const auto& p : pts) if (c1.isOnPerimeter(p) && c2.isOnPerimeter(p)) result.push_back(p);
            return result;
        }

        static bool spheresTooFar(const T &d, const T &r1, const T &r2){
            return d > r1 + r2;
        }

        static bool sphereInside(const T &d, const T &r1, const T &r2){
            return d < std::abs(r1 - r2);
        }

        static bool sphere1TangentInside2(const T &d, const T &r1, const T &r2){
            return std::abs(d + r2 - r1) < 1e-12;
        }

        static bool spheresExternalTangent(const T &d, const T &r1, const T &r2){
            return std::abs(d - (r1 + r2)) < 1e-12;
        }
    };

    /**
     * @brief Computes the intersection points between two circle objects.
     * @details Invokes @ref CircleCircleIntersection::intersection to compute real intersection points.
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension of ambient space (\f$ N \ge 2 \f$).
     * @param[in] c1 First circle object.
     * @param[in] c2 Second circle object.
     * @return std::vector<Vector<T, N>> List of 1 or 2 intersection points.
     * @throws NoIntersectionException If circles do not intersect.
     * @throws AreSameObject If circles are coincident.
     */
    template <typename T, std::size_t N>
    std::vector<Vector<T, N>> intersect(const CircleObj<T, N>& c1, const CircleObj<T, N>& c2) {
        return CircleCircleIntersection<T, N>::intersection(c1, c2);
    }

} // namespace GeometryLib
