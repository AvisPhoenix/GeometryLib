/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DPolarLine.hpp
 * @brief Dynamic reactive polar line of a pole point with respect to a circular primitive.
 * @ingroup DynamicObjects
 */

#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <GeometryLib/2-M/dynamic/DCircleObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/builders/Linear.hpp>
#include <GeometryLib/Config.hpp>

namespace GeometryLib {

    /**
     * @brief Dynamic polar line associated with a pole point and a circular primitive in N-dimensional space.
     * @details Inherits from @ref DLine. Implements the classical projective and inversive geometric
     *          concept of a pole and polar line with respect to a conic or circle.
     *
     *          ### Projective Polar-Pole Reciprocity
     *          In projective geometry, a conic or circle in homogeneous coordinates can be described
     *          by a symmetric coefficient matrix \f$ Q \f$. The polar line of a pole point \f$ \mathbf{p} \f$
     *          is defined by the bilinear harmonic conjugacy relation:
     *          \f[
     *              \mathbf{p}^T Q \mathbf{x} = 0
     *          \f]
     *          By polar-pole reciprocity (duality):
     *          - If point \f$ \mathbf{x} \f$ lies on the polar line of \f$ \mathbf{p} \f$, then the polar
     *            line of \f$ \mathbf{x} \f$ passes through \f$ \mathbf{p} \f$.
     *          - If \f$ \mathbf{p} \f$ lies strictly outside the circle, its polar line connects the two
     *            tangency contact points formed by tangents drawn from \f$ \mathbf{p} \f$ to the circle.
     *          - If \f$ \mathbf{p} \f$ lies on the circle boundary, the polar line coincides with the
     *            tangent line to the circle at \f$ \mathbf{p} \f$.
     *          - If \f$ \mathbf{p} \f$ lies strictly inside the circle, the polar line lies entirely outside
     *            the circle, perpendicular to the ray from center to pole.
     *
     *          ### Euclidean / Inversive Formulation
     *          For a circle with center \f$ \mathbf{C} \f$, radius \f$ R \f$, and orthonormal basis vectors
     *          \f$ (\mathbf{e}_1, \mathbf{e}_2) \f$, let \f$ \mathbf{v} = \mathbf{P} - \mathbf{C} \f$.
     *          The pole must lie in the plane of the circle. The pedal point (circle inversion of \f$ \mathbf{P} \f$) is:
     *          \f[
     *              \mathbf{Q} = \mathbf{C} + \mathbf{v} \frac{R^2}{\|\mathbf{v}\|^2}
     *          \f]
     *          and the unit direction along the polar line is:
     *          \f[
     *              \mathbf{u} = \frac{(\mathbf{v} \cdot \mathbf{e}_2) \mathbf{e}_1 - (\mathbf{v} \cdot \mathbf{e}_1) \mathbf{e}_2}{\|\mathbf{v}\|}
     *          \f]
     *
     *          ### DAG Relationships and Degeneracy Handling
     *          - The base @ref DLinearObj constructor registers `point` in the @ref DependencyGraph.
     *          - When @ref update is triggered, if either `_circle` or `_point` is null or does not exist
     *            (`exists() == false`), `this->exists_` is set to `false`.
     *          - If the pole point coincides with the center of the circle (\f$ \|\mathbf{v}\| < \varepsilon \f$),
     *            the polar line lies at infinity (undefined in affine space), and @ref PolarLineFromCircleBuilder
     *            throws an exception caught by @ref update, setting `this->exists_` to `false`.
     *          - If in dimension \f$ N \ge 3 \f$ the pole point is off the plane containing the circle,
     *            an exception is caught and `this->exists_` is set to `false`.
     *
     * @tparam T Floating-point scalar type.
     * @tparam N Spatial dimension (N >= 1).
     * @ingroup DynamicObjects
     */
    template <typename T, std::size_t N>
    class GeometryLib_API DPolarLine : public DLine<T, N> {
    public:
        /**
         * @brief Constructs a dynamic polar line from a dynamic circle and a dynamic pole point.
         * @param[in] circle Pointer to dynamic circular primitive acting as the reference quadric.
         * @param[in] point Pointer to dynamic pole point.
         * @param[in] epsilon Numerical tolerance for coplanarity and center distance checks (default \f$ 10^{-9} \f$).
         * @throws std::invalid_argument If either `circle` or `point` is `nullptr`.
         */
        DPolarLine(DCircleObj<T, N>* circle, Point<T, N>* point, T epsilon = T{1e-9})
            : LinearObj<T, N>(*static_cast<Point<T, N>*>(DynamicObj::nullValidate(point)),
                             *static_cast<Point<T, N>*>(DynamicObj::nullValidate(point))),
              DLine<T, N>(point, point),
              _circle(static_cast<DCircleObj<T, N>*>(DynamicObj::nullValidate(circle))),
              _point(static_cast<Point<T, N>*>(DynamicObj::nullValidate(point))),
              _epsilon(epsilon)
        {
            DPolarLine::update();
        }

        /**
         * @brief Virtual destructor for polymorphic cleanup.
         */
        virtual ~DPolarLine() = default;

        /**
         * @brief Recomputes polar line coordinates and existence status.
         * @details Constructs a temporary @ref PolarLineFromCircleBuilder. If computation succeeds,
         *          updates line endpoints and sets `exists_` to `true`. If validation fails (e.g. pole at
         *          center or off-plane), catches the exception and marks `exists_` as `false`.
         */
        void update() override {
            if (_circle == nullptr || _point == nullptr || !_circle->exists() || !_point->exists()) {
                this->exists_ = false;
                return;
            }
            try {
                PolarLineFromCircleBuilder<T, N> builder(*_circle, *_point, _epsilon);
                Line<T, N> polarLine = builder.build();
                this->start = polarLine.getStart();
                this->end = polarLine.getEnd();
                this->exists_ = true;
            } catch (...) {
                this->exists_ = false;
            }
        }

    private:
        DCircleObj<T, N>* _circle;  ///< Dynamic circular primitive acting as reference conic.
        Point<T, N>*      _point;   ///< Dynamic pole point.
        T                 _epsilon; ///< Numerical threshold for singularity and plane verification.
    };

} // namespace GeometryLib
