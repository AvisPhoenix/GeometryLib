/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DAngle.hpp
 * @brief Dynamic reactive angle computed from three dynamic points and an optional normal.
 * @ingroup DynamicObjects
 */

#include <cstddef>
#include <stdexcept>
#include <GeometryLib/Config.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>
#include <GeometryLib/builders/Point.hpp>

namespace GeometryLib {

/**
 * @brief A dynamic reactive angle object that monitors three dynamic points and an optional orientation normal.
 * @details Evaluates the angle at vertex point \f$ B \f$ subtended by arms \f$ \vec{BA} \f$ and \f$ \vec{BC} \f$:
 *          - In 2D (\f$ N = 2 \f$), evaluates the counter-clockwise oriented angle in \f$ [0, 2\pi) \f$.
 *          - In N-D (\f$ N \ge 3 \f$), evaluates the unoriented angle in \f$ [0, \pi] \f$ or an oriented angle
 *            with respect to an optional normal reference point \f$ N \f$.
 *
 *          Automatically registers dependency edges in the @ref DependencyGraph :
 *          \f[
 *              A \to \text{DAngle}, \quad B \to \text{DAngle}, \quad C \to \text{DAngle}
 *          \f]
 *          and re-evaluates @ref update whenever any dependency moves.
 *          If any dependency does not exist or if points are degenerate (\f$ A = B \f$ or \f$ C = B \f$),
 *          the angle marks itself as non-existent (`exists_ = false`).
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup DynamicObjects
 */
template <typename T, std::size_t N>
class GeometryLib_API DAngle : public DNumber<T> {
public:
    /**
     * @brief Constructs a dynamic angle from three dynamic points.
     * @param[in] A First dynamic point coordinate on arm 1.
     * @param[in] B Dynamic vertex point where the angle is measured.
     * @param[in] C Third dynamic point coordinate on arm 2.
     * @throws std::invalid_argument If any pointer `A`, `B`, or `C` is `nullptr`.
     */
    DAngle(Point<T, N>* A, Point<T, N>* B, Point<T, N>* C)
        : DNumber<T>(),
          _A(static_cast<Point<T, N>*>(DynamicObj::nullValidate(A))),
          _B(static_cast<Point<T, N>*>(DynamicObj::nullValidate(B))),
          _C(static_cast<Point<T, N>*>(DynamicObj::nullValidate(C))),
          _N(nullptr),
          inGrad(false),
          _value(T{})
    {
        DependencyGraph::instance().addDependency(_A, this);
        DependencyGraph::instance().addDependency(_B, this);
        DependencyGraph::instance().addDependency(_C, this);
        DAngle::update();
    }

    /**
     * @brief Recomputes the angle based on current positions of points A, B, C and optional normal.
     * @details Sets @ref exists_ to `false` if any dependency is absent, non-existent, or degenerate.
     */
    void update() override {
        if (!dependenciesExist()) { this->exists_ = false; return; }
        if (isDegenerate(*_A, *_B, *_C)) { this->exists_ = false; return; }
        _value = computeAngle(*_A, *_B, *_C, _N);
        this->exists_ = true;
    }

    /**
     * @brief Retrieves the current computed angle value.
     * @return Const reference to the scalar angle (in radians, or degrees if @ref inGrad is `true`).
     */
    const T& getValue() const override {
        return _value;
    }

    /**
     * @brief Sets or clears the normal vector point used for oriented 3D/N-D angle computation.
     * @details Updates dependency graph edges accordingly and triggers an immediate @ref update.
     * @param[in] normalPoint Pointer to normal Vector point, or `nullptr` for unoriented calculation.
     */
    void setNormalVector(Point<T, N>* normalPoint) {
        if (_N != nullptr) {
            DependencyGraph::instance().removeDependency(_N, this);
        }
        _N = normalPoint;
        if (_N != nullptr) {
            DependencyGraph::instance().addDependency(_N, this);
        }
        update();
    }

    /**
     * @brief Controls whether the output angle is evaluated in degrees (`true`) or radians (`false`).
     */
    bool inGrad;

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~DAngle() = default;

private:
    Point<T, N>* _A{nullptr}; ///< First dynamic point.
    Point<T, N>* _B{nullptr}; ///< Vertex dynamic point.
    Point<T, N>* _C{nullptr}; ///< Third dynamic point.
    Point<T, N>* _N{nullptr}; ///< Optional orientation normal reference point.

    T _value; ///< Cached computed angle value.

    /**
     * @brief Checks whether all required dependency points exist.
     */
    bool dependenciesExist() const {
        if (!_A || !_B || !_C) return false;
        if (!_A->exists() || !_B->exists() || !_C->exists()) return false;
        if (_N != nullptr && !_N->exists()) return false;
        return true;
    }

    /**
     * @brief Tests if vertex and either endpoint are coincident within tolerance.
     */
    static bool isDegenerate(const Point<T, N>& pA, const Point<T, N>& pB, const Point<T, N>& pC, T epsilon = T{1e-9}) {
        Vector<T, N> BA = pA - pB;
        Vector<T, N> BC = pC - pB;
        return (BA.square() < epsilon) || (BC.square() < epsilon);
    }

    /**
     * @brief Evaluates the angle between BA and BC.
     */
    T computeAngle(const Point<T, N>& pA, const Point<T, N>& pB, const Point<T, N>& pC, const Point<T, N>* pN) const {
        Vector<T, N> BA = pA - pB;
        Vector<T, N> BC = pC - pB;
        T theta;
        if constexpr (N == 2) {
            theta = detail::computeAngle2D(BA, BC);
        } else {
            theta = (pN != nullptr) ? detail::computeAngleOriented(BA, BC, *pN)
                                    : detail::computeAngleUnoriented(BA, BC);
        }
        return inGrad ? detail::toGrad(theta) : theta;
    }
};

} // namespace GeometryLib
