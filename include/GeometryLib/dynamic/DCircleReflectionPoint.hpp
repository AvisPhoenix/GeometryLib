/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DCircleReflectionPoint.hpp
 * @brief Dynamic point computed by circular inversion (reflection) with respect to a dynamic circle.
 * @ingroup DynamicObjects
 */

#include "Point.hpp"
#include <GeometryLib/2-M/dynamic/DCircleObj.hpp>
#include <GeometryLib/Exceptions.hpp>
#include "../Config.hpp"
#include <optional>

namespace GeometryLib {

/**
 * @brief A dynamic point that tracks the circular inversion of a source point across a dynamic circle.
 * @details Computes the *inverse* (Möbius-style reflection) of point \f$ A \f$ with respect to
 *          circle \f$ \bigcirc(O, R) \f$:
 *          \f[
 *              A' = O + \frac{R^2}{\|\mathbf{v}\|^2}\,\mathbf{v}, \quad \mathbf{v} = A - O
 *          \f]
 *          The relationship \f$ OA \cdot OA' = R^2 \f$ is preserved on every update.
 *
 *          The point is considered **non-existent** (`exists_ = false`) when:
 *          - Either dependency (`A` or `circle`) does not exist.
 *          - \f$ \|\mathbf{v}\|^2 < \varepsilon \f$ (source point at the inversion center).
 *          - The source point \f$ A \f$ does not lie in the plane of the circle
 *            (checked via the out-of-plane component condition).
 *
 *          ### DAG Dependencies
 *          | Dependency | Role |
 *          |---|---|
 *          | `A`      | Dynamic source point to invert |
 *          | `circle` | Dynamic circle defining the inversion |
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N ≥ 2).
 * @ingroup DynamicObjects
 */
template <typename T, std::size_t N>
class GeometryLib_API DCircleReflectionPoint : public Point<T, N> {
public:
    /**
     * @brief Constructs the circular inversion point.
     * @param[in] A       Dynamic source point to invert with respect to the circle.
     * @param[in] circle  Dynamic circle defining the inversion center \f$ O \f$ and radius \f$ R \f$.
     * @param[in] epsilon Threshold below which \f$ \|\mathbf{v}\|^2 \f$ is treated as zero
     *                    (i.e. the source is considered coincident with \f$ O \f$). Defaults to
     *                    \f$ 10^{-9} \f$.
     * @throws std::invalid_argument If `A` or `circle` is `nullptr`.
     */
    DCircleReflectionPoint(Point<T, N>* A, DCircleObj<T, N>* circle, T epsilon = T{1e-9})
        : Point<T, N>(),
          _A(static_cast<Point<T, N>*>(DynamicObj::nullValidate(A))),
          _circle(static_cast<DCircleObj<T, N>*>(DynamicObj::nullValidate(circle))),
          _epsilon(epsilon)
    {
        DependencyGraph::instance().addDependency(_A, this);
        DependencyGraph::instance().addDependency(_circle, this);
        DCircleReflectionPoint::update();
    }

    /**
     * @brief Recomputes the inverted point position from the current state of \f$ A \f$ and
     *        the circle.
     * @details Delegates dependency validation to checkDependenciesExist() and the inversion
     *          formula to computeInversion(). Sets `exists_ = false` if either returns a
     *          failure condition.
     */
    void update() override {
        if (!checkDependenciesExist()) { this->exists_ = false; return; }
        auto result = computeInversion();
        if (!result) { this->exists_ = false; return; }
        for (std::size_t i = 0; i < N; ++i) (*this)[i] = (*result)[i];
        this->exists_ = true;
    }

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~DCircleReflectionPoint() = default;

protected:
    Point<T, N>*      _A;       ///< Dynamic source point being inverted.
    DCircleObj<T, N>* _circle;  ///< Dynamic circle defining the inversion.
    T                 _epsilon; ///< Near-zero threshold for \f$ \|\mathbf{v}\|^2 \f$.

private:
    /**
     * @brief Checks whether both dependency objects currently exist.
     * @return `true` if `_A->exists() && _circle->exists()`, `false` otherwise.
     */
    bool checkDependenciesExist() const {
        return _A->exists() && _circle->exists();
    }

    /**
     * @brief Computes the circular inversion \f$ A' = O + (R^2 / \|\mathbf{v}\|^2)\,\mathbf{v} \f$.
     * @details Returns `std::nullopt` when:
     *          - \f$ \|\mathbf{v}\|^2 < \varepsilon \f$ (source at inversion center).
     *          - The source point is not coplanar with the circle (out-of-plane component exceeds
     *            `_epsilon`).
     * @return The inverted world-space position, or `std::nullopt` on degeneracy.
     */
    std::optional<Vector<T, N>> computeInversion() const {
        Vector<T, N> v = static_cast<Vector<T, N>>(*_A) - _circle->getCenter();
        T vSq = v.square();
        if (vSq < _epsilon) return std::nullopt;
        T p1 = v * _circle->getE1();
        T p2 = v * _circle->getE2();
        if (std::abs(static_cast<double>(vSq - (p1*p1 + p2*p2))) > static_cast<double>(_epsilon)) return std::nullopt;
        T r = _circle->getRadius();
        return _circle->getCenter() + v * (r * r / vSq);
    }
};

} // namespace GeometryLib
