/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file DPointFromAngle.hpp
 * @brief Dynamic reactive point evaluated from center point A, reference point B, plane, and angle.
 * @ingroup DynamicObjects
 */

#include <cstddef>
#include <cmath>
#include <stdexcept>
#include <type_traits>
#include <GeometryLib/Config.hpp>
#include <GeometryLib/Vector.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>
#include <GeometryLib/dynamic/DependencyGraph.hpp>
#include <GeometryLib/2-M/dynamic/DPlaneObj.hpp>
#include <GeometryLib/builders/Point.hpp>

namespace GeometryLib {

/**
 * @brief Dynamic reactive point evaluated from center point A, reference point B, plane, and angle.
 * @details Maintains a reactive point that rotates around center dynamic point \f$ A \f$ by angle \f$ \alpha \f$
 *          relative to reference point \f$ B \f$ within a supporting dynamic plane (or implicit 2D plane).
 *
 *          When dependencies change:
 *          - Validates existence of all upstream dependencies.
 *          - Validates that \f$ \|B - A\| \ge \epsilon \f$.
 *          - Validates that \f$ A \f$ and \f$ B \f$ lie on the supporting plane (for \f$ N \ge 3 \f$).
 *          - If valid, updates internal coordinates to \f$ P = A + (r \cos \alpha) \mathbf{u}_1 + (r \sin \alpha) \mathbf{u}_2 \f$
 *            and sets @c exists_ = true.
 *          - If invalid, sets @c exists_ = false.
 *
 * @tparam T Floating-point scalar type.
 * @tparam N Spatial dimension (N >= 2).
 * @ingroup DynamicObjects
 */
template <typename T, std::size_t N>
class GeometryLib_API DPointFromAngle : public Point<T, N> {
public:
    /**
     * @brief Constructs a dynamic point for 2D space (N = 2) with a raw angle pointer.
     * @param[in] A Pointer to center pivot point.
     * @param[in] B Pointer to reference baseline point.
     * @param[in] angle Pointer to rotation angle scalar.
     * @param[in] inDegrees Whether angle is measured in degrees (default false).
     * @param[in] epsilon Numerical tolerance threshold.
     * @throws std::invalid_argument If any pointer is nullptr.
     */
    template <std::size_t Dim = N, typename = std::enable_if_t<Dim == 2>>
    DPointFromAngle(Point<T, 2>* A, Point<T, 2>* B, const T* angle,
                    bool inDegrees = false, T epsilon = T{1e-9})
        : Point<T, N>(),
          _A(static_cast<Point<T, N>*>(DynamicObj::nullValidate(A))),
          _B(static_cast<Point<T, N>*>(DynamicObj::nullValidate(B))),
          _plane(nullptr),
          _rawAngle(angle),
          _dynAngle(nullptr),
          inDegrees_(inDegrees),
          epsilon_(epsilon)
    {
        if (angle == nullptr) throw std::invalid_argument("Angle pointer cannot be null.");
        DependencyGraph::instance().addDependency(_A, this);
        DependencyGraph::instance().addDependency(_B, this);
        DPointFromAngle::update();
    }

    /**
     * @brief Constructs a dynamic point for 2D space (N = 2) with a dynamic angle number.
     * @param[in] A Pointer to center pivot point.
     * @param[in] B Pointer to reference baseline point.
     * @param[in] angle Pointer to dynamic angle number.
     * @param[in] inDegrees Whether angle is measured in degrees (default false).
     * @param[in] epsilon Numerical tolerance threshold.
     * @throws std::invalid_argument If any pointer is nullptr.
     */
    template <std::size_t Dim = N, typename = std::enable_if_t<Dim == 2>>
    DPointFromAngle(Point<T, 2>* A, Point<T, 2>* B, DNumber<T>* angle,
                    bool inDegrees = false, T epsilon = T{1e-9})
        : Point<T, N>(),
          _A(static_cast<Point<T, N>*>(DynamicObj::nullValidate(A))),
          _B(static_cast<Point<T, N>*>(DynamicObj::nullValidate(B))),
          _plane(nullptr),
          _rawAngle(nullptr),
          _dynAngle(static_cast<DNumber<T>*>(DynamicObj::nullValidate(angle))),
          inDegrees_(inDegrees),
          epsilon_(epsilon)
    {
        DependencyGraph::instance().addDependency(_A, this);
        DependencyGraph::instance().addDependency(_B, this);
        DependencyGraph::instance().addDependency(_dynAngle, this);
        DPointFromAngle::update();
    }

    /**
     * @brief Constructs a dynamic point on an affine plane in N-D space (N >= 2) with a raw angle pointer.
     * @param[in] A Pointer to center pivot point on the plane.
     * @param[in] B Pointer to reference baseline point on the plane.
     * @param[in] plane Pointer to dynamic supporting plane.
     * @param[in] angle Pointer to rotation angle scalar.
     * @param[in] inDegrees Whether angle is measured in degrees (default false).
     * @param[in] epsilon Numerical tolerance threshold.
     * @throws std::invalid_argument If any pointer is nullptr.
     */
    DPointFromAngle(Point<T, N>* A, Point<T, N>* B, DPlaneObj<T, N>* plane,
                    const T* angle, bool inDegrees = false, T epsilon = T{1e-9})
        : Point<T, N>(),
          _A(static_cast<Point<T, N>*>(DynamicObj::nullValidate(A))),
          _B(static_cast<Point<T, N>*>(DynamicObj::nullValidate(B))),
          _plane(static_cast<DPlaneObj<T, N>*>(DynamicObj::nullValidate(plane))),
          _rawAngle(angle),
          _dynAngle(nullptr),
          inDegrees_(inDegrees),
          epsilon_(epsilon)
    {
        if (angle == nullptr) throw std::invalid_argument("Angle pointer cannot be null.");
        DependencyGraph::instance().addDependency(_A, this);
        DependencyGraph::instance().addDependency(_B, this);
        DependencyGraph::instance().addDependency(_plane, this);
        DPointFromAngle::update();
    }

    /**
     * @brief Constructs a dynamic point on an affine plane with a dynamic angle in N-D space (N >= 2).
     * @param[in] A Pointer to center pivot point on the plane.
     * @param[in] B Pointer to reference baseline point on the plane.
     * @param[in] plane Pointer to dynamic supporting plane.
     * @param[in] angle Pointer to dynamic angle number.
     * @param[in] inDegrees Whether angle is measured in degrees (default false).
     * @param[in] epsilon Numerical tolerance threshold.
     * @throws std::invalid_argument If any pointer is nullptr.
     */
    DPointFromAngle(Point<T, N>* A, Point<T, N>* B, DPlaneObj<T, N>* plane,
                    DNumber<T>* angle, bool inDegrees = false, T epsilon = T{1e-9})
        : Point<T, N>(),
          _A(static_cast<Point<T, N>*>(DynamicObj::nullValidate(A))),
          _B(static_cast<Point<T, N>*>(DynamicObj::nullValidate(B))),
          _plane(static_cast<DPlaneObj<T, N>*>(DynamicObj::nullValidate(plane))),
          _rawAngle(nullptr),
          _dynAngle(static_cast<DNumber<T>*>(DynamicObj::nullValidate(angle))),
          inDegrees_(inDegrees),
          epsilon_(epsilon)
    {
        DependencyGraph::instance().addDependency(_A, this);
        DependencyGraph::instance().addDependency(_B, this);
        DependencyGraph::instance().addDependency(_plane, this);
        DependencyGraph::instance().addDependency(_dynAngle, this);
        DPointFromAngle::update();
    }

    /**
     * @brief Recomputes point coordinates from current dependency states.
     */
    void update() override {
        if (!dependenciesExist()) { this->exists_ = false; return; }
        if (!validateGeometry())   { this->exists_ = false; return; }
        try {
            computePoint();
            this->exists_ = true;
        } catch (...) {
            this->exists_ = false;
        }
    }

    /**
     * @brief Sets whether the angle is interpreted in degrees.
     * @param[in] val @c true for degrees, @c false for radians.
     */
    void setInDegrees(bool val) { inDegrees_ = val; update(); }

    /**
     * @brief Checks whether the angle is interpreted in degrees.
     * @return @c true if degrees, @c false if radians.
     */
    bool isInDegrees() const { return inDegrees_; }

    /**
     * @brief Virtual destructor for polymorphic cleanup.
     */
    virtual ~DPointFromAngle() = default;

private:
    Point<T, N>* _A = nullptr;
    Point<T, N>* _B = nullptr;
    DPlaneObj<T, N>* _plane = nullptr;
    const T* _rawAngle = nullptr;
    DNumber<T>* _dynAngle = nullptr;
    bool inDegrees_ = false;
    T epsilon_ = T{1e-9};

    bool dependenciesExist() const {
        if (!_A || !_B || !_A->exists() || !_B->exists()) return false;
        if (_plane && !_plane->exists()) return false;
        if (_dynAngle && !_dynAngle->exists()) return false;
        if (!_dynAngle && !_rawAngle) return false;
        return true;
    }

    bool validateGeometry() const {
        if ((*_B - *_A).square() < epsilon_ * epsilon_) return false;
        if constexpr (N > 2) {
            if (!_plane) return false;
            if (!_plane->isInside(*_A, epsilon_) || !_plane->isInside(*_B, epsilon_)) return false;
        } else {
            if (_plane) {
                if (!_plane->isInside(*_A, epsilon_) || !_plane->isInside(*_B, epsilon_)) return false;
            }
        }
        return true;
    }

    void computePoint() {
        T ang = _dynAngle ? _dynAngle->getValue() : *_rawAngle;
        if constexpr (N == 2) {
            if (_plane) {
                static_cast<Vector<T, 2>&>(*this) = pointFromAngle(*_A, *_B, *_plane, ang, inDegrees_, epsilon_);
            } else {
                static_cast<Vector<T, 2>&>(*this) = pointFromAngle(*_A, *_B, ang, inDegrees_, epsilon_);
            }
        } else {
            static_cast<Vector<T, N>&>(*this) = pointFromAngle(*_A, *_B, *_plane, ang, inDegrees_, epsilon_);
        }
    }
};

} // namespace GeometryLib
