/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Vector.hpp
 * @brief High-performance N-dimensional geometric vector representation.
 * @ingroup Core
 */

#include <array>
#include <cmath>
#include <numeric>
#include <algorithm>
#include "Config.hpp"

namespace GeometryLib {

/**
 * @brief Represents a fixed-size N-dimensional geometric vector.
 * @details Implemented as a contiguous, stack-allocated @c std::array supporting standard
 *          vector space operations, normalization, L1/L2 norms, and geometric alignment tests.
 * @tparam T Floating-point or arithmetic scalar type satisfying the @ref Real concept.
 * @tparam N Spatial dimension (must be non-zero).
 * @ingroup Core
 */
template <Real T, std::size_t N>
class GeometryLib_API Vector {
public:
    /**
     * @brief Underlying container type storing the vector coordinates.
     */
    using Storage = std::array<T, N>;
    
    /**
     * @brief Default constructor initializing all vector components to zero.
     */
    Vector() { data.fill(T{}); }

    /**
     * @brief Constructs a vector from an existing std::array of coordinates.
     * @param[in] storage Coordinate array of size @p N.
     */
    explicit Vector(const Storage& storage) : data(storage) {}

    /**
     * @brief Constructs a vector from an initializer list of scalar components.
     * @details If the initializer list contains fewer than @p N elements, the remaining
     *          components are padded with zero. If it contains more, extra elements are ignored.
     * @param[in] list Initializer list of coordinates.
     */
    Vector(std::initializer_list<T> list) {
        std::copy_n(list.begin(), std::min(list.size(), N), data.begin());
        if (list.size() < N) std::fill(data.begin() + list.size(), data.end(), T{});
    }

    /**
     * @brief Accesses the vector coordinate at the specified index.
     * @param[in] i Coordinate index (\f$ 0 \le i < N \f$).
     * @return Reference to the scalar component at index @p i.
     */
    T& operator[](std::size_t i) { return data[i]; }

    /**
     * @brief Accesses the vector coordinate at the specified index (const overload).
     * @param[in] i Coordinate index (\f$ 0 \le i < N \f$).
     * @return Const reference to the scalar component at index @p i.
     */
    const T& operator[](std::size_t i) const { return data[i]; }

    /**
     * @brief Copy assignment operator from another vector of matching dimension.
     * @param[in] other Source vector.
     * @return Reference to this vector.
     */
    Vector& operator=(const Vector& other) {
        if (this != &other) data = other.data;
        return *this;
    }

    /**
     * @brief Dimension-adapting assignment operator.
     * @details Copies up to \f$ \min(N, M) \f$ components from @p other and pads
     *          remaining components with zero if \f$ M < N \f$.
     * @tparam M Spatial dimension of the source vector.
     * @param[in] other Source vector of dimension @p M.
     * @return Reference to this vector.
     */
    template <std::size_t M>
    Vector& operator=(const Vector<T, M>& other) {
        for (std::size_t i = 0; i < N; ++i) {
            data[i] = (i < M) ? other[i] : T{0};
        }
        return *this;
    }

    /**
     * @brief Normalizes the vector in-place to unit Euclidean length (\f$ \|\mathbf{v}\|_2 = 1 \f$).
     * @details If the vector has zero length, no modification is performed to avoid division by zero.
     */
    void normalize() {
        T norm = norm2();
        if (norm != T{0}){
            for (std::size_t i = 0; i < N; ++i) {
                data[i] = data[i] / norm;
            }
        }
    }

    /**
     * @brief Equality comparison operator.
     * @param[in] other Vector to compare against.
     * @return @c true if all corresponding components are equal, @c false otherwise.
     */
    bool operator==(const Vector& other) const { return data == other.data; }

    /**
     * @brief Inequality comparison operator.
     * @param[in] other Vector to compare against.
     * @return @c true if any corresponding components differ, @c false otherwise.
     */
    bool operator!=(const Vector& other) const { return !(*this == other); }

    /**
     * @brief Component-wise vector addition: \f$ \mathbf{r}_i = \mathbf{u}_i + \mathbf{v}_i \f$.
     * @param[in] other Vector to add.
     * @return Resulting sum vector.
     */
    Vector operator+(const Vector& other) const {
        Vector res;
        std::transform(data.begin(), data.end(), other.data.begin(), res.data.begin(), std::plus<T>());
        return res;
    }

    /**
     * @brief Component-wise vector subtraction: \f$ \mathbf{r}_i = \mathbf{u}_i - \mathbf{v}_i \f$.
     * @param[in] other Vector to subtract.
     * @return Resulting difference vector.
     */
    Vector operator-(const Vector& other) const {
        Vector res;
        std::transform(data.begin(), data.end(), other.data.begin(), res.data.begin(), std::minus<T>());
        return res;
    }

    /**
     * @brief Computes the Euclidean inner (dot) product with another vector.
     * @details Evaluates the summation:
     *          \f[
     *          \mathbf{u} \cdot \mathbf{v} = \sum_{i=0}^{N-1} u_i v_i
     *          \f]
     * @param[in] other Vector to take dot product with.
     * @return Inner product scalar.
     */
    T operator*(const Vector& other) const {
        return std::inner_product(data.begin(), data.end(), other.data.begin(), T{0});
    }

    /**
     * @brief Multiplies all components of the vector by a scalar value.
     * @param[in] scalar Scalar multiplier.
     * @return Scaled vector.
     */
    Vector operator*(T scalar) const {
        Vector res;
        std::transform(data.begin(), data.end(), res.data.begin(), [scalar](T val) { return val * scalar; });
        return res;
    }

    /**
     * @brief Divides all components of the vector by a scalar value.
     * @param[in] scalar Scalar divisor.
     * @return Scaled vector.
     */
    Vector operator/(T scalar) const {
        Vector res;
        std::transform(data.begin(), data.end(), res.data.begin(), [scalar](T val) { return val / scalar; });
        return res;
    }

    /**
     * @brief Projects the vector into an M-dimensional space.
     * @details Copies the first \f$ \min(N, M) \f$ components, zero-padding the rest if \f$ M > N \f$.
     * @tparam M Target spatial dimension.
     * @return Projected vector of dimension @p M.
     */
    template <std::size_t M>
    Vector<T, M> project() const {
        Vector<T, M> res;
        std::copy_n(data.begin(), std::min(N, M), &res[0]);
        return res;
    }

    /**
     * @brief Computes the L1 (Manhattan) norm of the vector.
     * @details Evaluates:
     *          \f[
     *          \|\mathbf{v}\|_1 = \sum_{i=0}^{N-1} |v_i|
     *          \f]
     * @return L1 norm scalar.
     */
    T norm1() const {
        return std::accumulate(data.begin(), data.end(), T{0}, [](T sum, T val) { return sum + std::abs(val); });
    }

    /**
     * @brief Computes the Euclidean L2 norm of the vector.
     * @details Evaluates:
     *          \f[
     *          \|\mathbf{v}\|_2 = \sqrt{\sum_{i=0}^{N-1} v_i^2}
     *          \f]
     * @return Euclidean magnitude as a @c double.
     */
    double norm2() const { return std::sqrt(static_cast<double>(square())); }

    /**
     * @brief Computes the squared Euclidean norm (\f$ \|\mathbf{v}\|_2^2 \f$).
     * @details Equivalent to the self dot product \f$ \mathbf{v} \cdot \mathbf{v} \f$.
     * @return Squared norm scalar.
     */
    T square() const { return (*this) * (*this); }

    /**
     * @brief Determines whether this vector is parallel or anti-parallel to another vector.
     * @details Checks the Cauchy-Schwarz equality \f$ (\mathbf{u} \cdot \mathbf{v})^2 = \|\mathbf{u}\|^2 \|\mathbf{v}\|^2 \f$
     *          within numerical tolerance @p epsilon.
     * @param[in] other Vector to compare against.
     * @param[in] epsilon Numerical tolerance threshold (default: 1e-12).
     * @return @c true if vectors are parallel or anti-parallel, @c false otherwise.
     */
    bool isParallel(const Vector& other, double epsilon = 1e-12) const {
        T dot = (*this) * other;
        T sq1 = square();
        T sq2 = other.square();
        if (sq1 < static_cast<T>(epsilon) || sq2 < static_cast<T>(epsilon)) return true;
        return std::abs(static_cast<double>(dot) * dot - static_cast<double>(sq1) * sq2) < epsilon * (static_cast<double>(sq1) * sq2 + 1e-15);
    }

    /**
     * @brief Determines whether this vector points in the same direction as another vector.
     * @details Requires both parallelism and a strictly positive dot product (\f$ \mathbf{u} \cdot \mathbf{v} > 0 \f$).
     * @param[in] other Vector to compare against.
     * @param[in] epsilon Numerical tolerance threshold (default: 1e-12).
     * @return @c true if vectors point in the same direction, @c false otherwise.
     */
    bool isSameDirection(const Vector& other, double epsilon = 1e-12) const {
        T sq1 = square();
        T sq2 = other.square();
        if (sq1 < static_cast<T>(epsilon) || sq2 < static_cast<T>(epsilon)) return true;
        T dot = (*this) * other;
        if (dot <= T{0}) return false;
        return std::abs(static_cast<double>(dot) * dot - static_cast<double>(sq1) * sq2) < epsilon * (static_cast<double>(sq1) * sq2 + 1e-15);
    }

    /**
     * @brief Returns the spatial dimension @p N of the vector.
     * @return Number of components (@p N).
     */
    std::size_t size() const { return N; }

    /**
     * @brief Provides direct read-only access to the internal coordinate array.
     * @return Const reference to the underlying @c std::array.
     */
    const Storage& get_data() const { return data; }

private:
    Storage data; ///< Contiguous array holding coordinate components.
};

} // namespace GeometryLib
