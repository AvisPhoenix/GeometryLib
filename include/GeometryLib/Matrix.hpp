/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Matrix.hpp
 * @brief Fixed-size generic matrix representation, transformations, and linear algebra operations.
 * @ingroup Core
 */

#include "Vector.hpp"
#include <array>
#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <thread>
#include <vector>
#include <numeric>
#include "Config.hpp"

namespace GeometryLib {

/**
 * @brief Fixed-size @p Rows by @p Cols dimensional matrix.
 * @details Implemented with contiguous row-major @c std::array storage. Supports standard matrix
 *          arithmetic, matrix-vector multiplication, parallel block multiplication, transposition,
 *          norms, and recursive determinant evaluation.
 * @tparam T Floating-point or arithmetic scalar type satisfying the @ref Real concept.
 * @tparam Rows Number of rows.
 * @tparam Cols Number of columns.
 * @ingroup Core
 */
template <Real T, std::size_t Rows, std::size_t Cols>
class GeometryLib_API Matrix {
public:
    /**
     * @brief Underlying container type storing matrix elements in row-major order.
     */
    using Storage = std::array<T, Rows * Cols>;

    /**
     * @brief Default constructor initializing all matrix elements to zero.
     */
    Matrix() { data.fill(T{}); }

    /**
     * @brief Accesses the element at the specified row and column.
     * @param[in] r Row index (\f$ 0 \le r < \text{Rows} \f$).
     * @param[in] c Column index (\f$ 0 \le c < \text{Cols} \f$).
     * @return Reference to the element at \f$(r, c)\f$.
     */
    T& operator()(std::size_t r, std::size_t c) { return data[r * Cols + c]; }

    /**
     * @brief Accesses the element at the specified row and column (const overload).
     * @param[in] r Row index (\f$ 0 \le r < \text{Rows} \f$).
     * @param[in] c Column index (\f$ 0 \le c < \text{Cols} \f$).
     * @return Const reference to the element at \f$(r, c)\f$.
     */
    const T& operator()(std::size_t r, std::size_t c) const { return data[r * Cols + c]; }

    /**
     * @brief Copy assignment operator from another matrix of identical dimensions.
     * @param[in] other Source matrix.
     * @return Reference to this matrix.
     */
    Matrix& operator=(const Matrix& other) {
        if (this != &other) data = other.data;
        return *this;
    }

    /**
     * @brief Dimension-adapting assignment operator.
     * @details Copies elements where row index \f$ < \text{OR} \f$ and column index \f$ < \text{OC} \f$,
     *          filling any other positions with zero.
     * @tparam OR Row count of source matrix.
     * @tparam OC Column count of source matrix.
     * @param[in] other Source matrix of dimensions @p OR x @p OC.
     * @return Reference to this matrix.
     */
    template <std::size_t OR, std::size_t OC>
    Matrix& operator=(const Matrix<T, OR, OC>& other) {
        for (std::size_t i = 0; i < Rows; ++i)
            for (std::size_t j = 0; j < Cols; ++j)
                (*this)(i, j) = (i < OR && j < OC) ? other(i, j) : T{0};
        return *this;
    }

    /**
     * @brief Equality comparison operator.
     * @param[in] other Matrix to compare against.
     * @return @c true if all corresponding entries are equal, @c false otherwise.
     */
    bool operator==(const Matrix& other) const { return data == other.data; }

    /**
     * @brief Inequality comparison operator.
     * @param[in] other Matrix to compare against.
     * @return @c true if any corresponding entry differs, @c false otherwise.
     */
    bool operator!=(const Matrix& other) const { return !(*this == other); }

    /**
     * @brief Component-wise matrix addition: \f$ C_{ij} = A_{ij} + B_{ij} \f$.
     * @param[in] other Matrix to add.
     * @return Sum matrix.
     */
    Matrix operator+(const Matrix& other) const {
        Matrix res;
        std::transform(data.begin(), data.end(), other.data.begin(), res.data.begin(), std::plus<T>());
        return res;
    }

    /**
     * @brief Component-wise matrix subtraction: \f$ C_{ij} = A_{ij} - B_{ij} \f$.
     * @param[in] other Matrix to subtract.
     * @return Difference matrix.
     */
    Matrix operator-(const Matrix& other) const {
        Matrix res;
        std::transform(data.begin(), data.end(), other.data.begin(), res.data.begin(), std::minus<T>());
        return res;
    }

    /**
     * @brief Sequential matrix multiplication: \f$ C = A \times B \f$.
     * @details Evaluates the standard algebraic inner product:
     *          \f[
     *          C_{ij} = \sum_{k=0}^{\text{Cols}-1} A_{ik} B_{kj}
     *          \f]
     * @tparam OtherCols Number of columns in matrix @p other.
     * @param[in] other Right-hand multiplicand matrix of dimension \f$ \text{Cols} \times \text{OtherCols} \f$.
     * @return Product matrix of dimension \f$ \text{Rows} \times \text{OtherCols} \f$.
     */
    template <std::size_t OtherCols>
    Matrix<T, Rows, OtherCols> operator*(const Matrix<T, Cols, OtherCols>& other) const {
        Matrix<T, Rows, OtherCols> res;
        T val = 0;
        for (std::size_t i = 0; i < Rows; ++i) {
            for (std::size_t k = 0; k < Cols; ++k) {
                val = (*this)(i, k);
                for (std::size_t j = 0; j < OtherCols; ++j) res(i, j) += val * other(k, j);
            }
        }
        return res;
    }

    /**
     * @brief Multi-threaded block matrix multiplication.
     * @details Partitions row and column blocks across worker threads for large matrices.
     * @tparam OtherCols Number of columns in matrix @p other.
     * @param[in] other Right-hand multiplicand matrix.
     * @param[in] threads Number of threads to utilize (0 uses @c std::thread::hardware_concurrency()).
     * @return Product matrix of dimension \f$ \text{Rows} \times \text{OtherCols} \f$.
     */
    template <std::size_t OtherCols>
    Matrix<T, Rows, OtherCols> multiplyT(const Matrix<T, Cols, OtherCols>& other, unsigned int threads = 0) const {
        Matrix<T, Rows, OtherCols> res;
        unsigned int n = (threads == 0) ? std::thread::hardware_concurrency() : threads;
        parallelMultiply(other, res, (n == 0) ? 1 : n);
        return res;
    }

    /**
     * @brief Multiplies all matrix entries by a scalar factor.
     * @param[in] scalar Scalar multiplier.
     * @return Scaled matrix.
     */
    Matrix operator*(T scalar) const {
        Matrix res;
        std::transform(data.begin(), data.end(), res.data.begin(), [scalar](T val) { return val * scalar; });
        return res;
    }

    /**
     * @brief Multiplies matrix by a column vector: \f$ \mathbf{y} = A \mathbf{v} \f$.
     * @param[in] v Input vector of dimension @p Cols.
     * @return Output vector of dimension @p Rows.
     */
    Vector<T, Rows> operator*(const Vector<T, Cols>& v) const {
        Vector<T, Rows> res;
        for (std::size_t i = 0; i < Rows; ++i) {
            T sum = T{0};
            for (std::size_t j = 0; j < Cols; j++) sum += (*this)(i, j) * v[j];
            res[i] = sum;
        }
        return res;
    }

    /**
     * @brief Extracts the specified row as a Vector.
     * @param[in] i Row index (\f$ 0 \le i < \text{Rows} \f$).
     * @return Vector of dimension @p Cols containing the row components.
     */
    Vector<T, Cols> row(std::size_t i) const {
        Vector<T, Cols> v;
        for (std::size_t j = 0; j < Cols; j++) v[j] = (*this)(i, j);
        return v;
    }

    /**
     * @brief Extracts the specified column as a Vector.
     * @param[in] i Column index (\f$ 0 \le i < \text{Cols} \f$).
     * @return Vector of dimension @p Rows containing the column components.
     */
    Vector<T, Rows> column(std::size_t i) const {
        Vector<T, Rows> v;
        for (std::size_t j = 0; j < Rows; j++) v[j] = (*this)(j, i);
        return v;
    }

    /**
     * @brief Sets the components of the specified row from a Vector of matching dimension.
     * @param[in] v Vector of dimension @p Cols containing the new row values.
     * @param[in] i Target row index.
     */
    void setRow(const Vector<T, Cols>& v, std::size_t i) {
        for (std::size_t j = 0; j < Cols; j++) (*this)(i, j) = v[j];
    }

    /**
     * @brief Sets the components of the specified row with dimension adaptation.
     * @details Fills trailing components with zero if \f$ N < \text{Cols} \f$.
     * @tparam N Dimension of the input vector.
     * @param[in] v Vector containing the new row values.
     * @param[in] i Target row index.
     */
    template <std::size_t N>
    void setRow(const Vector<T, N>& v, std::size_t i) {
        for (std::size_t j = 0; j < Cols; j++) (*this)(i, j) = (j < N) ? v[j] : T{0};
    }

    /**
     * @brief Sets the components of the specified column from a Vector of matching dimension.
     * @param[in] v Vector of dimension @p Rows containing the new column values.
     * @param[in] i Target column index.
     */
    void setColumn(const Vector<T, Rows>& v, std::size_t i) {
        for (std::size_t j = 0; j < Rows; j++) (*this)(j, i) = v[j];
    }

    /**
     * @brief Sets the components of the specified column with dimension adaptation.
     * @details Fills trailing components with zero if \f$ N < \text{Rows} \f$.
     * @tparam N Dimension of the input vector.
     * @param[in] v Vector containing the new column values.
     * @param[in] i Target column index.
     */
    template <std::size_t N>
    void setColumn(const Vector<T, N>& v, std::size_t i) {
        for (std::size_t j = 0; j < Rows; j++) (*this)(j, i) = (j < N) ? v[j] : T{0};
    }

    /**
     * @brief Computes the transpose of the matrix: \f$ A^T_{ij} = A_{ji} \f$.
     * @return Transposed matrix of dimension \f$ \text{Cols} \times \text{Rows} \f$.
     */
    Matrix<T, Cols, Rows> transpose() const {
        Matrix<T, Cols, Rows> res;
        for (std::size_t i = 0; i < Rows; ++i)
            for (std::size_t j = 0; j < Cols; ++j)
                res(j, i) = (*this)(i, j);
        return res;
    }

    /**
     * @brief Computes the entrywise L1 norm of the matrix.
     * @details Sum of the absolute values of all elements:
     *          \f[
     *          \|A\|_1 = \sum_{i,j} |A_{ij}|
     *          \f]
     * @return Entrywise L1 norm scalar.
     */
    T norm1() const {
        return std::accumulate(data.begin(), data.end(), T{0}, [](T sum, T val) { return sum + std::abs(val); });
    }

    /**
     * @brief Computes the Frobenius (L2) norm of the matrix.
     * @details Evaluates:
     *          \f[
     *          \|A\|_F = \sqrt{\sum_{i,j} A_{ij}^2}
     *          \f]
     * @return Frobenius norm as a @c double.
     */
    double norm2() const {
        T sum = std::accumulate(data.begin(), data.end(), T{0}, [](T sum, T val) { return sum + val * val; });
        return std::sqrt(static_cast<double>(sum));
    }

    /**
     * @brief Computes the determinant of the matrix.
     * @details Evaluated recursively via Laplace minor expansion for dimensions \f$ \le 4 \f$,
     *          and via Gaussian elimination with partial pivoting (LU decomposition, \f$ O(N^3) \f$)
     *          for dimensions \f$ \ge 5 \f$. Requires a square matrix (\f$ \text{Rows} == \text{Cols} \f$).
     * @return Determinant scalar.
     */
    T det() const {
        static_assert(Rows == Cols, "Determinant only for square matrices");
        if constexpr (Rows <= 4) {
            std::array<std::size_t, Rows> cols;
            for (std::size_t i = 0; i < Rows; ++i) cols[i] = i;
            return calculate_det_recursive<Rows>(*this, 0, cols);
        } else {
            return calculate_det_lu();
        }
    }

private:
    Storage data; ///< Contiguous array holding row-major matrix entries.

    template <std::size_t OtherCols>
    void parallelMultiply(const Matrix<T, Cols, OtherCols>& other, Matrix<T, Rows, OtherCols>& res, unsigned int n) const {
        std::vector<std::thread> workers;
        unsigned int rn = static_cast<unsigned int>(std::sqrt(n));
        if (rn == 0) rn = 1;
        unsigned int cn = n / rn;
        std::size_t r_chunk = (Rows + rn - 1) / rn;
        std::size_t c_chunk = (OtherCols + cn - 1) / cn;
        for (unsigned int r = 0; r < rn; ++r) {
            for (unsigned int c = 0; c < cn; ++c) {
                launchBlockWorker(other, res, r * r_chunk, std::min((r + 1) * r_chunk, Rows),
                                  c * c_chunk, std::min((c + 1) * c_chunk, OtherCols), workers);
            }
        }
        for (auto& w : workers) w.join();
    }

    template <std::size_t OtherCols>
    void launchBlockWorker(const Matrix<T, Cols, OtherCols>& other, Matrix<T, Rows, OtherCols>& res, std::size_t rs, std::size_t re, std::size_t cs, std::size_t ce, std::vector<std::thread>& workers) const {
        if (rs < Rows && cs < OtherCols) {
            workers.emplace_back([this, &other, &res, rs, re, cs, ce]() {
                this->multiplyWorker(other, res, rs, re, cs, ce);
            });
        }
    }

    template <std::size_t OtherCols>
    void multiplyWorker(const Matrix<T, Cols, OtherCols>& other, Matrix<T, Rows, OtherCols>& res, std::size_t rs, std::size_t re, std::size_t cs, std::size_t ce) const {
        for (std::size_t i = rs; i < re; ++i) multiplyRow(other, res, i, cs, ce);
    }

    template <std::size_t OtherCols>
    void multiplyRow(const Matrix<T, Cols, OtherCols>& other, Matrix<T, Rows, OtherCols>& res, std::size_t i, std::size_t cs, std::size_t ce) const {
        for (std::size_t k = 0; k < Cols; ++k) {
            T val = (*this)(i, k);
            for (std::size_t j = cs; j < ce; ++j) res(i, j) += val * other(k, j);
        }
    }

    template <std::size_t K>
    static T calculate_det_recursive(const Matrix<T, Rows, Cols>& m, std::size_t r, std::array<std::size_t, K> c) {
        if constexpr (K == 1) return m(r, c[0]);
        else if constexpr (K == 2) return m(r, c[0]) * m(r + 1, c[1]) - m(r, c[1]) * m(r + 1, c[0]);
        else {
            T d = T{0};
            for (std::size_t j = 0; j < K; ++j) {
                std::array<std::size_t, K - 1> minor;
                for (std::size_t k = 0, i = 0; k < K; ++k) if (k != j) minor[i++] = c[k];
                T term = m(r, c[j]) * calculate_det_recursive<K - 1>(m, r + 1, minor);
                d += (j % 2) ? -term : term;
            }
            return d;
        }
    }

    T calculate_det_lu() const {
        using CalcType = std::conditional_t<std::is_floating_point_v<T>, T, double>;
        Matrix<CalcType, Rows, Cols> A;
        for (std::size_t i = 0; i < Rows; ++i) {
            for (std::size_t j = 0; j < Cols; ++j) {
                A(i, j) = static_cast<CalcType>((*this)(i, j));
            }
        }

        CalcType det_sign = CalcType{1};
        for (std::size_t k = 0; k < Rows; ++k) {
            std::size_t pivot = k;
            CalcType max_val = std::abs(A(k, k));
            for (std::size_t i = k + 1; i < Rows; ++i) {
                CalcType val = std::abs(A(i, k));
                if (val > max_val) {
                    max_val = val;
                    pivot = i;
                }
            }

            if (max_val <= static_cast<CalcType>(1e-15)) {
                return T{0};
            }

            if (pivot != k) {
                for (std::size_t j = 0; j < Cols; ++j) {
                    std::swap(A(k, j), A(pivot, j));
                }
                det_sign = -det_sign;
            }

            CalcType pivot_val = A(k, k);
            for (std::size_t i = k + 1; i < Rows; ++i) {
                CalcType factor = A(i, k) / pivot_val;
                for (std::size_t j = k + 1; j < Cols; ++j) {
                    A(i, j) -= factor * A(k, j);
                }
            }
        }

        CalcType d = det_sign;
        for (std::size_t k = 0; k < Rows; ++k) {
            d *= A(k, k);
        }

        if constexpr (std::is_integral_v<T>) {
            return static_cast<T>(std::round(d));
        } else {
            return static_cast<T>(d);
        }
    }
};

} // namespace GeometryLib
