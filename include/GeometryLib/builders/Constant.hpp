/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Constant.hpp
 * @brief Constant vector and matrix generator functions.
 * @ingroup Builders
 */

#include "../Vector.hpp"
#include "../Matrix.hpp"
#include "../Config.hpp"
#include <algorithm>

namespace GeometryLib {

/**
 * @brief Generates a Vector with all elements set to a constant value.
 * @details Populates an N-dimensional @ref Vector such that each component equals @p value.
 * @tparam T Arithmetic scalar element type.
 * @tparam N Spatial dimension of the vector.
 * @param[in] value The scalar value with which to populate every component.
 * @return Vector<T, N> Vector populated with the specified constant value.
 */
template <typename T, std::size_t N>
GeometryLib_API Vector<T, N> constantVector(T value) {
    Vector<T, N> v;
    for (std::size_t i = 0; i < N; ++i) {
        v[i] = value;
    }
    return v;
}

/**
 * @brief Generates a Matrix with all entries set to a constant value.
 * @details Populates an (Rows x Cols) @ref Matrix such that entry (i, j) equals @p value for all i, j.
 * @tparam T Arithmetic scalar element type.
 * @tparam Rows The number of rows in the matrix.
 * @tparam Cols The number of columns in the matrix.
 * @param[in] value The scalar value with which to populate every entry.
 * @return Matrix<T, Rows, Cols> Matrix populated with the specified constant value.
 */
template <typename T, std::size_t Rows, std::size_t Cols>
GeometryLib_API Matrix<T, Rows, Cols> constantMatrix(T value) {
    Matrix<T, Rows, Cols> m;
    for (std::size_t i = 0; i < Rows; ++i) {
        for (std::size_t j = 0; j < Cols; ++j) {
            m(i, j) = value;
        }
    }
    return m;
}

} // namespace GeometryLib
