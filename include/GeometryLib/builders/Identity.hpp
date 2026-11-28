/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Identity.hpp
 * @brief Identity and diagonal matrix generator helper.
 * @ingroup Builders
 */

#include "../Matrix.hpp"
#include "../Config.hpp"

namespace GeometryLib {

/**
 * @brief Generates an identity matrix or rectangular matrix with a constant main diagonal.
 * @details Creates an instance of @ref Matrix with diagonal elements initialized to @p value
 *          and off-diagonal elements set to zero. Supports both square and rectangular dimensions.
 * @tparam T Arithmetic scalar element type.
 * @tparam Rows The number of rows in the matrix.
 * @tparam Cols The number of columns in the matrix (defaults to @p Rows for square matrices).
 * @param[in] value The scalar value to assign along the main diagonal (defaults to 1).
 * @return Matrix<T, Rows, Cols> The generated identity or scaled diagonal matrix.
 */
template <typename T, std::size_t Rows, std::size_t Cols = Rows>
GeometryLib_API Matrix<T, Rows, Cols> identityMatrix(T value = T{1}) {
    Matrix<T, Rows, Cols> m;
    std::size_t minDim = std::min(Rows, Cols);
    for (std::size_t i = 0; i < minDim; ++i) {
        m(i, i) = value;
    }
    return m;
}

} // namespace GeometryLib
