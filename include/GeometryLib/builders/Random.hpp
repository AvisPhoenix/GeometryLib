/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

/**
 * @file Random.hpp
 * @brief Random vector and matrix generation utilities.
 * @ingroup Builders
 */

#include "../Vector.hpp"
#include "../Matrix.hpp"
#include "../Config.hpp"
#include <random>

namespace GeometryLib {

/**
 * @brief Generates an N-dimensional Vector populated with pseudo-random elements.
 * @details Evaluates the provided random distribution across all N coordinate components.
 * @tparam T Arithmetic scalar element type.
 * @tparam N Spatial dimension of the vector.
 * @tparam Distribution Random number distribution type satisfying standard C++ distribution concepts (e.g. `std::uniform_real_distribution<T>`).
 * @tparam Engine Random number engine type satisfying standard C++ UniformRandomBitGenerator (e.g. `std::mt19937`).
 * @param[in,out] dist Distribution instance specifying the sample domain and characteristics.
 * @param[in,out] engine Random engine providing pseudo-random entropy.
 * @return Vector<T, N> Vector initialized with random values sampled from @p dist.
 */
template <typename T, std::size_t N, typename Distribution, typename Engine>
GeometryLib_API Vector<T, N> randomVector(Distribution& dist, Engine& engine) {
    Vector<T, N> v;
    for (std::size_t i = 0; i < N; ++i) {
        v[i] = static_cast<T>(dist(engine));
    }
    return v;
}

/**
 * @brief Generates an (Rows x Cols) Matrix populated with pseudo-random elements.
 * @details Evaluates the provided random distribution across all matrix entries in row-major order.
 * @tparam T Arithmetic scalar element type.
 * @tparam Rows The number of rows in the matrix.
 * @tparam Cols The number of columns in the matrix.
 * @tparam Distribution Random number distribution type (e.g. `std::uniform_real_distribution<T>`).
 * @tparam Engine Random number engine type (e.g. `std::mt19937`).
 * @param[in,out] dist Distribution instance specifying the sample domain.
 * @param[in,out] engine Random engine providing pseudo-random entropy.
 * @return Matrix<T, Rows, Cols> Matrix initialized with random values sampled from @p dist.
 */
template <typename T, std::size_t Rows, std::size_t Cols, typename Distribution, typename Engine>
GeometryLib_API Matrix<T, Rows, Cols> randomMatrix(Distribution& dist, Engine& engine) {
    Matrix<T, Rows, Cols> m;
    for (std::size_t i = 0; i < Rows; ++i) {
        for (std::size_t j = 0; j < Cols; ++j) {
            m(i, j) = static_cast<T>(dist(engine));
        }
    }
    return m;
}

} // namespace GeometryLib
