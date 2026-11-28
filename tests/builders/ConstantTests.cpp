/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include "GeometryLib/builders/Constant.hpp"

using namespace GeometryLib;

TEST(ConstantGeneratorTest, ConstantVectorGeneration) {
    auto v = constantVector<double, 3>(5.5);

    for (std::size_t i = 0; i < 3; ++i) {
        EXPECT_DOUBLE_EQ(v[i], 5.5);
    }
}

TEST(ConstantGeneratorTest, ConstantMatrixGeneration) {
    auto m = constantMatrix<int, 2, 3>(42);

    for (std::size_t i = 0; i < 2; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            EXPECT_EQ(m(i, j), 42);
        }
    }
}

TEST(ConstantGeneratorTest, ZeroInitialization) {
    auto v = constantVector<float, 5>(0.0f);
    for (std::size_t i = 0; i < 5; ++i) {
        EXPECT_FLOAT_EQ(v[i], 0.0f);
    }
}
