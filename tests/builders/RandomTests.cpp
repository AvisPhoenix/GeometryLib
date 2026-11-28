/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include "GeometryLib/builders/Random.hpp"
#include <random>

using namespace GeometryLib;

TEST(RandomGeneratorTest, RandomVectorGeneration) {
    std::mt19937 engine(12345); // Fixed seed for reproducibility
    std::uniform_real_distribution<double> dist(0.0, 1.0);

    auto v = randomVector<double, 3>(dist, engine);

    for (std::size_t i = 0; i < 3; ++i) {
        EXPECT_GE(v[i], 0.0);
        EXPECT_LE(v[i], 1.0);
    }
}

TEST(RandomGeneratorTest, RandomMatrixGeneration) {
    std::mt19937 engine(54321);
    std::uniform_int_distribution<int> dist(1, 100);

    auto m = randomMatrix<int, 2, 2>(dist, engine);

    for (std::size_t i = 0; i < 2; ++i) {
        for (std::size_t j = 0; j < 2; ++j) {
            EXPECT_GE(m(i, j), 1);
            EXPECT_LE(m(i, j), 100);
        }
    }
}

TEST(RandomGeneratorTest, DifferentTypes) {
    std::mt19937 engine(42);
    std::normal_distribution<float> dist(0.0f, 1.0f);

    auto v = randomVector<float, 5>(dist, engine);
    auto m = randomMatrix<float, 3, 3>(dist, engine);

    // Basic check that it works without crashing and produces some values
    EXPECT_EQ(v.size(), 5);
}
