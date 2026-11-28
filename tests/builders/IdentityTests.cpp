/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include "GeometryLib/builders/Identity.hpp"

using namespace GeometryLib;

TEST(IdentityGeneratorTest, SquareIdentity) {
    auto m = identityMatrix<double, 3>();

    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            if (i == j) {
                EXPECT_DOUBLE_EQ(m(i, j), 1.0);
            } else {
                EXPECT_DOUBLE_EQ(m(i, j), 0.0);
            }
        }
    }
}

TEST(IdentityGeneratorTest, RectangularIdentity) {
    auto m = identityMatrix<int, 3, 5>(10);

    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 5; ++j) {
            if (i == j) {
                EXPECT_EQ(m(i, j), 10);
            } else {
                EXPECT_EQ(m(i, j), 0);
            }
        }
    }
}

TEST(IdentityGeneratorTest, TallIdentity) {
    auto m = identityMatrix<float, 5, 2>(1.0f);

    for (std::size_t i = 0; i < 5; ++i) {
        for (std::size_t j = 0; j < 2; ++j) {
            if (i == j) {
                EXPECT_FLOAT_EQ(m(i, j), 1.0f);
            } else {
                EXPECT_FLOAT_EQ(m(i, j), 0.0f);
            }
        }
    }
}
