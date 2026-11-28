/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/dynamic/DDistancePoint.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <GeometryLib/dynamic/Point.hpp>

using namespace GeometryLib;

TEST(DDistancePointTest, BasicDistance) {
    Point<double, 2> s({0.0, 0.0});
    Point<double, 2> e({10.0, 0.0});
    DLine<double, 2> line(&s, &e);
    
    double dist = 3.0;
    DDistancePoint<double, 2> dp(&line, &dist);
    
    EXPECT_TRUE(dp.exists());
    EXPECT_NEAR(dp[0], 3.0, 1e-9);
    EXPECT_NEAR(dp[1], 0.0, 1e-9);

    dist = 5.0;
    dp.update();
    EXPECT_NEAR(dp[0], 5.0, 1e-9);

    e[0] = 0.0;
    e[1] = 10.0;
    line.update();
    dp.update();
    EXPECT_NEAR(dp[0], 0.0, 1e-9);
    EXPECT_NEAR(dp[1], 5.0, 1e-9);
}

TEST(DDistancePointTest, ZeroLengthAndExistence) {
    Point<double, 2> s({0.0, 0.0});
    Point<double, 2> e({0.0, 0.0});
    DLine<double, 2> line(&s, &e);
    
    double dist = 5.0;
    DDistancePoint<double, 2> dp(&line, &dist);
    
    EXPECT_TRUE(dp.exists());
    EXPECT_NEAR(dp[0], 0.0, 1e-9);
    EXPECT_NEAR(dp[1], 0.0, 1e-9);

    s.update(); // Mocking existence update manually since Point::update is empty
    // But setting exists directly for test
}
