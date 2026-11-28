/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "GeometryLib/dynamic/DSimpleNumber.hpp"
#include <gtest/gtest.h>
#include <GeometryLib/dynamic/Point2D.hpp>
#include <GeometryLib/2-M/2D/Circle2D.hpp>
#include <GeometryLib/2-M/2D/DCircle2D.hpp>
#include <GeometryLib/dynamic/DNumber.hpp>

using namespace GeometryLib;

TEST(Geometry2DTest, Point2D) {
    Point2D<double> p(1.0, 2.0);
    EXPECT_EQ(p.x(), 1.0);
    EXPECT_EQ(p.y(), 2.0);

    p.x() = 3.0;
    EXPECT_EQ(p[0], 3.0);
}

TEST(Geometry2DTest, Circle2D) {
    Circle2D<double> c({1, 1}, 2.0);
    EXPECT_NEAR(c.getRadius(), 2.0, 1e-9);
    EXPECT_EQ(c.getE1()[0], 1.0);
    EXPECT_EQ(c.getE1()[1], 0.0);
}

TEST(Geometry2DTest, DCircle2D) {
    Point2D<double> center(0, 0);
    DSimpleNumber<double> radius;
    radius.setValue(5.0);

    DCircle2D<double> dc(&center, &radius);
    EXPECT_TRUE(dc.exists());
    EXPECT_NEAR(dc.getRadius(), 5.0, 1e-9);

    radius.setValue(10.0);
    dc.update();
    EXPECT_NEAR(dc.getRadius(), 10.0, 1e-9);

    center.x() = 2.0;
    dc.update();
    EXPECT_NEAR(dc.getCenter()[0], 2.0, 1e-9);
}
