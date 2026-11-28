/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/1-M/dynamic/DPolarLine.hpp>
#include <GeometryLib/2-M/dynamic/DCircle.hpp>

using namespace GeometryLib;

template <typename T, std::size_t N>
class MockPoint : public Point<T, N> {
public:
    using Point<T, N>::Point;
    void setExists(bool exists) { this->exists_ = exists; }
};

TEST(DPolarLineTest, BasicLifecycleAndUpdate) {
    MockPoint<double, 2> p1({-2.0, 0.0});
    MockPoint<double, 2> p2({2.0, 0.0});
    MockPoint<double, 2> p3({0.0, 2.0});
    DCircle<double, 2> dCircle(&p1, &p2, &p3);

    MockPoint<double, 2> pole({4.0, 0.0});
    DPolarLine<double, 2> polarLine(&dCircle, &pole);

    EXPECT_TRUE(polarLine.exists());
    EXPECT_NEAR(polarLine.getStart()[0], 1.0, 1e-7);
    EXPECT_NEAR(polarLine.getStart()[1], 0.0, 1e-7);

    // 5.9 Move query point along circle plane
    pole = MockPoint<double, 2>({0.0, 4.0});
    polarLine.update();
    EXPECT_TRUE(polarLine.exists());
    EXPECT_NEAR(polarLine.getStart()[0], 0.0, 1e-7);
    EXPECT_NEAR(polarLine.getStart()[1], 1.0, 1e-7);

    // 5.10 Point doesn't exist
    pole.setExists(false);
    polarLine.update();
    EXPECT_FALSE(polarLine.exists());

    // Restore pole, disable circle dependency point
    pole.setExists(true);
    polarLine.update();
    EXPECT_TRUE(polarLine.exists());
    p1.setExists(false);
    dCircle.update();
    polarLine.update();
    EXPECT_FALSE(polarLine.exists());
    p1.setExists(true);
    dCircle.update();
    polarLine.update();
    EXPECT_TRUE(polarLine.exists());

    // 5.12 Move query point to center (0, 0) -> exists becomes false
    pole = MockPoint<double, 2>({0.0, 0.0});
    polarLine.update();
    EXPECT_FALSE(polarLine.exists());
}

TEST(DPolarLineTest, OffPlaneCheck3D) {
    MockPoint<double, 3> p1({-2.0, 0.0, 0.0});
    MockPoint<double, 3> p2({2.0, 0.0, 0.0});
    MockPoint<double, 3> p3({0.0, 2.0, 0.0});
    DCircle<double, 3> dCircle(&p1, &p2, &p3);

    MockPoint<double, 3> pole3d({4.0, 0.0, 0.0});
    DPolarLine<double, 3> polarLine3d(&dCircle, &pole3d);
    EXPECT_TRUE(polarLine3d.exists());

    // 5.13 Move query point off plane
    pole3d = MockPoint<double, 3>({4.0, 0.0, 1.0});
    polarLine3d.update();
    EXPECT_FALSE(polarLine3d.exists());
}

