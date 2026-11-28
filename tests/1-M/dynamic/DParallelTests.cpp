/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/1-M/dynamic/DParallelLine.hpp>
#include <GeometryLib/1-M/dynamic/DParallelRay.hpp>
#include <GeometryLib/1-M/dynamic/DParallelSegment.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>

using namespace GeometryLib;

class MockPoint : public Point<double, 2> {
public:
    using Point<double, 2>::Point;
    void setExists(bool exists) { exists_ = exists; }
};

TEST(DParallelTest, LineParallelUpdate) {
    MockPoint s1({0.0, 0.0});
    MockPoint e1({1.0, 1.0});
    DLine<double, 2> refLine(&s1, &e1);
    
    MockPoint s2({1.0, 0.0});
    DParallelLine<double, 2> parLine(&s2, &refLine);
    
    // refLine direction is (1, 1).
    // parLine start is (1, 0).
    // parLine end should be (1+1, 0+1) = (2, 1).
    
    EXPECT_NEAR(parLine.getStart()[0], 1.0, 1e-9);
    EXPECT_NEAR(parLine.getStart()[1], 0.0, 1e-9);
    EXPECT_NEAR(parLine.getEnd()[0], 2.0, 1e-9);
    EXPECT_NEAR(parLine.getEnd()[1], 1.0, 1e-9);
    
    // Move refLine
    e1[0] = 0.0;
    e1[1] = 2.0;
    refLine.update();
    parLine.update();
    
    // refLine direction is (0, 2).
    // parLine start is (1, 0).
    // parLine end should be (1, 2).
    EXPECT_NEAR(parLine.getEnd()[0], 1.0, 1e-9);
    EXPECT_NEAR(parLine.getEnd()[1], 2.0, 1e-9);
    
    // Move parLine start
    s2[0] = -1.0;
    s2[1] = -1.0;
    parLine.update();
    // parLine start is (-1, -1).
    // parLine end should be (-1, -1+2) = (-1, 1).
    EXPECT_NEAR(parLine.getStart()[0], -1.0, 1e-9);
    EXPECT_NEAR(parLine.getEnd()[1], 1.0, 1e-9);
}

TEST(DParallelTest, ExistenceTracking) {
    MockPoint s1({0.0, 0.0});
    MockPoint e1({1.0, 1.0});
    DLine<double, 2> refLine(&s1, &e1);
    
    MockPoint s2({1.0, 0.0});
    DParallelRay<double, 2> parRay(&s2, &refLine);
    EXPECT_TRUE(parRay.exists());
    
    s1.setExists(false);
    refLine.update();
    parRay.update();
    EXPECT_FALSE(parRay.exists());
    
    s1.setExists(true);
    refLine.update();
    parRay.update();
    EXPECT_TRUE(parRay.exists());
    
    s2.setExists(false);
    parRay.update();
    EXPECT_FALSE(parRay.exists());
}
