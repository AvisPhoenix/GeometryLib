/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/1-M/dynamic/DLine.hpp>

using namespace GeometryLib;

class MockPoint : public Point<double, 2> {
public:
    using Point<double, 2>::Point;
    void setExists(bool exists) { exists_ = exists; }
};

TEST(DLineTest, ConstructorAndInitialState) {
    MockPoint p1({0.0, 0.0});
    MockPoint p2({1.0, 0.0});
    
    DLine<double, 2> line(&p1, &p2);
    
    EXPECT_TRUE(line.exists());
    EXPECT_EQ(line.getStart(), p1);
    EXPECT_EQ(line.getEnd(), p2);
}

TEST(DLineTest, UpdatePosition) {
    MockPoint p1({0.0, 0.0});
    MockPoint p2({1.0, 0.0});
    
    DLine<double, 2> line(&p1, &p2);
    
    // Change point position
    p1[1] = 2.0;
    line.update();
    
    Vector<double, 2> expected_start({0.0, 2.0});
    EXPECT_EQ(line.getStart(), expected_start);
}

TEST(DLineTest, ExistenceTracking) {
    MockPoint p1({0.0, 0.0});
    MockPoint p2({1.0, 0.0});
    
    DLine<double, 2> line(&p1, &p2);
    
    EXPECT_TRUE(line.exists());
    
    // Mark one point as non-existent
    p1.setExists(false);
    line.update();
    
    EXPECT_FALSE(line.exists());
    
    // Restore point existence
    p1.setExists(true);
    line.update();
    
    EXPECT_TRUE(line.exists());
}

TEST(DLineTest, NullPointerValidation) {
    MockPoint p1({0.0, 0.0});
    
    EXPECT_THROW((DLine<double, 2>(nullptr, &p1)), std::invalid_argument);
    EXPECT_THROW((DLine<double, 2>(&p1, nullptr)), std::invalid_argument);
}
