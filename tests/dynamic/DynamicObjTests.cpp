/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/dynamic/DynamicObj.hpp>

using namespace GeometryLib;

class MockDynamicObj : public DynamicObj {
public:
    void update() override {
        updated_ = true;
    }

    bool isUpdated() const { return updated_; }
    void setExists(bool exists) { exists_ = exists; }

private:
    bool updated_ = false;
};

TEST(DynamicObjTest, InitialState) {
    MockDynamicObj obj;
    EXPECT_TRUE(obj.exists());
    EXPECT_FALSE(obj.isUpdated());
}

TEST(DynamicObjTest, UpdateMethod) {
    MockDynamicObj obj;
    obj.update();
    EXPECT_TRUE(obj.isUpdated());
}

TEST(DynamicObjTest, SetExists) {
    MockDynamicObj obj;
    obj.setExists(false);
    EXPECT_FALSE(obj.exists());
}
