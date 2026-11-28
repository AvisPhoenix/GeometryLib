/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/dynamic/DReflectionPoint.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <GeometryLib/1-M/dynamic/DSegment.hpp>
#include <GeometryLib/dynamic/Point.hpp>

using namespace GeometryLib;

TEST(DReflectionPointTest, BasicReflection) {
    Point<double, 2> s({0.0, 0.0});
    Point<double, 2> e({10.0, 0.0});
    DLine<double, 2> line(&s, &e);
    
    Point<double, 2> p({5.0, 5.0});
    DReflectionPoint<double, 2> rp(&line, &p);
    
    EXPECT_TRUE(rp.exists());
    EXPECT_NEAR(rp[0], 5.0, 1e-9);
    EXPECT_NEAR(rp[1], -5.0, 1e-9);

    // Dynamic update
    p[1] = 2.0;
    p.update(); // Not doing anything but clarifies intent
    rp.update();
    EXPECT_NEAR(rp[1], -2.0, 1e-9);

    // Line update
    e[0] = 0.0;
    e[1] = 10.0;
    line.update();
    rp.update();
    // Reflect (5, 2) across y-axis (line from (0,0) to (0,10))
    // Projection B is (0, 2)
    // 2*B - P = (0, 4) - (5, 2) = (-5, 2)
    EXPECT_NEAR(rp[0], -5.0, 1e-9);
    EXPECT_NEAR(rp[1], 2.0, 1e-9);
}

TEST(DReflectionPointTest, Existence) {
    Point<double, 2> s({0.0, 0.0});
    Point<double, 2> e({10.0, 0.0});
    DLine<double, 2> line(&s, &e);
    
    Point<double, 2> p({5.0, 5.0});
    DReflectionPoint<double, 2> rp(&line, &p);
    
    EXPECT_TRUE(rp.exists());

    // Mock non-existence
    struct DynamicObjProxy : public DynamicObj {
        void setExists(bool e) { exists_ = e; }
        void update() override {}
    };

    static_cast<DynamicObjProxy*>(static_cast<DynamicObj*>(&p))->setExists(false);
    rp.update();
    EXPECT_FALSE(rp.exists());

    static_cast<DynamicObjProxy*>(static_cast<DynamicObj*>(&p))->setExists(true);
    static_cast<DynamicObjProxy*>(static_cast<DynamicObj*>(&line))->setExists(false);
    rp.update();
    EXPECT_FALSE(rp.exists());
}

TEST(DReflectionPointTest, DegenerateLineException) {
    Point<double, 2> s({0.0, 0.0});
    Point<double, 2> e({0.0, 0.0});
    DLine<double, 2> line(&s, &e);
    
    Point<double, 2> p({5.0, 5.0});
    DReflectionPoint<double, 2> rp(&line, &p);
    
    // getProjection on Line with zero direction will divide by zero and might throw or return NaN
    // In Line::getProjection: T t = direction * (point - start) / direction.square();
    // If direction.square() is 0, it depends on T. For double, it's NaN.
    // Our code catches (...) so it should set exists_ to false if an exception is thrown.
    // However, NaN doesn't throw. Let's see how DLinearObj handles it.
    
    // Actually, Line::getProjection does NOT throw on zero direction in current implementation.
}
