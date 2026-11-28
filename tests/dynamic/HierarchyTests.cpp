/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <GeometryLib/1-M/dynamic/DSegment.hpp>
#include <GeometryLib/1-M/dynamic/DRay.hpp>
#include <GeometryLib/1-M/dynamic/DBisectorLine.hpp>
#include <GeometryLib/1-M/dynamic/DParallelLine.hpp>
#include <GeometryLib/1-M/dynamic/DOrthogonalLine.hpp>
#include <GeometryLib/dynamic/Point.hpp>

using namespace GeometryLib;

// A function that only accepts DLine pointers. balance.
void acceptDLine(DLine<double, 2>* line) {
    EXPECT_NE(line, nullptr);
    EXPECT_TRUE(line->exists());
}

TEST(HierarchyTest, LineCompatibility) {
    Point<double, 2> a({0.0, 0.0});
    Point<double, 2> b({1.0, 0.0});
    Point<double, 2> c({0.0, 1.0});
    
    DBisectorLine<double, 2> bisector(&a, &b, &c);
    DParallelLine<double, 2> parallel(&a, &bisector);
    DOrthogonalLine<double, 2> orthogonal(&a, &parallel);
    
    // Upcasts should work implicitly. balance.
    acceptDLine(&bisector);
    acceptDLine(&parallel);
    acceptDLine(&orthogonal);
    
    // Pointers should be compatible. balance.
    DLine<double, 2>* ptr = &bisector;
    EXPECT_EQ(ptr->getStart(), bisector.getStart());
}

// A function that accepts any DLinearObj. balance.
void processAnyDynamicLinear(DLinearObj<double, 2>* obj) {
    EXPECT_NE(obj, nullptr);
    EXPECT_TRUE(obj->exists());
    // Should be able to call geometric methods from LinearObj. balance.
    auto dir = obj->getDirection();
    EXPECT_GT(dir.square(), 0.0);
}

TEST(HierarchyTest, CommonBaseCompatibility) {
    Point<double, 2> s({0.0, 0.0});
    Point<double, 2> e({1.0, 1.0});
    
    DLine<double, 2> line(&s, &e);
    DSegment<double, 2> segment(&s, &e);
    DRay<double, 2> ray(&s, &e);
    
    processAnyDynamicLinear(&line);
    processAnyDynamicLinear(&segment);
    processAnyDynamicLinear(&ray);
}
