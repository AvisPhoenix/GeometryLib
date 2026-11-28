/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/dynamic/DependencyGraph.hpp>
#include <GeometryLib/dynamic/DynamicObj.hpp>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <GeometryLib/dynamic/DIntersectPoint.hpp>
#include <GeometryLib/2-M/dynamic/DCircle.hpp>
#include <GeometryLib/dynamic/DReflectionPoint.hpp>
#include <vector>
#include <memory>

using namespace GeometryLib;

class MockDynamic : public DynamicObj {
public:
    int updateCount = 0;
    int order = -1;
    static inline int globalOrder = 0;
    std::function<void()> onUpdate;

    void update() override {
        updateCount++;
        order = ++globalOrder;
        if (onUpdate) onUpdate();
    }

    static void resetOrder() {
        globalOrder = 0;
    }
};

class DependencyGraphTest : public ::testing::Test {
protected:
    void SetUp() override {
        DependencyGraph::instance().clear();
        MockDynamic::resetOrder();
    }

    void TearDown() override {
        DependencyGraph::instance().clear();
    }
};

// ==========================================
// Unit Tests
// ==========================================

TEST_F(DependencyGraphTest, BasicRegistration) {
    MockDynamic a, b;
    DependencyGraph::instance().addDependency(&a, &b);
    EXPECT_EQ(DependencyGraph::instance().size(), 2);
}

TEST_F(DependencyGraphTest, TopologicalOrder_Chain) {
    MockDynamic a, b, c;
    DependencyGraph::instance().addDependency(&a, &b);
    DependencyGraph::instance().addDependency(&b, &c);

    a.notifyChanged();

    EXPECT_EQ(a.updateCount, 0);
    EXPECT_EQ(b.updateCount, 1);
    EXPECT_EQ(c.updateCount, 1);
    EXPECT_LT(b.order, c.order);
}

TEST_F(DependencyGraphTest, TopologicalOrder_Diamond) {
    MockDynamic a, b, c, d;
    DependencyGraph::instance().addDependency(&a, &b);
    DependencyGraph::instance().addDependency(&a, &c);
    DependencyGraph::instance().addDependency(&b, &d);
    DependencyGraph::instance().addDependency(&c, &d);

    a.notifyChanged();

    EXPECT_EQ(b.updateCount, 1);
    EXPECT_EQ(c.updateCount, 1);
    EXPECT_EQ(d.updateCount, 1);
    EXPECT_LT(b.order, d.order);
    EXPECT_LT(c.order, d.order);
}

TEST_F(DependencyGraphTest, CycleDetection) {
    MockDynamic a, b, c;
    DependencyGraph::instance().addDependency(&a, &b);
    DependencyGraph::instance().addDependency(&b, &c);
    EXPECT_THROW(DependencyGraph::instance().addDependency(&c, &a), std::logic_error);
}

TEST_F(DependencyGraphTest, SelfDependency) {
    MockDynamic a;
    EXPECT_THROW(DependencyGraph::instance().addDependency(&a, &a), std::logic_error);
}

TEST_F(DependencyGraphTest, NullPointer) {
    MockDynamic a;
    EXPECT_THROW(DependencyGraph::instance().addDependency(nullptr, &a), std::invalid_argument);
    EXPECT_THROW(DependencyGraph::instance().addDependency(&a, nullptr), std::invalid_argument);
}

TEST_F(DependencyGraphTest, IdempotentAdd) {
    MockDynamic a, b;
    DependencyGraph::instance().addDependency(&a, &b);
    DependencyGraph::instance().addDependency(&a, &b);
    EXPECT_EQ(DependencyGraph::instance().size(), 2);

    a.notifyChanged();
    EXPECT_EQ(b.updateCount, 1);
}

TEST_F(DependencyGraphTest, RemoveDependency) {
    MockDynamic a, b;
    DependencyGraph::instance().addDependency(&a, &b);
    DependencyGraph::instance().removeDependency(&a, &b);

    a.notifyChanged();
    EXPECT_EQ(b.updateCount, 0);
}

TEST_F(DependencyGraphTest, Unregister) {
    MockDynamic a;
    auto* b = new MockDynamic();
    MockDynamic c;

    DependencyGraph::instance().addDependency(&a, b);
    DependencyGraph::instance().addDependency(b, &c);

    DependencyGraph::instance().unregister(b);
    delete b;

    a.notifyChanged();
    EXPECT_EQ(c.updateCount, 0);
}

TEST_F(DependencyGraphTest, DestructorCleanup) {
    MockDynamic a;
    {
        MockDynamic b;
        DependencyGraph::instance().addDependency(&a, &b);
        EXPECT_EQ(DependencyGraph::instance().size(), 2);
    }
    EXPECT_EQ(DependencyGraph::instance().size(), 0);
}

TEST_F(DependencyGraphTest, EmptyNotify) {
    MockDynamic a;
    EXPECT_NO_THROW(a.notifyChanged());
}

TEST_F(DependencyGraphTest, DisconnectedComponents) {
    MockDynamic a, b, c, d;
    DependencyGraph::instance().addDependency(&a, &b);
    DependencyGraph::instance().addDependency(&c, &d);

    a.notifyChanged();
    EXPECT_EQ(b.updateCount, 1);
    EXPECT_EQ(c.updateCount, 0);
    EXPECT_EQ(d.updateCount, 0);
}

TEST_F(DependencyGraphTest, ExistencePropagation) {
    MockDynamic a, b, c;
    DependencyGraph::instance().addDependency(&a, &b);
    DependencyGraph::instance().addDependency(&b, &c);

    b.onUpdate = [&b]() {
        // b updates its state to non-existent
    };

    a.notifyChanged();
    EXPECT_EQ(b.updateCount, 1);
    EXPECT_EQ(c.updateCount, 1);
}

TEST_F(DependencyGraphTest, Clear) {
    MockDynamic a, b;
    DependencyGraph::instance().addDependency(&a, &b);
    EXPECT_GT(DependencyGraph::instance().size(), 0);
    DependencyGraph::instance().clear();
    EXPECT_EQ(DependencyGraph::instance().size(), 0);
}

// ==========================================
// Integration Tests
// ==========================================

TEST_F(DependencyGraphTest, PointMoveLine) {
    Point<double, 2> p1{0.0, 0.0};
    Point<double, 2> p2{1.0, 0.0};
    DLine<double, 2> line(&p1, &p2);

    EXPECT_DOUBLE_EQ(line.getEndTarget()[0], 1.0);
    p2.setPosition({2.0, 3.0});
    EXPECT_DOUBLE_EQ(line.getEndTarget()[0], 2.0);
    EXPECT_DOUBLE_EQ(line.getEndTarget()[1], 3.0);
}

TEST_F(DependencyGraphTest, PointMoveIntersection) {
    Point<double, 2> p1{0.0, 0.0};
    Point<double, 2> p2{2.0, 2.0};
    Point<double, 2> p3{0.0, 2.0};
    Point<double, 2> p4{2.0, 0.0};

    DLine<double, 2> line1(&p1, &p2);
    DLine<double, 2> line2(&p3, &p4);
    DIntersectPoint<double, 2> inter(&line1, &line2);

    EXPECT_NEAR(inter[0], 1.0, 1e-6);
    EXPECT_NEAR(inter[1], 1.0, 1e-6);

    p3.setPosition({0.0, 4.0});
    p4.setPosition({4.0, 0.0});

    EXPECT_NEAR(inter[0], 2.0, 1e-6);
    EXPECT_NEAR(inter[1], 2.0, 1e-6);
}

TEST_F(DependencyGraphTest, PointMoveCircle) {
    Point<double, 2> p1{0.0, 0.0};
    Point<double, 2> p2{2.0, 0.0};
    Point<double, 2> p3{0.0, 2.0};
    DCircle<double, 2> circle(&p1, &p2, &p3);

    EXPECT_NEAR(circle.getCenter()[0], 1.0, 1e-6);
    EXPECT_NEAR(circle.getCenter()[1], 1.0, 1e-6);

    p1.setPosition({0.0, 0.0});
    p2.setPosition({4.0, 0.0});
    p3.setPosition({0.0, 4.0});

    EXPECT_NEAR(circle.getCenter()[0], 2.0, 1e-6);
    EXPECT_NEAR(circle.getCenter()[1], 2.0, 1e-6);
}

TEST_F(DependencyGraphTest, PointMoveReflection) {
    Point<double, 2> l1{0.0, 0.0};
    Point<double, 2> l2{1.0, 0.0};
    DLine<double, 2> line(&l1, &l2);
    Point<double, 2> p{1.0, 2.0};
    DReflectionPoint<double, 2> refl(&line, &p);

    EXPECT_NEAR(refl[0], 1.0, 1e-6);
    EXPECT_NEAR(refl[1], -2.0, 1e-6);

    p.setPosition({3.0, 4.0});
    EXPECT_NEAR(refl[0], 3.0, 1e-6);
    EXPECT_NEAR(refl[1], -4.0, 1e-6);
}

TEST_F(DependencyGraphTest, DeepChain) {
    MockDynamic a, b, c, d, e;
    DependencyGraph::instance().addDependency(&a, &b);
    DependencyGraph::instance().addDependency(&b, &c);
    DependencyGraph::instance().addDependency(&c, &d);
    DependencyGraph::instance().addDependency(&d, &e);

    a.notifyChanged();

    EXPECT_EQ(b.updateCount, 1);
    EXPECT_EQ(c.updateCount, 1);
    EXPECT_EQ(d.updateCount, 1);
    EXPECT_EQ(e.updateCount, 1);
    EXPECT_LT(b.order, c.order);
    EXPECT_LT(c.order, d.order);
    EXPECT_LT(d.order, e.order);
}

TEST_F(DependencyGraphTest, DiamondDependency) {
    Point<double, 2> pCommon{0.0, 0.0};
    Point<double, 2> p1{2.0, 2.0};
    Point<double, 2> p2{2.0, -2.0};

    DLine<double, 2> line1(&pCommon, &p1);
    DLine<double, 2> line2(&pCommon, &p2);
    DIntersectPoint<double, 2> inter(&line1, &line2);

    EXPECT_NEAR(inter[0], 0.0, 1e-6);
    EXPECT_NEAR(inter[1], 0.0, 1e-6);

    pCommon.setPosition({1.0, 1.0});
    EXPECT_NEAR(inter[0], 1.0, 1e-6);
    EXPECT_NEAR(inter[1], 1.0, 1e-6);
}
