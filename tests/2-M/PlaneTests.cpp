/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/2-M/3D/Plane3D.hpp>
#include <GeometryLib/1-M/Line.hpp>
#include <GeometryLib/builders/Intersection.hpp>
#include <GeometryLib/Exceptions.hpp>

using namespace GeometryLib;

TEST(PlaneTest, ConstructorAndGetters) {
    Vector<double, 3> p{0, 0, 0};
    Vector<double, 3> e1{1, 0, 0};
    Vector<double, 3> e2{0, 1, 0};
    
    Plane<double, 3> plane(p, e1, e2);
    
    EXPECT_EQ(plane.getOrigin(), p);
    EXPECT_EQ(plane.getBasisE1(), e1);
    EXPECT_EQ(plane.getBasisE2(), e2);
}

TEST(PlaneTest, ParallelBasisThrows) {
    Vector<double, 3> p{0, 0, 0};
    Vector<double, 3> e1{1, 0, 0};
    Vector<double, 3> e2{2, 0, 0};
    
    EXPECT_THROW((Plane<double, 3>(p, e1, e2)), std::invalid_argument);
}

TEST(Plane3DTest, Normal) {
    Vector<double, 3> p{0, 0, 0};
    Vector<double, 3> e1{1, 0, 0};
    Vector<double, 3> e2{0, 1, 0};
    Plane3D<double> plane(p, e1, e2);
    
    Vector<double, 3> normal = plane.getNormal();
    EXPECT_NEAR(normal[0], 0, 1e-9);
    EXPECT_NEAR(normal[1], 0, 1e-9);
    EXPECT_NEAR(normal[2], 1, 1e-9);
}

TEST(Plane3DTest, Conversion) {
    Vector<double, 4> p{1, 2, 3, 4};
    Vector<double, 4> e1{1, 0, 0, 0};
    Vector<double, 4> e2{0, 1, 0, 0};
    Plane<double, 4> plane4d(p, e1, e2);
    
    Plane3D<double> plane3d(plane4d);
    
    EXPECT_EQ(plane3d.getOrigin()[0], 1);
    EXPECT_EQ(plane3d.getOrigin()[1], 2);
    EXPECT_EQ(plane3d.getOrigin()[2], 3);
    
    EXPECT_EQ(plane3d.getBasisE1()[0], 1);
    EXPECT_EQ(plane3d.getBasisE1()[1], 0);
    EXPECT_EQ(plane3d.getBasisE1()[2], 0);
    
    EXPECT_EQ(plane3d.getBasisE2()[0], 0);
    EXPECT_EQ(plane3d.getBasisE2()[1], 1);
    EXPECT_EQ(plane3d.getBasisE2()[2], 0);
}

TEST(PlaneTest, Projection) {
    Vector<double, 3> p{0, 0, 0};
    Vector<double, 3> e1{1, 0, 0};
    Vector<double, 3> e2{0, 1, 0};
    Plane<double, 3> plane(p, e1, e2);
    
    Vector<double, 3> pt{1, 2, 3};
    Vector<double, 3> proj = plane.getProjection(pt);
    
    EXPECT_NEAR(proj[0], 1, 1e-9);
    EXPECT_NEAR(proj[1], 2, 1e-9);
    EXPECT_NEAR(proj[2], 0, 1e-9);
}

TEST(PlaneTest, IsInside) {
    Vector<double, 3> p{0, 0, 0};
    Vector<double, 3> e1{1, 0, 0};
    Vector<double, 3> e2{0, 1, 0};
    Plane<double, 3> plane(p, e1, e2);
    
    EXPECT_TRUE(plane.isInside(Vector<double, 3>{0.5, 0.5, 0}));
    EXPECT_FALSE(plane.isInside(Vector<double, 3>{0.5, 0.5, 1}));
}

TEST(PlaneIntersectionTest, PlaneLineIntersection) {
    Plane<double, 3> P({0, 0, 0}, {1, 0, 0}, {0, 1, 0}); // XY plane
    Line<double, 3> L({0, 0, 1}, {0, 0, -1}); // Vertical line starting at (0,0,1) passing through (0,0,-1)
    
    Vector<double, 3> inter = intersect(P, L);
    EXPECT_NEAR(inter[0], 0, 1e-9);
    EXPECT_NEAR(inter[1], 0, 1e-9);
    EXPECT_NEAR(inter[2], 0, 1e-9);
}

TEST(PlaneIntersectionTest, PlaneLineIntersection5DNonTrivial) {
    Plane<double, 5> P({0, 1, 4, 5, 9}, {1, 0, -1, 0, -2}, {-1, 0, -1, -4, -4}); 
    Line<double, 5> L({0, 2, 3, 3, 3}, {0, 4, 5, 7, 3}); 
    
    Vector<double, 5> inter = intersect(P, L);
    EXPECT_NEAR(inter[0], 0, 1e-9);
    EXPECT_NEAR(inter[1], 1, 1e-9);
    EXPECT_NEAR(inter[2], 2, 1e-9);
    EXPECT_NEAR(inter[3], 1, 1e-9);
    EXPECT_NEAR(inter[4], 3, 1e-9);
}

TEST(PlaneIntersectionTest, PlaneLineParallelNoInter) {
    Plane<double, 3> P({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    Line<double, 3> L({0, 0, 1}, {1, 0, 1}); // Parallel line at Z=1
    
    EXPECT_THROW((intersect(P, L)), NoIntersectionException);
}

TEST(PlaneIntersectionTest, PlaneLineInPlane) {
    Plane<double, 3> P({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    Line<double, 3> L({0, 0, 0}, {1, 0, 0}); // Line in XY plane
    
    EXPECT_THROW((intersect(P, L)), LineInPlaneException);
}

TEST(PlaneIntersectionTest, PlanePlaneIntersection3D) {
    Plane<double, 3> P1({0, 0, 0}, {1, 0, 0}, {0, 1, 0}); // XY plane
    Plane<double, 3> P2({0, 0, 0}, {1, 0, 0}, {0, 0, 1}); // XZ plane
    
    Line<double, 3> inter = intersect(P1, P2);
    // Intersection should be the X-axis
    EXPECT_NEAR(inter.getStart()[0], 0, 1e-9);
    EXPECT_NEAR(inter.getStart()[1], 0, 1e-9);
    EXPECT_NEAR(inter.getStart()[2], 0, 1e-9);
    
    Vector<double, 3> dir = inter.getDirection();
    dir.normalize();
    EXPECT_NEAR(std::abs(dir[0]), 1.0, 1e-9);
    EXPECT_NEAR(dir[1], 0, 1e-9);
    EXPECT_NEAR(dir[2], 0, 1e-9);
}

TEST(PlaneIntersectionTest, PlanePlaneIntersection4D) {
    Plane<double, 4> P1({0, 0, 0, 0}, {1, 0, 0, 0}, {0, 1, 0, 0}); // XY plane
    Plane<double, 4> P2({0, 0, 0, 0}, {1, 0, 0, 0}, {0, 0, 1, 0}); // XZ plane
    
    Line<double, 4> inter = intersect(P1, P2);
    // Intersection should be the X-axis
    EXPECT_NEAR(inter.getStart()[0], 0, 1e-9);
    EXPECT_NEAR(inter.getStart()[1], 0, 1e-9);
    EXPECT_NEAR(inter.getStart()[2], 0, 1e-9);
    EXPECT_NEAR(inter.getStart()[3], 0, 1e-9);
    
    Vector<double, 4> dir = inter.getDirection();
    dir.normalize();
    EXPECT_NEAR(std::abs(dir[0]), 1.0, 1e-9);
    EXPECT_NEAR(dir[1], 0, 1e-9);
    EXPECT_NEAR(dir[2], 0, 1e-9);
    EXPECT_NEAR(dir[3], 0, 1e-9);
}

TEST(PlaneIntersectionTest, PlanePlaneIntersection4DNonTrivial) {
    Plane<double, 4> P1( {5, 1, 1, 0}, {-3, 2, 1, 1}, {1, -2, -1, -1}); 
    Plane<double, 4> P2({-1,-1,-1,2}, {0,3,2,0}, {4,-1,0,-2});
    
    Line<double, 4> inter = intersect(P1, P2);

    EXPECT_TRUE(P1.isInside(inter.getStart()));
    EXPECT_TRUE(P2.isInside(inter.getStart()));
    EXPECT_TRUE(P1.isInside(inter.getEnd()));
    EXPECT_TRUE(P2.isInside(inter.getEnd()));
    EXPECT_TRUE(inter.isInside({1,3,2,1}));
    EXPECT_TRUE(inter.isInside({3,1,1,0}));
}


TEST(PlaneIntersectionTest, PlanePlaneParallelNoInter) {
    Plane<double, 4> P1({0, 0, 0, 0}, {1, 0, 0, 0}, {0, 1, 0, 0});
    Plane<double, 4> P2({0, 0, 1, 0}, {1, 0, 0, 0}, {0, 1, 0, 0}); // Parallel at Z=1
    
    EXPECT_THROW((intersect(P1, P2)), NoIntersectionException);
}

 TEST(PlaneIntersectionTest, PlanePlaneSame) {
     Plane<double, 5> P1({0, 0, 0, 0, 0}, {1, 0, 0, 0, 0}, {0, 1, 0, 0, 0});
     Plane<double, 5> P2({1, 1, 0, 0, 0}, {2, 1, 0, 0, 0}, {1, 2, 0, 0, 0}); // Same XY plane
     
     EXPECT_THROW((intersect(P1, P2)), AreSameObject);
 }

TEST(PlaneTest, Parallelism) {
    Plane<double, 3> P1({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    Plane<double, 3> P2({0, 0, 1}, {1, 0, 0}, {0, 1, 0}); // Parallel
    Plane<double, 3> P3({0, 0, 0}, {1, 0, 0}, {0, 0, 1}); // Not parallel
    
    EXPECT_TRUE(P1.isParallel(P2));
    EXPECT_TRUE(P2.isParallel(P1));
    EXPECT_FALSE(P1.isParallel(P3));

    // Same plane but different basis
    Plane<double, 3> P4({0, 0, 0}, {0, 1, 0}, {1, 0, 0});
    EXPECT_TRUE(P1.isParallel(P4));
}

TEST(PlaneTest, Equality) {
    Plane<double, 3> P1({0, 0, 0}, {1, 0, 0}, {0, 1, 0});
    Plane<double, 3> P2({0, 0, 0}, {0, 1, 0}, {1, 0, 0}); // Same plane, different basis
    Plane<double, 3> P3({1, 1, 0}, {1, 0, 0}, {0, 1, 0}); // Same plane, different origin
    Plane<double, 3> P4({0, 0, 1}, {1, 0, 0}, {0, 1, 0}); // Different plane, parallel
    Plane<double, 3> P5({0, 0, 0}, {1, 0, 0}, {0, 0, 1}); // Different plane, not parallel

    EXPECT_TRUE(P1 == P2);
    EXPECT_TRUE(P1 == P3);
    EXPECT_FALSE(P1 == P4);
    EXPECT_FALSE(P1 == P5);

    EXPECT_FALSE(P1 != P2);
    EXPECT_FALSE(P1 != P3);
    EXPECT_TRUE(P1 != P4);
    EXPECT_TRUE(P1 != P5);
}
