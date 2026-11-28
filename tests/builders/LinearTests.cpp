/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include <gtest/gtest.h>
#include "GeometryLib/builders/Linear.hpp"
#include "GeometryLib/2-M/Circle.hpp"

using namespace GeometryLib;

TEST(LinearGeneratorTest, LineFromPointDirection) {
    Vector<double, 3> start = {1.0, 2.0, 3.0};
    Vector<double, 3> direction = {0.0, 1.0, 0.0};
    
    auto line = lineFromPointDirection(start, direction);
    
    EXPECT_EQ(line.getStart(), start);
    EXPECT_EQ(line.getEnd(), start + direction);
    EXPECT_EQ(line.getDirection(), direction);
}

TEST(LinearGeneratorTest, RayFromPointDirection) {
    Vector<double, 3> start = {1.0, 2.0, 3.0};
    Vector<double, 3> direction = {0.0, 1.0, 0.0};
    
    auto ray = rayFromPointDirection(start, direction);
    
    EXPECT_EQ(ray.getStart(), start);
    EXPECT_EQ(ray.getEnd(), start + direction);
    EXPECT_EQ(ray.getDirection(), direction);
}

TEST(LinearGeneratorTest, SegmentFromPointDirection) {
    Vector<double, 3> start = {1.0, 2.0, 3.0};
    Vector<double, 3> direction = {0.0, 1.0, 0.0};
    
    auto segment = segmentFromPointDirection(start, direction);
    
    EXPECT_EQ(segment.getStart(), start);
    EXPECT_EQ(segment.getEnd(), start + direction);
    EXPECT_EQ(segment.getDirection(), direction);
}

TEST(LinearGeneratorTest, BisectorBuilders) {
    Vector<double, 2> a = {1.0, 0.0};
    Vector<double, 2> b = {0.0, 0.0};
    Vector<double, 2> c = {0.0, 1.0};
    
    // Bisector should go through (0.5, 0.5)
    Vector<double, 2> expected_e = {0.5, 0.5};
    
    auto lb = lineBisector(a, b, c);
    EXPECT_EQ(lb.getStart(), b);
    EXPECT_EQ(lb.getEnd(), expected_e);
    
    auto rb = rayBisector(a, b, c);
    EXPECT_EQ(rb.getStart(), b);
    EXPECT_EQ(rb.getEnd(), expected_e);
    
    auto sb = segmentBisector(a, b, c);
    EXPECT_EQ(sb.getStart(), b);
    EXPECT_EQ(sb.getEnd(), expected_e);
}

TEST(LinearGeneratorTest, ParallelBuilders) {
    Vector<double, 3> start = {1.0, 2.0, 3.0};
    Vector<double, 3> direction = {1.0, 0.0, 1.0};
    Line<double, 3> l1(start, start + direction);
    
    Vector<double, 3> p = {0.0, 0.0, 0.0};
    
    auto lp = lineParallel(l1, p);
    EXPECT_EQ(lp.getStart(), p);
    EXPECT_EQ(lp.getDirection(), direction);
    
    auto rp = rayParallel(l1, p);
    EXPECT_EQ(rp.getStart(), p);
    EXPECT_EQ(rp.getDirection(), direction);
    
    auto sp = segmentParallel(l1, p);
    EXPECT_EQ(sp.getStart(), p);
    EXPECT_EQ(sp.getDirection(), direction);
}

TEST(LinearGeneratorTest, OrthogonalBuilders) {
    // Horizontal line: y = 2
    Vector<double, 2> start = {0.0, 2.0};
    Vector<double, 2> end = {10.0, 2.0};
    Line<double, 2> l1(start, end);
    
    // Point above the line
    Vector<double, 2> a = {5.0, 5.0};
    
    // Orthogonal projection should be (5.0, 2.0)
    Vector<double, 2> expected_proj = {5.0, 2.0};
    
    auto lo = lineOrthogonal(l1, a);
    EXPECT_EQ(lo.getStart(), a);
    EXPECT_EQ(lo.getEnd(), expected_proj);
    
    auto ro = rayOrthogonal(l1, a);
    EXPECT_EQ(ro.getStart(), a);
    EXPECT_EQ(ro.getEnd(), expected_proj);
    
    auto so = segmentOrthogonal(l1, a);
    EXPECT_EQ(so.getStart(), a);
    EXPECT_EQ(so.getEnd(), expected_proj);
    
    // Test with Segment where projection is outside
    Segment<double, 2> s1({0.0, 2.0}, {1.0, 2.0});
    auto so2 = segmentOrthogonal(s1, a);
    EXPECT_EQ(so2.getStart(), a);
    EXPECT_EQ(so2.getEnd(), expected_proj); // Should still be (5, 2)
}

TEST(LinearGeneratorTest, PolarLineFromCircleBuilderTests) {
    // Circle at origin with radius 2 in 2D plane (standard e1, e2)
    Vector<double, 2> center = {0.0, 0.0};
    Vector<double, 2> e1 = {1.0, 0.0};
    Vector<double, 2> e2 = {0.0, 1.0};
    Circle<double, 2> circle(center, 2.0, e1, e2);

    // 5.1 Point on perimeter (2, 0)
    Vector<double, 2> pOnPerimeter = {2.0, 0.0};
    PolarLineFromCircleBuilder<double, 2> builderOnPerimeter(circle, pOnPerimeter);
    Line<double, 2> linePerimeter = builderOnPerimeter.build();
    // Q should be (2, 0) and direction should be (0, 2) normalized
    EXPECT_NEAR(linePerimeter.getStart()[0], 2.0, 1e-7);
    EXPECT_NEAR(linePerimeter.getStart()[1], 0.0, 1e-7);
    EXPECT_NEAR((linePerimeter.getEnd() - linePerimeter.getStart()) * (pOnPerimeter - center), 0.0, 1e-7);

    // 5.2 Point outside circle (4, 0) -> Q = (1, 0)
    Vector<double, 2> pOutside = {4.0, 0.0};
    PolarLineFromCircleBuilder<double, 2> builderOutside(circle, pOutside);
    Line<double, 2> lineOutside = builderOutside.build();
    EXPECT_NEAR(lineOutside.getStart()[0], 1.0, 1e-7);
    EXPECT_NEAR(lineOutside.getStart()[1], 0.0, 1e-7);

    // 5.3 Point inside circle (1, 0) -> Q = (4, 0)
    Vector<double, 2> pInside = {1.0, 0.0};
    PolarLineFromCircleBuilder<double, 2> builderInside(circle, pInside);
    Line<double, 2> lineInside = builderInside.build();
    EXPECT_NEAR(lineInside.getStart()[0], 4.0, 1e-7);
    EXPECT_NEAR(lineInside.getStart()[1], 0.0, 1e-7);

    // 5.4 Point at center (0, 0) throws std::invalid_argument
    Vector<double, 2> pCenter = {0.0, 0.0};
    PolarLineFromCircleBuilder<double, 2> builderCenter(circle, pCenter);
    EXPECT_THROW(builderCenter.build(), std::invalid_argument);

    // 5.5 Point not on plane (3D circle)
    Vector<double, 3> center3d = {0.0, 0.0, 0.0};
    Vector<double, 3> e1_3d = {1.0, 0.0, 0.0};
    Vector<double, 3> e2_3d = {0.0, 1.0, 0.0};
    Circle<double, 3> circle3d(center3d, 2.0, e1_3d, e2_3d);
    Vector<double, 3> pOffPlane = {2.0, 0.0, 1.0};
    PolarLineFromCircleBuilder<double, 3> builderOffPlane(circle3d, pOffPlane);
    EXPECT_THROW(builderOffPlane.build(), PointNotOnThePlaneException);

    // 5.7 Geometric duality check: Q on polar line of P implies P on polar line of Q
    Vector<double, 2> P = {3.0, 1.0};
    Line<double, 2> polarP = PolarLineFromCircleBuilder<double, 2>(circle, P).build();
    Vector<double, 2> Q = polarP.getStart();
    Line<double, 2> polarQ = PolarLineFromCircleBuilder<double, 2>(circle, Q).build();
    EXPECT_NEAR(polarQ.getDistance(P), 0.0, 1e-7);
}

