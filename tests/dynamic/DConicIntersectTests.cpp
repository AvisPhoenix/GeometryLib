#include <gtest/gtest.h>
#include <GeometryLib/dynamic/Point.hpp>
#include <GeometryLib/dynamic/DSimpleNumber.hpp>
#include <GeometryLib/dynamic/DIntersectPoint.hpp>
#include <GeometryLib/1-M/dynamic/DLine.hpp>
#include <GeometryLib/2-M/dynamic/DEllipse.hpp>
#include <GeometryLib/2-M/dynamic/DEllipse2D.hpp>

using namespace GeometryLib;

TEST(DConicIntersectTests, DynamicLineEllipseIntersection) {
    Point<double, 2> p1({-10.0, 0.0});
    Point<double, 2> p2({10.0, 0.0});
    DLine<double, 2> line(&p1, &p2);

    Point<double, 2> f1({-3.0, 0.0});
    Point<double, 2> f2({3.0, 0.0});
    DSimpleNumber<double> sumDist;
    sumDist.setValue(10.0);
    DEllipse2D<double> ellipse(&f1, &f2, &sumDist);

    DIntersectPoint<double, 2> ip0(&line, &ellipse, 0);
    DIntersectPoint<double, 2> ip1(&line, &ellipse, 1);

    EXPECT_TRUE(ip0.exists());
    EXPECT_TRUE(ip1.exists());
    EXPECT_NEAR(std::abs(ip0[0]), 5.0, 1e-4);
    EXPECT_NEAR(std::abs(ip1[0]), 5.0, 1e-4);

    // Move line out of range: y = 10
    static_cast<Vector<double, 2>&>(p1) = Vector<double, 2>{-10.0, 10.0};
    static_cast<Vector<double, 2>&>(p2) = Vector<double, 2>{10.0, 10.0};
    line.update();
    ip0.update();
    ip1.update();

    EXPECT_FALSE(ip0.exists());
    EXPECT_FALSE(ip1.exists());

    // Move line back into range: y = 0
    static_cast<Vector<double, 2>&>(p1) = Vector<double, 2>{-10.0, 0.0};
    static_cast<Vector<double, 2>&>(p2) = Vector<double, 2>{10.0, 0.0};
    line.update();
    ip0.update();
    ip1.update();

    EXPECT_TRUE(ip0.exists());
    EXPECT_TRUE(ip1.exists());
    EXPECT_NEAR(std::abs(ip0[0]), 5.0, 1e-4);
}
