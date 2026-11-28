#include <gtest/gtest.h>
#include <GeometryLib/builders/Point.hpp>
#include <GeometryLib/2-M/Plane.hpp>
#include <GeometryLib/Exceptions.hpp>
#include <cmath>

using namespace GeometryLib;

TEST(PointFromAngleTests, ZeroAngle2D) {
    Vector<double, 2> A{0.0, 0.0};
    Vector<double, 2> B{3.0, 0.0};

    Vector<double, 2> P = pointFromAngle(A, B, 0.0);
    EXPECT_NEAR(P[0], 3.0, 1e-9);
    EXPECT_NEAR(P[1], 0.0, 1e-9);
}

TEST(PointFromAngleTests, RightAngle2D_Radians) {
    Vector<double, 2> A{0.0, 0.0};
    Vector<double, 2> B{2.0, 0.0};

    Vector<double, 2> P = pointFromAngle(A, B, M_PI / 2.0);
    EXPECT_NEAR(P[0], 0.0, 1e-9);
    EXPECT_NEAR(P[1], 2.0, 1e-9);
}

TEST(PointFromAngleTests, RightAngle2D_Degrees) {
    Vector<double, 2> A{0.0, 0.0};
    Vector<double, 2> B{2.0, 0.0};

    Vector<double, 2> P = pointFromAngle(A, B, 90.0, true);
    EXPECT_NEAR(P[0], 0.0, 1e-9);
    EXPECT_NEAR(P[1], 2.0, 1e-9);
}

TEST(PointFromAngleTests, StraightAngle2D) {
    Vector<double, 2> A{1.0, 1.0};
    Vector<double, 2> B{4.0, 1.0};

    Vector<double, 2> P = pointFromAngle(A, B, M_PI);
    // P should be 2A - B = (2 - 4, 2 - 1) = (-2, 1)
    EXPECT_NEAR(P[0], -2.0, 1e-9);
    EXPECT_NEAR(P[1], 1.0, 1e-9);
}

TEST(PointFromAngleTests, ReflexAngle2D) {
    Vector<double, 2> A{0.0, 0.0};
    Vector<double, 2> B{3.0, 0.0};

    Vector<double, 2> P = pointFromAngle(A, B, 3.0 * M_PI / 2.0);
    EXPECT_NEAR(P[0], 0.0, 1e-9);
    EXPECT_NEAR(P[1], -3.0, 1e-9);

    Vector<double, 2> P_deg = pointFromAngle(A, B, 270.0, true);
    EXPECT_NEAR(P_deg[0], 0.0, 1e-9);
    EXPECT_NEAR(P_deg[1], -3.0, 1e-9);
}

TEST(PointFromAngleTests, FullCircle2D) {
    Vector<double, 2> A{2.0, 3.0};
    Vector<double, 2> B{5.0, 7.0};

    Vector<double, 2> P = pointFromAngle(A, B, 2.0 * M_PI);
    EXPECT_NEAR(P[0], B[0], 1e-9);
    EXPECT_NEAR(P[1], B[1], 1e-9);

    Vector<double, 2> P_deg = pointFromAngle(A, B, 360.0, true);
    EXPECT_NEAR(P_deg[0], B[0], 1e-9);
    EXPECT_NEAR(P_deg[1], B[1], 1e-9);
}

TEST(PointFromAngleTests, NegativeAngle2D) {
    Vector<double, 2> A{0.0, 0.0};
    Vector<double, 2> B{1.0, 0.0};

    Vector<double, 2> P = pointFromAngle(A, B, -M_PI / 2.0);
    EXPECT_NEAR(P[0], 0.0, 1e-9);
    EXPECT_NEAR(P[1], -1.0, 1e-9);
}

TEST(PointFromAngleTests, AcuteAngles2D) {
    Vector<double, 2> A{0.0, 0.0};
    Vector<double, 2> B{2.0, 0.0};

    // 45 degrees: (sqrt(2), sqrt(2))
    Vector<double, 2> P45 = pointFromAngle(A, B, 45.0, true);
    EXPECT_NEAR(P45[0], std::sqrt(2.0), 1e-9);
    EXPECT_NEAR(P45[1], std::sqrt(2.0), 1e-9);

    // 60 degrees: (1.0, sqrt(3))
    Vector<double, 2> P60 = pointFromAngle(A, B, 60.0, true);
    EXPECT_NEAR(P60[0], 1.0, 1e-9);
    EXPECT_NEAR(P60[1], std::sqrt(3.0), 1e-9);
}

TEST(PointFromAngleTests, DistanceInvariance2D) {
    Vector<double, 2> A{1.5, -2.3};
    Vector<double, 2> B{4.2, 3.8};
    double expectedRadius = (B - A).norm2();

    for (double deg = -360.0; deg <= 720.0; deg += 37.5) {
        Vector<double, 2> P = pointFromAngle(A, B, deg, true);
        double actualRadius = (P - A).norm2();
        EXPECT_NEAR(actualRadius, expectedRadius, 1e-9);
    }
}

TEST(PointFromAngleTests, CoincidentPointsThrow2D) {
    Vector<double, 2> A{3.0, 4.0};
    Vector<double, 2> B{3.0, 4.0};

    EXPECT_THROW(pointFromAngle(A, B, 45.0), std::invalid_argument);
}

TEST(PointFromAngleTests, 3D_XYPlane) {
    Vector<double, 3> origin{0.0, 0.0, 0.0};
    Vector<double, 3> e1{1.0, 0.0, 0.0};
    Vector<double, 3> e2{0.0, 1.0, 0.0};
    Plane<double, 3> plane(origin, e1, e2);

    Vector<double, 3> A{1.0, 2.0, 0.0};
    Vector<double, 3> B{4.0, 2.0, 0.0};

    Vector<double, 3> P = pointFromAngle(A, B, plane, 90.0, true);
    EXPECT_NEAR(P[0], 1.0, 1e-9);
    EXPECT_NEAR(P[1], 5.0, 1e-9);
    EXPECT_NEAR(P[2], 0.0, 1e-9);
}

TEST(PointFromAngleTests, 3D_XZPlane) {
    Vector<double, 3> origin{0.0, 0.0, 0.0};
    Vector<double, 3> e1{1.0, 0.0, 0.0};
    Vector<double, 3> e2{0.0, 0.0, 1.0};
    Plane<double, 3> plane(origin, e1, e2);

    Vector<double, 3> A{0.0, 0.0, 0.0};
    Vector<double, 3> B{0.0, 0.0, 3.0};

    Vector<double, 3> P = pointFromAngle(A, B, plane, 90.0, true);
    EXPECT_NEAR(P[0], -3.0, 1e-9);
    EXPECT_NEAR(P[1], 0.0, 1e-9);
    EXPECT_NEAR(P[2], 0.0, 1e-9);
}

TEST(PointFromAngleTests, 3D_TiltedPlane) {
    Vector<double, 3> origin{1.0, 1.0, 1.0};
    Vector<double, 3> e1{1.0, -1.0, 0.0};
    Vector<double, 3> e2{0.0, 1.0, -1.0};
    Plane<double, 3> plane(origin, e1, e2);

    Vector<double, 3> A{1.0, 1.0, 1.0};
    Vector<double, 3> B = A + e1; // (2, 0, 1)

    // angle = 0 -> B
    Vector<double, 3> P0 = pointFromAngle(A, B, plane, 0.0);
    EXPECT_NEAR(P0[0], B[0], 1e-9);
    EXPECT_NEAR(P0[1], B[1], 1e-9);
    EXPECT_NEAR(P0[2], B[2], 1e-9);

    // angle = 180 deg -> 2A - B
    Vector<double, 3> P180 = pointFromAngle(A, B, plane, 180.0, true);
    Vector<double, 3> expected180 = A * 2.0 - B;
    EXPECT_NEAR(P180[0], expected180[0], 1e-9);
    EXPECT_NEAR(P180[1], expected180[1], 1e-9);
    EXPECT_NEAR(P180[2], expected180[2], 1e-9);

    // verify coplanarity and distance invariance for intermediate angles
    double r = (B - A).norm2();
    for (double deg = 0.0; deg <= 360.0; deg += 45.0) {
        Vector<double, 3> P = pointFromAngle(A, B, plane, deg, true);
        EXPECT_TRUE(plane.isInside(P, 1e-8));
        EXPECT_NEAR((P - A).norm2(), r, 1e-8);
    }
}

TEST(PointFromAngleTests, 3D_ShearedBasis) {
    Vector<double, 3> origin{0.0, 0.0, 0.0};
    Vector<double, 3> e1{1.0, 0.0, 0.0};
    Vector<double, 3> e2{1.0, 1.0, 0.0}; // not orthogonal to e1
    Plane<double, 3> plane(origin, e1, e2);

    Vector<double, 3> A{0.0, 0.0, 0.0};
    Vector<double, 3> B{2.0, 0.0, 0.0};

    Vector<double, 3> P = pointFromAngle(A, B, plane, 90.0, true);
    EXPECT_NEAR(P[0], 0.0, 1e-9);
    EXPECT_NEAR(P[1], 2.0, 1e-9);
    EXPECT_NEAR(P[2], 0.0, 1e-9);
}

TEST(PointFromAngleTests, FourDimensionalPlane) {
    Vector<double, 4> origin{0.0, 0.0, 0.0, 0.0};
    Vector<double, 4> e1{1.0, 0.0, 0.0, 0.0};
    Vector<double, 4> e2{0.0, 1.0, 0.0, 0.0};
    Plane<double, 4> plane(origin, e1, e2);

    Vector<double, 4> A{0.0, 0.0, 0.0, 0.0};
    Vector<double, 4> B{3.0, 0.0, 0.0, 0.0};

    Vector<double, 4> P = pointFromAngle(A, B, plane, 90.0, true);
    EXPECT_NEAR(P[0], 0.0, 1e-9);
    EXPECT_NEAR(P[1], 3.0, 1e-9);
    EXPECT_NEAR(P[2], 0.0, 1e-9);
    EXPECT_NEAR(P[3], 0.0, 1e-9);
}

TEST(PointFromAngleTests, Exceptions_PointNotOnPlane) {
    Vector<double, 3> origin{0.0, 0.0, 0.0};
    Vector<double, 3> e1{1.0, 0.0, 0.0};
    Vector<double, 3> e2{0.0, 1.0, 0.0};
    Plane<double, 3> plane(origin, e1, e2);

    Vector<double, 3> A_on{0.0, 0.0, 0.0};
    Vector<double, 3> B_on{2.0, 0.0, 0.0};
    Vector<double, 3> offPlane{0.0, 0.0, 5.0};

    EXPECT_THROW(pointFromAngle(offPlane, B_on, plane, 45.0), PointNotOnThePlaneException);
    EXPECT_THROW(pointFromAngle(A_on, offPlane, plane, 45.0), PointNotOnThePlaneException);
    EXPECT_THROW(pointFromAngle(A_on, A_on, plane, 45.0), std::invalid_argument);
}
