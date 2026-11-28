#include <gtest/gtest.h>
#include <GeometryLib/builders/Point.hpp>
#include <cmath>

using namespace GeometryLib;

TEST(AngleTests, RightAngle2D) {
    Vector<double, 2> A{1.0, 0.0};
    Vector<double, 2> B{0.0, 0.0};
    Vector<double, 2> C{0.0, 1.0};

    double theta = angle(A, B, C);
    EXPECT_NEAR(theta, M_PI / 2.0, 1e-9);
}

TEST(AngleTests, RightAngle2D_Grad) {
    Vector<double, 2> A{1.0, 0.0};
    Vector<double, 2> B{0.0, 0.0};
    Vector<double, 2> C{0.0, 1.0};

    double deg = angle(A, B, C, true);
    EXPECT_NEAR(deg, 90.0, 1e-9);
}

TEST(AngleTests, ReflexAngle2D) {
    // BA = (1, 0), BC = (0, -1) -> 270 degrees in CCW (oriented in 2D)
    Vector<double, 2> A{1.0, 0.0};
    Vector<double, 2> B{0.0, 0.0};
    Vector<double, 2> C{0.0, -1.0};

    double theta = angle(A, B, C);
    EXPECT_NEAR(theta, 3.0 * M_PI / 2.0, 1e-9);
}

TEST(AngleTests, ReflexAngle2D_Grad) {
    Vector<double, 2> A{1.0, 0.0};
    Vector<double, 2> B{0.0, 0.0};
    Vector<double, 2> C{0.0, -1.0};

    double deg = angle(A, B, C, true);
    EXPECT_NEAR(deg, 270.0, 1e-9);
}

TEST(AngleTests, ZeroAngle2D) {
    Vector<double, 2> A{1.0, 2.0};
    Vector<double, 2> B{0.0, 0.0};
    Vector<double, 2> C{1.0, 2.0};

    double theta = angle(A, B, C);
    EXPECT_NEAR(theta, 0.0, 1e-9);
}

TEST(AngleTests, StraightAngle2D) {
    Vector<double, 2> A{-1.0, 0.0};
    Vector<double, 2> B{0.0, 0.0};
    Vector<double, 2> C{2.0, 0.0};

    double theta = angle(A, B, C);
    EXPECT_NEAR(theta, M_PI, 1e-9);
}

TEST(AngleTests, AcuteAngle2D) {
    // 60 degrees: BA = (1, 0), BC = (0.5, sqrt(3)/2)
    Vector<double, 2> A{1.0, 0.0};
    Vector<double, 2> B{0.0, 0.0};
    Vector<double, 2> C{0.5, std::sqrt(3.0) / 2.0};

    double theta = angle(A, B, C);
    EXPECT_NEAR(theta, M_PI / 3.0, 1e-9);

    double deg = angle(A, B, C, true);
    EXPECT_NEAR(deg, 60.0, 1e-9);
}

TEST(AngleTests, ObtuseAngle2D) {
    // 120 degrees: BA = (1, 0), BC = (-0.5, sqrt(3)/2)
    Vector<double, 2> A{1.0, 0.0};
    Vector<double, 2> B{0.0, 0.0};
    Vector<double, 2> C{-0.5, std::sqrt(3.0) / 2.0};

    double theta = angle(A, B, C);
    EXPECT_NEAR(theta, 2.0 * M_PI / 3.0, 1e-9);

    double deg = angle(A, B, C, true);
    EXPECT_NEAR(deg, 120.0, 1e-9);
}

TEST(AngleTests, RightAngle3D) {
    Vector<double, 3> A{0.0, 1.0, 0.0};
    Vector<double, 3> B{0.0, 0.0, 0.0};
    Vector<double, 3> C{0.0, 0.0, 2.0};

    double theta = angle(A, B, C);
    EXPECT_NEAR(theta, M_PI / 2.0, 1e-9);
}

TEST(AngleTests, HigherDimension4D) {
    Vector<double, 4> A{1.0, 0.0, 0.0, 0.0};
    Vector<double, 4> B{0.0, 0.0, 0.0, 0.0};
    Vector<double, 4> C{0.0, 0.0, 0.0, 1.0};

    double theta = angle(A, B, C);
    EXPECT_NEAR(theta, M_PI / 2.0, 1e-9);
}

TEST(AngleTests, OrientedAngle_Positive) {
    // BA = (1, 0, 0), BC = (0, 1, 0), normal = (0, 0, 1) -> +90 deg (pi/2)
    Vector<double, 3> A{1.0, 0.0, 0.0};
    Vector<double, 3> B{0.0, 0.0, 0.0};
    Vector<double, 3> C{0.0, 1.0, 0.0};
    Vector<double, 3> normal{0.0, 0.0, 1.0};

    double theta = angle(A, B, C, normal);
    EXPECT_NEAR(theta, M_PI / 2.0, 1e-9);
}

TEST(AngleTests, OrientedAngle_Negative) {
    // BA = (1, 0, 0), BC = (0, -1, 0), normal = (0, 0, 1)
    // V2 = (0, -1, 0) - 0 = (0, -1, 0)
    // normal * V2 = (0, 0, 1) * (0, -1, 0) is 0 in 3D if normal is along z, wait:
    // Gram-schmidt:
    // U1 = (1, 0, 0)
    // proj = BC * U1 = 0
    // V2 = (0, -1, 0)
    // If normal has component along V2, orientation is negative!
    // Let normal = (0, 1, 0) -> normal * V2 = -1 < 0 -> theta = 2*pi - pi/2 = 3*pi/2
    Vector<double, 3> A{1.0, 0.0, 0.0};
    Vector<double, 3> B{0.0, 0.0, 0.0};
    Vector<double, 3> C{0.0, -1.0, 0.0};
    Vector<double, 3> normal{0.0, 1.0, 0.0};

    double theta = angle(A, B, C, normal);
    EXPECT_NEAR(theta, 3.0 * M_PI / 2.0, 1e-9);
}

TEST(AngleTests, OrientedAngle_Grad) {
    Vector<double, 3> A{1.0, 0.0, 0.0};
    Vector<double, 3> B{0.0, 0.0, 0.0};
    Vector<double, 3> C{0.0, -1.0, 0.0};
    Vector<double, 3> normal{0.0, 1.0, 0.0};

    double deg = angle(A, B, C, normal, true);
    EXPECT_NEAR(deg, 270.0, 1e-9);
}

TEST(AngleTests, ThrowOnA_equals_B) {
    Vector<double, 2> A{1.0, 1.0};
    Vector<double, 2> B{1.0, 1.0};
    Vector<double, 2> C{2.0, 3.0};

    EXPECT_THROW(angle(A, B, C), std::invalid_argument);
}

TEST(AngleTests, ThrowOnC_equals_B) {
    Vector<double, 2> A{2.0, 3.0};
    Vector<double, 2> B{1.0, 1.0};
    Vector<double, 2> C{1.0, 1.0};

    EXPECT_THROW(angle(A, B, C), std::invalid_argument);
}

TEST(AngleTests, ThrowOnAllEqual) {
    Vector<double, 2> A{1.0, 1.0};
    Vector<double, 2> B{1.0, 1.0};
    Vector<double, 2> C{1.0, 1.0};

    EXPECT_THROW(angle(A, B, C), std::invalid_argument);
}
